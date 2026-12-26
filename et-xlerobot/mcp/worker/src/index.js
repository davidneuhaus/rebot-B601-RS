// E.T. (XLeRobot) MCP v1 — Cloudflare Worker + Durable Object Relay
// Implements MCP Streamable HTTP (2025-03-26 / 2025-06-18 JSON-RPC 2.0)
// compatible with ElevenLabs Agents native Streamable HTTP MCP.

const SERVICE_NAME = "et-mcp";
const SERVICE_VERSION = "1.1.0";
const TOOL_CALL_TIMEOUT_MS = 25000;
const TOOL_TIMEOUTS_MS = {
  et_grasp_object: 60000,
  et_locate_object: 30000,
};
const VISION_LOCATE_MODELS = [
  "@cf/meta/llama-4-scout-17b-16e-instruct",
  "@cf/mistralai/mistral-small-3.1-24b-instruct",
  "@cf/google/gemma-4-26b-a4b-it",
];
const SUPPORTED_PROTOCOL_VERSIONS = ["2025-06-18", "2025-03-26", "2024-11-05"];

const SERVER_INSTRUCTIONS = [
  "You are controlling E.T., a WowRobo XLeRobot 0.4.0 (dual SO-101 6-DOF arms + 2-DOF pan/tilt head).",
  "Best practices:",
  "1. Call et_status first to verify battery voltage (>= 10.5 V) and current pose.",
  "2. Respect hardware safety bounds: arm reach r in [0.08, 0.235] m, z in [-0.08, 0.24] m, yaw in [-75, 75] deg; head pan in [-45, 45] deg, tilt in [-25, 30] deg.",
  "3. The safety sandbox refuses out-of-range targets instead of silently clipping. If a call is rejected, read the allowed bounds in the error and choose a valid target.",
  "4. Prefer et_run_sequence (up to 8 steps) for multi-step choreographies to reduce latency.",
  "5. Wheels are locked off by default. Use et_stop immediately if anything looks unsafe.",
].join(" ");

const ET_TOOLS = [
  {
    name: "et_status",
    description:
      "Read E.T.'s current hardware status: left/right 12 V supply voltage, active servo count, current joint ticks for both SO-101 arms and pan/tilt head, gripper states, wheels lock state, and operating mode (sim/live).",
    inputSchema: {
      type: "object",
      properties: {},
      additionalProperties: false,
    },
  },
  {
    name: "et_look",
    description:
      "Move E.T.'s 2-DOF pan/tilt head camera using either a named preset (center, left, right, up, down) or explicit angles pan_deg in [-45, 45] and tilt_deg in [-25, 30]. Out-of-range values are rejected (never silently clipped).",
    inputSchema: {
      type: "object",
      properties: {
        preset: {
          type: "string",
          enum: ["center", "left", "right", "up", "down"],
          description: "Named head orientation preset.",
        },
        pan_deg: {
          type: "number",
          minimum: -45,
          maximum: 45,
          description: "Horizontal pan angle in degrees (+left, -right), range [-45, 45].",
        },
        tilt_deg: {
          type: "number",
          minimum: -25,
          maximum: 30,
          description: "Vertical tilt angle in degrees (+up, -down), range [-25, 30].",
        },
        speed: {
          type: "number",
          minimum: 0.1,
          maximum: 1.0,
          description: "Normalized movement speed in [0.1, 1.0] (default 0.5).",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_move_arm",
    description:
      "Move E.T.'s left or right 6-DOF SO-101 arm to a 3D target (x, y, z) in meters in the robot view frame (x=forward, y=+left/-right, z=+up/-down relative to shoulder) using analytical 2-link IK. Safe bounds: 3D reach r in [0.08, 0.235] m, z in [-0.08, 0.24] m, yaw in [-75, 75] deg. Out-of-range targets are rejected.",
    inputSchema: {
      type: "object",
      required: ["arm", "x", "y", "z"],
      properties: {
        arm: {
          type: "string",
          enum: ["left", "right"],
          description: "Which arm to move.",
        },
        x: {
          type: "number",
          description: "Forward distance in meters (robot view frame).",
        },
        y: {
          type: "number",
          description: "Lateral offset in meters (+left, -right).",
        },
        z: {
          type: "number",
          description: "Vertical offset in meters relative to shoulder, range [-0.08, 0.24].",
        },
        wrist_pitch_deg: {
          type: "number",
          minimum: -80,
          maximum: 80,
          description: "Optional wrist pitch in degrees, range [-80, 80] (default 0).",
        },
        wrist_roll_deg: {
          type: "number",
          minimum: -90,
          maximum: 90,
          description: "Optional wrist roll in degrees, range [-90, 90] (default 0).",
        },
        speed: {
          type: "number",
          minimum: 0.1,
          maximum: 1.0,
          description: "Normalized movement speed in [0.1, 1.0] (default 0.5).",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_set_gripper",
    description:
      "Control E.T.'s left or right gripper (servo ID 6). soft_grip limits torque (reg 48 = 380/1000) for safe object holding; open restores full torque (reg 48 = 1000). Reports torque limit and sensed motor current (reg 69, 6.5 mA/unit).",
    inputSchema: {
      type: "object",
      required: ["arm", "mode"],
      properties: {
        arm: {
          type: "string",
          enum: ["left", "right"],
          description: "Which arm's gripper to actuate.",
        },
        mode: {
          type: "string",
          enum: ["open", "close", "soft_grip"],
          description: "Gripper action mode.",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_run_action",
    description:
      "Execute a pre-calibrated, expressive named gesture or interactive macro on E.T.",
    inputSchema: {
      type: "object",
      required: ["action"],
      properties: {
        action: {
          type: "string",
          enum: [
            "wave",
            "high_five",
            "fist_bump",
            "rock_paper_scissors",
            "shrug",
            "bow",
            "clap",
            "point_left",
            "point_right",
            "hold_object",
            "release_object",
            "nod",
            "shake_head",
          ],
          description: "Named gesture or action to execute.",
        },
        speed: {
          type: "number",
          minimum: 0.1,
          maximum: 1.0,
          description: "Optional speed multiplier in [0.1, 1.0] (default 0.6).",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_run_sequence",
    description:
      "Execute an ordered sequence of 1 to 8 steps (look, move_arm, set_gripper, run_action, pause, park) in one roundtrip. Performs all-or-nothing preflight validation before moving any servo: if any step is invalid, zero steps execute. Interruptible mid-motion via et_stop.",
    inputSchema: {
      type: "object",
      required: ["steps"],
      properties: {
        steps: {
          type: "array",
          minItems: 1,
          maxItems: 8,
          description: "Ordered list of 1..8 steps to validate and execute.",
          items: {
            type: "object",
            required: ["tool"],
            properties: {
              tool: {
                type: "string",
                enum: ["look", "move_arm", "set_gripper", "run_action", "pause", "park"],
                description: "Step operation type.",
              },
              args: {
                type: "object",
                description: "Arguments for the step tool (e.g. {seconds: 0.5} for pause).",
              },
            },
            additionalProperties: false,
          },
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_park",
    description:
      "Gently return both arms to E.T.'s calibrated folded start pose and head to neutral, then disable servo torque (reg 40 = 0).",
    inputSchema: {
      type: "object",
      properties: {
        speed: {
          type: "number",
          minimum: 0.1,
          maximum: 1.0,
          description: "Optional return speed in [0.1, 1.0] (default 0.4).",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_stop",
    description:
      "Immediate software E-stop: sets abort_event to interrupt any running motion on the next 20 ms tick, zeroes wheel speeds, and disables torque (reg 40 = 0) on all servos.",
    inputSchema: {
      type: "object",
      properties: {},
      additionalProperties: false,
    },
  },
  {
    name: "et_snap",
    description:
      "Capture a snapshot from one of E.T.'s 4 auto-discovered cameras: head, wrist_left, wrist_right, or room (external room webcam or MacBook built-in). Returns image payload and camera UID metadata.",
    inputSchema: {
      type: "object",
      properties: {
        camera: {
          type: "string",
          enum: ["head", "wrist_left", "wrist_right", "room"],
          description: "Camera to capture from (default 'head').",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_locate_object",
    description:
      "Capture a photo from one of E.T.'s cameras and locate a target object using 2D Vision Grounding. Returns normalized coordinates cx, cy in [0.0, 1.0], bounding box [x1, y1, x2, y2], confidence, and (for the head camera) projected table-plane coordinates [x_m, y_m] in meters.",
    inputSchema: {
      type: "object",
      required: ["target"],
      properties: {
        target: {
          type: "string",
          description: "Name or description of the object to locate (e.g. 'red pen', 'cup', 'Stift').",
        },
        camera: {
          type: "string",
          enum: ["head", "wrist_left", "wrist_right", "room"],
          description: "Which camera to inspect (default 'head').",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_grasp_object",
    description:
      "Closed-loop two-stage autonomous grasp: (1) locate target with head camera and map to coarse table (x, y), (2) move chosen arm to pre-grasp hover with open gripper, (3) run eye-in-hand wrist camera visual servoing to center over the object, (4) descend, soft-grip with reg 48=380 and current-sense verification (reg 69), lift and hold, (5) optionally capture a room-camera verification photo and save telemetry.",
    inputSchema: {
      type: "object",
      required: ["target"],
      properties: {
        target: {
          type: "string",
          description: "Object to grasp (e.g. 'red marker', 'Stift', 'kleine Tasse').",
        },
        arm: {
          type: "string",
          enum: ["auto", "left", "right"],
          description: "Arm to use ('auto' picks left for y>=0, right for y<0; default 'auto').",
        },
        z_table_m: {
          type: "number",
          minimum: -0.08,
          maximum: 0.15,
          description: "Table grasp height z in meters in robot frame (default -0.02).",
        },
        max_servo_steps: {
          type: "integer",
          minimum: 0,
          maximum: 6,
          description: "Maximum wrist-camera visual servoing iterations (default 4).",
        },
        verify_with_room_cam: {
          type: "boolean",
          description: "Capture a room camera verification photo after lifting (default true).",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_calibration_status",
    description:
      "Inspect E.T.'s head-camera hand-eye calibration state (calibrated flag, point count, RMS error in mm, z_table_m/z_hover_m defaults) and all 4 auto-discovered camera UIDs.",
    inputSchema: {
      type: "object",
      properties: {},
      additionalProperties: false,
    },
  },
  {
    name: "et_calibrate_point",
    description:
      "Add a head-camera hand-eye calibration correspondence (cx, cy) -> robot table (x_m, y_m), update table/hover heights, or reset calibration. Automatically solves the 2D projective homography once 4+ points are stored in ~/.et_hand_eye_cal.json.",
    inputSchema: {
      type: "object",
      properties: {
        action: {
          type: "string",
          enum: ["add", "reset", "set_heights"],
          description: "Calibration action (default 'add').",
        },
        cx: {
          type: "number",
          minimum: 0,
          maximum: 1,
          description: "Normalized head-camera x coordinate in [0, 1].",
        },
        cy: {
          type: "number",
          minimum: 0,
          maximum: 1,
          description: "Normalized head-camera y coordinate in [0, 1].",
        },
        x_m: {
          type: "number",
          description: "Known robot table x coordinate in meters.",
        },
        y_m: {
          type: "number",
          description: "Known robot table y coordinate in meters.",
        },
        z_table_m: {
          type: "number",
          minimum: -0.08,
          maximum: 0.15,
          description: "Optional table height z in meters.",
        },
        z_hover_m: {
          type: "number",
          minimum: 0.0,
          maximum: 0.22,
          description: "Optional pre-grasp hover height z in meters.",
        },
        label: {
          type: "string",
          description: "Optional point label.",
        },
      },
      additionalProperties: false,
    },
  },
];

const KNOWN_TOOL_NAMES = new Set(ET_TOOLS.map((t) => t.name));

const CORS_HEADERS = {
  "Access-Control-Allow-Origin": "*",
  "Access-Control-Allow-Methods": "GET, POST, DELETE, OPTIONS",
  "Access-Control-Allow-Headers":
    "Content-Type, Authorization, Accept, Mcp-Session-Id, Mcp-Protocol-Version",
  "Access-Control-Expose-Headers": "Mcp-Session-Id, Mcp-Protocol-Version",
};

function timingSafeEqual(a, b) {
  if (typeof a !== "string" || typeof b !== "string") return false;
  const enc = new TextEncoder();
  const ba = enc.encode(a);
  const bb = enc.encode(b);
  const len = Math.max(ba.length, bb.length);
  let diff = ba.length ^ bb.length;
  for (let i = 0; i < len; i++) {
    diff |= (ba[i] || 0) ^ (bb[i] || 0);
  }
  return diff === 0;
}

function extractBearer(request) {
  const auth = request.headers.get("Authorization") || "";
  if (auth.startsWith("Bearer ")) {
    return auth.slice(7).trim();
  }
  return null;
}

function jsonResponse(body, status = 200, extraHeaders = {}) {
  return new Response(JSON.stringify(body), {
    status,
    headers: {
      "Content-Type": "application/json; charset=utf-8",
      ...CORS_HEADERS,
      ...extraHeaders,
    },
  });
}

function jsonRpcError(id, code, message, data = undefined) {
  const err = { code, message };
  if (data !== undefined) err.data = data;
  return { jsonrpc: "2.0", id: id ?? null, error: err };
}

export class EtBridgeRelay {
  constructor(state, env) {
    this.state = state;
    this.env = env;
    this.bridgeWs = null;
    this.bridgeMeta = null;
    this.pending = new Map(); // id -> { resolve, timer }
  }

  _isBridgeConnected() {
    return this.bridgeWs !== null && this.bridgeWs.readyState === 1;
  }

  _rejectAllPending(reason) {
    for (const [id, entry] of this.pending.entries()) {
      clearTimeout(entry.timer);
      entry.resolve({
        ok: false,
        error: reason,
        code: "BRIDGE_DISCONNECTED",
      });
      this.pending.delete(id);
    }
  }

  async _handleBridgeWs(request) {
    const expected = this.env.BRIDGE_AUTH_TOKEN;
    if (!expected) {
      return jsonResponse({ ok: false, error: "Server missing BRIDGE_AUTH_TOKEN" }, 500);
    }
    const url = new URL(request.url);
    const provided = extractBearer(request) || url.searchParams.get("token");
    if (!provided || !timingSafeEqual(provided, expected)) {
      return jsonResponse({ ok: false, error: "Unauthorized" }, 401);
    }

    const upgrade = (request.headers.get("Upgrade") || "").toLowerCase();
    if (upgrade !== "websocket") {
      return jsonResponse({ ok: false, error: "Expected Upgrade: websocket" }, 426);
    }

    const pair = new WebSocketPair();
    const [client, server] = Object.values(pair);
    server.accept();

    // Replace any existing stale bridge socket cleanly
    if (this.bridgeWs && this.bridgeWs !== server) {
      const oldWs = this.bridgeWs;
      this.bridgeWs = null;
      this._rejectAllPending("Bridge reconnected; previous in-flight request cancelled");
      try {
        oldWs.close(1000, "Replaced by new bridge connection");
      } catch (_) {
        // ignore close error on stale socket
      }
    }

    this.bridgeWs = server;
    this.bridgeMeta = {
      connected_at: new Date().toISOString(),
      mode: url.searchParams.get("mode") || "unknown",
      last_seen: new Date().toISOString(),
    };

    server.addEventListener("message", (event) => {
      if (this.bridgeWs !== server) return;
      if (this.bridgeMeta) {
        this.bridgeMeta.last_seen = new Date().toISOString();
      }
      let msg;
      try {
        msg = JSON.parse(typeof event.data === "string" ? event.data : "");
      } catch (_) {
        return;
      }

      if (msg.type === "ping") {
        try {
          server.send(JSON.stringify({ type: "pong", ts: Date.now() }));
        } catch (_) {}
        return;
      }

      if (msg.type === "hello") {
        if (this.bridgeMeta) {
          if (msg.mode) this.bridgeMeta.mode = String(msg.mode);
          if (msg.version) this.bridgeMeta.version = String(msg.version);
        }
        try {
          server.send(
            JSON.stringify({
              type: "hello_ack",
              service: SERVICE_NAME,
              version: SERVICE_VERSION,
              ts: Date.now(),
            })
          );
        } catch (_) {}
        return;
      }

      if (msg.type === "tool_result" && msg.id) {
        const entry = this.pending.get(msg.id);
        if (entry) {
          clearTimeout(entry.timer);
          this.pending.delete(msg.id);
          entry.resolve({
            ok: Boolean(msg.ok),
            result: msg.result,
            error: msg.error,
          });
        }
      }
    });

    const onDisconnect = () => {
      if (this.bridgeWs === server) {
        this.bridgeWs = null;
        this.bridgeMeta = null;
        this._rejectAllPending("E.T. bridge disconnected during tool call");
      }
    };

    server.addEventListener("close", onDisconnect);
    server.addEventListener("error", onDisconnect);

    return new Response(null, { status: 101, webSocket: client });
  }

  async _forwardToolCall(name, args) {
    if (!KNOWN_TOOL_NAMES.has(name)) {
      return {
        content: [
          {
            type: "text",
            text: JSON.stringify({
              ok: false,
              error: `Unknown tool '${name}'. Valid tools: ${Array.from(KNOWN_TOOL_NAMES).join(", ")}`,
              code: "UNKNOWN_TOOL",
            }),
          },
        ],
        isError: true,
      };
    }

    if (!this._isBridgeConnected()) {
      return {
        content: [
          {
            type: "text",
            text: JSON.stringify({
              ok: false,
              error: "E.T. bridge is currently offline",
              code: "BRIDGE_OFFLINE",
            }),
          },
        ],
        isError: true,
      };
    }

    const callId = crypto.randomUUID();
    const timeoutMs = TOOL_TIMEOUTS_MS[name] || TOOL_CALL_TIMEOUT_MS;
    const resultPromise = new Promise((resolve) => {
      const timer = setTimeout(() => {
        this.pending.delete(callId);
        resolve({
          ok: false,
          error: `Tool call '${name}' timed out after ${timeoutMs / 1000}s`,
          code: "BRIDGE_TIMEOUT",
        });
      }, timeoutMs);
      this.pending.set(callId, { resolve, timer });
    });

    try {
      this.bridgeWs.send(
        JSON.stringify({
          type: "tool_call",
          id: callId,
          name,
          arguments: args || {},
        })
      );
    } catch (err) {
      const entry = this.pending.get(callId);
      if (entry) {
        clearTimeout(entry.timer);
        this.pending.delete(callId);
      }
      this.bridgeWs = null;
      this.bridgeMeta = null;
      return {
        content: [
          {
            type: "text",
            text: JSON.stringify({
              ok: false,
              error: "Failed to send tool call to E.T. bridge (connection lost)",
              code: "BRIDGE_SEND_ERROR",
            }),
          },
        ],
        isError: true,
      };
    }

    const res = await resultPromise;
    const payload = res.ok
      ? res.result ?? { ok: true }
      : { ok: false, error: res.error || "Tool execution failed", ...(res.result ? { details: res.result } : {}) };

    return {
      content: [
        {
          type: "text",
          text: typeof payload === "string" ? payload : JSON.stringify(payload, null, 2),
        },
      ],
      isError: !res.ok,
    };
  }

  async _handleRpcMessage(msg) {
    if (!msg || typeof msg !== "object" || msg.jsonrpc !== "2.0" || typeof msg.method !== "string") {
      return { response: jsonRpcError(msg?.id, -32600, "Invalid Request") };
    }

    const isNotification = msg.id === undefined || msg.id === null;
    const method = msg.method;
    const params = msg.params || {};

    // Notifications produce no JSON-RPC response body (HTTP 202)
    if (method === "notifications/initialized" || method === "notifications/cancelled") {
      return { notification: true };
    }
    if (isNotification && method.startsWith("notifications/")) {
      return { notification: true };
    }

    if (method === "initialize") {
      const requestedVersion = params.protocolVersion;
      const protocolVersion = SUPPORTED_PROTOCOL_VERSIONS.includes(requestedVersion)
        ? requestedVersion
        : "2025-03-26";
      const sessionId = crypto.randomUUID();
      return {
        headers: {
          "Mcp-Session-Id": sessionId,
          "Mcp-Protocol-Version": protocolVersion,
        },
        response: {
          jsonrpc: "2.0",
          id: msg.id,
          result: {
            protocolVersion,
            capabilities: {
              tools: { listChanged: false },
            },
            serverInfo: {
              name: SERVICE_NAME,
              version: SERVICE_VERSION,
            },
            instructions: SERVER_INSTRUCTIONS,
          },
        },
      };
    }

    if (method === "ping") {
      return { response: { jsonrpc: "2.0", id: msg.id, result: {} } };
    }

    if (method === "tools/list") {
      return {
        response: {
          jsonrpc: "2.0",
          id: msg.id,
          result: { tools: ET_TOOLS },
        },
      };
    }

    if (method === "tools/call") {
      const toolName = params.name;
      if (typeof toolName !== "string" || !toolName) {
        return { response: jsonRpcError(msg.id, -32602, "Missing required param 'name'") };
      }
      const toolResult = await this._forwardToolCall(toolName, params.arguments);
      return {
        response: {
          jsonrpc: "2.0",
          id: msg.id,
          result: toolResult,
        },
      };
    }

    return { response: jsonRpcError(msg.id, -32601, `Method not found: ${method}`) };
  }

  async _handleMcp(request) {
    const expected = this.env.MCP_AUTH_TOKEN;
    if (!expected) {
      return jsonResponse({ ok: false, error: "Server missing MCP_AUTH_TOKEN" }, 500);
    }
    const provided = extractBearer(request);
    if (!provided || !timingSafeEqual(provided, expected)) {
      return jsonResponse(
        jsonRpcError(null, -32001, "Unauthorized: invalid or missing Bearer token"),
        401,
        { "WWW-Authenticate": 'Bearer realm="et-mcp"' }
      );
    }

    if (request.method === "GET") {
      // Streamable HTTP allows 405 when server does not offer unsolicited SSE push
      return new Response(null, { status: 405, headers: { Allow: "POST, DELETE, OPTIONS", ...CORS_HEADERS } });
    }

    if (request.method === "DELETE") {
      return jsonResponse({ ok: true, message: "Session closed" }, 200);
    }

    if (request.method !== "POST") {
      return new Response(null, { status: 405, headers: { Allow: "POST, DELETE, OPTIONS", ...CORS_HEADERS } });
    }

    let body;
    try {
      body = await request.json();
    } catch (_) {
      return jsonResponse(jsonRpcError(null, -32700, "Parse error: invalid JSON"), 400);
    }

    if (Array.isArray(body)) {
      if (body.length === 0) {
        return jsonResponse(jsonRpcError(null, -32600, "Invalid Request: empty batch"), 400);
      }
      const results = await Promise.all(body.map((item) => this._handleRpcMessage(item)));
      const responses = results.filter((r) => !r.notification && r.response).map((r) => r.response);
      if (responses.length === 0) {
        return new Response(null, { status: 202, headers: CORS_HEADERS });
      }
      return jsonResponse(responses, 200);
    }

    const res = await this._handleRpcMessage(body);
    if (res.notification) {
      return new Response(null, { status: 202, headers: CORS_HEADERS });
    }
    return jsonResponse(res.response, 200, res.headers || {});
  }

  async fetch(request) {
    if (request.method === "OPTIONS") {
      return new Response(null, { status: 204, headers: CORS_HEADERS });
    }

    const url = new URL(request.url);
    if (url.pathname === "/health" && request.method === "GET") {
      return jsonResponse({
        ok: true,
        service: SERVICE_NAME,
        version: SERVICE_VERSION,
        bridge_connected: this._isBridgeConnected(),
        bridge_mode: this.bridgeMeta ? this.bridgeMeta.mode : null,
        bridge_connected_at: this.bridgeMeta ? this.bridgeMeta.connected_at : null,
      });
    }

    if (url.pathname === "/ws/bridge") {
      return this._handleBridgeWs(request);
    }

    if (url.pathname === "/mcp") {
      return this._handleMcp(request);
    }

    return jsonResponse({ ok: false, error: "Not found" }, 404);
  }
}


function clamp01(v, fallback = 0.5) {
  const n = Number(v);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(0.0, Math.min(1.0, n));
}

function stripDataUrl(s) {
  const str = String(s || "").trim();
  const idx = str.indexOf("base64,");
  return idx !== -1 ? str.slice(idx + 7).trim() : str;
}

function extractFirstJsonObject(rawText) {
  const cleaned = String(rawText || "")
    .replace(/```(?:json)?/gi, "")
    .replace(/```/g, "")
    .trim();
  const start = cleaned.indexOf("{");
  const end = cleaned.lastIndexOf("}");
  if (start === -1 || end === -1 || end <= start) {
    return null;
  }
  try {
    return JSON.parse(cleaned.slice(start, end + 1));
  } catch (_) {
    return null;
  }
}

async function handleVisionLocate(request, env) {
  if (request.method !== "POST") {
    return jsonResponse({ ok: false, error: "Method not allowed" }, 405);
  }

  const provided = extractBearer(request);
  const validBridge = env.BRIDGE_AUTH_TOKEN && provided && timingSafeEqual(provided, env.BRIDGE_AUTH_TOKEN);
  const validMcp = env.MCP_AUTH_TOKEN && provided && timingSafeEqual(provided, env.MCP_AUTH_TOKEN);
  if (!validBridge && !validMcp) {
    return jsonResponse({ ok: false, error: "Unauthorized" }, 401);
  }

  if (!env.AI) {
    return jsonResponse({ ok: false, error: "Workers AI binding not configured" }, 500);
  }

  let body;
  try {
    body = await request.json();
  } catch (_) {
    return jsonResponse({ ok: false, error: "Invalid JSON body" }, 400);
  }

  const target = String(body?.target || "").trim();
  const camera = String(body?.camera || "head").trim();
  const b64 = stripDataUrl(body?.image_base64 || body?.image || "");
  if (!target) {
    return jsonResponse({ ok: false, error: "Missing required field 'target'" }, 400);
  }
  if (b64.length < 32) {
    return jsonResponse({ ok: false, error: "Missing or invalid 'image_base64'" }, 400);
  }

  const prompt = [
    `You are a precise 2D robotic vision grounding system viewing an image from camera '${camera}'.`,
    `Locate the object: "${target}".`,
    "Return ONLY a single valid JSON object (no markdown, no extra text) with these exact keys:",
    '{"found": boolean, "label": string, "cx": number, "cy": number, "bbox": [x1, y1, x2, y2], "confidence": number, "note": string}',
    "Coordinate convention: normalized image coordinates in [0.0, 1.0], where cx=0.0 is left edge, cx=1.0 is right edge, cy=0.0 is top edge, cy=1.0 is bottom edge.",
    "bbox must be [x1, y1, x2, y2] with 0.0 <= x1 < x2 <= 1.0 and 0.0 <= y1 < y2 <= 1.0, and cx=(x1+x2)/2, cy=(y1+y2)/2.",
    "If the target object is NOT clearly visible, set found=false, confidence=0.0, cx=0.5, cy=0.5, bbox=[0,0,0,0], and explain briefly in note.",
  ].join(" ");

  const errors = [];
  for (const model of VISION_LOCATE_MODELS) {
    try {
      const resp = await env.AI.run(model, {
        messages: [
          {
            role: "user",
            content: [
              { type: "text", text: prompt },
              { type: "image_url", image_url: { url: "data:image/jpeg;base64," + b64 } },
            ],
          },
        ],
        max_tokens: 220,
        temperature: 0.1,
      });
      const raw = resp?.response ?? resp?.choices?.[0]?.message?.content ?? "";
      let parsed = null;
      if (raw && typeof raw === "object" && !Array.isArray(raw)) {
        parsed = raw;
      } else {
        const text = (Array.isArray(raw) ? raw.map((p) => p?.text || "").join(" ") : String(raw)).trim();
        parsed = extractFirstJsonObject(text);
        if (!parsed || typeof parsed !== "object") {
          errors.push(`${model}: unparseable JSON (${text.slice(0, 120)})`);
          continue;
        }
      }

      const found = Boolean(parsed.found);
      let bbox = Array.isArray(parsed.bbox) && parsed.bbox.length === 4
        ? parsed.bbox.map((v) => clamp01(v, 0.0))
        : null;
      let cx = Number.isFinite(Number(parsed.cx)) ? clamp01(parsed.cx, 0.5) : null;
      let cy = Number.isFinite(Number(parsed.cy)) ? clamp01(parsed.cy, 0.5) : null;

      if (found) {
        if (bbox && bbox[2] > bbox[0] && bbox[3] > bbox[1]) {
          if (cx === null) cx = (bbox[0] + bbox[2]) / 2;
          if (cy === null) cy = (bbox[1] + bbox[3]) / 2;
        } else if (cx !== null && cy !== null) {
          bbox = [clamp01(cx - 0.08), clamp01(cy - 0.08), clamp01(cx + 0.08), clamp01(cy + 0.08)];
        } else {
          cx = 0.5;
          cy = 0.5;
          bbox = [0.42, 0.42, 0.58, 0.58];
        }
      } else {
        cx = 0.5;
        cy = 0.5;
        bbox = [0.0, 0.0, 0.0, 0.0];
      }

      return jsonResponse({
        ok: true,
        found,
        label: String(parsed.label || target).slice(0, 80),
        cx: Number(cx.toFixed(4)),
        cy: Number(cy.toFixed(4)),
        bbox: bbox.map((v) => Number(v.toFixed(4))),
        confidence: Number(clamp01(parsed.confidence, found ? 0.6 : 0.0).toFixed(3)),
        note: String(parsed.note || "").slice(0, 200),
        model,
      });
    } catch (err) {
      errors.push(`${model}: ${err?.message || String(err)}`);
    }
  }

  return jsonResponse({ ok: false, error: "vision_locate_failed", details: errors }, 502);
}

export default {
  async fetch(request, env) {
    if (request.method === "OPTIONS") {
      return new Response(null, { status: 204, headers: CORS_HEADERS });
    }
    const url = new URL(request.url);
    if (url.pathname === "/api/vision-locate") {
      return handleVisionLocate(request, env);
    }
    const id = env.ET_BRIDGE.idFromName("et-primary");
    const stub = env.ET_BRIDGE.get(id);
    return stub.fetch(request);
  },
};
