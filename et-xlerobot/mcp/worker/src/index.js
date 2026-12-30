// E.T. (XLeRobot) MCP v1 — Cloudflare Worker + Durable Object Relay
// Implements MCP Streamable HTTP (2025-03-26 / 2025-06-18 JSON-RPC 2.0)
// compatible with ElevenLabs Agents native Streamable HTTP MCP.

const SERVICE_NAME = "et-mcp";
const SERVICE_VERSION = "1.3.6";
const TOOL_CALL_TIMEOUT_MS = 25000;
const TOOL_TIMEOUTS_MS = {
  et_find_and_point: 180000,
  et_grasp_object: 60000,
  et_go_home: 420000,
  et_go_to: 420000,
  et_locate_object: 30000,
};
const VISION_LOCATE_MODELS = [
  "@cf/meta/llama-4-scout-17b-16e-instruct",
  "@cf/mistralai/mistral-small-3.1-24b-instruct",
  "@cf/google/gemma-4-26b-a4b-it",
];
const VISION_DETECT_MODELS = [
  "@cf/mistralai/mistral-small-3.1-24b-instruct",
  "@cf/meta/llama-4-scout-17b-16e-instruct",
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
  "5. Wheels can only be driven with et_drive, et_go_home, or et_go_to, which always enforce the LiDAR collision stop; drive only when explicitly asked. Use et_stop immediately if anything looks unsafe.",
].join(" ");

const NAV_ASYNC_TOOLS = new Set(["et_go_home", "et_go_to"]);
const NAV_REPLY_AFTER_MS = 90000;
const NAV_POLL_MAX_MS = 90000;

function navReply(payload, isError = false) {
  return {
    content: [{ type: "text", text: JSON.stringify(payload, null, 2) }],
    isError,
  };
}

const ET_TOOLS = [
  {
    name: "et_navigation_status",
    description: "Read-only status and final result of a navigation command (et_go_home or et_go_to). Use this when a navigation call returns status 'running'. Never start another drive while it is running. et_stop remains available.",
    inputSchema: {
      type: "object",
      properties: {
        navigation_id: { type: "string", description: "Navigation ID returned by the drive call. Omit for the latest navigation." },
        wait_s: { type: "number", minimum: 0, maximum: 90, description: "Seconds to wait for completion before returning status (default 30)." },
      },
      additionalProperties: false,
    },
    annotations: { readOnlyHint: true },
  },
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
    name: "et_drive",
    description:
      "Drive E.T.'s wheels for a limited time with the LiDAR collision guard always active. direction: forward | backward | turn_left (counter-clockwise) | turn_right (clockwise). duration_s is clamped to 0.1..8.0 (default 1.0), speed to 200..1100 (default 600). For forward/backward the LiDAR travel cone is checked before start and ~25 times per second while moving; E.T. stops immediately if an obstacle is closer than stop_distance_m (default from LiDAR config, minimum 0.25 m) or if the LiDAR signal is lost. et_stop aborts the drive. Wheels are always zeroed and their torque disabled afterwards. Only use when David explicitly asks E.T. to drive.",
    inputSchema: {
      type: "object",
      required: ["direction"],
      properties: {
        direction: {
          type: "string",
          enum: ["forward", "backward", "turn_left", "turn_right"],
          description: "Driving direction.",
        },
        duration_s: {
          type: "number",
          minimum: 0.1,
          maximum: 8.0,
          description: "Drive duration in seconds, clamped to [0.1, 8.0] (default 1.0).",
        },
        speed: {
          type: "integer",
          minimum: 200,
          maximum: 1100,
          description: "Wheel speed, clamped to [200, 1100] (default 600).",
        },
        stop_distance_m: {
          type: "number",
          minimum: 0.25,
          description: "Optional LiDAR stop distance in meters (default: LiDAR config stop_distance_m, never below 0.25).",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_save_waypoint",
    description:
      "Save E.T.'s current LiDAR 360-deg scan (averaged over 5 scans) as a named waypoint in ~/.et_map_graph.json (e.g. 'home', 'sofa', 'kueche') without moving any servos. Creates the room entry automatically if new.",
    inputSchema: {
      type: "object",
      properties: {
        name: {
          type: "string",
          description: "Waypoint name, e.g. 'home' (default 'home').",
        },
        room: {
          type: "string",
          description: "Room name/id, e.g. 'wohnzimmer' or 'kueche' (default 'start_room').",
        },
        scan_count: {
          type: "integer",
          minimum: 1,
          maximum: 10,
          description: "Number of LiDAR scans to average (default 5).",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_localize",
    description:
      "Read-only 2D LiDAR relocalization of E.T. against a saved waypoint in ~/.et_map_graph.json (default 'home'). Returns robot_x_m, robot_y_m, robot_yaw_deg, dist_to_goal_m, bearing_to_goal_deg, final_turn_deg, confidence, and elapsed_ms without moving any servos.",
    inputSchema: {
      type: "object",
      properties: {
        reference: {
          type: "string",
          description: "Reference waypoint name in ~/.et_map_graph.json (default 'home').",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_go_home",
    description:
      "Drive E.T. smoothly and continuously (zero stop-and-go pauses) back to 'home' or any saved room/waypoint in ~/.et_map_graph.json ('home', 'kueche', 'fernsehzimmer', etc.) including exact saved facing orientation. Uses continuous ~5 Hz closed-loop 2D LiDAR differential steering, fast local-window floor-map tracking, A* path planning, and continuous ~25 Hz 30 cm LiDAR collision protection. If still driving after 90 seconds, returns status 'running'; poll et_navigation_status (or et_status) and do not resend the drive command. Only use when David explicitly asks E.T. to drive or go home.",
    inputSchema: {
      type: "object",
      properties: {
        waypoint: {
          type: "string",
          description: "Target waypoint name (default 'home').",
        },
        mode: {
          type: "string",
          enum: ["continuous", "step"],
          description: "Driving mode: 'continuous' (default, smooth closed-loop LiDAR steering) or 'step' (legacy stop-and-go fallback).",
        },
        max_steps: {
          type: "integer",
          minimum: 1,
          maximum: 16,
          description: "Maximum closed-loop drive/turn steps when mode='step' (default 8).",
        },
        pos_tol_m: {
          type: "number",
          minimum: 0.02,
          maximum: 0.25,
          description: "Position arrival tolerance in meters (default 0.06).",
        },
        yaw_tol_deg: {
          type: "number",
          minimum: 2.0,
          maximum: 25.0,
          description: "Orientation arrival tolerance in degrees (default 6.0).",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_map_start",
    description:
      "Start background 2D LiDAR SLAM mapping (~2 Hz) on E.T. without moving any servos. Builds a 5 cm occupancy grid in ~/.et_floor_map.json aligned to E.T.'s saved 'home' frame (0,0,0) while David pushes E.T. through rooms.",
    inputSchema: {
      type: "object",
      properties: {
        reset: {
          type: "boolean",
          description: "If true, discard any previous ~/.et_floor_map.json and start a fresh map (default false).",
        },
        seed_home: {
          type: "boolean",
          description: "If true (default), seed a fresh map with ~/.et_home_scan.json at (0,0,0) so Home stays the origin.",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_map_stop",
    description:
      "Stop active 2D LiDAR SLAM mapping, save ~/.et_floor_map.json, render a 2D floor map PNG (~/.et_floor_map.png) with saved rooms and E.T.'s pose, and return mapping stats + map_png_path.",
    inputSchema: {
      type: "object",
      properties: {
        save: {
          type: "boolean",
          description: "Save ~/.et_floor_map.json before stopping (default true).",
        },
        render_png: {
          type: "boolean",
          description: "Render ~/.et_floor_map.png on stop (default true).",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_map_status",
    description:
      "Read-only status of E.T.'s 2D floor map & live SLAM mapping session: running flag, current pose, scans integrated/rejected, mapped area (m^2), saved rooms/waypoints, and optional freshly rendered ~/.et_floor_map.png.",
    inputSchema: {
      type: "object",
      properties: {
        render_png: {
          type: "boolean",
          description: "If true, render a fresh ~/.et_floor_map.png snapshot (default false).",
        },
      },
      additionalProperties: false,
    },
  },
  {
    name: "et_go_to",
    description:
      "Drive E.T. smoothly and continuously (zero stop-and-go pauses) to ANY named room or waypoint in ~/.et_map_graph.json (e.g. 'home', 'kueche', 'fernsehzimmer'; German umlauts like 'Küche' are normalized automatically). Uses A* path planning with doorway centering on ~/.et_floor_map.json, continuous ~5 Hz closed-loop LiDAR differential steering, fast local-window floor-map tracking, cautious doorway speed, and continuous ~25 Hz 30 cm LiDAR collision protection. Only use when David explicitly asks E.T. to drive.",
    inputSchema: {
      type: "object",
      properties: {
        target: {
          type: "string",
          description: "Target room or waypoint name (e.g. 'home', 'kueche', 'fernsehzimmer').",
        },
        mode: {
          type: "string",
          enum: ["continuous", "step"],
          description: "Driving mode: 'continuous' (default, smooth closed-loop LiDAR steering) or 'step' (legacy stop-and-go fallback).",
        },
        max_steps: {
          type: "integer",
          minimum: 1,
          maximum: 24,
          description: "Maximum closed-loop drive/turn steps when mode='step' (default 12).",
        },
        pos_tol_m: {
          type: "number",
          minimum: 0.02,
          maximum: 0.25,
          description: "Position arrival tolerance in meters (default 0.06).",
        },
        yaw_tol_deg: {
          type: "number",
          minimum: 2.0,
          maximum: 25.0,
          description: "Orientation arrival tolerance in degrees (default 6.0).",
        },
      },
      required: ["target"],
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
  {
    name: "et_find_and_point",
    description:
      "Find a described object (e.g. 'pinker Becher' / pink cup on a stool or table) with E.T.'s head camera + OpenAI Vision, estimate its direction and LiDAR distance, optionally drive safely toward it (continuous LiDAR collision stop, visual table-edge stop), then look at it and point at it with the right arm (closed gripper), hold briefly and park again. Only use when David explicitly asks E.T. to search for something and point at it.",
    inputSchema: {
      type: "object",
      properties: {
        target: {
          type: "string",
          description: "Object to find, German or English (default 'pinker Becher').",
        },
        approach: {
          type: "boolean",
          description: "If true (default), drive safely toward the object before pointing; if false, point from the current spot.",
        },
        stop_distance_m: {
          type: "number",
          minimum: 0.35,
          maximum: 1.5,
          description: "Safe stopping distance in front of the object/stool/table in meters (default 0.48).",
        },
        max_drive_m: {
          type: "number",
          minimum: 0.5,
          maximum: 8.0,
          description: "Maximum total forward travel in meters (default 6.0).",
        },
        hold_s: {
          type: "number",
          minimum: 1.0,
          maximum: 10.0,
          description: "Seconds to hold the pointing pose before parking (default 4.0).",
        },
        scan_angles_deg: {
          type: "array",
          items: { type: "number", minimum: -70, maximum: 70 },
          description: "Head pan scan angles in degrees, positive = left (default [0, -35, 35, -65, 65]).",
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

  async _saveNavigation(job) {
    const storage = this.state && this.state.storage;
    if (!storage) return;
    const saved = {
      id: job.id, tool: job.tool, started: job.started,
      status: job.status, result: job.result || null, ended: job.ended || null,
    };
    try {
      await storage.put("navigation:" + job.id, saved);
      await storage.put("navigation:latest", job.id);
    } catch (_) {
      // In-memory state remains available.
    }
  }

  _navigationPayload(job) {
    const end = job.ended || Date.now();
    const payload = {
      ok: job.status !== "failed",
      navigation_id: job.id,
      tool: job.tool,
      status: job.status,
      elapsed_s: Math.round((end - job.started) / 100) / 10,
    };
    if (job.status === "running") {
      payload.message = "E.T. is still driving. Call et_navigation_status with this navigation_id to wait for the result. Do not send another drive command. Use et_stop if needed.";
      payload.poll_tool = "et_navigation_status";
    } else if (job.result) {
      let result = job.result;
      try {
        result = JSON.parse(job.result.content[0].text);
      } catch (_) {}
      payload.result = result;
    }
    return payload;
  }

  async _navigationStatus(args) {
    if (!this.navigationJobs) this.navigationJobs = new Map();
    const storage = this.state && this.state.storage;
    let id = args && args.navigation_id;
    if (!id) id = this.latestNavigation;
    if (!id && storage) {
      try { id = await storage.get("navigation:latest"); } catch (_) {}
    }
    let job = id ? this.navigationJobs.get(id) : null;
    if (!job && id && storage) {
      try { job = await storage.get("navigation:" + id); } catch (_) {}
    }
    if (!job) {
      return navReply({ ok: false, error: "No navigation command found", code: "NAVIGATION_NOT_FOUND" }, true);
    }
    let wait = args && args.wait_s !== undefined ? Number(args.wait_s) : 30;
    if (!Number.isFinite(wait)) wait = 30;
    wait = Math.max(0, Math.min(NAV_POLL_MAX_MS / 1000, wait));
    if (job.status === "running" && job.done && wait > 0) {
      await this._waitNavigation(job.done, wait * 1000);
    }
    if (job.status === "running" && !job.done) {
      return navReply({
        ...this._navigationPayload(job),
        ok: false, status: "unknown",
        message: "The relay restarted during this navigation. Check et_status and localization before sending another drive command.",
      }, true);
    }
    return navReply(this._navigationPayload(job), job.status === "failed");
  }

  async _waitNavigation(promise, ms) {
    let timer;
    try {
      return await Promise.race([
        promise,
        new Promise((resolve) => { timer = setTimeout(() => resolve(null), ms); }),
      ]);
    } finally {
      clearTimeout(timer);
    }
  }

  async _forwardToolCall(name, args) {
    if (name === "et_navigation_status") return this._navigationStatus(args || {});
    if (NAV_ASYNC_TOOLS.has(name)) {
      if (!this.navigationJobs) this.navigationJobs = new Map();
      for (const existing of this.navigationJobs.values()) {
        if (existing.status === "running") {
          return navReply({
            ...this._navigationPayload(existing),
            ok: false,
            code: "NAVIGATION_BUSY",
            error: "Another navigation command is still running; no new command was sent.",
          }, true);
        }
      }
      if (!this._isBridgeConnected()) return this._sendToolCall(name, args);
      const job = {
        id: crypto.randomUUID(), tool: name, started: Date.now(),
        status: "running", result: null, ended: null,
      };
      this.navigationJobs.set(job.id, job);
      this.latestNavigation = job.id;
      while (this.navigationJobs.size > 10) {
        const oldest = this.navigationJobs.keys().next().value;
        this.navigationJobs.delete(oldest);
        if (this.state && this.state.storage) {
          Promise.resolve().then(() => this.state.storage.delete("navigation:" + oldest)).catch(() => {});
        }
      }
      job.done = (async () => {
        let result;
        try {
          result = await this._sendToolCall(name, args);
        } catch (err) {
          result = navReply({ ok: false, error: String(err && err.message || err) }, true);
        }
        job.result = result;
        job.status = result && result.isError ? "failed" : "completed";
        job.ended = Date.now();
        await this._saveNavigation(job);
        return result;
      })();
      await this._saveNavigation(job);
      const result = await this._waitNavigation(job.done, NAV_REPLY_AFTER_MS);
      return result || navReply(this._navigationPayload(job));
    }
    const result = await this._sendToolCall(name, args);
    if (name === "et_status" && this.navigationJobs && this.latestNavigation) {
      const job = this.navigationJobs.get(this.latestNavigation);
      if (job) {
        return {
          ...result,
          content: [...(result.content || []), {
            type: "text", text: JSON.stringify({ navigation: this._navigationPayload(job) }),
          }],
        };
      }
    }
    return result;
  }

  async _sendToolCall(name, args) {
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


const OPENAI_VISION_MODEL = "gpt-4.1";
const OPENAI_COORD_PROMPT = [
  "Coordinates are on a 0-1000 scale for BOTH axes independently: x = horizontal position / image width * 1000 (0 = left edge, 1000 = right edge);",
  "y = vertical position / image height * 1000 (0 = top edge, 1000 = bottom edge). The image is wider than tall, so do not assume a square.",
  "box fields: x1 = left edge of the object, y1 = top edge, x2 = right edge, y2 = bottom edge. Give absolute edge positions, never width or height.",
  "The box must tightly touch the outermost visible pixels of the object, including thin parts such as legs, branches and open flaps.",
].join(" ");

const OPENAI_EDGE_SCHEMA = {
  type: "object",
  additionalProperties: false,
  properties: { x1: { type: "number" }, y1: { type: "number" }, x2: { type: "number" }, y2: { type: "number" } },
  required: ["x1", "y1", "x2", "y2"],
};
const OPENAI_DETECT_SCHEMA = {
  type: "object",
  additionalProperties: false,
  properties: {
    objects: {
      type: "array",
      items: {
        type: "object",
        additionalProperties: false,
        properties: {
          label: { type: "string" },
          confidence: { type: "number" },
          box: OPENAI_EDGE_SCHEMA,
          is_focus: { type: "boolean" },
        },
        required: ["label", "confidence", "box", "is_focus"],
      },
    },
  },
  required: ["objects"],
};
const OPENAI_LOCATE_SCHEMA = {
  type: "object",
  additionalProperties: false,
  properties: {
    found: { type: "boolean" },
    label: { type: "string" },
    box: OPENAI_EDGE_SCHEMA,
    confidence: { type: "number" },
    note: { type: "string" },
  },
  required: ["found", "label", "box", "confidence", "note"],
};

function openaiDetectPrompt(target, maxObjects) {
  const parts = [
    "You are a precise object detector for a home robot camera.",
    "Detect every distinct physical object: boxes, cartons, furniture, stands, plants, appliances, bags, toys.",
    "Use short English snake_case labels such as white_box, cardboard_box, music_stand, christmas_tree, chair, armchair, sofa, table, stove, ladder_shelf.",
    "A pale/beige open cardboard shipping box is labeled white_box.",
    "Do not return the floor, walls, doors or the whole image as an object.",
    `Return at most ${maxObjects} objects.`,
  ];
  if (target) {
    parts.push(
      `FOCUS: the user is looking for "${target}" (German or English; weisse Schachtel = white/cream/beige/light cardboard box or open shipping box; Notenstaender = music stand; Weihnachtsbaum = Christmas tree). Locate every object matching that description precisely, set is_focus=true on the matches and list them first; set is_focus=false on all other objects.`,
    );
  } else {
    parts.push("Set is_focus=false for every object.");
  }
  parts.push(OPENAI_COORD_PROMPT);
  return parts.join(" ");
}

function openaiLocatePrompt(target, camera) {
  const isWrist = /^wrist_|_wrist$/i.test(String(camera || ""));
  const parts = [
    `You are a precise 2D object grounding system for a home robot camera '${camera}'.`,
    `Locate the single object described as "${target}". The description may be German or English. Match by meaning, including synonyms and close colors.`,
    "weisse Schachtel / weiße Schachtel / white box = a white or light-colored box, carton, or small product box (IMPORTANT: from a head-on camera angle, a small white box/carton with printed text on its front face often looks like a flat white card or sheet of paper — still locate it as the white box!). Match size and color faithfully (prefer a small white box over a large brown/beige open shipping carton on the floor). Notenständer = music stand. Weihnachtsbaum = Christmas tree. Stift = pen. Becher/Tasse = cup or mug. Buch = book.",
  ];
  if (isWrist) {
    parts.push(
      "WRIST CAMERA CLOSE-UP: This camera is mounted on the robot's wrist looking forward/down past the robot's two white-and-black 3D-printed gripper jaws at the bottom of the frame. NEVER detect or include the robot's own gripper jaws as the target object.",
      "Because this is a close-up wrist view, background or surface context words in the description (such as 'auf dem Notenständer' / 'on the music stand' / 'on the table') may be partially or fully cropped out — ignore missing surface context and locate the target object itself even if it is near the top/edge of the frame or partially cropped.",
      "If multiple boxes or candidates are visible, strongly prefer the foreground object closest to the gripper jaws that best matches the target's size and color.",
    );
  } else {
    parts.push(
      "Prefer the graspable object on the stand, table, or floor in front of the robot that best matches the description. If several objects match, choose the best-matching graspable one.",
    );
  }
  parts.push(
    "Set found=false only if nothing matching the object itself is visible; then box x1=y1=x2=y2=0 and confidence=0, and explain briefly in note.",
    OPENAI_COORD_PROMPT,
  );
  return parts.join(" ");
}

async function callOpenAIVision(env, b64, prompt, schema, name) {
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), 45000);
  try {
    const resp = await fetch("https://api.openai.com/v1/chat/completions", {
      method: "POST",
      signal: ctrl.signal,
      headers: {
        Authorization: "Bearer " + env.OPENAI_API_KEY,
        "Content-Type": "application/json",
      },
      body: JSON.stringify({
        model: OPENAI_VISION_MODEL,
        temperature: 0,
        max_tokens: 1800,
        response_format: { type: "json_schema", json_schema: { name, strict: true, schema } },
        messages: [
          {
            role: "user",
            content: [
              { type: "text", text: prompt },
              { type: "image_url", image_url: { url: "data:image/jpeg;base64," + b64, detail: "high" } },
            ],
          },
        ],
      }),
    });
    const text = await resp.text();
    if (!resp.ok) {
      throw new Error(`openai http ${resp.status}: ${text.slice(0, 200)}`);
    }
    const data = JSON.parse(text);
    const content = data?.choices?.[0]?.message?.content;
    if (!content) throw new Error("openai empty content");
    return JSON.parse(content);
  } finally {
    clearTimeout(timer);
  }
}

// Named edge box on the 0-1000 scale -> normalized [x1, y1, x2, y2].
function edgeBoxToNorm(box) {
  if (!box || typeof box !== "object") return null;
  let nums;
  if (Array.isArray(box)) nums = box.slice(0, 4).map(Number);
  else nums = [box.x1, box.y1, box.x2, box.y2].map(Number);
  if (nums.length < 4 || nums.some((v) => !Number.isFinite(v))) return null;
  const maxAbs = Math.max(...nums.map((v) => Math.abs(v)));
  const scale = maxAbs <= 1.5 ? 1 : 1000;
  let [a, b, c, d] = nums.map((v) => v / scale);
  const x1 = clamp01(Math.min(a, c), 0);
  const y1 = clamp01(Math.min(b, d), 0);
  const x2 = clamp01(Math.max(a, c), 1);
  const y2 = clamp01(Math.max(b, d), 1);
  if (!(x2 > x1 && y2 > y1)) return null;
  return [x1, y1, x2, y2].map((v) => Number(v.toFixed(4)));
}

function boxIou(a, b) {
  const ix1 = Math.max(a[0], b[0]);
  const iy1 = Math.max(a[1], b[1]);
  const ix2 = Math.min(a[2], b[2]);
  const iy2 = Math.min(a[3], b[3]);
  const inter = Math.max(0, ix2 - ix1) * Math.max(0, iy2 - iy1);
  const areaA = Math.max(0, a[2] - a[0]) * Math.max(0, a[3] - a[1]);
  const areaB = Math.max(0, b[2] - b[0]) * Math.max(0, b[3] - b[1]);
  const uni = areaA + areaB - inter;
  return uni > 0 ? inter / uni : 0;
}

function centerInside(inner, outer) {
  const cx = (inner[0] + inner[2]) / 2;
  const cy = (inner[1] + inner[3]) / 2;
  return cx >= outer[0] && cx <= outer[2] && cy >= outer[1] && cy <= outer[3];
}

async function openaiLocate(env, b64, target, camera) {
  const parsed = await callOpenAIVision(env, b64, openaiLocatePrompt(target, camera), OPENAI_LOCATE_SCHEMA, "locate");
  const found = Boolean(parsed.found);
  const bbox = found ? edgeBoxToNorm(parsed.box) : null;
  return {
    found: found && Boolean(bbox),
    label: String(parsed.label || target).slice(0, 80),
    bbox: bbox || [0, 0, 0, 0],
    confidence: Number(clamp01(parsed.confidence, found ? 0.6 : 0).toFixed(3)),
    note: String(parsed.note || "").slice(0, 200),
  };
}

async function openaiDetect(env, b64, target, maxObjects) {
  const parsed = await callOpenAIVision(env, b64, openaiDetectPrompt(target, maxObjects), OPENAI_DETECT_SCHEMA, "detect");
  const list = Array.isArray(parsed?.objects) ? parsed.objects : [];
  const out = [];
  for (const item of list) {
    if (!item || typeof item !== "object") continue;
    const bbox = edgeBoxToNorm(item.box || item.bbox);
    if (!bbox) continue;
    let conf = Number(item.confidence);
    if (!Number.isFinite(conf)) conf = 0.7;
    if (conf > 1 && conf <= 100) conf = conf / 100;
    out.push({
      label: slugLabel(item.label || "object"),
      confidence: Number(clamp01(conf, 0.7).toFixed(3)),
      bbox,
      cx: Number(((bbox[0] + bbox[2]) / 2).toFixed(4)),
      cy: Number(((bbox[1] + bbox[3]) / 2).toFixed(4)),
      is_focus: Boolean(target) && item.is_focus === true,
    });
  }
  return out.slice(0, maxObjects);
}

// Focus refinement: single-object grounding (gpt-4.1 locate) places boxes more
// tightly than multi-object detection, so the focused object gets the locate box.
function applyFocusLocate(objects, loc, target) {
  const objs = objects.map((o) => ({ ...o, is_focus: false }));
  if (!loc || !loc.found) {
    // Fall back to the detector's own focus flags / label matching.
    let any = false;
    for (let i = 0; i < objects.length; i++) {
      if (objects[i].is_focus) {
        objs[i].is_focus = true;
        any = true;
      }
    }
    if (!any) {
      const hit = pickDetectedTarget(objs, target);
      if (hit) hit.is_focus = true;
    }
    return { objects: objs, focus_source: any ? "detect" : "label_match" };
  }
  let bestIdx = -1;
  let bestIou = 0;
  objs.forEach((o, i) => {
    const iou = boxIou(o.bbox, loc.bbox);
    if (iou > bestIou) {
      bestIou = iou;
      bestIdx = i;
    }
  });
  if (bestIdx < 0 || (bestIou < 0.25 && !centerInside(objs[bestIdx].bbox, loc.bbox) && !centerInside(loc.bbox, objs[bestIdx].bbox))) {
    // Prefer a label match whose center lies inside the locate box.
    const cand = objs
      .map((o, i) => ({ o, i }))
      .filter(({ o }) => labelMatchesTarget(target, o.label) >= 3 && (centerInside(o.bbox, loc.bbox) || centerInside(loc.bbox, o.bbox)));
    bestIdx = cand.length ? cand[0].i : -1;
  }
  const focused = {
    label: bestIdx >= 0 ? objs[bestIdx].label : slugLabel(loc.label || target),
    confidence: loc.confidence,
    bbox: loc.bbox,
    cx: Number(((loc.bbox[0] + loc.bbox[2]) / 2).toFixed(4)),
    cy: Number(((loc.bbox[1] + loc.bbox[3]) / 2).toFixed(4)),
    is_focus: true,
    focus_query: target,
  };
  if (bestIdx >= 0) objs.splice(bestIdx, 1);
  // Drop detector duplicates that sit on the same focused object.
  const rest = objs.filter((o) => !(boxIou(o.bbox, loc.bbox) > 0.6));
  return { objects: [focused, ...rest], focus_source: "locate" };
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

  if (!env.AI && !env.OPENAI_API_KEY) {
    return jsonResponse({ ok: false, error: "Workers AI binding not configured" }, 500);
  }

  let body;
  try {
    body = await request.json();
  } catch (_) {
    return jsonResponse({ ok: false, error: "Invalid JSON body" }, 400);
  }

  const target = String(body?.target || body?.focus || "").trim();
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
    `Locate the object described as: "${target}".`,
    "The description may be German or English. Match by meaning, including synonyms and close colors.",
    "Examples: 'weiße Schachtel' / 'weisse Schachtel' / 'white box' = a white, cream, beige or light cardboard box, carton, parcel or open shipping box (Schachtel, Karton, Kiste, Paket).",
    "'Stift' = pen, 'Becher'/'Tasse' = cup or mug, 'Buch' = book. Do not reject a match only because the shade is slightly off or the box is open.",
    "Ignore decorations and background clutter unless they are the requested object. Prefer the graspable object on the floor or table in front of the robot.",
    "If several candidates match, choose the most prominent one that best fits the description.",
    "Return ONLY a single valid JSON object (no markdown, no extra text) with these exact keys:",
    '{"found": boolean, "label": string, "cx": number, "cy": number, "bbox": [x1, y1, x2, y2], "confidence": number, "note": string}',
    "Coordinate convention: normalized image coordinates in [0.0, 1.0], where cx=0.0 is left edge, cx=1.0 is right edge, cy=0.0 is top edge, cy=1.0 is bottom edge.",
    "bbox must be [x1, y1, x2, y2] with 0.0 <= x1 < x2 <= 1.0 and 0.0 <= y1 < y2 <= 1.0, and cx=(x1+x2)/2, cy=(y1+y2)/2.",
    "Set found=false only if no object matching the description is visible. In that case use confidence=0.0, cx=0.5, cy=0.5, bbox=[0,0,0,0], and explain briefly in note.",
  ].join(" ");

  const requestedModel = String(body?.model || "").trim();
  const wantsCloudflare = requestedModel.startsWith("@cf/");
  const openaiErrors = [];
  const locateStarted = Date.now();
  if (env.OPENAI_API_KEY && !wantsCloudflare) {
    try {
      const loc = await openaiLocate(env, b64, target, camera);
      const bbox = loc.bbox;
      return jsonResponse({
        ok: true,
        found: loc.found,
        label: loc.label,
        cx: loc.found ? Number(((bbox[0] + bbox[2]) / 2).toFixed(4)) : 0.5,
        cy: loc.found ? Number(((bbox[1] + bbox[3]) / 2).toFixed(4)) : 0.5,
        bbox,
        confidence: loc.confidence,
        note: loc.note,
        model: "openai/" + OPENAI_VISION_MODEL,
        latency_ms: Date.now() - locateStarted,
      });
    } catch (err) {
      openaiErrors.push("openai/" + OPENAI_VISION_MODEL + ": " + (err?.message || String(err)));
    }
  }
  if (!env.AI) {
    return jsonResponse({ ok: false, error: "vision_locate_failed", details: openaiErrors }, 502);
  }
  const locateModels = requestedModel && VISION_LOCATE_MODELS.includes(requestedModel)
    ? [requestedModel]
    : VISION_LOCATE_MODELS;

  if (!requestedModel) {
    try {
      const detected = await detectObjectsWithModel(
        env,
        "@cf/mistralai/mistral-small-3.1-24b-instruct",
        b64,
        target,
        15,
      );
      const hit = pickDetectedTarget(detected, target);
      if (hit) {
        return jsonResponse({
          ok: true,
          found: true,
          label: hit.label,
          cx: hit.cx,
          cy: hit.cy,
          bbox: hit.bbox,
          confidence: hit.confidence,
          note: "matched via multi-object detection",
          model: "@cf/mistralai/mistral-small-3.1-24b-instruct",
          via: "vision-detect",
        });
      }
    } catch (_) {
      // Fall through to the single-object grounding prompt.
    }
  }

  const errors = [];
  for (const model of locateModels) {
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

  return jsonResponse({ ok: false, error: "vision_locate_failed", details: [...openaiErrors, ...errors] }, 502);
}


function salvageObjects(rawText) {
  const text = String(rawText || "");
  const objects = [];
  const re = /\{[^{}]*\}/g;
  let m;
  while ((m = re.exec(text))) {
    try {
      const obj = JSON.parse(m[0]);
      if (obj && typeof obj === "object" && (obj.bbox || obj.box || obj.box_2d || obj.bounding_box)) objects.push(obj);
    } catch (_) {}
  }
  return objects.length ? { objects } : null;
}

function extractJsonValue(rawText) {
  const cleaned = String(rawText || "")
    .replace(/```(?:json)?/gi, "")
    .replace(/```/g, "")
    .trim();
  const objStart = cleaned.indexOf("{");
  const arrStart = cleaned.indexOf("[");
  let start = -1;
  let endChar = "}";
  if (objStart === -1 && arrStart === -1) return null;
  if (arrStart !== -1 && (objStart === -1 || arrStart < objStart)) {
    start = arrStart;
    endChar = "]";
  } else {
    start = objStart;
    endChar = "}";
  }
  const end = cleaned.lastIndexOf(endChar);
  if (start === -1 || end === -1 || end <= start) return null;
  try {
    return JSON.parse(cleaned.slice(start, end + 1));
  } catch (_) {
    return null;
  }
}

function responseText(resp) {
  const raw = resp?.response ?? resp?.choices?.[0]?.message?.content ?? resp;
  if (raw && typeof raw === "object") return raw;
  return String(raw || "").trim();
}

function normalizeCoordScale(values) {
  const nums = values.filter((v) => Number.isFinite(v));
  if (!nums.length) return 1;
  const maxAbs = Math.max(...nums.map((v) => Math.abs(v)));
  if (maxAbs <= 1.5) return 1;
  if (maxAbs <= 100) return 100;
  if (maxAbs <= 1000) return 1000;
  return maxAbs;
}

function normalizeBox(rawBox, scaleHint) {
  if (!Array.isArray(rawBox) || rawBox.length < 4) return null;
  let nums = rawBox.slice(0, 4).map((v) => Number(v));
  if (nums.some((v) => !Number.isFinite(v))) return null;
  const scale = scaleHint || normalizeCoordScale(nums);
  nums = nums.map((v) => v / scale);
  let [a, b, c, d] = nums;
  let x1 = Math.min(a, c);
  let y1 = Math.min(b, d);
  let x2 = Math.max(a, c);
  let y2 = Math.max(b, d);
  x1 = clamp01(x1, 0);
  y1 = clamp01(y1, 0);
  x2 = clamp01(x2, 1);
  y2 = clamp01(y2, 1);
  if (!(x2 > x1 && y2 > y1)) return null;
  // Drop near-full-frame boxes that are usually the whole scene, unless tiny.
  return [x1, y1, x2, y2];
}

function slugLabel(label) {
  const s = String(label || "object")
    .trim()
    .toLowerCase()
    .replace(/[^a-z0-9äöüß]+/gi, "_")
    .replace(/^_+|_+$/g, "");
  return (s || "object").slice(0, 60);
}

function normalizeDetectedObjects(parsed, maxObjects) {
  let list = [];
  if (Array.isArray(parsed)) list = parsed;
  else if (parsed && typeof parsed === "object") {
    if (Array.isArray(parsed.objects)) list = parsed.objects;
    else if (Array.isArray(parsed.detections)) list = parsed.detections;
    else if (Array.isArray(parsed.items)) list = parsed.items;
  }
  const rawBoxes = [];
  for (const item of list) {
    if (!item || typeof item !== "object") continue;
    const box = item.bbox || item.box || item.bounding_box || item.box_2d;
    if (Array.isArray(box)) rawBoxes.push(...box.slice(0, 4).map(Number));
  }
  const scale = normalizeCoordScale(rawBoxes);
  const out = [];
  for (const item of list) {
    if (!item || typeof item !== "object") continue;
    const box = item.bbox || item.box || item.bounding_box || item.box_2d;
    const bbox = normalizeBox(box, scale);
    if (!bbox) continue;
    const label = slugLabel(item.label || item.name || item.class || item.object || "object");
    let conf = Number(item.confidence ?? item.score ?? item.probability);
    if (!Number.isFinite(conf)) conf = 0.7;
    if (conf > 1 && conf <= 100) conf = conf / 100;
    conf = clamp01(conf, 0.7);
    const cx = (bbox[0] + bbox[2]) / 2;
    const cy = (bbox[1] + bbox[3]) / 2;
    out.push({
      label,
      confidence: Number(conf.toFixed(3)),
      bbox: bbox.map((v) => Number(v.toFixed(4))),
      cx: Number(cx.toFixed(4)),
      cy: Number(cy.toFixed(4)),
    });
  }
  out.sort((a, b) => b.confidence - a.confidence);
  return out.slice(0, maxObjects);
}


function foldText(s) {
  return String(s || "")
    .toLowerCase()
    .replace(/ä/g, "ae")
    .replace(/ö/g, "oe")
    .replace(/ü/g, "ue")
    .replace(/ß/g, "ss");
}

function labelMatchesTarget(target, label) {
  const t = foldText(target);
  const l = foldText(label).replace(/_/g, " ");
  if (!t || !l) return 0;
  const groups = [
    ["schachtel", "karton", "kiste", "paket", "box", "carton", "parcel"],
    ["stift", "pen", "marker"],
    ["becher", "tasse", "cup", "mug"],
    ["buch", "book"],
    ["stuhl", "chair", "sessel", "armchair"],
    ["tisch", "table"],
    ["baum", "tree", "christmas"],
    ["stander", "staender", "stand", "noten"],
  ];
  let score = 0;
  for (const g of groups) {
    const tHit = g.some((w) => t.includes(w));
    const lHit = g.some((w) => l.includes(w));
    if (tHit && lHit) score += 3;
  }
  const words = t.split(/[^a-z0-9]+/).filter((w) => w.length >= 3);
  for (const w of words) {
    if (l.includes(w)) score += 2;
  }
  const wantsWhite = t.includes("weiss") || t.includes("white");
  if (wantsWhite && (l.includes("white") || l.includes("weiss"))) score += 2;
  if (wantsWhite && l.includes("cardboard")) score += 1;
  return score;
}

function pickDetectedTarget(objects, target) {
  let best = null;
  let bestScore = 0;
  for (const obj of objects || []) {
    const score = labelMatchesTarget(target, obj.label);
    if (score > bestScore) {
      best = obj;
      bestScore = score;
    }
  }
  return bestScore >= 3 ? best : null;
}

async function detectObjectsWithModel(env, model, b64, target, maxObjects) {
  const focusLine = target
    ? `The user is especially interested in: "${target}". Still list the other visible objects too, and include the focused object if it is present.`
    : "List every distinct graspable or notable object you can see.";
  const prompt = [
    "You are a multi-object detector for a home robot camera.",
    "Detect distinct physical objects: boxes, cartons, books, pens, cups, furniture, toys, plants, stands, bags.",
    "German and English names are both fine; prefer short English snake_case labels such as white_box, cardboard_box, book, pen, cup, chair, music_stand, christmas_tree.",
    "A light cardboard shipping box is a box even if it looks beige rather than pure white. If it is the pale open box, label it white_box.",
    "Do not label a music stand, ladder or floor as a box.",
    focusLine,
    `Return at most ${maxObjects} objects.`,
    "Return ONLY compact valid JSON (no markdown) of the form:",
    '{"objects":[{"label":"white_box","confidence":0.92,"bbox":[x1,y1,x2,y2]}]}',
    "bbox uses normalized coordinates in [0.0, 1.0]: x1 left, y1 top, x2 right, y2 bottom.",
    "Each box must tightly enclose that object. Do not invent objects that are not visible.",
    "Do not return the whole image as one object.",
  ].join(" ");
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
    max_tokens: 1800,
    temperature: 0.1,
  });
  const raw = responseText(resp);
  let parsed = null;
  if (raw && typeof raw === "object") parsed = raw;
  else parsed = extractJsonValue(raw);
  if (!parsed) parsed = salvageObjects(typeof raw === "string" ? raw : JSON.stringify(raw));
  if (!parsed) {
    const err = new Error(`unparseable JSON (${String(raw).slice(0, 180)})`);
    throw err;
  }
  return normalizeDetectedObjects(parsed, maxObjects);
}

async function handleVisionDetect(request, env) {
  if (request.method !== "POST") {
    return jsonResponse({ ok: false, error: "Method not allowed" }, 405);
  }

  const provided = extractBearer(request);
  const validBridge = env.BRIDGE_AUTH_TOKEN && provided && timingSafeEqual(provided, env.BRIDGE_AUTH_TOKEN);
  const validMcp = env.MCP_AUTH_TOKEN && provided && timingSafeEqual(provided, env.MCP_AUTH_TOKEN);
  if (!validBridge && !validMcp) {
    return jsonResponse({ ok: false, error: "Unauthorized" }, 401);
  }
  if (!env.AI && !env.OPENAI_API_KEY) {
    return jsonResponse({ ok: false, error: "Workers AI binding not configured" }, 500);
  }

  let body;
  try {
    body = await request.json();
  } catch (_) {
    return jsonResponse({ ok: false, error: "Invalid JSON body" }, 400);
  }

  const target = String(body?.target || body?.focus || "").trim().slice(0, 120);
  const b64 = stripDataUrl(body?.image_base64 || body?.image || "");
  let maxObjects = Number(body?.max_objects);
  if (!Number.isFinite(maxObjects)) maxObjects = 15;
  maxObjects = Math.max(1, Math.min(30, Math.round(maxObjects)));
  if (b64.length < 32) {
    return jsonResponse({ ok: false, error: "Missing or invalid 'image_base64'" }, 400);
  }

  const requestedModel = String(body?.model || "").trim();
  const wantsCloudflare = requestedModel.startsWith("@cf/");
  const openaiErrors = [];
  const started = Date.now();
  if (env.OPENAI_API_KEY && !wantsCloudflare) {
    try {
      const detectPromise = openaiDetect(env, b64, target, maxObjects);
      const locatePromise = target
        ? openaiLocate(env, b64, target, String(body?.camera || "head")).catch((err) => ({ found: false, error: String(err?.message || err) }))
        : Promise.resolve(null);
      const [objectsRaw, loc] = await Promise.all([detectPromise, locatePromise]);
      let objects = objectsRaw;
      let focusSource = null;
      let focusFound = null;
      if (target) {
        const applied = applyFocusLocate(objects, loc, target);
        objects = applied.objects;
        focusSource = applied.focus_source;
        focusFound = objects.some((o) => o.is_focus);
      } else {
        objects = objects.map((o) => ({ ...o, is_focus: false }));
      }
      if (objects.length || target) {
        return jsonResponse({
          ok: true,
          model: "openai/" + OPENAI_VISION_MODEL,
          objects,
          count: objects.length,
          latency_ms: Date.now() - started,
          target: target || null,
          focus: target || null,
          focus_found: focusFound,
          focus_source: focusSource,
        });
      }
      openaiErrors.push("openai/" + OPENAI_VISION_MODEL + ": no objects parsed");
    } catch (err) {
      openaiErrors.push("openai/" + OPENAI_VISION_MODEL + ": " + (err?.message || String(err)));
    }
  }
  if (!env.AI) {
    return jsonResponse({ ok: false, error: "vision_detect_failed", details: openaiErrors, latency_ms: Date.now() - started }, 502);
  }
  const models = requestedModel && VISION_LOCATE_MODELS.includes(requestedModel)
    ? [requestedModel]
    : VISION_DETECT_MODELS;

  const focusLine = target
    ? `The user is especially interested in: "${target}". Still list the other visible objects too, and include the focused object if it is present.`
    : "List every distinct graspable or notable object you can see.";

  const prompt = [
    "You are a multi-object detector for a home robot camera.",
    "Detect distinct physical objects: boxes, cartons, books, pens, cups, furniture, toys, plants, stands, bags.",
    "German and English names are both fine; prefer short English snake_case labels such as white_box, cardboard_box, book, pen, cup, chair, music_stand, christmas_tree.",
    "A light cardboard shipping box is a box even if it looks beige rather than pure white. Label it white_box or cardboard_box.",
    focusLine,
    `Return at most ${maxObjects} objects.`,
    "Return ONLY valid JSON (no markdown) of the form:",
    '{"objects":[{"label":"white_box","confidence":0.92,"bbox":[x1,y1,x2,y2]}]}',
    "bbox uses normalized coordinates in [0.0, 1.0]: x1 left, y1 top, x2 right, y2 bottom.",
    "Each box must tightly enclose that object. Do not invent objects that are not visible.",
    "Do not return the whole image as one object.",
  ].join(" ");

  const errors = [];
  for (const model of models) {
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
        max_tokens: 1800,
        temperature: 0.1,
      });
      const raw = responseText(resp);
      let parsed = null;
      if (raw && typeof raw === "object") parsed = raw;
      else parsed = extractJsonValue(raw);
      if (!parsed) parsed = salvageObjects(typeof raw === "string" ? raw : JSON.stringify(raw));
      if (!parsed) {
        errors.push(`${model}: unparseable JSON (${String(raw).slice(0, 180)})`);
        continue;
      }
      const objects = normalizeDetectedObjects(parsed, maxObjects);
      if (!objects.length) {
        errors.push(`${model}: no objects parsed`);
        continue;
      }
      return jsonResponse({
        ok: true,
        model,
        objects,
        count: objects.length,
        latency_ms: Date.now() - started,
        target: target || null,
      });
    } catch (err) {
      errors.push(`${model}: ${err?.message || String(err)}`);
    }
  }
  return jsonResponse({ ok: false, error: "vision_detect_failed", details: [...openaiErrors, ...errors], latency_ms: Date.now() - started }, 502);
}

const OPENAI_FIND_MODEL = "gpt-4.1";

function openaiFindPrompt(target) {
  return [
    "You are the vision system of a small home robot looking through its head camera.",
    `Find the object described as "${target}". The description may be German or English (pinker Becher / pinke Tasse = pink cup or mug; Becher = cup; Hocker = stool; Tisch = table).`,
    "Return JSON with: found (boolean), confidence (0..1), cx and cy = center of the object as fractions of image width/height (0..1, cx 0 = left edge, cy 0 = top edge), bbox_h = height of the object bounding box as a fraction of image height (0..1),",
    "est_distance_m = rough distance from the robot to the object in meters if you can estimate it, otherwise null,",
    "surface_type = what the object stands on: 'stool', 'table', 'floor' or 'other',",
    "table_edge_close = true only if a table edge / table top edge is close in front of the robot (large in the lower part of the image, roughly within ~0.6 m), otherwise false,",
    "description = one short sentence describing what you see (German or English).",
    "If the object is not visible, set found=false, confidence=0, and describe what is visible instead.",
  ].join(" ");
}

async function handleVisionFind(request, env) {
  if (request.method !== "POST") {
    return jsonResponse({ ok: false, error: "Method not allowed" }, 405);
  }
  const provided = extractBearer(request);
  const validBridge = env.BRIDGE_AUTH_TOKEN && provided && timingSafeEqual(provided, env.BRIDGE_AUTH_TOKEN);
  const validMcp = env.MCP_AUTH_TOKEN && provided && timingSafeEqual(provided, env.MCP_AUTH_TOKEN);
  if (!validBridge && !validMcp) {
    return jsonResponse({ ok: false, error: "Unauthorized" }, 401);
  }
  if (!env.OPENAI_API_KEY) {
    return jsonResponse({ ok: false, error: "OpenAI vision not configured" }, 500);
  }
  let body;
  try {
    body = await request.json();
  } catch (_) {
    return jsonResponse({ ok: false, error: "Invalid JSON" }, 400);
  }
  let b64 = String(body?.image_base64 || "");
  if (b64.startsWith("data:")) b64 = b64.split(",", 2)[1] || "";
  if (!b64) return jsonResponse({ ok: false, error: "image_base64 required" }, 400);
  const target = String(body?.target || "pinker Becher").slice(0, 120);
  const started = Date.now();
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), 45000);
  try {
    const resp = await fetch("https://api.openai.com/v1/chat/completions", {
      method: "POST",
      signal: ctrl.signal,
      headers: { Authorization: "Bearer " + env.OPENAI_API_KEY, "Content-Type": "application/json" },
      body: JSON.stringify({
        model: OPENAI_FIND_MODEL,
        temperature: 0,
        max_tokens: 600,
        response_format: { type: "json_object" },
        messages: [
          {
            role: "user",
            content: [
              { type: "text", text: openaiFindPrompt(target) },
              { type: "image_url", image_url: { url: "data:image/jpeg;base64," + b64, detail: "high" } },
            ],
          },
        ],
      }),
    });
    const text = await resp.text();
    if (!resp.ok) {
      return jsonResponse({ ok: false, error: `openai http ${resp.status}` }, 502);
    }
    const data = JSON.parse(text);
    const content = data?.choices?.[0]?.message?.content;
    const parsed = content ? JSON.parse(content) : null;
    if (!parsed || typeof parsed !== "object") {
      return jsonResponse({ ok: false, error: "openai empty content" }, 502);
    }
    return jsonResponse({ ok: true, ...parsed, target, model: OPENAI_FIND_MODEL, latency_ms: Date.now() - started });
  } catch (err) {
    return jsonResponse({ ok: false, error: "vision_find_failed: " + (err?.message || String(err)) }, 502);
  } finally {
    clearTimeout(timer);
  }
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
    if (url.pathname === "/api/vision-find") {
      return handleVisionFind(request, env);
    }
    if (url.pathname === "/api/vision-detect") {
      return handleVisionDetect(request, env);
    }
    if (url.pathname === "/worker-version") {
      return jsonResponse({ ok: true, service: SERVICE_NAME, version: SERVICE_VERSION, tools_count: ET_TOOLS.length });
    }
    const id = env.ET_BRIDGE.idFromName("et-primary-v2");
    const stub = env.ET_BRIDGE.get(id);
    return stub.fetch(request);
  },
};
