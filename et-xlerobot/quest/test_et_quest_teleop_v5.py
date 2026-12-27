#!/usr/bin/env python3
"""Offline unit tests for et_quest_teleop v5 (mock/SIM serial only, no hardware)."""
import ast
import importlib.util
import inspect
import os
import socket
import ssl
import struct
import sys
import threading
import time
from http.client import HTTPSConnection

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.join(HERE, "et_quest_teleop.py")
if not os.path.exists(PATH):
    PATH = os.path.join(HERE, "et_quest_teleop_v5.py")

spec = importlib.util.spec_from_file_location("etv5", PATH)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

fails = 0
passed = 0

def check(cond, msg):
    global fails, passed
    print(("PASS " if cond else "FAIL ") + msg)
    if cond:
        passed += 1
    else:
        fails += 1

check(m.VERSION.startswith("et_quest_teleop v5"), "version is v5: %s" % m.VERSION)

# ---------------------------------------------------------------- syntax / 3.9
src = open(PATH, encoding="utf-8").read()
try:
    ast.parse(src, feature_version=(3, 9))
    ok39 = True
except TypeError:
    ast.parse(src)
    ok39 = True
except SyntaxError as e:
    ok39 = False
    print("syntax", e)
check(ok39, "parses with Python 3.9 grammar")
check("time.sleep(0.002)" not in src, "no fixed 2 ms sleep after writes")

# forbidden registers: no write call targets reg 5 or 16
bad = []
tree = ast.parse(src)
for node in ast.walk(tree):
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
        if node.func.attr in ("write_bytes", "write_u16"):
            if len(node.args) >= 2 and isinstance(node.args[1], ast.Constant) and node.args[1].value in (5, 16):
                bad.append(node.lineno)
            if len(node.args) >= 2 and isinstance(node.args[1], ast.Name) and node.args[1].id in ("REG_ID",):
                bad.append(node.lineno)
check(not bad, "no writes to STS3215 reg 5 (ID) or reg 16 (max torque): %r" % bad)

# ---------------------------------------------------------------- SYNC_WRITE packet
bus = m.FeetechBus("/dev/null", "test")
entries = [(1, 2048, 60, 1800), (2, 1526, 60, 1800), (3, 3051, 60, 1800),
           (4, 2209, 60, 1800), (5, 2001, 60, 1800), (6, 2053, 20, 500)]
pkt = bus.build_sync_write(entries)
# expected: FF FF FE LEN 83 29 07 [id acc posL posH 0 0 spdL spdH]... CHK
params = bytes([41, 7])
for sid, pos, acc, speed in entries:
    params += bytes([sid, acc]) + struct.pack("<HHH", pos, 0, speed)
body = bytes([0xFE, len(params) + 2, 0x83]) + params
expected = b"\xFF\xFF" + body + bytes([(~sum(body)) & 0xFF])
check(pkt == expected, "SYNC_WRITE packet byte-for-byte for 6 servos (reg 41..47), len=%d" % len(pkt))
check(pkt[2] == 0xFE and pkt[4] == 0x83 and pkt[5] == 41 and pkt[6] == 7, "broadcast ID 0xFE, instr 0x83, start 41, 7 bytes/servo")
check(len(pkt) == 2 + 3 + 2 + 6 * 8 + 1, "packet length %d == 56" % len(pkt))
check(((~sum(pkt[2:-1])) & 0xFF) == pkt[-1], "Feetech checksum valid")
# clamping inside packet
pkt2 = bus.build_sync_write([(1, 10, 60, 1800), (2, 4090, 60, 1800)])
p1 = struct.unpack("<H", pkt2[9:11])[0]
p2 = struct.unpack("<H", pkt2[17:19])[0]
check(p1 == 200 and p2 == 3900, "SYNC_WRITE clamps positions to 200..3900 (got %d, %d)" % (p1, p2))

# protected register guard
class Rec:
    pass
m.SIM = False
fb = m.FeetechBus("/dev/null", "guard")
written = []
fb.fd = 999999
orig_write = os.write
def fake_os_write(fd, data):
    written.append(bytes(data))
    return len(data)
os.write = fake_os_write
try:
    fb.write_bytes(1, 5, b"\x02")
    fb.write_bytes(1, 16, b"\x01\x00")
    fb.write_bytes(1, 40, b"\x01")
finally:
    os.write = orig_write
    fb.fd = None
check(len(written) == 1 and written[0][4] == 0x03 and written[0][5] == 40, "writes to reg 5/16 blocked, reg 40 allowed (%d packets)" % len(written))

# ---------------------------------------------------------------- SIM teleop helpers
m.SIM = True

def live():
    t = m.Teleop()
    t.left.open()
    t.right.open()
    t.mode = "live"
    t.live_hw = True
    t.owner = 1
    t.last_packet = time.time()
    for b in (t.left, t.right):
        for sid, p in m.ARM_READY_POSE.items():
            b.sim_regs[(sid, m.REG_PRESENT_POSITION)] = struct.pack("<H", p)
    return t

def ctrl(grip=1.0, trig=0.0, p=(0.2, 1.1, -0.4), q=(0, 0, 0, 1)):
    return {"grip": grip, "trigger": trig, "p": list(p), "q": list(q), "stick": [0, 0]}

def msg(lp=None, rp=None, lt=0.0, rt=0.0, lg=1.0, rg=1.0):
    return {"left": ctrl(lg, lt, lp or (0.2, 1.1, -0.4)),
            "right": ctrl(rg, rt, rp or (-0.2, 1.1, -0.4)),
            "head": {"q": [0, 0, 0, 1]}}

# ---------------------------------------------------------------- latency rx -> both buses written
t = live()
t.handle_input(1, msg(), time.perf_counter())
now = time.time()
t.last_packet = now
t.tick(now)  # engage
samples = []
for i in range(30):
    now += 0.01
    mm = msg(lp=(0.2, 1.1, -0.4 - 0.004 * (i + 1)), rp=(-0.2, 1.1, -0.4 - 0.004 * (i + 1)))
    rx = time.perf_counter()
    t.handle_input(1, mm, rx)
    t.last_packet = time.time()
    t.tick(time.time())
    samples.append((time.perf_counter() - rx) * 1000.0)
samples.sort()
med = samples[len(samples) // 2]
worst = samples[-1]
check(med < 3.0, "mock rx -> both buses written median %.3f ms (< 3 ms), max %.3f ms" % (med, worst))
check(len(getattr(t.left, "sync_packets", [])) > 5 and len(getattr(t.right, "sync_packets", [])) > 5,
      "both buses received SYNC_WRITE packets (L=%d R=%d)" % (len(getattr(t.left, "sync_packets", [])), len(getattr(t.right, "sync_packets", []))))
check(t.latency["rx_to_serial_ms"] is not None and t.latency["serial_write_ms"] is not None, "latency telemetry populated: %r" % t.latency)
st = t.status()
check("latency" in st and "rx_to_serial_ms" in st["latency"] and "control_hz" in st["latency"] and "serial_write_ms" in st["latency"],
      "status JSON exposes latency telemetry")

# ---------------------------------------------------------------- parallel buses
class SlowBus(m.FeetechBus):
    def __init__(self, name):
        super().__init__("/dev/null", name)
        self.spans = []
    def sync_write_positions(self, entries):
        a = time.perf_counter()
        time.sleep(0.005)
        b = time.perf_counter()
        self.spans.append((a, b))

t2 = live()
t2.left = SlowBus("L")
t2.right = SlowBus("R")
t2.left._sim_open = True
t2.right._sim_open = True
pending = {"left": {1: (2100, 60, 1800)}, "right": {1: (2100, 60, 1800)}}
t0 = time.perf_counter()
t2._flush_pending(pending, t2.hw_epoch, time.perf_counter())
elapsed = (time.perf_counter() - t0) * 1000.0
overlap = False
if t2.left.spans and t2.right.spans:
    la, lb = t2.left.spans[0]
    ra, rb = t2.right.spans[0]
    overlap = la < rb and ra < lb
check(elapsed < 8.0 and overlap, "parallel left+right writes with 5 ms each: total %.2f ms (< 8 ms), overlap=%s" % (elapsed, overlap))

# lock is not held during serial I/O
class LockProbe(m.FeetechBus):
    def __init__(self, tele, name):
        super().__init__("/dev/null", name)
        self.tele = tele
        self.held = []
    def sync_write_positions(self, entries):
        got = self.tele.lock.acquire(blocking=False)
        # RLock can be re-acquired by same thread; check from another thread instead
        if got:
            self.tele.lock.release()
        res = {}
        def other():
            ok = self.tele.lock.acquire(timeout=0.2)
            res["ok"] = ok
            if ok:
                self.tele.lock.release()
        th = threading.Thread(target=other)
        th.start()
        th.join()
        self.held.append(not res.get("ok"))
        super().sync_write_positions(entries)

t3 = live()
lp = LockProbe(t3, "L")
rp = LockProbe(t3, "R")
lp._sim_open = True
rp._sim_open = True
t3.left = lp
t3.right = rp
for b in (lp, rp):
    for sid, p in m.ARM_READY_POSE.items():
        b.sim_regs[(sid, m.REG_PRESENT_POSITION)] = struct.pack("<H", p)
now = time.time()
t3.handle_input(1, msg(), time.perf_counter())
t3.tick(now)
for i in range(4):
    now += 0.01
    t3.last_packet = now
    t3.handle_input(1, msg(lp=(0.2, 1.1, -0.45 - 0.01 * i), rp=(-0.2, 1.1, -0.45 - 0.01 * i)), time.perf_counter())
    t3.tick(now)
check(lp.held and not any(lp.held) and rp.held and not any(rp.held),
      "self.lock is free while serial writes run (L blocked=%r R blocked=%r)" % (lp.held, rp.held))

# ---------------------------------------------------------------- dt-scaled step limit
t4 = live()
a = t4.arms["left"]
# manually engage-like state
sgn = m.ARM_SIGNS["left"]
pose = m.ARM_READY_POSE
a.anchor_p = (0.2, 1.1, -0.4)
a.anchor_q = m.q_norm((0, 0, 0, 1))
a.anchor_servo = {k: pose[k] for k in range(1, 6)}
t1 = m.SO101_THETA1_HOME + sgn["j2"] * (pose[2] - m.SO101_HOME_POS2) / m.TICKS_PER_RAD
t2_ = m.SO101_THETA2_HOME + sgn["j3"] * (pose[3] - m.SO101_HOME_POS3) / m.TICKS_PER_RAD
t2_ = max(0.08, min(3.0, t2_))
r0, z0 = m.SO101_IK.forward_kinematics(t1, t2_)
r0, z0 = m.SO101_IK.clamp_workspace(r0, z0)
t1, t2_ = m.SO101_IK.inverse_kinematics(r0, z0)
a.anchor_theta = (t1, t2_)
a.anchor_rz = (r0, z0)
a.anchor_fwd_xz, a.anchor_right_xz = t4._user_heading({})
a.anchor_yaw = sgn["yaw"] * (pose[1] - 2048) / m.TICKS_PER_RAD
a.anchor_xy = (r0 * __import__("math").cos(a.anchor_yaw), r0 * __import__("math").sin(a.anchor_yaw))
a.cmd = dict(a.anchor_servo)
before = dict(a.cmd)
far = ctrl(p=(0.2, 1.1, -0.4 - 0.30))
pend = {"left": {}, "right": {}}
t4._follow(a, far, t4.left, 0.010, pend)
d10 = max(abs(a.cmd[k] - before[k]) for k in range(1, 6))
check(d10 <= 2400 * 0.010 + 1.0, "dt=10 ms step limited to ~24 ticks (max joint delta %.1f)" % d10)
before = dict(a.cmd)
pend = {"left": {}, "right": {}}
t4._follow(a, far, t4.left, 0.020, pend)
d20 = max(abs(a.cmd[k] - before[k]) for k in range(1, 6))
check(d20 <= 2400 * 0.020 + 1.0 and d20 > d10 + 5, "dt=20 ms allows about twice the step (%.1f vs %.1f)" % (d20, d10))

# clamp during follow
a.cmd = {k: 3890 for k in range(1, 6)}
a.anchor_servo = {k: 3890 for k in range(1, 6)}
for _ in range(40):
    t4._follow(a, ctrl(p=(0.2, 1.6, -0.7)), t4.left, 0.02, {"left": {}, "right": {}})
check(all(200 <= a.cmd[k] <= 3900 for k in a.cmd), "follow keeps commands inside 200..3900: %r" % a.cmd)

# ---------------------------------------------------------------- speed presets
t5 = live()
check(t5.speed_preset == "normal" and t5.arm_speed == 1800 and t5.arm_acc == 60, "default preset Normal (v5) speed 1800 acc 60")
check(t5.set_speed_preset("sanft") and t5.arm_speed == 700, "preset Sanft = 700")
check(t5.set_speed_preset("schnell") and t5.arm_speed == 2600, "preset Schnell = 2600")
check(t5.set_speed_preset("normal") and t5.arm_speed == 1800, "preset Normal = 1800")
check(not t5.set_speed_preset("warp"), "unknown preset rejected")
t5.handle_input(1, {"speed": "schnell"})
check(t5.arm_speed == 2600, "speed field in Quest packet selects preset")
t5.handle_input(1, {"cmd": "speed_sanft"})
check(t5.arm_speed == 700, "cmd speed_sanft selects preset")
check(m.PRESET_SPEED == 350 and m.PRESET_ACC == 15 and m.GENTLE_ACC == 15, "parking/startup ramp stays gentle (preset speed 350, acc 15)")
page = m.PAGE
check('data-speed="sanft"' in page and 'data-speed="normal"' in page and 'data-speed="schnell"' in page, "Quest UI has 3 speed buttons")
check("bufferedAmount" in page, "browser skips stale frames when socket is backed up")
check("rx_to_serial_ms" in page, "HUD shows live latency")

# preset speed encoded in sync packet
t6 = live()
for b in (t6.left, t6.right):
    for sid, pv in m.ARM_START_POSE.items():
        b.sim_regs[(sid, m.REG_PRESENT_POSITION)] = struct.pack("<H", pv)
t6.handle_input(1, {"cmd": "ready"})
now = time.time()
for _ in range(5):
    now += 0.01
    t6.last_packet = now
    t6.tick(now)
pk = getattr(t6.left, "sync_packets", [])
speeds = []
for p in pk:
    # parse entries
    n = (len(p) - 8) // 8
    for i in range(n):
        off = 7 + i * 8
        speeds.append((p[off], p[off + 1], struct.unpack("<H", p[off + 6:off + 8])[0]))
arm_speeds = [(acc, sp) for sid, acc, sp in speeds if sid <= 6]
check(pk and arm_speeds and all(sp == 350 and acc == 15 for acc, sp in arm_speeds), "ready pose uses gentle speed 350 / acc 15 in SYNC_WRITE (%r)" % sorted(set(arm_speeds)))

# ---------------------------------------------------------------- gripper default open, trigger closes, soft torque
t7 = m.Teleop()
a = t7.arms["left"]
class GripBus(m.FeetechBus):
    def __init__(self):
        super().__init__("/dev/null", "grip")
        self.limits = []
        self.pos = {6: 2053}
    def read_position(self, sid, timeout=0.06):
        return self.pos.get(sid, 2048)
    def read_current_ma(self, sid):
        return 0.0
    def write_u16(self, sid, reg, v):
        if reg == m.REG_TORQUE_LIMIT:
            self.limits.append(v)
        super().write_u16(sid, reg, v)
gb = GripBus()
gb._sim_open = True
for _ in range(120):
    t7._gripper(a, gb, 0.0, 0.01)
check(a.grip_cmd == m.GRIP_OPEN_POS, "default gripper opens to %d (cmd %s)" % (m.GRIP_OPEN_POS, a.grip_cmd))
gb.limits.clear()
for _ in range(120):
    t7._gripper(a, gb, 0.6, 0.01)
check(a.grip_cmd < m.GRIP_OPEN_POS - 100, "trigger squeeze closes gripper (cmd %s)" % a.grip_cmd)
check(any(320 <= v <= 380 for v in gb.limits), "closing uses soft torque limit reg 48 around 380: %r" % gb.limits[:6])
gb.limits.clear()
for _ in range(160):
    t7._gripper(a, gb, 0.0, 0.01)
check(1000 in gb.limits and a.grip_cmd == m.GRIP_OPEN_POS, "release restores torque 1000 and opens again (cmd %s)" % a.grip_cmd)

# ---------------------------------------------------------------- estop cleanup
t8 = live()
t8.wheels_active = True
t8.estop("unit")
check(t8.mode == "test" and not t8.live_hw and t8.wheels == (0, 0), "estop returns to TESTMODUS, wheels state 0")
check(t8.left.sim_regs.get((1, m.REG_TORQUE_ENABLE)) == b"\x00" and t8.right.sim_regs.get((9, m.REG_TORQUE_ENABLE)) == b"\x00",
      "estop disables torque on arm and wheel servos")
check(t8.right.sim_regs.get((9, m.REG_GOAL_SPEED)) == struct.pack("<H", 0) and t8.right.sim_regs.get((10, m.REG_GOAL_SPEED)) == struct.pack("<H", 0),
      "estop sets wheel goal speed 0")
check("finally:" in inspect.getsource(m.main), "main() keeps finally cleanup")

# motion after stop is suppressed by epoch
t9 = live()
epoch = t9.hw_epoch
t9.estop("unit")
t9.left.sync_packets = []
t9._flush_pending({"left": {1: (2200, 60, 1800)}, "right": {}}, epoch, time.perf_counter())
check(not getattr(t9.left, "sync_packets", []), "stale motion write after estop is dropped (epoch guard)")

# watchdog
t10 = live()
t10.last_packet = time.time() - 1.0
t10.tick(time.time())
check(t10.mode == "test" and not t10.live_hw, "watchdog stops LIVE when packets stop")

# ---------------------------------------------------------------- event wake
t11 = live()
m.TELEOP = t11
loop = threading.Thread(target=t11.control_loop, daemon=True)
loop.start()
time.sleep(0.05)
delays = []
for i in range(10):
    time.sleep(0.013)
    t_send = time.perf_counter()
    t11.handle_input(1, msg())
    # wait until seen
    deadline = time.perf_counter() + 0.05
    while t11.seen_seq != t11.input_seq and time.perf_counter() < deadline:
        time.sleep(0.0002)
    delays.append((time.perf_counter() - t_send) * 1000.0)
m.STOP.set()
loop.join(1.0)
m.STOP.clear()
delays.sort()
check(delays[len(delays)//2] < 5.0, "new Quest packet wakes control loop quickly (median %.2f ms)" % delays[len(delays)//2])

# ---------------------------------------------------------------- HTTP keep-alive + TLS
# Use existing cert if present, else generate
try:
    m.ensure_cert("127.0.0.1")
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(m.CERT_PATH, m.KEY_PATH)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", 0))
    srv.listen(8)
    port = srv.getsockname()[1]
    stop_srv = threading.Event()
    def accept_loop():
        srv.settimeout(0.3)
        while not stop_srv.is_set():
            try:
                raw, addr = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=m.handle_client, args=(raw, addr, ctx), daemon=True).start()
    threading.Thread(target=accept_loop, daemon=True).start()
    cctx = ssl._create_unverified_context()
    conn = HTTPSConnection("127.0.0.1", port, context=cctx, timeout=5)
    conn.request("GET", "/status")
    r1 = conn.getresponse()
    b1 = r1.read()
    conn1 = r1.getheader("Connection")
    sock_id_1 = id(conn.sock)
    conn.request("GET", "/cam.jpg")
    r2 = conn.getresponse()
    b2 = r2.read()
    conn2 = r2.getheader("Connection")
    clen = r2.getheader("Content-Length")
    same = id(conn.sock) == sock_id_1
    conn.request("GET", "/status")
    r3 = conn.getresponse()
    b3 = r3.read()
    js = __import__("json").loads(b3.decode())
    check(conn1 == "keep-alive" and conn2 == "keep-alive" and same, "HTTP/1.1 keep-alive on /status and /cam.jpg (Connection=%s/%s, same socket=%s, cam status %s)" % (conn1, conn2, same, r2.status))
    check(clen is not None and int(clen) == len(b2), "camera response has Content-Length")
    check("latency" in js, "GET /status includes latency")
    conn.close()
    # websocket still works and TCP_NODELAY path doesn't break handshake
    import base64, hashlib
    raw = socket.create_connection(("127.0.0.1", port), timeout=5)
    ss = cctx.wrap_socket(raw, server_hostname="localhost")
    key = base64.b64encode(os.urandom(16)).decode()
    ss.sendall(("GET /ws HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n" % key).encode())
    resp = b""
    while b"\r\n\r\n" not in resp:
        chunk = ss.recv(4096)
        if not chunk:
            break
        resp += chunk
    check(b"101" in resp.split(b"\r\n")[0], "WSS upgrade still works")
    ss.close()
    stop_srv.set()
    srv.close()
except Exception as e:
    check(False, "HTTP keep-alive test error: %r" % e)

# ---------------------------------------------------------------- LIVE before XR / recovery over real WSS
try:
    import json as _json
    m.SIM = True
    m.STOP.clear()
    tw = m.Teleop()
    m.TELEOP = tw
    tw.awaiting_first_input = True
    check(tw.go_live(), "startup enables LIVE in simulation")
    wsrv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    wsrv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    wsrv.bind(("127.0.0.1", 0))
    wsrv.listen(8)
    wsrv.settimeout(0.2)
    wstop = threading.Event()
    def waccept():
        while not wstop.is_set():
            try:
                raw, addr = wsrv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=m.handle_client, args=(raw, addr, ctx), daemon=True).start()
    threading.Thread(target=waccept, daemon=True).start()
    wloop = threading.Thread(target=tw.control_loop, daemon=True)
    wloop.start()
    wclients = []

    def wopen():
        raw = socket.create_connection(("127.0.0.1", wsrv.getsockname()[1]), timeout=5)
        c = cctx.wrap_socket(raw, server_hostname="localhost")
        key = base64.b64encode(os.urandom(16)).decode()
        c.sendall(("GET /ws HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n" % key).encode())
        data = b""
        while b"\r\n\r\n" not in data:
            chunk = c.recv(1)
            if not chunk:
                raise ConnectionError("handshake closed")
            data += chunk
        assert b"101" in data
        wclients.append(c)
        return c

    def wsend(c, data):
        payload = _json.dumps(data).encode()
        mask = os.urandom(4)
        n = len(payload)
        head = bytes([0x81, 0x80 | n]) if n < 126 else bytes([0x81, 0x80 | 126]) + struct.pack(">H", n)
        c.sendall(head + mask + bytes(v ^ mask[i % 4] for i, v in enumerate(payload)))

    def wait_for(fn, timeout=1.5):
        end = time.time() + timeout
        while time.time() < end:
            if fn():
                return True
            time.sleep(0.01)
        return bool(fn())

    idle = {"type": "state", "left": None, "right": None, "xr": False}
    frame = dict(msg(), type="state", xr=True)
    c1 = wopen()
    before = (dict(tw.left.sim_regs), dict(tw.right.sim_regs))
    time.sleep(1.0)
    check(tw.mode == "live" and tw.live_hw, "silent WSS connection stays LIVE for 1 s before XR")
    wsend(c1, idle)
    time.sleep(1.0)
    check(tw.mode == "live" and tw.awaiting_first_input, "pre-XR browser heartbeat does not arm watchdog")
    check(before == (dict(tw.left.sim_regs), dict(tw.right.sim_regs)), "no servo writes while waiting for XR")

    c2 = wopen()
    wsend(c2, frame)
    check(wait_for(lambda: tw.owner is not None and not tw.awaiting_first_input), "new browser tab can start XR while old idle tab is connected")
    check(wait_for(lambda: any(a.engaged for a in tw.arms.values())), "XR grip engages simulated arm")
    wsend(c2, idle)
    check(wait_for(lambda: tw.mode == "test"), "stopping XR frames trips watchdog despite non-XR heartbeat")
    check(wait_for(lambda: not tw.live_hw and not tw.left.is_open and not tw.right.is_open), "watchdog releases serial ports")
    check(tw.wheels == (0, 0) and
          all(tw.right.sim_regs.get((wid, m.REG_GOAL_SPEED)) == struct.pack("<H", 0) for wid in (9, 10)) and
          all(tw.left.sim_regs.get((sid, m.REG_TORQUE_ENABLE)) == b"\x00" for sid in range(1, 9)) and
          all(tw.right.sim_regs.get((sid, m.REG_TORQUE_ENABLE)) == b"\x00" for sid in (1, 2, 3, 4, 5, 6, 9, 10)),
          "watchdog zeros wheels and disables torque")
    wsend(c2, frame)
    time.sleep(0.1)
    check(tw.mode == "test", "ordinary XR frames do not automatically re-enable LIVE after watchdog")
    # 27.12.: c2 took over earlier and the stale tab c1 was evicted (closed on purpose).
    c1 = wopen()
    wsend(c1, dict(idle, cmd="live"))
    check(wait_for(lambda: tw.mode == "live"), "LIVE command from another browser tab re-enables LIVE")
    time.sleep(0.65)
    check(tw.mode == "live" and tw.awaiting_first_input, "re-enabled LIVE waits for XR without tripping")
    wsend(c1, frame)
    check(wait_for(lambda: not tw.awaiting_first_input), "first XR frame re-arms watchdog")
    check(wait_for(lambda: tw.mode == "test" and not tw.live_hw), "second loss of XR frames safely stops LIVE")

    # Voltage protection remains mandatory when re-enabling LIVE.
    orig_voltage = tw._read_volts_live
    def no_voltage():
        tw.volts = {"left": None, "right": None}
    tw._read_volts_live = no_voltage
    c3 = wopen()
    wsend(c3, dict(idle, cmd="live"))
    check(wait_for(lambda: "LIVE nicht moeglich" in tw.message) and tw.mode == "test", "LIVE recovery still requires voltage check")
    tw._read_volts_live = orig_voltage
    wsend(c3, dict(idle, cmd="live"))
    check(wait_for(lambda: tw.mode == "live"), "LIVE can be retried after voltage returns")
    wsend(c3, frame)
    check(wait_for(lambda: not tw.awaiting_first_input), "XR resumes after recovery")
    c3.shutdown(socket.SHUT_RDWR)
    c1.close()
    check(wait_for(lambda: tw.mode == "test" and not tw.live_hw), "disconnect during active XR safely stops LIVE")
except Exception as e:
    check(False, "LIVE/XR watchdog regression error: %r" % e)
finally:
    try:
        m.STOP.set()
        wloop.join(1.0)
        for c in wclients:
            c.close()
        wstop.set()
        wsrv.close()
        tw.stop_to_test("test cleanup")
        m.STOP.clear()
    except Exception:
        pass


# ---------------------------------------------------------------- 27.12.: stale tab owns, new tab takes over (12:41 bug)
try:
    import json as _json
    m.SIM = True
    m.STOP.clear()
    tk = m.Teleop()
    m.TELEOP = tk
    tk.awaiting_first_input = True
    check(tk.go_live(), "takeover test: LIVE armed in simulation")
    ksrv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    ksrv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    ksrv.bind(("127.0.0.1", 0))
    ksrv.listen(8)
    ksrv.settimeout(0.2)
    kstop = threading.Event()
    def kaccept():
        while not kstop.is_set():
            try:
                raw, addr = ksrv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=m.handle_client, args=(raw, addr, ctx), daemon=True).start()
    threading.Thread(target=kaccept, daemon=True).start()
    kloop = threading.Thread(target=tk.control_loop, daemon=True)
    kloop.start()
    kclients = []

    def kopen():
        raw = socket.create_connection(("127.0.0.1", ksrv.getsockname()[1]), timeout=5)
        c = cctx.wrap_socket(raw, server_hostname="localhost")
        key = base64.b64encode(os.urandom(16)).decode()
        c.sendall(("GET /ws HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n" % key).encode())
        data = b""
        while b"\r\n\r\n" not in data:
            chunk = c.recv(1)
            if not chunk:
                raise ConnectionError("handshake closed")
            data += chunk
        assert b"101" in data
        c.settimeout(0.3)
        kclients.append(c)
        return c

    def ksend(c, data):
        payload = _json.dumps(data).encode()
        mask = os.urandom(4)
        n = len(payload)
        head = bytes([0x81, 0x80 | n]) if n < 126 else bytes([0x81, 0x80 | 126]) + struct.pack(">H", n)
        c.sendall(head + mask + bytes(v ^ mask[i % 4] for i, v in enumerate(payload)))

    def kclosed(c, timeout=1.5):
        """True if the server closed this socket (recv returns EOF or errors)."""
        end = time.time() + timeout
        while time.time() < end:
            try:
                d = c.recv(65536)
                if d == b"":
                    return True
            except socket.timeout:
                continue
            except (OSError, ssl.SSLError):
                return True
        return False

    def kwait(fn, timeout=1.5):
        end = time.time() + timeout
        while time.time() < end:
            if fn():
                return True
            time.sleep(0.01)
        return bool(fn())

    idle = {"type": "state", "left": None, "right": None, "xr": False}
    nogrip = msg(lg=0.0, rg=0.0)
    frame = dict(nogrip, type="state", xr=True)
    gripframe = dict(msg(), type="state", xr=True)

    # Three tabs like 12:39/12:41: old idle tab becomes owner via heartbeats.
    old1 = kopen()
    old2 = kopen()
    for _ in range(3):
        ksend(old1, idle)
        ksend(old2, idle)
        time.sleep(0.05)
    check(kwait(lambda: tk.owner is not None), "old idle tab becomes owner via heartbeats")
    owner_before = tk.owner
    st = tk.status()
    check(st.get("active_clients") == 2 and st.get("xr_frames") == 0 and st.get("last_xr_age") is None,
          "/status shows active_clients=2, xr_frames=0 before XR (%r, %r)" % (st.get("active_clients"), st.get("xr_frames")))

    # Old owner had an XR session earlier that ended without dropping ownership:
    # simulate owner that already consumed its first XR input, then went quiet.
    with tk.lock:
        tk.awaiting_first_input = False
        tk.xr_watchdog = False
    new = kopen()
    ksend(new, dict(idle, event="vr_click"))
    check(kwait(lambda: tk.owner is not owner_before and tk.owner is not None),
          "VR-start click in the new tab takes control from a stale owner")
    check(tk.mode == "live" and tk.live_hw, "takeover by new tab keeps LIVE (no false TESTMODUS drop)")
    check(kclosed(old1) and kclosed(old2), "stale background tabs are closed after takeover")
    check(tk.mode == "live" and tk.live_hw, "closing stale tabs does not drop LIVE to TESTMODUS")
    check(kwait(lambda: tk.status().get("active_clients") == 1), "only the active tab stays connected")

    ksend(new, dict(idle, cmd="live", xr=True, event="xr_start"))
    ksend(new, frame)
    check(kwait(lambda: tk.xr_frames >= 1 and not tk.awaiting_first_input), "XR frames from the new tab are accepted")
    st = tk.status()
    check(st.get("xr_frames", 0) >= 1 and st.get("last_xr_age") is not None and st.get("last_xr_age") < 1.0,
          "/status exposes xr_frames and fresh last_xr_age (%r, %r)" % (st.get("xr_frames"), st.get("last_xr_age")))

    # While the active tab streams XR frames, a stray heartbeat/click from another tab must not steal control.
    active_owner = tk.owner
    stray = kopen()
    stop_stream = threading.Event()
    def streamer():
        while not stop_stream.is_set():
            try:
                ksend(new, frame)
            except Exception:
                return
            time.sleep(0.05)
    th = threading.Thread(target=streamer, daemon=True)
    th.start()
    time.sleep(0.15)
    ksend(stray, dict(idle, event="vr_click"))
    time.sleep(0.2)
    check(tk.owner is active_owner and tk.mode == "live", "non-XR claim cannot steal from a tab that is streaming XR")
    # ...but real XR frames from another tab do take over.
    ksend(stray, gripframe)
    check(kwait(lambda: tk.owner is not active_owner), "XR frames from another tab take over a streaming owner")
    stop_stream.set()
    th.join(1.0)
    check(kclosed(new), "previously active tab is evicted after XR takeover")
    check(tk.mode == "live", "XR takeover keeps LIVE")
    ksend(stray, gripframe)
    check(kwait(lambda: any(a.engaged for a in tk.arms.values())), "GRIP from the new owner engages simulated arm")

    # Page JS: stale tab must not reconnect after being replaced.
    check("m.type === 'evicted'" in src and "if (!replaced) setTimeout(connect, 1000)" in src,
          "client stops reconnecting after eviction")
    check("sendEvent('vr_click')" in src and "xr_active = true" in src, "client reports VR click and active XR session")
except Exception as e:
    check(False, "takeover regression error: %r" % e)
finally:
    try:
        m.STOP.set()
        kloop.join(1.0)
        for c in kclients:
            c.close()
        kstop.set()
        ksrv.close()
        tk.stop_to_test("test cleanup")
        m.STOP.clear()
    except Exception:
        pass

check(m.CONTROL_HZ == 100.0, "control fallback rate is 100 Hz")
check("TCP_NODELAY" in src, "TCP_NODELAY set")
check("IOSSDATALAT" in src, "macOS IOSSDATALAT requested")

print("RESULT %d passed, %d failed, %d total" % (passed, fails, passed + fails))
sys.exit(1 if fails else 0)
