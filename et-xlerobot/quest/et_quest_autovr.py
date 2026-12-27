#!/usr/bin/python3
"""E.T. - start the Quest browser WebXR (Passthrough) session over USB without a click in the headset.

Verified on Quest 3S / Meta Quest Browser, 27.12.2026 (sim server on port 8444):
  * CDP Runtime.evaluate(userGesture=true) calling #btnVR.onclick, or
    CDP Input.dispatchMouseEvent press+release at the centre of #btnVR,
    both count as a user gesture and call navigator.xr.requestSession('immersive-ar').
  * The first time per origin the browser shows the native prompt
    "<origin> gestatten, immersive Erlebnisse zu oeffnen?" with "Zulassen".
    ADB "input tap" on that button grants it; afterwards the permission is remembered
    and the CDP click alone starts immersive-ar (xr_frames > 0).

Usage:
  et_quest_autovr.py --adb ADB --serial SERIAL --port 8443 [--timeout 25] [--devtools-port 19223]

Exit codes: 0 = WebXR streaming (xr_frames increasing), 3 = not started (caller shows fallback hint).
Uses only the Python standard library. Removes its own adb forward on exit.
Never touches serial ports.
"""
import argparse
import base64
import json
import os
import re
import socket
import ssl
import struct
import subprocess
import sys
import time
import urllib.request
import xml.etree.ElementTree as ET


def log(msg):
    print("[Auto-VR] " + msg, flush=True)


class Adb:
    def __init__(self, adb, serial):
        self.adb = adb
        self.serial = serial

    def run(self, *args, timeout=20):
        try:
            r = subprocess.run([self.adb, "-s", self.serial] + list(args), stdin=subprocess.DEVNULL,
                               capture_output=True, text=True, timeout=timeout)
            return r.returncode, (r.stdout or "") + (r.stderr or "")
        except subprocess.TimeoutExpired:
            return 124, "timeout"
        except OSError as e:
            return 127, str(e)

    def shell(self, cmd, timeout=20):
        return self.run("shell", cmd, timeout=timeout)


def status(port):
    ctx = ssl._create_unverified_context()
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), urllib.request.HTTPSHandler(context=ctx))
    with opener.open("https://127.0.0.1:%d/status" % port, timeout=3) as r:
        return json.loads(r.read().decode("utf-8"))


def xr_streaming(port):
    try:
        d = status(port)
    except Exception:
        return False, None
    age = d.get("last_xr_age")
    frames = d.get("xr_frames") or 0
    return bool(frames > 0 and age is not None and age < 1.5), d


# ---------------------------------------------------------------- minimal CDP websocket client
class WS:
    def __init__(self, url, timeout=15):
        rest = url[5:]
        hostport, _, path = rest.partition("/")
        host, _, port = hostport.partition(":")
        self.s = socket.create_connection((host, int(port or 80)), timeout=timeout)
        self.s.settimeout(timeout)
        key = base64.b64encode(os.urandom(16)).decode()
        req = ("GET /%s HTTP/1.1\r\nHost: %s\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
               "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n") % (path, hostport, key)
        self.s.sendall(req.encode())
        buf = b""
        while b"\r\n\r\n" not in buf:
            chunk = self.s.recv(4096)
            if not chunk:
                raise IOError("closed during handshake")
            buf += chunk
        head, _, self.buf = buf.partition(b"\r\n\r\n")
        if b" 101 " not in head.split(b"\r\n")[0]:
            raise IOError("handshake failed")
        self.id = 0

    def _read(self, n):
        while len(self.buf) < n:
            chunk = self.s.recv(65536)
            if not chunk:
                raise IOError("socket closed")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def send(self, text):
        data = text.encode()
        mask = os.urandom(4)
        hdr = bytearray([0x81])
        n = len(data)
        if n < 126:
            hdr.append(0x80 | n)
        elif n < 65536:
            hdr.append(0x80 | 126)
            hdr += struct.pack(">H", n)
        else:
            hdr.append(0x80 | 127)
            hdr += struct.pack(">Q", n)
        hdr += mask
        self.s.sendall(bytes(hdr) + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))

    def recv(self):
        msg = b""
        while True:
            b0, b1 = self._read(2)
            op = b0 & 0x0F
            n = b1 & 0x7F
            if n == 126:
                n = struct.unpack(">H", self._read(2))[0]
            elif n == 127:
                n = struct.unpack(">Q", self._read(8))[0]
            payload = self._read(n)
            if op == 0x8:
                raise IOError("ws closed")
            if op == 0x9:
                continue
            msg += payload
            if b0 & 0x80:
                return msg.decode("utf-8", "replace")

    def call(self, method, params=None, timeout=15):
        self.id += 1
        mid = self.id
        self.send(json.dumps({"id": mid, "method": method, "params": params or {}}))
        end = time.time() + timeout
        old = self.s.gettimeout()
        try:
            while time.time() < end:
                self.s.settimeout(max(0.5, end - time.time()))
                m = json.loads(self.recv())
                if m.get("id") == mid:
                    return m
        finally:
            self.s.settimeout(old)
        raise TimeoutError(method)

    def close(self):
        try:
            self.s.close()
        except Exception:
            pass


def devtools_targets(port):
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open("http://127.0.0.1:%d/json" % port, timeout=4) as r:
        return json.loads(r.read().decode("utf-8"))


def find_page(devtools_port, teleop_port):
    needle = "127.0.0.1:%d" % teleop_port
    try:
        targets = devtools_targets(devtools_port)
    except Exception:
        return None
    cands = [t for t in targets if t.get("type") == "page" and needle in t.get("url", "")
             and t.get("webSocketDebuggerUrl")]
    # Prefer a loaded teleop page over a certificate error page with the same URL.
    good = [t for t in cands if "Datenschutz" not in (t.get("title") or "") and "Privacy" not in (t.get("title") or "")]
    return (good or cands or [None])[0]


PAGE_STATE = r"""
(function(){
  var b = document.getElementById('btnVR');
  var r = b ? b.getBoundingClientRect() : null;
  return JSON.stringify({
    xr: !!navigator.xr,
    hasBtn: !!b,
    disabled: b ? b.disabled : null,
    fallback: (document.getElementById('fallback')||{}).textContent || '',
    cx: r ? r.x + r.width/2 : null,
    cy: r ? r.y + r.height/2 : null,
    vis: document.visibilityState
  });
})()
"""

CLICK_JS = r"""
(function(){
  var b = document.getElementById('btnVR');
  if (!b) return 'no-button';
  if (b.disabled) return 'already-starting';
  b.onclick.call(b, new MouseEvent('click'));
  return 'clicked';
})()
"""


def eval_js(ws, expr, gesture=False):
    params = {"expression": expr, "returnByValue": True}
    if gesture:
        params["userGesture"] = True
    res = ws.call("Runtime.evaluate", params)
    return res.get("result", {}).get("result", {}).get("value")


def page_state(ws):
    try:
        return json.loads(eval_js(ws, PAGE_STATE) or "{}")
    except Exception:
        return {}


def allow_prompt_button(adb):
    """Return (x, y) of the 'Zulassen'/'Allow' button if the immersive permission prompt is visible."""
    rc, out = adb.shell("uiautomator dump /sdcard/et_autovr_ui.xml", timeout=25)
    if rc != 0:
        return None
    rc, xml = adb.shell("cat /sdcard/et_autovr_ui.xml", timeout=15)
    if rc != 0 or "<hierarchy" not in xml:
        return None
    xml = xml[xml.index("<hierarchy"):]
    try:
        root = ET.fromstring(xml)
    except ET.ParseError:
        return None
    prompt = False
    allow = None
    for node in root.iter("node"):
        text = (node.get("text") or "").strip()
        low = text.lower()
        if "immersive" in low and ("gestatten" in low or "allow" in low or "zulassen" in low):
            prompt = True
        if low in ("zulassen", "allow") and node.get("clickable") == "true":
            allow = node.get("bounds")
    if not prompt or not allow:
        return None
    m = re.match(r"\[(\d+),(\d+)\]\[(\d+),(\d+)\]", allow)
    if not m:
        return None
    x1, y1, x2, y2 = map(int, m.groups())
    return (x1 + x2) // 2, (y1 + y2) // 2


def wakefulness(adb):
    rc, out = adb.shell("dumpsys power | grep mWakefulness=", timeout=10)
    m = re.search(r"mWakefulness=(\w+)", out)
    return m.group(1) if m else "unknown"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--adb", required=True)
    ap.add_argument("--serial", required=True)
    ap.add_argument("--port", type=int, default=8443)
    ap.add_argument("--devtools-port", type=int, default=19223)
    ap.add_argument("--timeout", type=float, default=25.0)
    args = ap.parse_args()
    adb = Adb(args.adb, args.serial)
    fwd = "tcp:%d" % args.devtools_port

    ok, _ = xr_streaming(args.port)
    if ok:
        log("WebXR laeuft bereits (xr_frames aktiv).")
        return 0

    wake = wakefulness(adb)
    if wake != "Awake":
        adb.shell("am broadcast -a com.oculus.vrpowermanager.prox_close")
        adb.shell("input keyevent KEYCODE_WAKEUP")
        time.sleep(2.0)
        wake = wakefulness(adb)
        if wake != "Awake":
            log("Quest ist nicht wach (mWakefulness=%s). Auto-VR uebersprungen." % wake)
            return 3

    rc, out = adb.run("forward", fwd, "localabstract:chrome_devtools_remote")
    if rc != 0:
        log("DevTools-Weiterleitung fehlgeschlagen: %s" % out.strip())
        return 3
    ws = None
    try:
        page = None
        deadline = time.time() + 12
        while time.time() < deadline and page is None:
            page = find_page(args.devtools_port, args.port)
            if page is None:
                time.sleep(1.0)
        if page is None:
            log("Keine Quest-Browser-Seite fuer Port %d im DevTools gefunden." % args.port)
            return 3
        title = page.get("title") or ""
        if "Datenschutz" in title or "Privacy" in title:
            log("Quest Browser zeigt eine Zertifikatswarnung (%s)." % title)
            return 3
        ws = WS(page["webSocketDebuggerUrl"])
        st = page_state(ws)
        if not st.get("xr"):
            log("Seite meldet kein WebXR (navigator.xr fehlt).")
            return 3
        if not st.get("hasBtn"):
            log("Button #btnVR nicht gefunden.")
            return 3

        # Method 1: CDP click with user gesture.
        result = eval_js(ws, CLICK_JS, gesture=True)
        log("CDP-Klick auf 'VR / Passthrough starten': %s" % result)
        if result == "no-button":
            return 3

        start = time.time()
        mouse_tried = False
        allowed = False
        last_prompt_check = 0.0
        while time.time() - start < args.timeout:
            time.sleep(1.0)
            ok, d = xr_streaming(args.port)
            if ok:
                log("WebXR aktiv: xr_frames=%s, last_xr_age=%s." % (d.get("xr_frames"), d.get("last_xr_age")))
                return 0
            st = page_state(ws)
            fb = st.get("fallback") or ""
            if fb.startswith("VR konnte nicht gestartet werden"):
                log("Browser meldet: %s" % fb)
                return 3
            # Method 2 fallback: synthetic mouse press/release on the button centre, once.
            if not mouse_tried and time.time() - start > 6 and not st.get("disabled") and st.get("cx") is not None:
                mouse_tried = True
                for typ in ("mouseMoved", "mousePressed", "mouseReleased"):
                    ws.call("Input.dispatchMouseEvent", {
                        "type": typ, "x": st["cx"], "y": st["cy"],
                        "button": "left" if typ != "mouseMoved" else "none",
                        "clickCount": 0 if typ == "mouseMoved" else 1})
                    time.sleep(0.08)
                log("Zweiter Versuch: CDP-Mausklick auf #btnVR.")
            # First-time permission prompt (native browser UI): tap "Zulassen" via ADB.
            if not allowed and time.time() - last_prompt_check > 2.5:
                last_prompt_check = time.time()
                pt = allow_prompt_button(adb)
                if pt:
                    adb.shell("input tap %d %d" % pt)
                    allowed = True
                    log("Browser-Abfrage 'immersive Erlebnisse' mit ADB-Tipp auf 'Zulassen' bestaetigt.")
        ok, d = xr_streaming(args.port)
        if ok:
            log("WebXR aktiv: xr_frames=%s." % d.get("xr_frames"))
            return 0
        st = page_state(ws)
        log("WebXR wurde nicht aktiv (Fallback-Text: %r, Button deaktiviert: %s)." % (st.get("fallback"), st.get("disabled")))
        return 3
    except Exception as e:
        log("Auto-VR Fehler: %r" % (e,))
        return 3
    finally:
        if ws is not None:
            ws.close()
        adb.run("forward", "--remove", fwd)
        adb.shell("rm -f /sdcard/et_autovr_ui.xml")


if __name__ == "__main__":
    sys.exit(main())
