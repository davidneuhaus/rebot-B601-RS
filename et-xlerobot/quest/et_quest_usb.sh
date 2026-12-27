#!/bin/bash
# E.T. - Meta Quest 3S USB-C / ADB one-click teleop launcher.
# Compatible with the macOS system Bash 3.2. Installs nothing and changes no macOS permissions.
#
# Usage:
#   ~/et_quest_usb.sh                 Start (or reuse) LIVE teleop and open it on the Quest
#   ~/et_quest_usb.sh --test          Start in TEST mode instead
#   ~/et_quest_usb.sh --sim           Start simulated teleop (no robot hardware)
#   ~/et_quest_usb.sh --port 8443     Use a custom HTTPS/WSS port
#   ~/et_quest_usb.sh --status        Show ADB, reverse tunnels and teleop status
#   ~/et_quest_usb.sh --stop          Reset Quest and stop teleop started by this launcher
#   ~/et_quest_usb.sh --reset         Same as --stop
#
# Optional Wi-Fi ADB fallback (USB is always preferred):
#   ET_QUEST_WIFI=192.168.1.50:5555 ~/et_quest_usb.sh
#   or save the address permanently in ~/.et_quest_usb/wifi
# Other overrides: ET_ADB=/path/to/adb, ET_QUEST_TELEOP=/path/to/et_quest_teleop.py,
#                  ET_PYTHON=/path/to/python3, ET_QUEST_SERIAL=<adb serial>
#                  ET_QUEST_AUTOVR=0  (skip the automatic VR / Passthrough start)
#
# Serial ports: this launcher NEVER stops or signals et_bridge.py.
# This launcher starts et_quest_teleop.py --live by default. With --test it starts in TEST mode
# and probes voltage every 3 s (short, exclusive opens).
# In LIVE mode it holds both serial ports exclusively (TIOCEXCL). Do not run bridge/grasp
# movements and Quest LIVE teleop at the same time.

set -u

STATE_DIR="$HOME/.et_quest_usb"
LOG="$STATE_DIR/teleop.log"
SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
ADB=""
DEV=""
TRANSPORT=""
PORT=8443
PORT_SET=0
MODE=start
SIM=0
WANT_MODE=live
MODE_CHOICE=""
WIFI="${ET_QUEST_WIFI:-}"
LOCKED=0

die() { printf 'Fehler: %s\n' "$*" >&2; exit 1; }
warn() { printf 'Hinweis: %s\n' "$*" >&2; }

usage() {
  cat <<'EOF'
E.T. Quest USB-Teleop
  ~/et_quest_usb.sh [--live | --test] [--sim] [--port 8443] [--wifi IP[:5555]]
    Standard: LIVE-MODUS. --test startet ohne Servo-Bewegung.
  ~/et_quest_usb.sh --status
  ~/et_quest_usb.sh --stop | --reset

WLAN-Fallback dauerhaft: IP:5555 in ~/.et_quest_usb/wifi eintragen.
USB hat immer Vorrang. Die Bridge (et_bridge.py) wird nie beendet.
EOF
}

valid_port() {
  case "$1" in ''|*[!0-9]*) return 1 ;; esac
  [ "${#1}" -le 5 ] && [ "$1" -ge 1 ] && [ "$1" -le 65535 ]
}

while [ "$#" -gt 0 ]; do
  case "$1" in
    --stop|--reset) MODE=stop ;;
    --status) MODE=status ;;
    --sim) SIM=1 ;;
    --live|--test)
      choice=${1#--}
      if [ -n "$MODE_CHOICE" ] && [ "$MODE_CHOICE" != "$choice" ]; then
        die "--live und --test können nicht kombiniert werden."
      fi
      MODE_CHOICE=$choice
      WANT_MODE=$choice ;;
    --port)
      [ "$#" -ge 2 ] || die "--port braucht eine Portnummer."
      PORT=$2; PORT_SET=1; shift ;;
    --port=*) PORT=${1#--port=}; PORT_SET=1 ;;
    --wifi)
      [ "$#" -ge 2 ] || die "--wifi braucht eine IP-Adresse."
      WIFI=$2; shift ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; die "Unbekannte Option: $1" ;;
  esac
  shift
done
valid_port "$PORT" || die "Ungültiger Port: $PORT"
PORT=$((10#$PORT))

# Find an existing ADB binary. Never download or install anything.
find_adb() {
  local candidate
  if [ -n "${ET_ADB:-}" ]; then
    if [ -f "$ET_ADB" ] && [ -x "$ET_ADB" ]; then ADB=$ET_ADB; return 0; fi
    return 1
  fi
  candidate=$(command -v adb 2>/dev/null || true)
  if [ -n "$candidate" ] && [ -x "$candidate" ]; then ADB=$candidate; return 0; fi
  for candidate in \
    "$HOME/Library/Android/sdk/platform-tools/adb" \
    /opt/homebrew/bin/adb \
    /usr/local/bin/adb \
    "$HOME/platform-tools/adb" \
    "$HOME/Downloads/platform-tools/adb" \
    "$SCRIPT_DIR/platform-tools/adb" \
    "$HOME/bin/adb" \
    "$HOME/.local/bin/adb" \
    "${ANDROID_HOME:-/nonexistent}/platform-tools/adb" \
    "${ANDROID_SDK_ROOT:-/nonexistent}/platform-tools/adb" \
    /opt/local/bin/adb \
    /Applications/SideQuest.app/Contents/Resources/platform-tools/adb; do
    if [ -f "$candidate" ] && [ -x "$candidate" ]; then ADB=$candidate; return 0; fi
  done
  return 1
}

missing_adb() {
  printf '%s\n' "ADB fehlt: Google SDK Platform-Tools für Mac von https://developer.android.com/tools/releases/platform-tools nach ~/platform-tools oder ~/Downloads/platform-tools entpacken (ohne Paketmanager) oder auf SH-0000-0052 ausführen." >&2
}

# Print PIDs of Python processes actually executing et_quest_teleop.py.
# Ignore editors, test scripts, grep, and unrelated processes mentioning the filename.
teleop_pids() {
  ps -axww -o pid=,stat=,args= 2>/dev/null | awk '
    function base(s, a, n) { n=split(s,a,"/"); return a[n] }
    {
      if ($2 ~ /^Z/) next
      if (base($3)=="et_quest_teleop.py") { print $1; next }
      if (tolower(base($3)) !~ /^python/) next
      for (i=4; i<=NF; i++) {
        if ($i=="-c" || $i=="-m") break
        if (base($i)=="et_quest_teleop.py") { print $1; break }
        if ($i !~ /^-/) break
      }
    }'
}

proc_start() {
  LC_ALL=C ps -p "$1" -o lstart= 2>/dev/null | awk '{$1=$1; print}'
}

proc_args() {
  ps -ww -p "$1" -o args= 2>/dev/null
}

is_teleop() {
  local p
  [ -n "$1" ] || return 1
  for p in $(teleop_pids); do
    [ "$p" = "$1" ] && return 0
  done
  return 1
}

read_state() {
  if [ -f "$STATE_DIR/$1" ]; then cat "$STATE_DIR/$1"; fi
}

# Return the owned PID only if it is still the same process (protects against PID reuse).
owned_pid() {
  local p started
  p=$(read_state owned.pid)
  started=$(read_state owned.start)
  case "$p" in ''|*[!0-9]*) return 1 ;; esac
  is_teleop "$p" || return 1
  [ -n "$started" ] && [ "$(proc_start "$p")" = "$started" ] || return 1
  printf '%s\n' "$p"
}

clear_owned() {
  rm -f "$STATE_DIR/owned.pid" "$STATE_DIR/owned.start"
}

# Graceful shutdown only: SIGTERM lets teleop stop wheels, disable torque and release serial.
stop_owned() {
  local p i
  if ! p=$(owned_pid); then
    clear_owned
    if [ -n "$(teleop_pids)" ]; then
      echo "Extern gestarteter Teleop-Server bleibt aktiv (nicht von diesem Skript gestartet)."
    else
      echo "Kein von diesem Skript gestarteter Teleop-Server aktiv."
    fi
    return 0
  fi
  kill -TERM "$p" 2>/dev/null || true
  i=0
  while [ "$i" -lt 50 ]; do
    if ! is_teleop "$p"; then
      clear_owned
      echo "Teleop-Server beendet (PID $p)."
      return 0
    fi
    sleep 0.2
    i=$((i+1))
  done
  warn "Teleop-Server (PID $p) reagiert noch nicht auf SIGTERM. Kein hartes Beenden; bitte Log prüfen: $LOG"
  return 1
}

# Serialize start/stop invocations. Recover a lock left behind by a dead launcher.
acquire_lock() {
  local holder
  umask 077
  mkdir -p "$STATE_DIR" || die "Kann $STATE_DIR nicht anlegen."
  if ! mkdir "$STATE_DIR/lock" 2>/dev/null; then
    holder=$(cat "$STATE_DIR/lock/pid" 2>/dev/null || true)
    case "$holder" in
      ''|*[!0-9]*) die "Ein anderer Start/Stopp läuft möglicherweise. Falls nicht, $STATE_DIR/lock entfernen." ;;
      *)
        if kill -0 "$holder" 2>/dev/null; then
          die "Ein anderer Start/Stopp läuft bereits (PID $holder)."
        fi
        rm -f "$STATE_DIR/lock/pid"
        rmdir "$STATE_DIR/lock" 2>/dev/null || true
        mkdir "$STATE_DIR/lock" 2>/dev/null || die "Kann Launcher-Sperre nicht setzen."
        ;;
    esac
  fi
  LOCKED=1
  echo "$$" > "$STATE_DIR/lock/pid"
  trap 'if [ "$LOCKED" -eq 1 ]; then rm -f "$STATE_DIR/lock/pid"; rmdir "$STATE_DIR/lock" 2>/dev/null || true; fi' EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM HUP
}

normalize_wifi() {
  [ -n "$WIFI" ] || WIFI=$(read_state wifi)
  WIFI=$(printf '%s' "$WIFI" | tr -d '\r\n ')
  [ -n "$WIFI" ] || return 0
  case "$WIFI" in
    *[!0-9A-Za-z.:-]*) die "Ungültige WLAN-ADB-Adresse: $WIFI" ;;
    -*) die "Ungültige WLAN-ADB-Adresse: $WIFI" ;;
  esac
  case "$WIFI" in
    *:*) ;;
    *) WIFI="$WIFI:5555" ;;
  esac
}

is_wireless() {
  case "$1" in
    *:*) return 0 ;;
    *_adb._tcp*|*_adb-tls-*) return 0 ;;
  esac
  return 1
}

# Identify Meta headsets so another connected Android phone is never modified.
is_quest() {
  local serial=$1 details=$2 props
  case " $details " in
    *" model:Quest"*|*" model:Oculus"*|*" model:Meta_Quest"*|*" product:panther "*|*" product:eureka "*|*" product:hollywood "*|*" product:monterey "*)
      return 0 ;;
  esac
  props=$("$ADB" -s "$serial" shell 'getprop ro.product.manufacturer; getprop ro.product.model' </dev/null 2>/dev/null | tr -d '\r')
  printf '%s\n' "$props" | grep -Eiq 'oculus|meta platforms|^meta$|quest'
}

USB_FOUND=""
WIFI_FOUND=""
UNAUTHORIZED=0

scan_devices() {
  local list serial state rest
  USB_FOUND=""
  WIFI_FOUND=""
  UNAUTHORIZED=0
  list=$("$ADB" devices -l </dev/null 2>/dev/null | tr -d '\r') || true
  while read -r serial state rest; do
    [ -n "$serial" ] || continue
    case "$serial" in List|\*) continue ;; esac
    if [ -n "${ET_QUEST_SERIAL:-}" ] && [ "$serial" != "$ET_QUEST_SERIAL" ]; then continue; fi
    case "$state" in
      unauthorized|offline)
        if ! is_wireless "$serial"; then UNAUTHORIZED=1; fi
        warn "ADB-Gerät $serial ist $state. Quest entsperren und USB-Debugging in der Brille erlauben."
        continue ;;
      device) ;;
      *) continue ;;
    esac
    is_quest "$serial" "$rest" || continue
    if is_wireless "$serial"; then
      WIFI_FOUND="${WIFI_FOUND}$serial
"
    else
      USB_FOUND="${USB_FOUND}$serial
"
    fi
  done <<EOF
$list
EOF
}

pick_device() {
  local candidates=$1 count
  count=$(printf '%s' "$candidates" | awk 'NF {n++} END {print n+0}')
  [ "$count" -gt 0 ] || return 1
  if [ "$count" -gt 1 ]; then
    printf '%s' "$candidates" >&2
    die "Mehrere Quests gefunden. Mit ET_QUEST_SERIAL=<Seriennummer> eine auswählen."
  fi
  DEV=$(printf '%s' "$candidates" | head -n 1)
  return 0
}

contains_line() {
  printf '%s' "$1" | grep -Fxq -- "$2"
}

select_device() {
  local saved
  DEV=""
  TRANSPORT=""
  scan_devices

  # When stopping, prefer the headset that this launcher originally configured.
  if [ "$MODE" = stop ]; then
    saved=$(read_state device)
    if [ -n "$saved" ]; then
      if contains_line "$USB_FOUND" "$saved"; then DEV=$saved; TRANSPORT=USB; return 0; fi
      if contains_line "$WIFI_FOUND" "$saved"; then DEV=$saved; TRANSPORT=WLAN; return 0; fi
    fi
  fi

  if pick_device "$USB_FOUND"; then TRANSPORT=USB; return 0; fi

  # If a USB device is waiting for authorization, ask the user to approve it first.
  if [ "$UNAUTHORIZED" -eq 1 ] && [ "$MODE" = start ]; then return 1; fi

  if [ -n "$WIFI" ]; then
    if ! contains_line "$WIFI_FOUND" "$WIFI"; then
      "$ADB" connect "$WIFI" </dev/null >/dev/null 2>&1 || true
      scan_devices
    fi
    if contains_line "$WIFI_FOUND" "$WIFI"; then
      DEV=$WIFI; TRANSPORT=WLAN; return 0
    fi
  fi
  return 1
}

find_teleop() {
  local candidate
  TELEOP=""
  if [ -n "${ET_QUEST_TELEOP:-}" ]; then
    [ -f "$ET_QUEST_TELEOP" ] || die "ET_QUEST_TELEOP nicht gefunden: $ET_QUEST_TELEOP"
    TELEOP=$ET_QUEST_TELEOP
  else
    for candidate in "$SCRIPT_DIR/et_quest_teleop.py" "$HOME/et_quest_teleop.py"; do
      if [ -f "$candidate" ]; then TELEOP=$candidate; break; fi
    done
  fi
  [ -n "$TELEOP" ] || die "et_quest_teleop.py nicht gefunden. Erwartet neben dem Launcher oder in ~/et_quest_teleop.py."
  case "$TELEOP" in
    /*) ;;
    *) TELEOP="$(cd "$(dirname "$TELEOP")" && pwd)/$(basename "$TELEOP")" ;;
  esac
}

find_python() {
  if [ -n "${ET_PYTHON:-}" ]; then
    PY=$ET_PYTHON
  else
    PY=$(command -v python3 2>/dev/null || true)
    [ -n "$PY" ] || PY=/usr/bin/python3
  fi
  command -v "$PY" >/dev/null 2>&1 || die "Python 3 nicht gefunden."
}

# Check the local HTTPS status endpoint without sending requests through a proxy.
server_ready() {
  "$PY" - "$PORT" <<'PY'
import json, ssl, sys, urllib.request
try:
    ctx = ssl._create_unverified_context()  # local self-signed certificate
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), urllib.request.HTTPSHandler(context=ctx))
    with opener.open("https://127.0.0.1:%s/status" % sys.argv[1], timeout=1) as r:
        data = json.loads(r.read().decode("utf-8"))
        sys.exit(0 if r.status == 200 and isinstance(data, dict) else 1)
except Exception:
    sys.exit(1)
PY
}

# Return the actual mode of the local teleop server: live, test, or unknown.
server_mode() {
  local target_port=$1
  find_python
  "$PY" - "$target_port" <<'PY'
import json, ssl, sys, urllib.request
try:
    ctx = ssl._create_unverified_context()  # local self-signed certificate
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), urllib.request.HTTPSHandler(context=ctx))
    with opener.open("https://127.0.0.1:%s/status" % sys.argv[1], timeout=1) as r:
        data = json.loads(r.read().decode("utf-8"))
        mode = data.get("mode")
        print(mode if mode in ("live", "test") else "unknown")
except Exception:
    print("unknown")
PY
}

mode_label() {
  case "$1" in
    live) echo "LIVE-MODUS" ;;
    test) echo "TESTMODUS" ;;
    *) echo "MODUS UNBEKANNT" ;;
  esac
}

port_in_use() {
  "$PY" - "$PORT" <<'PY'
import socket, sys
s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
s.settimeout(0.3)
try:
    sys.exit(0 if s.connect_ex(("127.0.0.1", int(sys.argv[1]))) == 0 else 1)
finally:
    s.close()
PY
}

# Read the port and bind address of an already running teleop process.
existing_option() {
  local pid=$1 option=$2 fallback=$3
  proc_args "$pid" | awk -v opt="$option" -v fallback="$fallback" '
    BEGIN { value=fallback }
    {
      for (i=1; i<=NF; i++) {
        if ($i==opt && i<NF) value=$(i+1)
        else if (index($i, opt "=")==1) value=substr($i, length(opt)+2)
      }
    }
    END { print value }'
}

ensure_server() {
  local pids count existing host i dir actual
  pids=$(teleop_pids)
  count=$(printf '%s' "$pids" | awk 'NF {n++} END {print n+0}')
  [ "$count" -le 1 ] || die "Mehrere Teleop-Server laufen (PIDs: $pids). Bitte zuerst prüfen."

  if [ "$count" -eq 1 ]; then
    existing=$(existing_option "$pids" --port 8443)
    valid_port "$existing" || die "Unbekannter Port des laufenden Teleop-Servers: $existing"
    existing=$((10#$existing))
    if [ "$PORT_SET" -eq 1 ] && [ "$PORT" -ne "$existing" ]; then
      die "Teleop läuft bereits auf Port $existing, angefordert wurde $PORT."
    fi
    PORT=$existing
    host=$(existing_option "$pids" --host 0.0.0.0)
    case "$host" in
      0.0.0.0|127.0.0.1|localhost|"") ;;
      *) die "Laufender Teleop-Server bindet nur an $host; für USB bitte mit --host 0.0.0.0 starten." ;;
    esac
    if [ "$SIM" -eq 1 ]; then
      case " $(proc_args "$pids") " in
        *" --sim "*) ;;
        *) die "Teleop läuft bereits ohne --sim. Erst beenden, dann im Simulationsmodus starten." ;;
      esac
    else
      case " $(proc_args "$pids") " in
        *" --sim "*) warn "Der vorhandene Teleop-Server läuft im SIMULATIONSMODUS." ;;
      esac
    fi
    actual=$(server_mode "$PORT")
    if [ "$actual" != "$WANT_MODE" ]; then
      if [ "$(owned_pid || true)" = "$pids" ]; then
        find_teleop
        if [ "$actual" = unknown ]; then
          die "Modus des laufenden Teleop-Servers konnte nicht gelesen werden. Erst --stop ausführen."
        fi
        case " $(proc_args "$pids") " in
          *" --sim "*) SIM=1 ;;
        esac
        echo "Teleop-Server läuft im $(mode_label "$actual"); Neustart im $(mode_label "$WANT_MODE")."
        stop_owned || die "Teleop-Server konnte nicht beendet werden."
        count=0
      else
        die "Extern gestarteter Teleop-Server (PID $pids) läuft im $(mode_label "$actual"), angefordert wurde $(mode_label "$WANT_MODE"). Bitte diesen Server zuerst beenden."
      fi
    else
      echo "Verwende laufenden Teleop-Server (PID $pids, Port $PORT, $(mode_label "$actual"))."
    fi
  fi
  if [ "$count" -eq 0 ]; then
    clear_owned
    find_teleop
    if port_in_use; then
      die "Port $PORT ist bereits von einem anderen Prozess belegt."
    fi
    dir=$(dirname "$TELEOP")
    # LIVE by default; the teleop server checks voltage and still requires GRIP for arm motion.
    set -- --port "$PORT"
    if [ "$SIM" -eq 1 ]; then set -- "$@" --sim; fi
    if [ "$WANT_MODE" = live ]; then set -- "$@" --live; fi
    (
      cd "$dir" || exit 1
      exec nohup "$PY" -u "$TELEOP" "$@"
    ) </dev/null >>"$LOG" 2>&1 &
    pids=$!
    printf '%s\n' "$pids" > "$STATE_DIR/owned.pid"
    i=0
    while [ "$i" -lt 20 ] && ! is_teleop "$pids"; do
      kill -0 "$pids" 2>/dev/null || break
      sleep 0.1
      i=$((i+1))
    done
    proc_start "$pids" > "$STATE_DIR/owned.start"
    echo "Teleop-Server gestartet (PID $pids, angefordert: $(mode_label "$WANT_MODE")). Log: $LOG"
  fi

  i=0
  while [ "$i" -lt 60 ]; do
    if ! is_teleop "$pids"; then
      [ ! -f "$LOG" ] || tail -n 20 "$LOG" >&2
      die "Teleop-Server wurde unerwartet beendet."
    fi
    if server_ready; then return 0; fi
    sleep 0.25
    i=$((i+1))
  done
  [ ! -f "$LOG" ] || tail -n 20 "$LOG" >&2
  die "Teleop-Server antwortet nicht auf https://127.0.0.1:$PORT. Zurücksetzen mit: $0 --stop"
}

open_browser() {
  local url=$1 result
  # Explicitly target Meta Quest Browser; fall back to the default browser if needed.
  result=$("$ADB" -s "$DEV" shell am start -a android.intent.action.VIEW -c android.intent.category.BROWSABLE -d "'$url'" -p com.oculus.browser </dev/null 2>&1) || true
  if printf '%s\n' "$result" | grep -Eqi 'error|exception|unable' || [ -z "$result" ]; then
    result=$("$ADB" -s "$DEV" shell am start -a android.intent.action.VIEW -d "'$url'" </dev/null 2>&1) || {
      printf '%s\n' "$result" >&2
      return 1
    }
  fi
  if printf '%s\n' "$result" | grep -Eqi 'error|exception|unable'; then
    printf '%s\n' "$result" >&2
    return 1
  fi
  return 0
}

# Start the immersive WebXR (Passthrough) session without a click in the headset.
# Uses et_quest_autovr.py (CDP user-gesture click on #btnVR, ADB tap on the first-time
# "immersive Erlebnisse" permission prompt). Never fatal: on failure the user can still tap in the headset.
AUTO_VR_OK=0
auto_vr() {
  local helper="" candidate rc
  AUTO_VR_OK=0
  if [ "${ET_QUEST_AUTOVR:-1}" = 0 ]; then
    echo "Auto-VR deaktiviert (ET_QUEST_AUTOVR=0)."
    return 0
  fi
  for candidate in "$SCRIPT_DIR/et_quest_autovr.py" "$HOME/et_quest_autovr.py"; do
    if [ -f "$candidate" ]; then helper=$candidate; break; fi
  done
  if [ -z "$helper" ]; then
    warn "et_quest_autovr.py nicht gefunden; VR bitte in der Quest starten."
    return 0
  fi
  find_python
  # Give the browser a moment to load the teleop page.
  sleep 2
  "$PY" "$helper" --adb "$ADB" --serial "$DEV" --port "$PORT" --timeout 25 </dev/null
  rc=$?
  if [ "$rc" -eq 0 ]; then
    AUTO_VR_OK=1
  else
    warn "VR / Passthrough konnte nicht automatisch gestartet werden (Quest schlaeft, Zertifikatswarnung oder Browser-Abfrage). Bitte in der Quest 'VR / Passthrough starten' antippen."
  fi
  return 0
}

start() {
  local url actual
  find_adb || { missing_adb; exit 1; }
  acquire_lock
  normalize_wifi
  select_device || die "Keine autorisierte Quest gefunden. Quest per USB-C-Datenkabel verbinden, Entwicklermodus aktivieren und USB-Debugging in der Brille erlauben."
  echo "Quest verbunden über $TRANSPORT: $DEV"
  if [ "$TRANSPORT" = WLAN ]; then
    warn "WLAN-Fallback aktiv; die Verbindung läuft nicht über USB-C."
  fi
  find_python

  # Remember the headset before changing anything so --stop can reset it after a partial start.
  printf '%s\n' "$DEV" > "$STATE_DIR/device"

  ensure_server

  # HTTPS and WSS (/ws) share this single TCP port.
  "$ADB" -s "$DEV" reverse "tcp:$PORT" "tcp:$PORT" </dev/null || die "ADB-Tunnel konnte nicht eingerichtet werden. Zurücksetzen mit: $0 --stop"
  printf '%s\n' "$PORT" > "$STATE_DIR/port"

  "$ADB" -s "$DEV" shell am broadcast -a com.oculus.vrpowermanager.prox_close </dev/null >/dev/null || die "Quest konnte nicht wach gehalten werden. Zurücksetzen mit: $0 --stop"
  "$ADB" -s "$DEV" shell input keyevent KEYCODE_WAKEUP </dev/null >/dev/null || warn "Aufwecken der Quest fehlgeschlagen."

  url="https://127.0.0.1:$PORT/"
  open_browser "$url" || die "Quest Browser konnte $url nicht öffnen. Zurücksetzen mit: $0 --stop"

  auto_vr

  actual=$(server_mode "$PORT")
  echo "Bereit: $url ($(mode_label "$actual"))"
  if [ "$AUTO_VR_OK" -eq 1 ]; then
    echo "VR / Passthrough wurde automatisch gestartet. Arme folgen nur, solange GRIP gehalten wird."
  else
    echo "Falls VR nicht automatisch gestartet ist: beim ersten Aufruf das lokale Zertifikat akzeptieren und in der Quest 'VR / Passthrough starten' antippen."
  fi
  echo "Quest-Teleop nicht gleichzeitig mit Bridge-/Greiftests verwenden. Beenden: $0 --stop"
  if [ "$actual" != "$WANT_MODE" ]; then
    [ ! -f "$LOG" ] || tail -n 8 "$LOG" >&2
    die "Teleop-Server ist nicht im angeforderten $(mode_label "$WANT_MODE"). Stromversorgung und Log prüfen: $LOG"
  fi
}

stop() {
  local failed=0
  acquire_lock
  normalize_wifi

  # Stop the robot controller first, even if the headset or ADB is unavailable.
  stop_owned || failed=1

  if ! find_adb; then
    missing_adb
    [ -z "$(read_state device)" ] && return "$failed"
    return 1
  fi

  if select_device; then
    "$ADB" -s "$DEV" shell am broadcast -a com.oculus.vrpowermanager.prox_far </dev/null >/dev/null || failed=1
    # prox_far simulates taking the headset off; automation_disable returns control to the physical sensor.
    "$ADB" -s "$DEV" shell am broadcast -a com.oculus.vrpowermanager.automation_disable </dev/null >/dev/null || failed=1
    "$ADB" -s "$DEV" reverse --remove-all </dev/null || failed=1
    if [ "$failed" -eq 0 ]; then
      rm -f "$STATE_DIR/device" "$STATE_DIR/port"
      echo "Quest zurückgesetzt: Näherungssensor wieder automatisch, ADB-Tunnel entfernt."
    else
      warn "Zurücksetzen unvollständig. Quest verbunden lassen und erneut --stop ausführen."
    fi
  else
    warn "Keine Quest für das Zurücksetzen erreichbar. Quest wieder anschließen und --stop erneut ausführen."
    failed=1
  fi
  return "$failed"
}

status() {
  local pids p owned saved current_port current_mode
  if find_adb; then
    echo "ADB: $ADB"
    "$ADB" devices -l </dev/null 2>&1 || true
    normalize_wifi
    # Status is read-only: do not initiate a Wi-Fi connection.
    scan_devices
    saved=$(read_state device)
    if [ -n "$saved" ] && { contains_line "$USB_FOUND" "$saved" || contains_line "$WIFI_FOUND" "$saved"; }; then
      DEV=$saved
    elif pick_device "$USB_FOUND"; then
      :
    elif [ -n "$WIFI" ] && contains_line "$WIFI_FOUND" "$WIFI"; then
      DEV=$WIFI
    fi
    if [ -n "$DEV" ]; then
      if is_wireless "$DEV"; then TRANSPORT=WLAN; else TRANSPORT=USB; fi
      echo "Quest: verbunden über $TRANSPORT ($DEV)"
      echo "Aktive ADB-Reverse-Tunnel:"
      "$ADB" -s "$DEV" reverse --list </dev/null 2>&1 || true
    else
      echo "Quest: nicht verbunden oder nicht autorisiert."
    fi
  else
    missing_adb
    echo "ADB: nicht verfügbar."
  fi

  pids=$(teleop_pids)
  owned=$(owned_pid || true)
  if [ -z "$pids" ]; then
    echo "et_quest_teleop.py: läuft nicht."
  else
    for p in $pids; do
      current_port=$(existing_option "$p" --port 8443)
      current_mode=unknown
      if valid_port "$current_port"; then current_mode=$(server_mode "$current_port"); fi
      if [ "$p" = "$owned" ]; then
        echo "et_quest_teleop.py: läuft (PID $p, Port $current_port, $(mode_label "$current_mode"), von diesem Skript gestartet)."
      else
        echo "et_quest_teleop.py: läuft (PID $p, Port $current_port, $(mode_label "$current_mode"), extern gestartet)."
      fi
    done
  fi
}

case "$MODE" in
  start) start ;;
  stop) stop ;;
  status) status ;;
esac
