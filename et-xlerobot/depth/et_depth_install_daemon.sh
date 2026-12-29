#!/bin/bash
# Installiert den D415-Tiefenserver als LaunchDaemon (root, KeepAlive, RunAtLoad).
# Aufruf als root:  /bin/bash /Users/david.neuhaus/et_depth_install_daemon.sh
# Test ohne root:   /bin/bash /Users/david.neuhaus/et_depth_install_daemon.sh --dry-run
set -u
LABEL="com.neuhaus.et-depth"
SRC="/Users/david.neuhaus/com.neuhaus.et-depth.plist"
DST="/Library/LaunchDaemons/${LABEL}.plist"
PIDFILE="/Users/david.neuhaus/et_depth_server.pid"
PORT=8769
DRY=0
[ "${1:-}" = "--dry-run" ] && DRY=1

log() { echo "[et-depth-install] $*"; }

port_busy() {
  # nc works for unprivileged users too; lsof hides root-owned sockets from them.
  /usr/bin/nc -z -G 1 127.0.0.1 ${PORT} >/dev/null 2>&1
}

is_depth_server() {
  # $1 = pid; true only if that pid is et_depth_server.py
  ps -p "$1" -o command= 2>/dev/null | /usr/bin/grep -q "et_depth_server.py"
}

if [ "$DRY" = 0 ] && [ "$(id -u)" != 0 ]; then
  log "FEHLER: muss als root laufen (Admin-Dialog). Nichts geaendert."
  exit 1
fi
if [ ! -f "$SRC" ]; then
  log "FEHLER: $SRC fehlt."
  exit 1
fi
if ! /usr/bin/plutil -lint "$SRC" >/dev/null; then
  log "FEHLER: $SRC ist keine gueltige plist."
  exit 1
fi

# Kandidaten: pidfile, bekannte PID 92946, Listener auf 8769
CANDS=""
[ -f "$PIDFILE" ] && CANDS="$CANDS $(tr -dc '0-9' < "$PIDFILE")"
CANDS="$CANDS 92946"
CANDS="$CANDS $(/usr/sbin/lsof -nP -t -iTCP:${PORT} -sTCP:LISTEN 2>/dev/null | tr '\n' ' ')"
CANDS="$CANDS $(/usr/sbin/netstat -anv -p tcp 2>/dev/null | /usr/bin/awk -v p="127.0.0.1.${PORT}" '$1=="tcp4" && $4==p && $6=="LISTEN" {split($9,a,":"); print a[2]}')"
STOPPED=""
for P in $CANDS; do
  [ -n "$P" ] || continue
  case " $STOPPED " in *" $P "*) continue ;; esac
  if ps -p "$P" >/dev/null 2>&1 && is_depth_server "$P"; then
    if [ "$DRY" = 1 ]; then
      log "dry-run: wuerde SIGTERM an Tiefenserver PID $P senden"
    else
      log "SIGTERM an Tiefenserver PID $P"
      kill -TERM "$P" 2>/dev/null || true
    fi
    STOPPED="$STOPPED $P"
  fi
done
[ -n "$STOPPED" ] || log "kein laufender Tiefenserver gefunden"

if [ "$DRY" = 1 ]; then
  if port_busy; then log "dry-run: Port $PORT ist belegt"; else log "dry-run: Port $PORT ist frei"; fi
  log "dry-run: wuerde $SRC nach $DST kopieren (root:wheel 644)"
  log "dry-run: wuerde launchctl bootout system/$LABEL (falls geladen) und launchctl bootstrap system $DST ausfuehren"
  log "dry-run: nichts geaendert"
  exit 0
fi

# Warten bis Port frei ist (max. 20 s), sonst SIGKILL an die gestoppten Server
for i in $(seq 1 40); do
  port_busy || break
  sleep 0.5
done
if port_busy; then
  for P in $STOPPED; do
    if ps -p "$P" >/dev/null 2>&1 && is_depth_server "$P"; then
      log "PID $P reagiert nicht, SIGKILL"
      kill -KILL "$P" 2>/dev/null || true
    fi
  done
  for i in $(seq 1 10); do
    port_busy || break
    sleep 0.5
  done
fi
if port_busy; then
  log "FEHLER: Port $PORT ist nach Timeout noch belegt. plist nicht installiert."
  /usr/sbin/netstat -anv -p tcp | /usr/bin/grep "127.0.0.1.${PORT} .*LISTEN" || true
  exit 2
fi
log "Port $PORT ist frei"

/bin/cp "$SRC" "$DST" || { log "FEHLER: Kopieren fehlgeschlagen"; exit 3; }
/usr/sbin/chown root:wheel "$DST" || { log "FEHLER: chown fehlgeschlagen"; exit 3; }
/bin/chmod 644 "$DST" || { log "FEHLER: chmod fehlgeschlagen"; exit 3; }
log "plist installiert: $DST"

/bin/launchctl bootout "system/${LABEL}" >/dev/null 2>&1 || true
/bin/sleep 1
if /bin/launchctl bootstrap system "$DST"; then
  log "launchctl bootstrap system ok"
else
  log "bootstrap fehlgeschlagen, versuche launchctl load -w"
  if /bin/launchctl load -w "$DST"; then
    log "launchctl load ok"
  else
    log "FEHLER: LaunchDaemon konnte nicht geladen werden"
    exit 4
  fi
fi
/bin/launchctl enable "system/${LABEL}" >/dev/null 2>&1 || true
/bin/sleep 3
/bin/launchctl print "system/${LABEL}" 2>/dev/null | /usr/bin/grep -E 'state|pid' | head -5 || true
log "fertig"
exit 0
