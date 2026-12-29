#!/bin/bash
# Entfernt den LaunchDaemon des D415-Tiefenservers. Muss als root laufen (Admin-Dialog).
set -u
LABEL="com.neuhaus.et-depth"
DST="/Library/LaunchDaemons/${LABEL}.plist"
if [ "$(id -u)" != 0 ]; then
  echo "[et-depth-uninstall] FEHLER: muss als root laufen. Nichts geaendert."
  exit 1
fi
/bin/launchctl bootout "system/${LABEL}" 2>/dev/null || /bin/launchctl unload -w "$DST" 2>/dev/null || true
/bin/rm -f "$DST"
echo "[et-depth-uninstall] $LABEL entfernt. Der Tiefenserver laeuft nicht mehr und startet nicht mehr automatisch."
exit 0
