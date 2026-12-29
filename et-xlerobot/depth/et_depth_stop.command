#!/bin/bash
# Stoppt den D415-Tiefenserver (laeuft als root, daher Admin-Dialog).
PID=""
[ -f /Users/david.neuhaus/et_depth_server.pid ] && PID=$(cat /Users/david.neuhaus/et_depth_server.pid | tr -dc '0-9')
if [ -z "$PID" ] || ! ps -p "$PID" >/dev/null 2>&1; then
  echo "Tiefenserver laeuft nicht."
  exit 0
fi
if osascript -e "do shell script \"kill -TERM $PID\" with administrator privileges" >/dev/null; then
  sleep 2
  echo "Tiefenserver gestoppt."
else
  echo "Abgebrochen. Der Tiefenserver laeuft weiter."
fi
