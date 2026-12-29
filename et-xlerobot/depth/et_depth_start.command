#!/bin/bash
# Startet den D415-Tiefenserver mit Root-Rechten ueber den macOS-Admin-Dialog.
PY="/Applications/Xcode.app/Contents/Developer/Library/Frameworks/Python3.framework/Versions/3.9/Resources/Python.app/Contents/MacOS/Python"
if curl -s -m 2 http://127.0.0.1:8769/health | /usr/bin/grep -q '"root": true'; then
  echo "Tiefenserver laeuft bereits:"
  curl -s -m 2 http://127.0.0.1:8769/health; echo
  exit 0
fi
echo "Bitte im macOS-Fenster Benutzername und Passwort eingeben ..."
if osascript -e 'do shell script "cd /Users/david.neuhaus && (/Applications/Xcode.app/Contents/Developer/Library/Frameworks/Python3.framework/Versions/3.9/Resources/Python.app/Contents/MacOS/Python -u /Users/david.neuhaus/et_depth_server.py --daemon)" with administrator privileges' >/dev/null; then
  sleep 4
  echo "Status:"
  curl -s -m 3 http://127.0.0.1:8769/health; echo
else
  echo "Abgebrochen oder fehlgeschlagen. Der Tiefenserver wurde nicht gestartet."
fi
