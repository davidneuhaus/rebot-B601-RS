# E.T. (XLeRobot) – Skripte

Quellcode für E.T., den WowRobo XLeRobot 0.4.0. Dieser Ordner liegt auf dem Branch `et-xlerobot` des Humanoid-Repos `davidneuhaus/rebot-B601-RS`. `main` bleibt der Stand des reBot B601-RS.

Alles hier läuft mit der Python-Standardbibliothek bzw. als Cloudflare Worker. Auf dem Arbeits-Laptop `SH-0000-0223` nichts per `pip` installieren und keine macOS-Berechtigungen ändern.

## Inhalt

- `quest/et_quest_teleop.py` – Meta-Quest-Teleop (WebXR + Passthrough). HTTPS und WebSocket auf Port 8443. Stand: `et_quest_teleop v2 (25.12.2026)`.
- `face/index.html`, `face/pin.html`, `face/worker.js`, `face/wrangler.toml` – E.T.-Gesicht (PWA) als Cloudflare Worker `et-face`.
- `face/bridge/et_bridge.py` – lokale WebSocket-Bridge (Port 8765) von der Gesichts-App zu den Feetech-STS3215-Servos.

Nicht im Repo: TLS-Zertifikate (`/tmp/et_quest_cert.pem`, `/tmp/et_quest_key.pem`, werden beim Start erzeugt), Wrangler-Cache, Backups, Kamerabilder.

## Quest-Teleop

Auf `SH-0000-0223` oder `SH-0000-0052`, im Ordner `et-xlerobot/quest`:

```bash
python3 et_quest_teleop.py
```

Danach im Meta Quest Browser `https://<ip>:8443` öffnen (gleiches WLAN). `<ip>` ist die LAN-Adresse des Macs, z. B. per `ipconfig getifaddr en0`. Die lokale Zertifikatswarnung einmal bestätigen, dann „VR / Passthrough starten“.

Beide Waveshare-USB-Boards müssen stecken, die Anker SOLIX C300 DC muss an sein (Power-Knopf 3 Sekunden halten). Ohne USB startet die Seite im Testmodus.

Steuerung (v2):

- Arme folgen den Controllern nur, solange die seitliche Grip-Taste gehalten wird.
- Greifer: Zeigefinger-Trigger.
- Fahren und Drehen: linker Stick.
- Kopf: folgt der Kopfbewegung der Brille, rechter Stick zur Feinjustierung.
- TESTMODUS / LIVE: Button auf der Seite oder A / X etwa 1 Sekunde halten.
- NOT-AUS: B oder Y. Verlassen der VR-Sitzung über die Meta-Taste.

## Gesichts-App und Bridge

Bridge, auf dem Mac, an dem E.T. per USB hängt:

```bash
cd et-xlerobot/face/bridge
python3 et_bridge.py          # echter Roboter
python3 et_bridge.py --sim    # Simulation ohne Hardware
```

Worker deployen (nur auf einem Rechner, auf dem Wrangler schon vorhanden ist; nicht auf `SH-0000-0223` installieren):

```bash
cd et-xlerobot/face
npx wrangler deploy
```

Der PIN steht nicht im Repo. Er kommt aus dem Worker-Secret `ET_FACE_PIN`:

```bash
npx wrangler secret put ET_FACE_PIN
```

Ohne dieses Secret lehnt die hier abgelegte `worker.js` jede PIN-Eingabe ab.

## Beide Laptops

Denselben Branch auf beiden Rechnern holen:

```bash
git fetch origin et-xlerobot
git checkout et-xlerobot
git pull origin et-xlerobot
```

`SH-0000-0052` ist das Roboter-MacBook, `SH-0000-0223` der Arbeits-Laptop. Nicht nach `main` mergen, solange das nicht ausdrücklich gewünscht ist.
