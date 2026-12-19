# Garduino firmware (ESP32)

Built with PlatformIO. The Garduino's own page is at http://garduino.local
(or the IP address shown on its screen at start-up).

## One-time setup on each computer you upload from

1. Copy `ota_secrets.example.ini` to `ota_secrets.ini` (in this folder).
2. In `ota_secrets.ini`, set `password` to your own password: 8 or more
   letters and numbers. Use the same password on every computer.
   If `garduino.local` doesn't work on that computer, set `host` to the
   Garduino's IP address.

`ota_secrets.ini` is ignored by git. **Never commit it**: this repo is
public, and anyone with the password can put their own firmware on the
Garduino. If the build stops with `No section: 'ota'`, this file is missing.

## Uploading

- **Over Wi-Fi (normal):** Upload as usual. The default environment,
  `esp32dev-ota`, sends the firmware to the Garduino over your network.
  The Garduino shows the progress, then restarts into the new version. If
  the upload fails partway, it keeps running the old version.
- **Over USB:** use the `esp32dev` environment (in VS Code: PlatformIO
  sidebar > `esp32dev` > Upload, or `pio run -e esp32dev -t upload`).
  Needed the first time, to put Wi-Fi updates on the board, and as a
  fallback if a Wi-Fi update ever leaves it unreachable.

## Watering schedule

Add and remove cycles on either the Garduino's page or the website's
Schedule page. Every 30 seconds, and right after an edit on its own page,
the Garduino syncs with the Pi, and whichever copy was changed most recently
wins. Edits on one side show up on the other within about 30 seconds. If you
edit both within the same 30 seconds, the older edit is lost.

The Garduino keeps its schedule in flash and runs it itself, so watering
carries on if the Pi is down. Edits made on the Garduino meanwhile are sent
once the Pi is back. A new Garduino takes the schedule from the website.

## Sensor calibration

Calibration is saved on the Garduino, so after a power cut or an update it
starts straight up with the saved values. To calibrate again, hold the knob
button down while it starts up.
