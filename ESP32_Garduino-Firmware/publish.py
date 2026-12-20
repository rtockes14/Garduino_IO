# "Publish to Pi": builds the firmware and sends it to the Pi, which keeps
# every version so the Garduino's page can install any of them.
# Run it from the PlatformIO sidebar (Custom > Publish to Pi) or with
#   pio run -e esp32dev -t publish
import hashlib
import json
import os
import urllib.error
import urllib.parse
import urllib.request

Import("env")  # noqa: F821  (provided by PlatformIO)


def setting(config, section, option):
    try:
        return config.get(section, option).strip()
    except Exception:
        return ""


def publish(source, target, env):
    config = env.GetProjectConfig()
    version = setting(config, "garduino", "version")
    server = setting(config, "garduino", "server").rstrip("/")
    notes = setting(config, "garduino", "notes")
    key = setting(config, "ota", "publish_key")
    if not key:
        env.Exit("Set publish_key in ota_secrets.ini (see ota_secrets.example.ini)")

    path = str(source[0])
    with open(path, "rb") as f:
        data = f.read()
    print(f"Publishing v{version} ({len(data)} bytes, sha256 {hashlib.sha256(data).hexdigest()[:12]}...) to {server}")

    url = f"{server}/api/firmware/{urllib.parse.quote(version)}?" + urllib.parse.urlencode({"notes": notes})
    request = urllib.request.Request(url, data=data, method="PUT", headers={
        "Authorization": f"Bearer {key}",
        "Content-Type": "application/octet-stream",
    })
    try:
        with urllib.request.urlopen(request, timeout=60) as reply:
            print(f"Published v{version}. Install it from the Garduino's page.")
    except urllib.error.HTTPError as e:
        try:
            message = json.loads(e.read()).get("error", "")
        except ValueError:
            message = ""
        env.Exit(f"The Pi refused it ({e.code}): {message or e.reason}")
    except urllib.error.URLError as e:
        env.Exit(f"Couldn't reach the Pi at {server}: {e.reason}")


env.AddCustomTarget(  # noqa: F821
    name="publish",
    dependencies="$BUILD_DIR/${PROGNAME}.bin",
    actions=publish,
    title="Publish to Pi",
    description="Build this version and send it to the Pi, for the Garduino's page to install",
)
