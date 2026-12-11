# ASCOM Alpaca server (optional)

The mount plugin can serve an ASCOM Alpaca `telescope/0`, which lets you read the mount's settings and
change them at runtime without going through TheSkyX's dialogs. It is off by default. Turn it on under
"Remote control (Alpaca API)" in the settings dialog, or with tsx-ekos-bridge `deploy/x2-alpaca-setup.py`
while TheSkyX is stopped. The default address is 127.0.0.1:8767.

- Auth: `Authorization: Bearer <token>`, or HTTP Basic with the token as the password. `/management/*` is
  open.
- Readable: `rightascension`, `declination`, `tracking`, `atpark`. TheSkyX drives the mount, so every other
  Telescope member returns NotImplemented.
- `PUT action` with `Action=zwo:getsettings` returns the mount's live meridian config plus the plugin's
  saved settings.
- `PUT action` with `Action=zwo:setsettings` and `Parameters={"meridianLimit":-1,...}` validates every key
  before applying any, then applies them to the mount and saves them to the INI as the dialog's OK does.
  The keys and ranges are in tsx-ekos-bridge `docs/DEVICE-API.md`.
- `RestServer.*` and `AlpacaServer.*` are vendored from tsx-ekos-bridge `x2/alpaca/`.

Quick check:

    T=$(cat ~/Documents/ekos/.alpaca/mount.token)
    curl -s -H "Authorization: Bearer $T" -X PUT -d 'Action=zwo:getsettings&Parameters=' http://127.0.0.1:8767/api/v1/telescope/0/action
    curl -s -H "Authorization: Bearer $T" -X PUT --data-urlencode 'Action=zwo:setsettings' \
         --data-urlencode 'Parameters={"meridianLimit":-1}' http://127.0.0.1:8767/api/v1/telescope/0/action
