# Optional REST API (runtime settings without TSX's dialogs)

Off by default. Turn it on in the mount's settings dialog → **Remote control (REST API)**:
enable it, pick the listen address (127.0.0.1 = this computer only) and port (default 8767),
and set a token (**New token** generates one; at least 16 characters). The status line in the
dialog shows whether it's running. Settings are saved in the plugin's INI
(`RestEnabled`, `RestPort`, `RestBind`, `RestToken`), and the server starts with the plugin.

Every request needs `Authorization: Bearer <token>`. Replies are JSON.

| Method | Path | What |
|---|---|---|
| GET | `/api/v1/status` | linked, tracking, RA/Dec, and the meridian setting as the mount reports it |
| GET | `/api/v1/settings` | the plugin's settings (never the token) |
| PATCH (or POST) | `/api/v1/settings` | change any subset (flat JSON) |

Settable keys (ZWO variant): `meridianFlip`, `meridianTrack` (bool), `meridianLimit` (-15..15,
**in the mount's own hour angle**), `heightLimitsEnabled` (bool), `heightLimitUpper` (60..90),
`heightLimitLower` (0..30), `guideRate` (0.1..0.9 × sidereal); any variant: `debugLevel` (0..3).

Everything is validated before anything is applied. Each group is saved to the INI exactly like
the dialog's OK (so it is pushed again at the next connect) and sent to the mount if linked.
The reply lists, per group, whether it was sent and the mount's error code; HTTP 502 if the mount
refused something (e.g. this firmware rejects `:STa01+00#`).

```
TOKEN=...   # from the dialog
curl -s -H "Authorization: Bearer $TOKEN" http://127.0.0.1:8767/api/v1/status
curl -s -X PATCH -H "Authorization: Bearer $TOKEN" -d '{"meridianTrack":true,"meridianLimit":-1}' \
     http://127.0.0.1:8767/api/v1/settings
```

Implementation: `RestServer.{h,cpp}` (POSIX sockets, one thread, one request per connection,
64 KiB body limit, constant-time token compare). Handlers in `x2mount.cpp` take the same mutex as
TSX's own calls. The server is restarted after the dialog closes (outside the mutex), because a
request may be waiting on that mutex and `stop()` joins the thread. Linux/macOS only: on Windows
`start()` reports "not supported". The Xcode and Visual Studio projects don't list
`RestServer.cpp` yet; add it there before building on those platforms.

Not yet tested inside TheSkyX (written 2026-12-11 while TSX was busy imaging); the HTTP server was
tested standalone. Test: build, install, open the dialog, enable, then the curl calls above.
