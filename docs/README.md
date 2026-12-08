# Protocol references

Fetched 2026-12-08 for checking ZWO AM-series commands. Not built or installed.

- `zwo-protocol/*.pdf`, `zwo-protocol/Undocumented Serial Commands.md`, `zwo-protocol/indigo_mount_asi.c` —
  from INDIGO's ASI mount driver, https://github.com/indigo-astronomy/indigo/tree/master/indigo_drivers/mount_asi
  (`ZWO_Mount_communication_protocol_v2.1.pdf` is the current ZWO spec).
- `indi/lx200am5.{cpp,h}` — INDI's ZWO AM5 driver, https://github.com/indilib/indi/tree/master/drivers/telescope

Where the firmware disagrees with the spec, note it in `ZWO_TODO.md`.
