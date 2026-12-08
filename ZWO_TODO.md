# ZWO AMx Mount Support — Status

Selected via `mountlist OnStep.txt` (ZWO entry). `ZWOMount` overrides `OnStep` where the ZWO protocol (v2.1) differs. USB serial only.

## Interfaces

Standard X2 mount interfaces as for OnStep, plus `FindHomeInterface` / `MotorStatusInterface` (undocumented, see `UNDOCUMENTED_INTERFACES.md`).
`DriverSlewsToParkPositionInterface` is OnStep only; on ZWO, TSX slews to park via `SlewToInterface`.

## ZWO-specific behaviour

| Area | Commands | Notes |
|------|----------|-------|
| Connect | `:SMGE…` `:SMTI…` | Sets site and date/time/TZ. No motion on connect. |
| Tracking status | `:GAT#` | `0` = off, `1` = on, `eN` = stopped by firmware (`e8` = meridian limit) → off. |
| Homing | `:hC#`, `:Gh#` | `:Gh#` returns 0 even after homing; `m_bHasBeenHomed` is the fallback. |
| Park | `:Sp01#` `:hP#` / `:Spu#` | TSX slews to park, then `gotoPark` stores and parks. `:Gps#` always empty and `:GU#` never sets `P`; `m_bZWOParked` tracks state. |
| Meridian | `:GTa#` `:STannsnn#` | `:STa` replies a bare `1`/`0`. `:GTa#` cached, re-read after `:STa`. Flags = flip, keep tracking; limit −15…+15°. |
| Height limits | `:SLE#` `:SLD#` `:SLHnn#` `:SLLnn#` `:GLC#` `:GLH#` `:GLL#` | Setters reply a bare `1`/`0`. Upper 60–90, lower 0–30. Tested firmware answers `:GLH#`/`:GLL#` with the local time, so reads are validated and the INI is the source of truth. Park must be above the lower limit (firmware error `e6`). |
| Guide rate | `:Rg0.nn#` `:Ggr#` | 0.10–0.90. `:Rg` has no response. |
| Pulse guide | `:Mg{n,s,e,w}nnnn#` | 0–3000 ms, no response. Used when TSX guide rate = "Pulse guide". |
| GOTO Alt/Az | `:MA#` | Not in the ZWO protocol; `gotoPark` avoids it. |

Serial: no inter-command gap; rate (`:Rn#`) and alignment cached to keep guide moves short.

## Guiding

- Use guide rate **"Pulse guide (ZWO rate below)"**. TSX open-loop moves become firmware `:Mg` pulses at the `:Rg` rate; tracking is unaffected. One move is capped at 10 s, so keep calibration time ≤ 10 s.
- Open-loop guide rates 0.25x / 0.5x don't work: the firmware stops RA tracking during sub-sidereal `:Mx#` moves. 1x works but is coarse.

## TODO

### Meridian / height limits (found 2026-12-08)

Found while staging meridian-limit tests on the C9.25 (SCT tracked into the pier on the west side
at TSX HA ≈ −3°; mount's own frame is ~4.1° ahead of TSX's TPoint-corrected HA).
Protocol references: ZWO v2.1 spec and notes in INDIGO's `indigo_drivers/mount_asi`; INDI's `lx200am5.cpp` (see AGENTS.md).
Fixed on branch `zwo-meridian-limits`; all items still need a hardware test (`[~]` = fixed, untested).

- [~] **Push limit settings at connect.** Limits were only sent from the dialog's OK handler while
      linked, so OK while disconnected only wrote the INI (observed: INI `ZWOMeridianSlew=-12`, mount
      `:GTa#` → `00+00`). INI is the source of truth; push it after link.
- [~] **Dialog labels/ranges wrong for `:STa`.** `nn` is two flags (flip, continue tracking), `snn` the
      signed limit (−15…+15). Two checkboxes + a −15…+15 spinbox.
- [~] **`getflipHourAngle()` drops the sign** (`std::fabs`); `getLimits()` keeps it.
- [~] **Tracking flag after a firmware limit stop.** `:GAT#` → `e8` (spec: "meridian has been passed
      over in tracking") was reported as tracking on.
- [~] **`:STa`, `:SLH`, `:SLL` → 2 s timeout each (error 6), GUI frozen ~6 s on dialog OK.** Per spec they
      reply a bare `1`/`0` with no `#`; we waited for `#`. `:SLE`/`:SLD` also reply `1` but were sent as
      no-response, leaving the byte in the input buffer.
- [~] **Dialog sent height limits upper=8 lower=8.** This firmware answers `:GLH#`/`:GLL#` with the local
      time (`08:19:02#`); `stoi` → 8. Validate reads; never send limits the user didn't change.
- [~] **Log size.** `~/OnStepLog.txt` reached 8.4 GB in one session: rotation only ran at log open.
      Also log cached `:GTa#` hits only at level 3.

### Other

- [ ] Daylight saving (`:GH#` / `:SHn#`): SMTI sets the TZ offset; DST unverified.
- [ ] Alt/Az read, sync, lunar/solar rates: implemented, untested.
