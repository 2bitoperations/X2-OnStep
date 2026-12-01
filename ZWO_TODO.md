# ZWO AMx Mount Support — Status

Selected via `mountlist OnStep.txt` (ZWO entry). `ZWOMount` overrides `OnStep` where the ZWO protocol (v2.1) differs. USB serial only.

## Interfaces

Standard X2 mount interfaces as for OnStep, plus `FindHomeInterface` / `MotorStatusInterface` (undocumented, see `UNDOCUMENTED_INTERFACES.md`).
`DriverSlewsToParkPositionInterface` is OnStep only; on ZWO, TSX slews to park via `SlewToInterface`.

## ZWO-specific behaviour

| Area | Commands | Notes |
|------|----------|-------|
| Connect | `:SMGE…` `:SMTI…` | Sets site and date/time/TZ. No motion on connect. |
| Tracking status | `:GAT#` | `0` = off. |
| Homing | `:hC#`, `:Gh#` | `:Gh#` returns 0 even after homing; `m_bHasBeenHomed` is the fallback. |
| Park | `:Sp01#` `:hP#` / `:Spu#` | TSX slews to park, then `gotoPark` stores and parks. `:Gps#` always empty and `:GU#` never sets `P`; `m_bZWOParked` tracks state. |
| Meridian | `:GTa#` `:STannsnn#` | `:GTa#` cached; refreshed when the dialog opens. |
| Height limits | `:SLE#` `:SLD#` `:SLHnn#` `:SLLnn#` `:GLH#` `:GLL#` | Park must be above the lower limit (firmware error `e6`). |
| Guide rate | `:Rg0.nn#` `:Ggr#` | 0.10–0.90. `:Rg` has no response. |
| Pulse guide | `:Mg{n,s,e,w}nnnn#` | 0–3000 ms, no response. Used when TSX guide rate = "Pulse guide". |
| GOTO Alt/Az | `:MA#` | Not in the ZWO protocol; `gotoPark` avoids it. |

Serial: no inter-command gap; rate (`:Rn#`) and alignment cached to keep guide moves short.

## Guiding

- Use guide rate **"Pulse guide (ZWO rate below)"**. TSX open-loop moves become firmware `:Mg` pulses at the `:Rg` rate; tracking is unaffected. One move is capped at 10 s, so keep calibration time ≤ 10 s.
- Open-loop guide rates 0.25x / 0.5x don't work: the firmware stops RA tracking during sub-sidereal `:Mx#` moves. 1x works but is coarse.

## TODO

- [ ] Daylight saving (`:GH#` / `:SHn#`): SMTI sets the TZ offset; DST unverified.
- [ ] Alt/Az read, sync, lunar/solar rates: implemented, untested.
