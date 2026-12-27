# Development

## Tests
```
pio test -e native
```
runs the logic, whole simulated wake cycles and the discovery document on the PC. A host GCC compiler is needed (e.g. [WinLibs](https://winlibs.com/) on Windows). The contract tests in `contract/` run the discovery document through a real Home Assistant in Docker, see `HA-Device-Kit`.

## Hardware checklist before a release
1. `restart_reason`: `software` after OTA, `deep_sleep` on normal wake-ups, `power_on` after a power cycle.
2. Retained under `pool-thermometer/`: only the two commands and the two states. One document per wake-up.
3. Both switches work; `1`, `on` and an empty payload are refused; a retained command that changes nothing causes no message.
4. Power cycle: OTA is reachable for 60 s, the first sleep is 60 s.
5. OTA with the same version and with the next one; a wrong password is refused; no answer during the normal cycle.
6. Awake time and success rate over at least 50 wake-ups are not worse than those of the previous release (debug build, see CLAUDE.md).
7. A power cycle with the broker switched off: the window opens as well.
8. One probe unplugged: its value is unknown, `sensor_status` names it, the others stay.
9. 24 hours without unexplained `unavailable`.
