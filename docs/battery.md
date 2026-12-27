# Battery and WiFi

## Battery and sleep interval
The battery (two 18650 Li-ion cells in parallel, charged by a small solar panel) voltage is measured right after the wake-up, before WiFi starts, so the WiFi and light load don't distort it. The voltage drop under the boot current is compensated using the internal resistance of the cell, which grows in the cold (temperature from the BME280). The result is smoothed and converted to the state of charge with an 18650 OCV table.

The deep sleep interval depends on the battery voltage:

| Battery (open-circuit) | State of charge | Sleep interval |
|---|---|---|
| ≥ 3850 mV | ≥ 55 % | 60 s |
| 3750 – 3850 mV | 25 – 55 % | 120 s |
| 3690 – 3750 mV | 10 – 25 % | 300 s |
| < 3690 mV | < 10 % | 600 s |

A longer interval is used at once, a shorter one only with a 30 mV margin, so the interval doesn't flap at a boundary.

While the solar panel is charging, the measured voltage is above the open-circuit voltage, so the state of charge reads higher in sunlight and settles after dark.

- On a low battery (`LIGHT_CUTOFF_MV`) the light is switched off and sleep mode is forced on.
- The charging board protects the cells from overcharge and deep discharge. The firmware has no cutoff of its own: on a low battery it goes on waking up every 10 minutes until the board switches the supply off.

## Fast WiFi connect
To save battery, the device keeps the access point (BSSID and channel) and its DHCP lease in RTC memory during deep sleep. A normal wake-up connects without a scan and without DHCP, and is online about 1.5 s after boot instead of 4.2 s. The median awake time of 1.3.0 was 4.6 s per wake-up (measured on one device); 2.0.0 drops a fixed wait of 2 s and is not measured yet.

- The leased address is reused only until its renewal time, and for 4 hours at most. Then the device scans and runs DHCP again.
- If the fast connect fails, the same wake-up falls back to a normal connect with a scan and DHCP.
