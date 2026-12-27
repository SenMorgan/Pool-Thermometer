# Troubleshooting

## What happens when something fails
| Failure | Reaction |
|---|---|
| A sensor doesn't answer | its value is `null` (unknown), `sensor_status` names it |
| The BME280 hangs | forced sleep after 5 s, then 10 wakes without it |
| WiFi or the broker is not reachable | sleep; from the second time in a row the sleep doubles, up to 10 minutes |
| WiFi works, the broker doesn't | additionally a 60 s OTA window at the 8th failed wake and then every 36th |
| Broker lost while held awake | reconnect after 5, 10, 20, 40 s; sleep after 120 s |
| Anything hangs | forced sleep 30 s after the start |
| Three boots in a row crash or hang | a 60 s OTA window, then 10 minutes of sleep and one normal attempt; the window opens at every 6th such round |
