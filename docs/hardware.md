# Hardware

## Wiring (ESP-01)
| Signal                      | GPIO | Pin |
|-----------------------------|------|-----|
| BME280 SDA                  | 0    | IO0 |
| BME280 SCL                  | 2    | IO2 |
| DS18B20 data (OneWire)      | 1    | TX  |
| Light output (MOSFET gate)  | 3    | RX  |

The BME280 uses the alternate I2C address `0x76`. Supply voltage is measured by the internal ADC (`ADC_MODE(ADC_VCC)`), so no voltage divider is needed; calibrate `VCC_CORR_COEFFICIENT` and `VCC_CORR_OFFSET_MV` for your board.

## Notes
- The cells are connected through an ordinary charging board, which protects them from overcharge and deep discharge.
- Serial output is not available: the TX and RX pins are used for OneWire and the light.
- The light is an ordinary flashlight. It has no supply of its own: it runs on the same 18650 cells as the thermometer and is switched by a MOSFET.
- The light keeps the device awake, because a GPIO output can't be held through deep sleep.
