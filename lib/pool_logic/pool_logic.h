/**
 * @file pool_logic.h
 * @brief Hardware-independent decision logic of the firmware.
 *
 * Must not include Arduino or board headers: it is unit-tested on the host
 * with "pio test -e native".
 */

#pragma once

#include <stdint.h>

namespace pool
{

    /**
     * @brief Check a DS18B20 reading before publishing it.
     * Rejects -127 (disconnected / CRC error), exactly 85.0 (power-on reset value,
     * conversion was not completed), NaN and anything out of the sensor range.
     */
    bool ds18b20_reading_valid(float temp_c);

    /**
     * @brief Inclusive range check that is false for NaN
     */
    bool in_range(float v, float lo, float hi);

    /**
     * @brief Average raw VCC samples, then apply the calibration once
     *
     * @return Rounded voltage in mV, 0 if there are no samples
     */
    int vcc_average_mv(const uint16_t *raw_mv, uint8_t count, float coef, float offset_mv);

    /**
     * @brief Deep sleep duration in microseconds without 32-bit overflow
     */
    uint64_t sleep_duration_us(uint32_t seconds);

    /**
     * @brief Commands received on the retained set/light and set/sleep topics
     */
    enum class Command : uint8_t
    {
        LightOn,
        LightOff,
        SleepOn,
        SleepOff
    };

    /**
     * @brief Light and sleep state, rebuilt from retained commands on every wake
     */
    struct ControlState
    {
        bool light_on = false;
        bool sleep_enabled = true;
        // Sleep is off only because the light is on: turn it back on with the light off
        bool sleep_disabled_by_light = false;
    };

    /**
     * @brief Side effects the firmware must perform after a command
     */
    struct ControlActions
    {
        bool light_changed = false;       // write LIGHT_PIN and publish state/light
        bool publish_sleep_state = false; // publish state/sleep
        bool bme_normal_mode = false;     // switch BME280 to normal mode
        bool go_sleep = false;            // go to deep sleep now
    };

    /**
     * @brief Apply a command to the state. A repeated command is a no-op, so the
     * broker can redeliver retained commands on every (re)subscription.
     */
    ControlActions apply_command(ControlState &s, Command c);

    /**
     * @brief Parse a command payload: only exactly "1" or "0" is accepted
     *
     * @return false for anything else (empty retained payload, "ON", "true"...)
     */
    bool parse_on_off(const uint8_t *payload, unsigned int len, bool &on);

} // namespace pool
