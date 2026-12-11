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

} // namespace pool
