/**
 * @file state_doc.h
 * @brief From raw readings to the JSON state document. Pure code, tested on the host.
 */

#pragma once

#include <math.h>
#include <stdint.h>

#include <hakit/json_state.h>

namespace pool
{

    /**
     * @brief The five sensor values. NaN = no valid reading
     */
    struct RawReadings
    {
        float upper_c = NAN, bottom_c = NAN, air_temp_c = NAN, air_humidity = NAN, air_pressure_hpa = NAN;
    };

    struct StateValues
    {
        int rssi_dbm = 0;
        const char *restart_reason = nullptr;
        bool awake_ms_valid = false; // false after a cold boot
        uint32_t awake_ms = 0;       // length of the previous wake
        RawReadings readings;        // validated
        int battery_percent = 0;
        int battery_mv = 0;      // under the WiFi load
        int battery_rest_mv = 0; // before WiFi starts
        uint32_t sleep_interval_s = 0;
    };

    /**
     * @brief Replace impossible readings by NaN, then add the offset to the bottom probe
     */
    RawReadings validated(const RawReadings &raw, float bottom_offset_c);

    /**
     * @brief Token of POOL_SENSOR_STATUS_OPS. It names the value that failed, not the chip
     */
    const char *sensor_status(bool upper_ok, bool bottom_ok, bool air_ok);

    /**
     * @brief Write the state document: always all 13 keys, null for a failed value
     *
     * @return false if it doesn't fit
     */
    bool write_state_json(hakit::JsonState &out, const StateValues &v);

} // namespace pool
