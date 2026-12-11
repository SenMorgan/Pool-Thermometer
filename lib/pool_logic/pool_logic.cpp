#include "pool_logic.h"

#include <math.h>

namespace pool
{

    // DS18B20 measurement range from the datasheet
    static const float DS18B20_MIN_C = -55.0f;
    static const float DS18B20_MAX_C = 125.0f;
    static const float DS18B20_DISCONNECTED_C = -127.0f;
    static const float DS18B20_POWER_ON_C = 85.0f;

    bool in_range(float v, float lo, float hi)
    {
        // Comparisons with NaN are always false, so NaN is rejected here
        return v >= lo && v <= hi;
    }

    bool ds18b20_reading_valid(float temp_c)
    {
        if (temp_c == DS18B20_DISCONNECTED_C || temp_c == DS18B20_POWER_ON_C)
            return false;
        return in_range(temp_c, DS18B20_MIN_C, DS18B20_MAX_C);
    }

    int vcc_average_mv(const uint16_t *raw_mv, uint8_t count, float coef, float offset_mv)
    {
        if (count == 0)
            return 0;

        uint32_t sum = 0;
        for (uint8_t i = 0; i < count; i++)
            sum += raw_mv[i];

        const float mean = (float)sum / count;
        return (int)lroundf(mean * coef + offset_mv);
    }

    uint64_t sleep_duration_us(uint32_t seconds)
    {
        return (uint64_t)seconds * 1000000ULL;
    }

    ControlActions apply_command(ControlState &s, Command c)
    {
        ControlActions a;
        switch (c)
        {
        case Command::LightOn:
            if (s.light_on)
                break;
            s.light_on = true;
            // GPIO can't be held through deep sleep, so the light keeps the board awake
            if (s.sleep_enabled)
            {
                s.sleep_enabled = false;
                s.sleep_disabled_by_light = true;
            }
            a.light_changed = true;
            a.publish_sleep_state = true;
            a.bme_normal_mode = true;
            break;

        case Command::LightOff:
            if (!s.light_on)
                break;
            s.light_on = false;
            a.light_changed = true;
            if (s.sleep_disabled_by_light)
            {
                s.sleep_enabled = true;
                s.sleep_disabled_by_light = false;
                a.publish_sleep_state = true;
            }
            break;

        case Command::SleepOn:
            if (s.sleep_enabled)
                break;
            if (s.light_on)
            {
                // Refused for now, sleep resumes when the light goes off
                s.sleep_disabled_by_light = true;
                a.publish_sleep_state = true;
            }
            else
            {
                s.sleep_enabled = true;
                a.go_sleep = true;
            }
            break;

        case Command::SleepOff:
            if (s.sleep_enabled)
            {
                s.sleep_enabled = false;
                a.publish_sleep_state = true;
                a.bme_normal_mode = true;
            }
            else
            {
                // Explicit user intent: keep sleep off even after the light goes off
                s.sleep_disabled_by_light = false;
            }
            break;
        }
        return a;
    }

    bool parse_on_off(const uint8_t *payload, unsigned int len, bool &on)
    {
        if (payload == nullptr || len != 1)
            return false;
        if (payload[0] == '1')
            on = true;
        else if (payload[0] == '0')
            on = false;
        else
            return false;
        return true;
    }

    uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len)
    {
        // Bitwise, no table: a few KB of discovery payload take ~2 ms on the ESP8266
        for (size_t i = 0; i < len; i++)
        {
            crc ^= data[i];
            for (uint8_t bit = 0; bit < 8; bit++)
                crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1UL)));
        }
        return crc;
    }

    uint32_t crc32_final(uint32_t crc)
    {
        return crc ^ 0xFFFFFFFFUL;
    }

    bool discovery_needed(bool deep_sleep_wake, bool rtc_valid, uint32_t stored_crc, uint32_t current_crc,
                          uint32_t wakes_since_publish, uint32_t refresh_wakes)
    {
        return !(deep_sleep_wake && rtc_valid && stored_crc == current_crc) ||
               wakes_since_publish >= refresh_wakes;
    }

    bool rssi_valid(int rssi)
    {
        return rssi >= -120 && rssi <= -1;
    }

} // namespace pool
