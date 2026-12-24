#include "pool_logic.h"

#include <math.h>

#include "def.h"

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

    uint32_t remaining_ms(uint32_t start_ms, uint32_t now_ms, uint32_t duration_ms)
    {
        const uint32_t elapsed = now_ms - start_ms;
        return elapsed < duration_ms ? duration_ms - elapsed : 0;
    }

    // 18650 Li-ion OCV -> SoC table (from the former HA compensation sensor)
    struct SocPoint
    {
        int16_t mv;
        uint8_t soc;
    };
    static const SocPoint SOC_TABLE[] = {
        {4200, 100}, {4150, 95}, {4110, 90}, {4080, 85}, {4020, 80}, {3980, 75}, {3950, 70},
        {3910, 65}, {3870, 60}, {3850, 55}, {3840, 50}, {3820, 45}, {3800, 40}, {3790, 35},
        {3770, 30}, {3750, 25}, {3730, 20}, {3710, 15}, {3690, 10}, {3610, 5}, {3270, 0}};
    static const uint8_t SOC_POINTS = sizeof(SOC_TABLE) / sizeof(SOC_TABLE[0]);

    int soc_from_mv(int ocv_mv)
    {
        if (ocv_mv >= SOC_TABLE[0].mv)
            return SOC_TABLE[0].soc;
        for (uint8_t i = 1; i < SOC_POINTS; i++)
        {
            const SocPoint &hi = SOC_TABLE[i - 1];
            const SocPoint &lo = SOC_TABLE[i];
            if (ocv_mv >= lo.mv)
            {
                const float k = (float)(ocv_mv - lo.mv) / (hi.mv - lo.mv);
                return (int)lroundf(lo.soc + k * (hi.soc - lo.soc));
            }
        }
        return 0;
    }

    int ocv_estimate_mv(int measured_mv, float temp_c, uint16_t current_ma, uint16_t r25_mohm, float r_temp_coef)
    {
        if (isnan(temp_c))
            temp_c = 25.0f;
        if (temp_c < -20.0f)
            temp_c = -20.0f;
        if (temp_c > 45.0f)
            temp_c = 45.0f;
        const float r_mohm = r25_mohm * (1.0f + r_temp_coef * (25.0f - temp_c));
        return (int)lroundf(measured_mv + current_ma * r_mohm / 1000.0f);
    }

    float ema(float prev, float sample, float alpha)
    {
        return prev + alpha * (sample - prev);
    }

    static constexpr uint32_t TIER_SECONDS[] = SLEEP_TIERS_S;
    static constexpr int TIER_MIN_MV[] = SLEEP_TIER_MIN_MV;
    static constexpr uint8_t TIER_COUNT = sizeof(TIER_SECONDS) / sizeof(TIER_SECONDS[0]);
    static_assert(sizeof(TIER_MIN_MV) / sizeof(TIER_MIN_MV[0]) == TIER_COUNT - 1,
                  "SLEEP_TIER_MIN_MV needs one threshold less than SLEEP_TIERS_S");
    static_assert(TIER_SECONDS[TIER_COUNT - 1] == MAX_SLEEP_TIME_S,
                  "MAX_SLEEP_TIME_S must be the last of SLEEP_TIERS_S");
    static_assert(TIER_SECONDS[0] == MIN_SLEEP_TIME_S && MIN_SLEEP_TIME_S > 0,
                  "MIN_SLEEP_TIME_S must be the first of SLEEP_TIERS_S; a deep sleep of 0 s never ends");

    uint8_t sleep_tier_for_mv(int ocv_mv)
    {
        for (uint8_t i = 0; i < TIER_COUNT - 1; i++)
            if (ocv_mv >= TIER_MIN_MV[i])
                return i;
        return TIER_COUNT - 1;
    }

    uint8_t next_sleep_tier(uint8_t current_tier, int ocv_mv)
    {
        const uint8_t plain = sleep_tier_for_mv(ocv_mv);
        if (plain >= current_tier)
            return plain;
        // Shorter interval only with a margin, so the tier doesn't flap at a boundary
        const uint8_t with_margin = sleep_tier_for_mv(ocv_mv - SLEEP_TIER_HYST_MV);
        return with_margin < current_tier ? with_margin : current_tier;
    }

    uint32_t sleep_tier_seconds(uint8_t tier)
    {
        return TIER_SECONDS[tier < TIER_COUNT ? tier : TIER_COUNT - 1];
    }

    uint32_t sleep_with_backoff(uint32_t base_s, uint8_t fail_streak, uint32_t max_s)
    {
        uint32_t s = base_s;
        for (uint8_t n = 1; n < fail_streak && s < max_s; n++)
            s = s > max_s / 2 ? max_s : s * 2;
        return s;
    }

    uint32_t next_sleep_seconds(uint8_t tier, uint8_t fail_streak, bool min_once)
    {
        if (min_once)
            return MIN_SLEEP_TIME_S;
        return sleep_with_backoff(sleep_tier_seconds(tier), fail_streak, MAX_SLEEP_TIME_S);
    }

    uint32_t age_after_sleep(uint32_t age_s, uint32_t awake_ms, uint32_t sleep_s)
    {
        const uint32_t passed = awake_ms / 1000 + 1 + sleep_s;
        return age_s > UINT32_MAX - passed ? UINT32_MAX : age_s + passed;
    }

    void rom_from_u64(uint64_t rom, uint8_t out[8])
    {
        for (uint8_t i = 0; i < 8; i++)
            out[i] = (uint8_t)(rom >> (56 - 8 * i));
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

    ControlActions apply_low_battery(ControlState &s)
    {
        ControlActions a;
        a.light_changed = s.light_on;
        a.go_sleep = !s.sleep_enabled;
        s = ControlState(); // light off, sleep on
        return a;
    }

    uint8_t control_bits(const ControlState &s)
    {
        return (s.light_on ? 1 : 0) | (s.sleep_enabled ? 2 : 0);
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

    bool wifi_cache_usable(bool rtc_valid, uint8_t channel, uint32_t lease_left_s)
    {
        return rtc_valid && channel >= 1 && channel <= 13 && lease_left_s > 0;
    }

    uint32_t lease_left_after_sleep(uint32_t lease_left_s, uint32_t awake_ms, uint32_t sleep_s)
    {
        const uint32_t used = awake_ms / 1000 + 1 + sleep_s;
        return lease_left_s > used ? lease_left_s - used : 0;
    }

    bool rssi_valid(int rssi)
    {
        return rssi >= -120 && rssi <= -1;
    }

} // namespace pool
