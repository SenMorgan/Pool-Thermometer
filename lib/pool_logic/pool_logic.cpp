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

} // namespace pool
