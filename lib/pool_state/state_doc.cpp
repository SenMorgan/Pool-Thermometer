#include "state_doc.h"

#include "pool_logic.h"

namespace pool
{

    RawReadings validated(const RawReadings &raw, float bottom_offset_c)
    {
        RawReadings r;
        if (ds18b20_reading_valid(raw.upper_c))
            r.upper_c = raw.upper_c;
        if (ds18b20_reading_valid(raw.bottom_c))
            r.bottom_c = raw.bottom_c + bottom_offset_c;
        if (in_range(raw.air_temp_c, -40.0f, 80.0f))
            r.air_temp_c = raw.air_temp_c;
        if (in_range(raw.air_humidity, 0.0f, 100.0f))
            r.air_humidity = raw.air_humidity;
        if (in_range(raw.air_pressure_hpa, 300.0f, 1100.0f))
            r.air_pressure_hpa = raw.air_pressure_hpa;
        return r;
    }

    const char *sensor_status(bool upper_ok, bool bottom_ok, bool air_ok)
    {
        if (upper_ok + bottom_ok + air_ok < 2)
            return "multiple_failed";
        if (!upper_ok)
            return "upper_water_failed";
        if (!bottom_ok)
            return "bottom_water_failed";
        return air_ok ? "ok" : "air_failed";
    }

    bool write_state_json(hakit::JsonState &out, const StateValues &v)
    {
        const RawReadings &r = v.readings;

        if (rssi_valid(v.rssi_dbm))
            out.integer("rssi", v.rssi_dbm);
        else
            out.null("rssi");
        out.str("restart_reason", v.restart_reason);
        if (v.awake_ms_valid)
            out.uinteger("awake_ms", v.awake_ms);
        else
            out.null("awake_ms");

        out.num("upper_water_temperature", r.upper_c, 2)
            .num("bottom_water_temperature", r.bottom_c, 2)
            .num("air_temperature", r.air_temp_c, 2)
            .num("air_humidity", r.air_humidity, 2)
            .num("air_pressure", r.air_pressure_hpa, 2);

        out.integer("battery", v.battery_percent);
        if (v.battery_mv > 0)
            out.integer("battery_voltage", v.battery_mv);
        else
            out.null("battery_voltage");
        out.integer("battery_voltage_rest", v.battery_rest_mv)
            .uinteger("sleep_interval", v.sleep_interval_s)
            .str("sensor_status", sensor_status(!isnan(r.upper_c), !isnan(r.bottom_c),
                                                !isnan(r.air_temp_c) && !isnan(r.air_humidity) &&
                                                    !isnan(r.air_pressure_hpa)));
        return out.finish();
    }

} // namespace pool
