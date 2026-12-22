/**
 * @file main.cpp
 * @brief Pool thermometer: wakes from deep sleep, publishes the water and air
 * readings and the battery state over MQTT (with Home Assistant discovery),
 * applies the retained light/sleep commands and sleeps for an interval that
 * depends on the battery charge. See CLAUDE.md for the wake cycle.
 */

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>
#include <Adafruit_BME280.h>
#include <Ticker.h>

#include "def.h"
#include "ha_discovery.h"
#include "pool_logic.h"
#include "rtc_data.h"

const char ssid[] = WIFI_SSID;
const char pass[] = WIFI_PASSWD;

WiFiClient espClient;
PubSubClient mqttClient(espClient);

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);

Adafruit_BME280 bme280;

static const DeviceAddress upper_water_thermometer = UPPER_WATER_THERMOMETER_ADDR;
static const DeviceAddress bottom_water_thermometer = BOTTOM_WATER_THERMOMETER_ADDR;

ADC_MODE(ADC_VCC);

static int vcc_mv;      // under load (WiFi on): used for the light cutoff
static int vcc_rest_mv; // before WiFi starts: used for SoC and the sleep tier
static float upper_water_sensor_temp, bottom_water_sensor_temp;
static float bme280_temp = NAN, bme280_hum = NAN, bme280_pres = NAN; // NaN = no valid reading
static bool bme280_ready;       // found on this wake
static bool bme280_normal_mode; // continuous readings instead of forced ones
static uint32_t ds18b20_start;  // start of the conversion launched in setup()
static bool ds18b20_started;    // that conversion wasn't read yet
static Ticker setup_watchdog;
// Light and sleep state, rebuilt from retained commands on every wake
static pool::ControlState control;
static uint32_t time_stamp_sleep, time_stamp_publish, time_stamp_reconnect, disconnected_time_stamp;

// RTC memory content, read once in setup()
static RtcData rtc_data;
static bool rtc_data_valid; // true only after a deep-sleep wake with a matching magic

// Forward declarations
void set_bme280_normal_mode();
void asleep_sensors();
bool mqtt_connect();
int read_filter_vcc();

/**
 * @brief Read RTC memory, it is valid only after a deep-sleep wake
 */
void read_rtc_data()
{
    ESP.rtcUserMemoryRead(RTC_DATA_OFFSET, (uint32_t *)&rtc_data, sizeof(rtc_data));
    rtc_data_valid = ESP.getResetInfoPtr()->reason == REASON_DEEP_SLEEP_AWAKE &&
                     rtc_data.magic == RTC_DATA_MAGIC;
    if (!rtc_data_valid)
    {
        memset(&rtc_data, 0, sizeof(rtc_data));
        rtc_data.air_temp_c = NAN;
    }
}

/**
 * @brief Read the battery at rest, before WiFi starts, and choose the sleep tier.
 * The reading is still under the boot / RF calibration current: the drop is added
 * back using the BME280 temperature of the previous wake (BME280 isn't started yet).
 */
void read_battery_at_rest()
{
    vcc_rest_mv = read_filter_vcc();
    const int ocv = pool::ocv_estimate_mv(vcc_rest_mv, rtc_data.air_temp_c, BOOT_CURRENT_MA,
                                          BATTERY_R25_MOHM, BATTERY_R_TEMP_COEF);
    if (rtc_data_valid && rtc_data.ocv_ema_mv > 0)
    {
        rtc_data.ocv_ema_mv = pool::ema(rtc_data.ocv_ema_mv, ocv, BATTERY_EMA_ALPHA);
        rtc_data.sleep_tier = pool::next_sleep_tier(rtc_data.sleep_tier, lroundf(rtc_data.ocv_ema_mv));
    }
    else
    {
        // Cold boot: no history, no hysteresis
        rtc_data.ocv_ema_mv = ocv;
        rtc_data.sleep_tier = pool::sleep_tier_for_mv(ocv);
    }
}

/**
 * @brief Publish the battery state measured at rest on this wake and the sleep interval.
 * Called with every sensor publish, also while awake (the values stay those of the wake),
 * so these sensors expire in HA (exp_aft) together with the measurements.
 */
void publish_battery_state()
{
    static char buff[12];
    sprintf(buff, "%d", vcc_rest_mv);
    mqttClient.publish(MQTT_VCC_REST_TOPIC, buff);
    sprintf(buff, "%d", pool::soc_from_mv(lroundf(rtc_data.ocv_ema_mv)));
    mqttClient.publish(MQTT_SOC_TOPIC, buff);
    sprintf(buff, "%u", pool::sleep_tier_seconds(rtc_data.sleep_tier));
    mqttClient.publish(MQTT_SLEEP_TIME_TOPIC, buff, true);
}

/**
 * @brief Save RTC memory, called right before deep sleep
 */
void write_rtc_data()
{
    rtc_data.magic = RTC_DATA_MAGIC;
    rtc_data.awake_ms = millis();
    ESP.rtcUserMemoryWrite(RTC_DATA_OFFSET, (uint32_t *)&rtc_data, sizeof(rtc_data));
}

/**
 * @brief Clean shutdown and deep sleep
 *
 * @param publish_state publish retained state/sleep=1 before sleeping
 */
void go_sleep(bool publish_state)
{
    asleep_sensors();
    if (publish_state)
        mqttClient.publish(MQTT_STATE_TOPIC_SLEEP, MQTT_CMD_ON, true);
    // Send DISCONNECT so the broker doesn't fire the LWT; disconnect() also stops the
    // TCP client, which flushes the pending publications to the network
    if (mqttClient.connected())
        mqttClient.disconnect();
    delay(GO_SLEEP_SETTLE_MS);
    write_rtc_data();
    ESP.deepSleep(pool::sleep_duration_us(pool::sleep_tier_seconds(rtc_data.sleep_tier)));
}

/**
 * @brief setup() took too long: sleep now, the next wake starts from scratch.
 * E.g. Adafruit_BME280::begin() waits without a timeout and feeds the watchdog, so a
 * sensor lost at that moment would keep the board awake until the battery is empty.
 * Runs in the SDK timer context: no delay(), no network calls.
 */
void setup_timeout()
{
    write_rtc_data();
    ESP.deepSleep(pool::sleep_duration_us(pool::sleep_tier_seconds(rtc_data.sleep_tier)));
}

/**
 * @brief Perform the side effects of a command, in a fixed order
 */
void apply_actions(const pool::ControlActions &a)
{
    if (a.light_changed)
    {
        digitalWrite(LIGHT_PIN, control.light_on ? HIGH : LOW);
        mqttClient.publish(MQTT_STATE_TOPIC_LIGHT, control.light_on ? MQTT_CMD_ON : MQTT_CMD_OFF, true);
    }
    // Sleep is off now, so power consumption doesn't matter: read BME280 continuously
    if (a.bme_normal_mode)
        set_bme280_normal_mode();
    if (a.publish_sleep_state)
    {
        mqttClient.publish(MQTT_STATE_TOPIC_SLEEP, control.sleep_enabled ? MQTT_CMD_ON : MQTT_CMD_OFF, true);
        // Sleep was turned back on (light off): loop() sleeps after SLEEP_AFTER_MS
        if (control.sleep_enabled && !a.go_sleep)
            time_stamp_sleep = millis();
    }
    if (a.go_sleep)
        go_sleep(true);
}

/**
 * @brief MQTT callback: only the set/light and set/sleep commands are subscribed
 */
void callback(char *topic, byte *payload, unsigned int length)
{
    bool on;
    // Ignore anything but "1"/"0", e.g. an empty payload clearing a retained message
    if (!pool::parse_on_off(payload, length, on))
        return;

    if (strcmp(topic, MQTT_CMD_TOPIC_LIGHT) == 0)
        apply_actions(pool::apply_command(control, on ? pool::Command::LightOn : pool::Command::LightOff));
    else if (strcmp(topic, MQTT_CMD_TOPIC_SLEEP) == 0)
        apply_actions(pool::apply_command(control, on ? pool::Command::SleepOn : pool::Command::SleepOff));
}

/**
 * @brief Initialize the sensors on every wake (BME280 in forced mode for low power)
 */
void init_sensors()
{
    bme280_ready = bme280.begin(BME280_ADDRESS_ALTERNATE);
    bme280.setSampling(
        bme280.MODE_FORCED,
        bme280.SAMPLING_X1,
        bme280.SAMPLING_X1,
        bme280.SAMPLING_X1,
        bme280.FILTER_OFF,
        bme280.STANDBY_MS_1000);

    // OneWire is on GPIO1 (TX), so Serial must stay disabled
    sensors.begin();
    sensors.setResolution(upper_water_thermometer, 12);
    sensors.setResolution(bottom_water_thermometer, 12);

    // Convert while WiFi connects instead of blocking later with the radio on;
    // the next readings (while awake) block as usual
    sensors.setWaitForConversion(false);
    sensors.requestTemperatures();
    sensors.setWaitForConversion(true);
    ds18b20_start = millis();
    ds18b20_started = true;
}

/**
 * @brief BME280 in normal mode: continuous readings while the board stays awake
 */
void set_bme280_normal_mode()
{
    bme280_normal_mode = true;
    bme280.setSampling(
        bme280.MODE_NORMAL,
        bme280.SAMPLING_X16,
        bme280.SAMPLING_X16,
        bme280.SAMPLING_X16,
        bme280.FILTER_X8,
        bme280.STANDBY_MS_1000);
}

/**
 * @brief Put the BME280 to sleep before deep sleep (it stays powered)
 */
void asleep_sensors()
{
    bme280.setSampling(
        bme280.MODE_SLEEP,     // no measurements until the next wake
        bme280.SAMPLING_X1,    // temperature 1x oversample
        bme280.SAMPLING_X1,    // pressure 1x oversample
        bme280.SAMPLING_X1,    // humidity 1x oversample
        bme280.FILTER_OFF,     // no IIR filtering
        bme280.STANDBY_MS_1000 // unused in sleep mode
    );
}

/**
 * @brief Read internal VCC voltage with oversampling
 *
 * @return Voltage in mV
 */
int read_filter_vcc()
{
    uint16_t raw[20];
    for (uint8_t i = 0; i < 20; i++)
    {
        raw[i] = ESP.getVcc();
        delay(2);
    }
    return pool::vcc_average_mv(raw, 20, VCC_CORR_COEFFICIENT, VCC_CORR_OFFSET_MV);
}

/**
 * @brief Read the BME280, all values are NaN if it fails.
 * The library ignores I2C errors and returns garbage that can look valid (humidity is
 * clamped to 0-100 %), so check that the sensor still answers before every reading.
 */
void read_bme280()
{
    bme280_temp = bme280_hum = bme280_pres = NAN;
    if (!bme280_ready)
        return;

    Wire.beginTransmission(BME280_ADDRESS_ALTERNATE);
    if (Wire.endTransmission() != 0)
        return;
    // In normal mode there is nothing to start (the call would return false)
    if (!bme280_normal_mode && !bme280.takeForcedMeasurement())
        return;

    bme280_temp = bme280.readTemperature();       // ˚C
    bme280_pres = bme280.readPressure() / 100.0F; // hPa
    bme280_hum = bme280.readHumidity();           // %
}

/**
 * @brief Read all sensors and publish the valid values (non-retained).
 * An invalid or missing reading is skipped, never replaced by a placeholder,
 * so its HA sensor expires instead of showing a fake value.
 */
void read_send_sensors_data()
{
    if (ds18b20_started)
    {
        // First reading: the conversion was started in setup() and is normally done by now
        ds18b20_started = false;
        delay(pool::remaining_ms(ds18b20_start, millis(), DS18B20_CONVERSION_MS));
    }
    else
    {
        sensors.requestTemperatures();
    }
    vcc_mv = read_filter_vcc();                                            // mV
    upper_water_sensor_temp = sensors.getTempC(upper_water_thermometer);   // ˚C
    bottom_water_sensor_temp = sensors.getTempC(bottom_water_thermometer); // ˚C

    read_bme280();

    publish_battery_state();

    static char buff[20];
    if (vcc_mv > 0)
    {
        sprintf(buff, "%d", vcc_mv);
        mqttClient.publish(MQTT_VCC_TOPIC, buff);
    }
    const int rssi = WiFi.RSSI();
    if (pool::rssi_valid(rssi))
    {
        sprintf(buff, "%d", rssi);
        mqttClient.publish(MQTT_RSSI_TOPIC, buff);
    }
    if (pool::ds18b20_reading_valid(upper_water_sensor_temp))
    {
        sprintf(buff, "%0.2f", upper_water_sensor_temp);
        mqttClient.publish(MQTT_UPPER_WATER_TOPIC, buff);
    }
    if (pool::ds18b20_reading_valid(bottom_water_sensor_temp))
    {
        sprintf(buff, "%0.2f", bottom_water_sensor_temp);
        mqttClient.publish(MQTT_BOTTOM_WATER_TOPIC, buff);
    }

    if (pool::in_range(bme280_temp, -40.0f, 80.0f))
    {
        sprintf(buff, "%0.2f", bme280_temp);
        mqttClient.publish(MQTT_AIR_TEMP_TOPIC, buff);
    }
    if (pool::in_range(bme280_hum, 0.0f, 100.0f))
    {
        sprintf(buff, "%0.2f", bme280_hum);
        mqttClient.publish(MQTT_AIR_HUM_TOPIC, buff);
    }
    if (pool::in_range(bme280_pres, 300.0f, 1100.0f))
    {
        sprintf(buff, "%0.2f", bme280_pres);
        mqttClient.publish(MQTT_AIR_PRESS_TOPIC, buff);
    }
}

/**
 * @brief Low-battery cutoff, checked on every loop() with the voltage under load.
 * Switches the light off and forces sleep on, and overwrites the retained commands
 * so they don't undo it on the next wake.
 */
void low_battery_control(int vcc, int cutoff_voltage)
{
    if (vcc >= cutoff_voltage)
        return;

    const pool::ControlActions a = pool::apply_low_battery(control);
    // Change the old retained commands, so the light stays off on the next wake and
    // sleep isn't turned off again just to be forced back
    if (a.light_changed)
        mqttClient.publish(MQTT_CMD_TOPIC_LIGHT, MQTT_CMD_OFF, true);
    if (a.go_sleep)
        mqttClient.publish(MQTT_CMD_TOPIC_SLEEP, MQTT_CMD_ON, true);
    apply_actions(a);
}

/**
 * @brief CRC32 of the discovery payload, read from flash in chunks
 */
uint32_t discovery_crc()
{
    const size_t length = sizeof(HA_DISCOVERY_PAYLOAD) - 1; // without the trailing '\0'
    uint8_t chunk[64];
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t pos = 0; pos < length; pos += sizeof(chunk))
    {
        const size_t n = std::min(sizeof(chunk), length - pos);
        memcpy_P(chunk, HA_DISCOVERY_PAYLOAD + pos, n);
        crc = pool::crc32_update(crc, chunk, n);
    }
    return pool::crc32_final(crc);
}

/**
 * @brief Publish the retained Home Assistant discovery config.
 * The payload lives in flash and is streamed in small chunks, so no large
 * MQTT buffer is needed. If streaming fails midway the TCP connection is
 * closed: the broker drops the incomplete packet instead of storing a
 * partial (or empty) retained config.
 *
 * @return true if the whole payload was sent
 */
bool publish_discovery()
{
    const size_t length = sizeof(HA_DISCOVERY_PAYLOAD) - 1; // without the trailing '\0'
    size_t sent = 0;

    if (mqttClient.beginPublish(HA_DISCOVERY_TOPIC, length, true))
    {
        uint8_t chunk[256];
        while (sent < length)
        {
            const size_t n = std::min(sizeof(chunk), length - sent);
            memcpy_P(chunk, HA_DISCOVERY_PAYLOAD + sent, n);
            const size_t written = mqttClient.write(chunk, n);
            sent += written;
            if (written != n)
                break;
        }
    }

    if (sent != length || !mqttClient.endPublish())
    {
        espClient.stop();
        return false;
    }
    return true;
}

/**
 * @brief Publish discovery on a cold boot, when the
 * payload changed or every DISCOVERY_REFRESH_WAKES wakes. No Serial (the pins are used
 * by OneWire and the light): a failure is retried on the next wake, because the CRC
 * is stored only on success.
 */
void update_discovery()
{
    const uint32_t crc = discovery_crc();
    const bool deep_sleep_wake = ESP.getResetInfoPtr()->reason == REASON_DEEP_SLEEP_AWAKE;
    if (!pool::discovery_needed(deep_sleep_wake, rtc_data_valid, rtc_data.discovery_crc, crc,
                                rtc_data.discovery_age, DISCOVERY_REFRESH_WAKES))
    {
        rtc_data.discovery_age++;
        return;
    }

    if (publish_discovery())
    {
        rtc_data.discovery_crc = crc;
        rtc_data.discovery_age = 0;
    }
    // An aborted publish closes the socket and the broker fires the LWT:
    // reconnect so "online" is restored and the retained commands still arrive
    if (!mqttClient.connected())
        mqtt_connect();
}

/**
 * @brief Connect to the broker, announce availability, subscribe and publish the states.
 * Used on wake and to reconnect while awake. The broker then redelivers the retained
 * commands, which are no-ops if the state already matches.
 *
 * @return true if connected
 */
bool mqtt_connect()
{
    if (!mqttClient.connect(HOSTNAME, MQTT_LOGIN, MQTT_PASSWORD,
                            MQTT_AVAILABILITY_TOPIC, MQTT_WILL_QOS, MQTT_WILL_RETAIN,
                            MQTT_PAYLOAD_NOT_AVAILABLE))
        return false;

    // Replaces a retained "offline" (LWT or HA automation after sensors expired)
    mqttClient.publish(MQTT_AVAILABILITY_TOPIC, MQTT_PAYLOAD_AVAILABLE, true);
    mqttClient.subscribe(MQTT_SUBSCRIBE_TOPIC);
    // Current states, not defaults: after a reconnect the light may be on
    mqttClient.publish(MQTT_STATE_TOPIC_SLEEP, control.sleep_enabled ? MQTT_CMD_ON : MQTT_CMD_OFF, true);
    mqttClient.publish(MQTT_STATE_TOPIC_LIGHT, control.light_on ? MQTT_CMD_ON : MQTT_CMD_OFF, true);
    return mqttClient.connected();
}

void setup()
{
    read_rtc_data();
    read_battery_at_rest();
    setup_watchdog.once_ms(SETUP_TIMEOUT_MS, setup_timeout);

    pinMode(LIGHT_PIN, OUTPUT);
    digitalWrite(LIGHT_PIN, LOW);

    WiFi.mode(WIFI_STA);
    WiFi.hostname(HOSTNAME); // before begin(), so DHCP sends it
    WiFi.begin(ssid, pass);

    // Arduino OTA initializing
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.begin(false); // no mDNS: OTA is done by IP address
    ArduinoOTA.onStart([]()
                       { digitalWrite(LIGHT_PIN, LOW); });

    // I2C stuff
    Wire.begin(SDA_PIN, SCL_PIN);
    init_sensors();

    uint8_t cnt = 0;
    while (WiFi.status() != WL_CONNECTED)
    {
        delay(100);
        cnt++;
        // Fall asleep if the WiFi network isn't reached in ~5 s
        if (cnt > 50)
            go_sleep(false);
    }

    mqttClient.setServer(MQTT_SERVER, MQTT_SERVER_PORT);
    mqttClient.setCallback(callback);

    if (mqtt_connect())
    {
#ifdef DEBUG_AWAKE_TIME
        // Awake time of the previous cycle (without ~0.1-0.3 s of ROM boot before millis() starts)
        if (rtc_data_valid)
        {
            char buff[12];
            sprintf(buff, "%u", rtc_data.awake_ms);
            mqttClient.publish(DEFAULT_TOPIC "debug/awake_ms", buff);
        }
#endif

        // Discovery first: HA must know the entities before their non-retained values arrive.
        // The retained commands are delivered meanwhile by mqttClient.loop() in loop().
        update_discovery();
        read_send_sensors_data();
        // For the battery temperature compensation on the next wake
        if (pool::in_range(bme280_temp, -40.0f, 80.0f))
            rtc_data.air_temp_c = bme280_temp;
    }
    // Fall asleep if can't connect to the broker
    else
    {
        go_sleep(false);
    }

    // From here on loop() limits the awake time (and an OTA update may take longer)
    setup_watchdog.detach();
    time_stamp_sleep = millis();
}

void loop()
{
    ArduinoOTA.handle();
    uint8_t connected_to_broker = mqttClient.loop();
    low_battery_control(vcc_mv, LIGHT_CUTOFF_MV);

    // Sleep enabled: wait SLEEP_AFTER_MS for the retained commands, then sleep
    if (control.sleep_enabled)
    {
        if (millis() - time_stamp_sleep > SLEEP_AFTER_MS)
        {
            go_sleep(false);
        }
    }
    else
    {
        // Sleep disabled (light on or user): publish every PUBLISH_INTERVAL_S
        if (millis() - time_stamp_publish > PUBLISH_INTERVAL_S * 1000UL)
        {
            time_stamp_publish = millis();

            if (connected_to_broker)
            {
                read_send_sensors_data();
            }
            // Keep the low-battery cutoff working without the broker
            else
            {
                vcc_mv = read_filter_vcc();
            }
        }

        // Reconnect to the broker, one attempt per MQTT_RECONNECT_INTERVAL_MS
        if (!connected_to_broker && WiFi.status() == WL_CONNECTED &&
            millis() - time_stamp_reconnect > MQTT_RECONNECT_INTERVAL_MS)
        {
            time_stamp_reconnect = millis();
            connected_to_broker = mqtt_connect();
        }

        // Remember when the broker connection was lost
        if (!connected_to_broker && !disconnected_time_stamp)
            disconnected_time_stamp = millis();
        else if (connected_to_broker && disconnected_time_stamp)
            disconnected_time_stamp = 0;

        // Give up and sleep after SLEEP_AFTER_DISCONNECT_MS without the broker
        if (disconnected_time_stamp && millis() - disconnected_time_stamp > SLEEP_AFTER_DISCONNECT_MS)
        {
            go_sleep(false);
        }
    }

    yield();
}