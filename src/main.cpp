#include <Arduino.h>
#include <ArduinoOTA.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>
#include <Adafruit_BME280.h>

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

static int vcc_mv;
static float upper_water_sensor_temp, bottom_water_sensor_temp;
static float bme280_temp, bme280_hum, bme280_pres;
static uint8_t bme280_ready;
// Light and sleep state, rebuilt from retained commands on every wake
static pool::ControlState control;
static uint32_t time_stamp_sleep, time_stamp_publish, time_stamp_reconnect, disconnected_time_stamp;

// RTC memory content, read once in setup()
static RtcData rtc_data;
static bool rtc_data_valid; // true only after a deep-sleep wake with a matching magic

// Force declaration of static functions
void set_bme280_normal_mode();
void asleep_sensors();
bool mqtt_connect();

/**
 * @brief Read RTC memory, it is valid only after a deep-sleep wake
 */
void read_rtc_data()
{
    ESP.rtcUserMemoryRead(RTC_DATA_OFFSET, (uint32_t *)&rtc_data, sizeof(rtc_data));
    rtc_data_valid = ESP.getResetInfoPtr()->reason == REASON_DEEP_SLEEP_AWAKE &&
                     rtc_data.magic == RTC_DATA_MAGIC;
    if (!rtc_data_valid)
        memset(&rtc_data, 0, sizeof(rtc_data));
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
    // Send DISCONNECT so the broker doesn't fire the LWT; stopping the client also
    // flushes the pending publications to the network
    if (mqttClient.connected())
        mqttClient.disconnect();
    delay(GO_SLEEP_SETTLE_MS);
    write_rtc_data();
    ESP.deepSleep(pool::sleep_duration_us(SLEEP_TIME_S));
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
 * @brief MQTT Callback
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
 * @brief Initialize sensors after sleep mode
 *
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

    // Onewire not working on Rx pin #3 when serial is enabled
    sensors.begin();
    sensors.setResolution(upper_water_thermometer, 12);
    sensors.setResolution(bottom_water_thermometer, 12);
}

/**
 * @brief Setup BME280 sensor to read data periodically
 *
 */
void set_bme280_normal_mode()
{
    bme280.setSampling(
        bme280.MODE_NORMAL,
        bme280.SAMPLING_X16,
        bme280.SAMPLING_X16,
        bme280.SAMPLING_X16,
        bme280.FILTER_X8,
        bme280.STANDBY_MS_1000);
}

/**
 * @brief Enable sensors sleep mode
 *
 */
void asleep_sensors()
{
    bme280.setSampling(        // use recommended settings for low-power weather monitoring
        bme280.MODE_SLEEP,     // sleep after each reading
        bme280.SAMPLING_X1,    // temperature 1x oversample
        bme280.SAMPLING_X1,    // pressure 1x oversample
        bme280.SAMPLING_X1,    // humidity 1x oversample
        bme280.FILTER_OFF,     // no IIR filtering
        bme280.STANDBY_MS_1000 // 1 sec standby duration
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
 * @brief Read sensors data
 *
 */
void read_send_sensors_data()
{
    sensors.requestTemperatures();
    vcc_mv = read_filter_vcc();                                            // mV
    upper_water_sensor_temp = sensors.getTempC(upper_water_thermometer);   // ˚C
    bottom_water_sensor_temp = sensors.getTempC(bottom_water_thermometer); // ˚C

    // Read data only if BME280 is connected
    if (bme280_ready)
    {
        // Start a conversion in forced (sleep) mode; returns at once in normal mode
        bme280.takeForcedMeasurement();
        bme280_temp = bme280.readTemperature();       // ˚C
        bme280_pres = bme280.readPressure() / 100.0F; // hPa
        bme280_hum = bme280.readHumidity();           // %
    }

    static char buff[20];
    if (vcc_mv > 0)
    {
        sprintf(buff, "%d", vcc_mv);
        mqttClient.publish(DEFAULT_TOPIC "vcc", buff);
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
        mqttClient.publish(DEFAULT_TOPIC "ds18b20/upper-water-temp", buff);
    }
    if (pool::ds18b20_reading_valid(bottom_water_sensor_temp))
    {
        sprintf(buff, "%0.2f", bottom_water_sensor_temp);
        mqttClient.publish(DEFAULT_TOPIC "ds18b20/bottom-water-temp", buff);
    }

    // Publish data only if BME280 is connected
    if (bme280_ready)
    {
        if (pool::in_range(bme280_temp, -40.0f, 80.0f))
        {
            sprintf(buff, "%0.2f", bme280_temp);
            mqttClient.publish(DEFAULT_TOPIC "bme280/temp", buff);
        }
        if (pool::in_range(bme280_hum, 0.0f, 100.0f))
        {
            sprintf(buff, "%0.2f", bme280_hum);
            mqttClient.publish(DEFAULT_TOPIC "bme280/hum", buff);
        }
        if (pool::in_range(bme280_pres, 300.0f, 1100.0f))
        {
            sprintf(buff, "%0.2f", bme280_pres);
            mqttClient.publish(DEFAULT_TOPIC "bme280/press", buff);
        }
    }
}

void low_battery_control(int vcc, int cutoff_voltage)
{
    if (vcc < cutoff_voltage)
    {
        if (control.light_on)
        {
            control.light_on = false;
            digitalWrite(LIGHT_PIN, LOW);
            mqttClient.publish(MQTT_STATE_TOPIC_LIGHT, MQTT_CMD_OFF, true);
            // Change the old retained command, so the light stays off on the next wake
            mqttClient.publish(MQTT_CMD_TOPIC_LIGHT, MQTT_CMD_OFF, true);
        }
        if (!control.sleep_enabled)
        {
            // Change the old retained command (light or user), so the next wake doesn't
            // turn sleep off again just to be forced back to sleep
            mqttClient.publish(MQTT_CMD_TOPIC_SLEEP, MQTT_CMD_ON, true);
            control.sleep_enabled = true;
            control.sleep_disabled_by_light = false;
            go_sleep(true);
        }
    }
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
 * @brief Publish discovery and the retained sleep interval on a cold boot, when the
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

    if (publish_discovery() &&
        mqttClient.publish(MQTT_SLEEP_TIME_TOPIC, HA_STR(SLEEP_TIME_S), true))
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

    pinMode(LIGHT_PIN, OUTPUT);
    digitalWrite(LIGHT_PIN, LOW);

    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, pass);
    WiFi.hostname(HOSTNAME);

    // Arduino OTA initializing
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.begin();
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
        // Fall asleep if can't connect to the WiFi network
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

        // Discovery first: HA must know the entities before their non-retained values arrive
        update_discovery();
        read_send_sensors_data();
    }
    // Fall asleep if can't connect to the broker
    else
    {
        go_sleep(false);
    }

    time_stamp_sleep = millis();
}

void loop()
{
    ArduinoOTA.handle();
    uint8_t connected_to_broker = mqttClient.loop();
    low_battery_control(vcc_mv, LIGHT_CUTOFF_MV);

    // If sleep mode enabled, wait for retained messages from broker
    if (control.sleep_enabled)
    {
        if (millis() - time_stamp_sleep > SLEEP_AFTER_MS)
        {
            go_sleep(false);
        }
    }
    else
    {
        // If sleep disabled and connected to the broker, read sensors data and publish it
        if (millis() - time_stamp_publish > PUBLISH_INTERVAL_S * 1000UL)
        {
            time_stamp_publish = millis();

            if (connected_to_broker)
            {
                read_send_sensors_data();
            }
            // Read battery Voltage even if we are not connected to the broker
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

        // Save timestamp when loose connection to the broker
        if (!connected_to_broker && !disconnected_time_stamp)
            disconnected_time_stamp = millis();
        else if (connected_to_broker && disconnected_time_stamp)
            disconnected_time_stamp = 0;

        // Fall asleep after some time if can't connect to the broker
        if (disconnected_time_stamp && millis() - disconnected_time_stamp > SLEEP_AFTER_DISCONNECT_MS)
        {
            go_sleep(false);
        }
    }

    yield();
}