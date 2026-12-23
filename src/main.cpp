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
#include <lwip/dhcp.h>
#include <lwip/netif.h>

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
static bool cached_ip; // the IP address comes from RTC memory, DHCP is off
// WiFi diagnostics for the debug build
#define WIFI_REASON_NO_IP 255
static volatile uint32_t wifi_joined_ms; // joined the access point, before DHCP
static volatile uint8_t wifi_reason;     // why there is no connection, see rtc_data.h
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
    rtc_data.lease_left_s = pool::lease_left_after_sleep(rtc_data.lease_left_s, rtc_data.awake_ms,
                                                         pool::sleep_tier_seconds(rtc_data.sleep_tier));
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
#ifdef DEBUG_AWAKE_TIME
    // Experiment: does leaving the access point on every second sleep make the next join faster?
    rtc_data.debug_variant ^= 1;
    if (rtc_data.debug_variant)
    {
        WiFi.disconnect();
        delay(GO_SLEEP_SETTLE_MS);
    }
#endif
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

/**
 * @brief Wait for WiFi (including DHCP)
 *
 * @return true if connected within timeout_ms
 */
bool wait_wifi(uint32_t timeout_ms)
{
    const uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED)
    {
        if (millis() - start > timeout_ms)
            return false;
        delay(10);
    }
    return true;
}

/**
 * @brief Time until the current DHCP lease has to be renewed, 0 if unknown
 */
uint32_t dhcp_renew_time_s()
{
    for (const netif *n = netif_list; n; n = n->next)
    {
        const dhcp *d = netif_dhcp_data(n);
        if (d && ip_2_ip4(&n->ip_addr)->addr == WiFi.localIP().v4())
            return d->offered_t1_renew;
    }
    return 0;
}

/**
 * @brief Finish the connection started in setup(). If the cached access point doesn't
 * answer, forget it and connect with a scan and DHCP. The result is remembered for the
 * next wakes; a failed wake leaves no cache, so the next one starts with a scan.
 *
 * @param fast the connection was started with the cached access point
 * @param started_ms millis() at WiFi.begin()
 * @return true if connected
 */
bool finish_wifi_connect(bool fast, uint32_t started_ms)
{
    if (fast)
    {
        if (wait_wifi(pool::remaining_ms(started_ms, millis(), WIFI_FAST_TIMEOUT_MS)))
        {
            return true;
        }
        rtc_data.fast_fails++;
        rtc_data.fast_fail_reason = wifi_reason;
        rtc_data.wifi_channel = 0;
        WiFi.disconnect();
        WiFi.config(0U, 0U, 0U); // DHCP
        cached_ip = false;
        wifi_reason = 0;
        WiFi.begin(ssid, pass);
    }

    if (!wait_wifi(WIFI_TIMEOUT_MS))
    {
        rtc_data.wifi_fails++;
        rtc_data.wifi_fail_reason = wifi_reason;
        return false;
    }
    memcpy(rtc_data.wifi_bssid, WiFi.BSSID(), sizeof(rtc_data.wifi_bssid));
    rtc_data.wifi_channel = WiFi.channel();
    rtc_data.ip = WiFi.localIP().v4();
    rtc_data.gateway = WiFi.gatewayIP().v4();
    rtc_data.netmask = WiFi.subnetMask().v4();
    rtc_data.dns = WiFi.dnsIP().v4();
    rtc_data.lease_left_s = std::min<uint32_t>(dhcp_renew_time_s(), WIFI_CACHE_MAX_S);
    return true;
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
    static WiFiEventHandler on_joined = WiFi.onStationModeConnected(
        [](const WiFiEventStationModeConnected &)
        {
            wifi_joined_ms = millis();
            wifi_reason = WIFI_REASON_NO_IP;
        });
    static WiFiEventHandler on_disconnected = WiFi.onStationModeDisconnected(
        [](const WiFiEventStationModeDisconnected &e) { wifi_reason = e.reason; });
    const bool wifi_fast = pool::wifi_cache_usable(rtc_data_valid, rtc_data.wifi_channel,
                                                   rtc_data.lease_left_s);
    const uint32_t wifi_started_ms = millis();
    if (wifi_fast)
    {
        cached_ip = WiFi.config(rtc_data.ip, rtc_data.gateway, rtc_data.netmask, rtc_data.dns);
        WiFi.begin(ssid, pass, rtc_data.wifi_channel, rtc_data.wifi_bssid);
    }
    else
    {
        rtc_data.wifi_channel = 0;
        WiFi.begin(ssid, pass);
    }

    // Arduino OTA initializing
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.begin(OTA_USE_MDNS);
    ArduinoOTA.onStart([]()
                       { digitalWrite(LIGHT_PIN, LOW); });

    // I2C stuff
    Wire.begin(SDA_PIN, SCL_PIN);
    init_sensors();

    // Fall asleep if the WiFi network isn't reached
    if (!finish_wifi_connect(wifi_fast, wifi_started_ms))
        go_sleep(false);

#ifdef DEBUG_AWAKE_TIME
    const uint32_t wifi_ready_ms = millis();
#endif

    mqttClient.setServer(MQTT_SERVER, MQTT_SERVER_PORT);
    mqttClient.setCallback(callback);

    if (mqtt_connect())
    {
#ifdef DEBUG_AWAKE_TIME
        char buff[12];
        mqttClient.publish(DEFAULT_TOPIC "debug/wifi_fast", cached_ip ? "1" : "0");
        mqttClient.publish(DEFAULT_TOPIC "debug/variant", rtc_data.debug_variant ? "1" : "0");
        sprintf(buff, "%u", rtc_data.lease_left_s);
        mqttClient.publish(DEFAULT_TOPIC "debug/lease_left_s", buff);
        // count:reason of the failures without a scan / of the failed wakes
        char fails[24];
        sprintf(fails, "%u:%u/%u:%u", rtc_data.fast_fails, rtc_data.fast_fail_reason,
                rtc_data.wifi_fails, rtc_data.wifi_fail_reason);
        mqttClient.publish(DEFAULT_TOPIC "debug/wifi_fails", fails);
        sprintf(buff, "%u", wifi_joined_ms);
        mqttClient.publish(DEFAULT_TOPIC "debug/wifi_joined_ms", buff);
        sprintf(buff, "%u", wifi_ready_ms);
        mqttClient.publish(DEFAULT_TOPIC "debug/wifi_ready_ms", buff);
        // Awake time of the previous cycle (without ~0.1-0.3 s of ROM boot before millis() starts)
        if (rtc_data_valid)
        {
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
        rtc_data.wifi_channel = 0; // the cached IP address may be wrong: use DHCP next time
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

        // Staying awake with the cached IP address: DHCP has to renew the lease from now on
        if (cached_ip && millis() / 1000 >= rtc_data.lease_left_s)
        {
            cached_ip = false;
            WiFi.config(0U, 0U, 0U);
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