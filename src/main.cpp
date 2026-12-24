/**
 * @file main.cpp
 * @brief Pool thermometer: glue between the Arduino framework and lib/wake_cycle, which holds
 * all decisions. See CLAUDE.md for the wake cycle.
 */

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>

#include "esp_hal.h"
#include "ha_discovery.h"
#include "wake_cycle.h"

ADC_MODE(ADC_VCC);

// A panic is reported as "exception", not as a normal restart
HAKIT_CRASH_MARK_CALLBACK();

static EspHal hal;
static WiFiClient sock;
static PubSubClient mqtt(sock);
static hakit::esp::RtcStorage rtc_storage(RTC_DATA_BLOCK, RTC_BLOB_BYTES);
static hakit::esp::RtcStorage guard_storage(RTC_GUARD_BLOCK, RTC_GUARD_BYTES);
static pool::Settings settings;
static pool::WakeCycle<PubSubClient, WiFiClient> cycle(hal, mqtt, sock, rtc_storage, guard_storage, settings);

void setup()
{
    settings.mqtt_host = MQTT_HOST;
    settings.mqtt_port = MQTT_PORT;
    settings.mqtt_password = MQTT_PASSWORD;
    settings.discovery = kDiscoveryPayload;
    settings.discovery_length = sizeof(kDiscoveryPayload) - 1;
    settings.bottom_offset_c = BOTTOM_WATER_OFFSET_C;
#ifdef DEBUG_AWAKE_TIME
    settings.debug_topics = true;
#endif

    // A message is two small writes: without this the second one waits for the answer to the first.
    // The default, because the option of one socket is lost with every new connection
    WiFiClient::setDefaultNoDelay(true);
    hakit::esp::setTcpTimeout(sock, TCP_TIMEOUT_MS);
    mqtt.setCallback([](char *topic, uint8_t *payload, size_t length) { cycle.onMessage(topic, payload, length); });

    cycle.setup();
}

void loop()
{
    cycle.loop();
    yield();
}
