/**
 * @file esp_hal.h
 * @brief The board behind lib/wake_cycle: ESP8266, 2x DS18B20, BME280, light, WiFi, OTA.
 */

#pragma once

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <ESP8266WiFi.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>
#include <Adafruit_BME280.h>
#include <Ticker.h>
#include <lwip/dhcp.h>
#include <lwip/netif.h>

#include <hakit/esp/platform.h>

#include "def.h"
#include "hal.h"
#include "pool_logic.h"
#include "settings.h"

class EspHal : public pool::Hal
{
public:
    uint32_t now() override { return millis(); }
    void wait(uint32_t ms) override { delay(ms); }
    uint32_t random() override { return ESP.random(); }
    bool deepSleepWake() override { return ESP.getResetInfoPtr()->reason == REASON_DEEP_SLEEP_AWAKE; }
    const char *restartReason() override { return hakit::esp::restartReason(); }
    void serialNumber(char out[13]) override { hakit::esp::serialNumber(out); }

    int readVccMv() override
    {
        uint16_t raw[20];
        for (uint16_t &sample : raw)
        {
            sample = ESP.getVcc();
            delay(2);
        }
        return pool::vcc_average_mv(raw, 20, VCC_CORR_COEFFICIENT, VCC_CORR_OFFSET_MV);
    }

    // ---------------------------------------------------------------- WiFi

    void wifiBegin(const pool::WifiLease *cached) override
    {
        if (wifi_begun_)
        {
            WiFi.disconnect();
            wifiUseDhcp();
        }
        else
        {
            WiFi.mode(WIFI_STA);
            WiFi.hostname(HAKIT_SLUG); // before begin(), so DHCP sends it
            on_joined_ = WiFi.onStationModeConnected(
                [this](const WiFiEventStationModeConnected &)
                {
                    joined_ms_ = millis();
                    fail_reason_ = REASON_NO_IP;
                });
            on_disconnected_ = WiFi.onStationModeDisconnected(
                [this](const WiFiEventStationModeDisconnected &e) { fail_reason_ = e.reason; });
        }
        wifi_begun_ = true;
        fail_reason_ = 0;
        if (cached)
        {
            WiFi.config(cached->ip, cached->gateway, cached->netmask, cached->dns);
            WiFi.begin(WIFI_SSID, WIFI_PASSWORD, cached->channel, cached->bssid);
        }
        else
            WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }

    bool wifiWait(uint32_t timeout_ms) override
    {
        const uint32_t start = millis();
        while (!wifiUp())
        {
            if (millis() - start > timeout_ms)
                return false;
            delay(10);
        }
        return true;
    }

    bool wifiUp() override { return WiFi.status() == WL_CONNECTED; }

    void wifiCurrent(pool::WifiLease &out) override
    {
        memcpy(out.bssid, WiFi.BSSID(), sizeof(out.bssid));
        out.channel = WiFi.channel();
        out.ip = WiFi.localIP().v4();
        out.gateway = WiFi.gatewayIP().v4();
        out.netmask = WiFi.subnetMask().v4();
        out.dns = WiFi.dnsIP().v4();
        out.renew_s = 0;
        for (const netif *n = netif_list; n; n = n->next)
        {
            const dhcp *d = netif_dhcp_data(n);
            if (d && ip_2_ip4(&n->ip_addr)->addr == out.ip)
                out.renew_s = d->offered_t1_renew;
        }
    }

    uint32_t wifiJoinedMs() override { return joined_ms_; }
    uint8_t wifiFailReason() override { return fail_reason_; }
    void wifiUseDhcp() override { WiFi.config(0U, 0U, 0U); }
    int rssi() override { return WiFi.RSSI(); }

    // ---------------------------------------------------------------- sensors

    void sensorsBegin(bool with_air) override
    {
        Wire.begin(SDA_PIN, SCL_PIN);
        if (with_air)
        {
            bme_started_ = true;
            bme_ready_ = bme_.begin(BME280_ADDRESS_ALTERNATE);
            // Forced mode: one measurement per reading
            bme_.setSampling(Adafruit_BME280::MODE_FORCED, Adafruit_BME280::SAMPLING_X1, Adafruit_BME280::SAMPLING_X1,
                             Adafruit_BME280::SAMPLING_X1, Adafruit_BME280::FILTER_OFF, Adafruit_BME280::STANDBY_MS_1000);
        }

        // OneWire is on GPIO1 (TX), so Serial must stay disabled
        pool::rom_from_u64(DS18B20_UPPER_ROM, upper_);
        pool::rom_from_u64(DS18B20_BOTTOM_ROM, bottom_);
        water_.begin();
        water_.setResolution(upper_, 12);
        water_.setResolution(bottom_, 12);
        // Convert while WiFi connects instead of blocking later with the radio on
        water_.setWaitForConversion(false);
        water_.requestTemperatures();
        water_.setWaitForConversion(true);
    }

    void sensorsRequest() override { water_.requestTemperatures(); }

    void readSensors(pool::RawReadings &out) override
    {
        out = pool::RawReadings();
        out.upper_c = water_.getTempC(upper_);
        out.bottom_c = water_.getTempC(bottom_);

        // The library ignores I2C errors and returns garbage that can look valid (humidity is
        // clamped to 0-100 %), so check that the sensor still answers before every reading
        if (!bme_ready_)
            return;
        Wire.beginTransmission(BME280_ADDRESS_ALTERNATE);
        if (Wire.endTransmission() != 0)
            return;
        // In normal mode there is nothing to start (the call would return false)
        if (!bme_normal_ && !bme_.takeForcedMeasurement())
            return;
        out.air_temp_c = bme_.readTemperature();
        out.air_pressure_hpa = bme_.readPressure() / 100.0F;
        out.air_humidity = bme_.readHumidity();
    }

    // setSampling() crashes if begin() was never called

    void bmeNormalMode() override
    {
        if (!bme_started_)
            return;
        bme_normal_ = true;
        bme_.setSampling(Adafruit_BME280::MODE_NORMAL, Adafruit_BME280::SAMPLING_X16, Adafruit_BME280::SAMPLING_X16,
                         Adafruit_BME280::SAMPLING_X16, Adafruit_BME280::FILTER_X8, Adafruit_BME280::STANDBY_MS_1000);
    }

    // It stays powered during deep sleep
    void sensorsSleep() override
    {
        if (bme_started_)
            bme_.setSampling(Adafruit_BME280::MODE_SLEEP, Adafruit_BME280::SAMPLING_X1, Adafruit_BME280::SAMPLING_X1,
                             Adafruit_BME280::SAMPLING_X1, Adafruit_BME280::FILTER_OFF, Adafruit_BME280::STANDBY_MS_1000);
    }

    void setLight(bool on) override
    {
        pinMode(LIGHT_PIN, OUTPUT);
        digitalWrite(LIGHT_PIN, on ? HIGH : LOW);
    }

    // ---------------------------------------------------------------- OTA, watchdog, sleep

    void otaBegin() override
    {
        ArduinoOTA.setHostname(HAKIT_SLUG);
        ArduinoOTA.setPassword(OTA_PASSWORD);
        ArduinoOTA.onStart([this]() { events_->onOtaStart(); });
        ArduinoOTA.onEnd([this]() { events_->onOtaEnd(true); });
        ArduinoOTA.onError(
            [this](ota_error_t error)
            {
                // The only one that ends an upload. A receive error is reported every second while
                // the library goes on waiting, and must not stop the OTA watchdog; the others come
                // before the start or are followed by this one
                if (error == OTA_END_ERROR)
                    events_->onOtaEnd(false);
            });
        ArduinoOTA.begin(false); // no mDNS
    }

    void otaHandle() override { ArduinoOTA.handle(); }

    void armWatchdog(uint32_t ms) override
    {
        watchdog_.once_ms(ms > 0 ? ms : 1, [this]() { events_->onWatchdog(); });
    }
    void disarmWatchdog() override { watchdog_.detach(); }

    void deepSleep(uint32_t seconds) override { ESP.deepSleep(pool::sleep_duration_us(seconds)); }

private:
    static constexpr uint8_t REASON_NO_IP = 255;

    OneWire one_wire_{ONE_WIRE_BUS};
    DallasTemperature water_{&one_wire_};
    DeviceAddress upper_, bottom_;
    Adafruit_BME280 bme_;
    bool bme_started_ = false; // begin() was called
    bool bme_ready_ = false;   // and found the sensor
    bool bme_normal_ = false;  // continuous readings instead of forced ones

    Ticker watchdog_;
    WiFiEventHandler on_joined_, on_disconnected_;
    bool wifi_begun_ = false;
    volatile uint32_t joined_ms_ = 0;  // joined the access point, before DHCP
    volatile uint8_t fail_reason_ = 0; // see rtc_data.h
};
