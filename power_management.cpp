#include "power_management.h"
#include <esp_sleep.h>
#include <driver/rtc_io.h>
#include <driver/adc.h>

PowerManagement::PowerManagement() {
    // 构造函数
}

PowerManagement::~PowerManagement() {
    // 析构函数
}

void PowerManagement::begin() {
    // 初始化ADC
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(ADC1_CHANNEL_6, ADC_ATTEN_DB_11); // GPIO34 (BATTERY_PIN)
    adc1_config_channel_atten(ADC1_CHANNEL_7, ADC_ATTEN_DB_11); // GPIO35 (SOLAR_PIN)
    
    // 打印唤醒原因
    printWakeupReason();
}

void PowerManagement::enterDeepSleep(uint32_t sleepTimeSeconds) {
    // 配置定时器唤醒
    esp_sleep_enable_timer_wakeup(sleepTimeSeconds * 1000000ULL);
    
    // 关闭不需要的外设
    disablePeripherals();
    
    // 进入深度睡眠
    Serial.println("Entering deep sleep...");
    Serial.flush();
    esp_deep_sleep_start();
}

void PowerManagement::enterLightSleep(uint32_t sleepTimeSeconds) {
    // 配置定时器唤醒
    esp_sleep_enable_timer_wakeup(sleepTimeSeconds * 1000000ULL);
    
    // 进入轻度睡眠
    Serial.println("Entering light sleep...");
    Serial.flush();
    esp_light_sleep_start();
}

void PowerManagement::disablePeripherals() {
    // 关闭WiFi
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    
    // 关闭蓝牙（如果启用）
    // btStop();
    
    // 关闭ADC（如果不需要）
    // adc_power_off();
}

void PowerManagement::enablePeripherals() {
    // 启用WiFi（如果需要）
    // WiFi.mode(WIFI_STA);
}

void PowerManagement::printWakeupReason() {
    esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
    
    switch (wakeup_reason) {
        case ESP_SLEEP_WAKEUP_EXT0:
            Serial.println("Wakeup caused by external signal using RTC_IO");
            break;
        case ESP_SLEEP_WAKEUP_EXT1:
            Serial.println("Wakeup caused by external signal using RTC_CNTL");
            break;
        case ESP_SLEEP_WAKEUP_TIMER:
            Serial.println("Wakeup caused by timer");
            break;
        case ESP_SLEEP_WAKEUP_TOUCHPAD:
            Serial.println("Wakeup caused by touchpad");
            break;
        case ESP_SLEEP_WAKEUP_ULP:
            Serial.println("Wakeup caused by ULP program");
            break;
        default:
            Serial.printf("Wakeup was not caused by deep sleep: %d\n", wakeup_reason);
            break;
    }
}

void PowerManagement::configureAccelInterruptWakeup(uint8_t interruptPin) {
    // 配置外部中断唤醒
    // 注意：需要使用RTC_GPIO
    rtc_gpio_deinit((gpio_num_t)interruptPin);
    esp_sleep_enable_ext0_wakeup((gpio_num_t)interruptPin, 1); // 高电平唤醒
}

void PowerManagement::configureTimerWakeup(uint32_t seconds) {
    esp_sleep_enable_timer_wakeup(seconds * 1000000ULL);
}

uint16_t PowerManagement::readBatteryVoltage() {
    // 读取电池电压
    uint32_t raw = adc1_get_raw(ADC1_CHANNEL_6);
    float voltage = (raw * _adcReference / _adcResolution) * _voltageDividerRatio * _batteryCalibration;
    
    // 转换为毫伏
    return (uint16_t)(voltage * 1000);
}

uint16_t PowerManagement::readSolarVoltage() {
    // 读取太阳能电池板电压
    uint32_t raw = adc1_get_raw(ADC1_CHANNEL_7);
    float voltage = (raw * _adcReference / _adcResolution) * _voltageDividerRatio * _solarCalibration;
    
    // 转换为毫伏
    return (uint16_t)(voltage * 1000);
}

bool PowerManagement::isCharging() {
    // 简单的充电检测逻辑
    // 如果太阳能电压高于电池电压，认为正在充电
    uint16_t batteryVoltage = readBatteryVoltage();
    uint16_t solarVoltage = readSolarVoltage();
    
    return solarVoltage > batteryVoltage + 100; // 100mV阈值
}
