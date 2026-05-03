#ifndef POWER_MANAGEMENT_H
#define POWER_MANAGEMENT_H

#include <Arduino.h>
#include "config.h"

class PowerManagement {
public:
    PowerManagement();
    ~PowerManagement();
    
    // 初始化电源管理
    void begin();
    
    // 进入深度睡眠
    void enterDeepSleep(uint32_t sleepTimeSeconds);
    
    // 进入轻度睡眠
    void enterLightSleep(uint32_t sleepTimeSeconds);
    
    // 关闭不需要的外设以节省功耗
    void disablePeripherals();
    
    // 启用需要的外设
    void enablePeripherals();
    
    // 检查唤醒原因
    void printWakeupReason();
    
    // 配置加速度计中断唤醒
    void configureAccelInterruptWakeup(uint8_t interruptPin);
    
    // 配置定时器唤醒
    void configureTimerWakeup(uint32_t seconds);
    
    // 读取电池电压
    uint16_t readBatteryVoltage();
    
    // 读取太阳能电池板电压
    uint16_t readSolarVoltage();
    
    // 检查是否正在充电
    bool isCharging();

private:
    // 电池电压校准值
    float _batteryCalibration = 1.0;
    
    // 太阳能电压校准值
    float _solarCalibration = 1.0;
    
    // ADC参考电压
    const float _adcReference = 3.3;
    
    // ADC分辨率
    const int _adcResolution = 4096;
    
    // 电压分压器比例（假设使用100k和10k电阻）
    const float _voltageDividerRatio = 11.0;
};

#endif
