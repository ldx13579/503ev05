#ifndef LED_CONTROL_H
#define LED_CONTROL_H

#include <Arduino.h>
#include "config.h"

enum LEDMode {
    LED_MODE_OFF = 0,
    LED_MODE_ON = 1,
    LED_MODE_BLINK_SLOW = 2,
    LED_MODE_BLINK_FAST = 3,
    LED_MODE_STROBE = 4,
    LED_MODE_SOS = 5
};

class LEDControl {
public:
    LEDControl();
    ~LEDControl();
    
    // 初始化LED控制
    void begin();
    
    // 设置LED模式
    void setMode(LEDMode mode);
    
    // 获取当前模式
    LEDMode getMode();
    
    // 设置亮度
    void setBrightness(uint8_t brightness);
    
    // 获取亮度
    uint8_t getBrightness();
    
    // 打开LED
    void on();
    
    // 关闭LED
    void off();
    
    // 切换LED状态
    void toggle();
    
    // 开始SOS模式
    void startSOS();
    
    // 停止SOS模式
    void stopSOS();
    
    // 开始爆闪模式
    void startStrobe();
    
    // 停止爆闪模式
    void stopStrobe();
    
    // 更新LED状态（需要在loop中调用）
    void update();
    
    // 设置紧急模式（高频爆闪）
    void setEmergencyMode(bool enabled);
    
    // 检查是否处于紧急模式
    bool isEmergencyMode();

private:
    uint8_t _ledPin;
    uint8_t _emergencyLedPin;
    uint8_t _brightness;
    LEDMode _mode;
    bool _emergencyMode;
    
    // 定时相关变量
    unsigned long _lastUpdateTime;
    unsigned long _blinkInterval;
    bool _ledState;
    
    // SOS模式相关变量
    int _sosIndex;
    int _sosSequence[18] = {1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1,  // S: 三个短
                              2, 2, 2, 0, 2, 2, 2, 0, 2, 2, 2};  // O: 三个长
    
    // 更新PWM输出
    void updatePWM();
    
    // SOS模式更新
    void updateSOS();
    
    // 爆闪模式更新
    void updateStrobe();
    
    // 普通闪烁更新
    void updateBlink();
};

#endif
