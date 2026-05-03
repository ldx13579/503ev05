#include "led_control.h"

// 时间定义（毫秒）
#define SHORT_DURATION 200
#define LONG_DURATION 600
#define GAP_DURATION 200
#define LETTER_GAP 600
#define WORD_GAP 1400

LEDControl::LEDControl() {
    _ledPin = LED_PIN;
    _emergencyLedPin = EMERGENCY_LED_PIN;
    _brightness = LED_BRIGHTNESS;
    _mode = LED_MODE_OFF;
    _emergencyMode = false;
    _lastUpdateTime = 0;
    _blinkInterval = 500;
    _ledState = false;
    _sosIndex = 0;
}

LEDControl::~LEDControl() {
    // 析构函数
}

void LEDControl::begin() {
    // 初始化LED引脚
    pinMode(_ledPin, OUTPUT);
    pinMode(_emergencyLedPin, OUTPUT);
    
    // 关闭LED
    off();
    
    Serial.println("LED control initialized");
}

void LEDControl::setMode(LEDMode mode) {
    if (_mode == mode) {
        return;
    }
    
    _mode = mode;
    _sosIndex = 0;
    _lastUpdateTime = millis();
    
    switch (mode) {
        case LED_MODE_OFF:
            off();
            break;
        case LED_MODE_ON:
            on();
            break;
        case LED_MODE_BLINK_SLOW:
            _blinkInterval = 1000;
            break;
        case LED_MODE_BLINK_FAST:
            _blinkInterval = 200;
            break;
        case LED_MODE_STROBE:
            _blinkInterval = 50;
            break;
        case LED_MODE_SOS:
            _sosIndex = 0;
            break;
    }
}

LEDMode LEDControl::getMode() {
    return _mode;
}

void LEDControl::setBrightness(uint8_t brightness) {
    if (brightness > 255) {
        brightness = 255;
    }
    _brightness = brightness;
    
    // 如果LED当前是开启状态，更新亮度
    if (_mode == LED_MODE_ON) {
        updatePWM();
    }
}

uint8_t LEDControl::getBrightness() {
    return _brightness;
}

void LEDControl::on() {
    _ledState = true;
    _mode = LED_MODE_ON;
    updatePWM();
}

void LEDControl::off() {
    _ledState = false;
    _mode = LED_MODE_OFF;
    analogWrite(_ledPin, 0);
    analogWrite(_emergencyLedPin, 0);
}

void LEDControl::toggle() {
    _ledState = !_ledState;
    updatePWM();
}

void LEDControl::startSOS() {
    setMode(LED_MODE_SOS);
}

void LEDControl::stopSOS() {
    off();
}

void LEDControl::startStrobe() {
    setMode(LED_MODE_STROBE);
}

void LEDControl::stopStrobe() {
    off();
}

void LEDControl::update() {
    unsigned long currentTime = millis();
    
    switch (_mode) {
        case LED_MODE_OFF:
        case LED_MODE_ON:
            // 不需要更新
            break;
        case LED_MODE_BLINK_SLOW:
        case LED_MODE_BLINK_FAST:
            updateBlink();
            break;
        case LED_MODE_STROBE:
            updateStrobe();
            break;
        case LED_MODE_SOS:
            updateSOS();
            break;
    }
}

void LEDControl::setEmergencyMode(bool enabled) {
    _emergencyMode = enabled;
    
    if (enabled) {
        // 紧急模式：高频爆闪
        setMode(LED_MODE_STROBE);
        _brightness = 255;  // 最大亮度
    } else {
        off();
    }
}

bool LEDControl::isEmergencyMode() {
    return _emergencyMode;
}

void LEDControl::updatePWM() {
    if (_ledState) {
        analogWrite(_ledPin, _brightness);
        analogWrite(_emergencyLedPin, _brightness);
    } else {
        analogWrite(_ledPin, 0);
        analogWrite(_emergencyLedPin, 0);
    }
}

void LEDControl::updateSOS() {
    unsigned long currentTime = millis();
    unsigned long elapsed = currentTime - _lastUpdateTime;
    
    if (_sosIndex >= 22) {
        // SOS序列结束，等待单词间隔
        if (elapsed >= WORD_GAP) {
            _sosIndex = 0;
            _lastUpdateTime = currentTime;
        }
        return;
    }
    
    int duration = _sosSequence[_sosIndex];
    
    if (duration == 0) {
        // 间隔
        _ledState = false;
        if (elapsed >= GAP_DURATION) {
            _sosIndex++;
            _lastUpdateTime = currentTime;
        }
    } else if (duration == 1) {
        // 短信号
        _ledState = true;
        if (elapsed >= SHORT_DURATION) {
            _sosIndex++;
            _lastUpdateTime = currentTime;
        }
    } else if (duration == 2) {
        // 长信号
        _ledState = true;
        if (elapsed >= LONG_DURATION) {
            _sosIndex++;
            _lastUpdateTime = currentTime;
        }
    }
    
    updatePWM();
}

void LEDControl::updateStrobe() {
    unsigned long currentTime = millis();
    unsigned long elapsed = currentTime - _lastUpdateTime;
    
    // 爆闪模式：快速闪烁
    if (elapsed >= _blinkInterval) {
        _ledState = !_ledState;
        _lastUpdateTime = currentTime;
        updatePWM();
    }
}

void LEDControl::updateBlink() {
    unsigned long currentTime = millis();
    unsigned long elapsed = currentTime - _lastUpdateTime;
    
    if (elapsed >= _blinkInterval) {
        _ledState = !_ledState;
        _lastUpdateTime = currentTime;
        updatePWM();
    }
}
