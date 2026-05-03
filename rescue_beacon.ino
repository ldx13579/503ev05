#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include "config.h"
#include "power_management.h"
#include "gps_module.h"
#include "lora_module.h"
#include "accelerometer.h"
#include "led_control.h"

// 模块实例
PowerManagement powerMan;
GPSModule gps;
LoRaModule lora;
Accelerometer accel;
LEDControl ledCtrl;

// 系统状态
SystemState systemState = STATE_NORMAL;
uint32_t lastMotionTime = 0;
uint32_t lastGPSUpdate = 0;
uint32_t lastLoRaSend = 0;

// 休眠间隔
uint32_t currentSleepInterval = NORMAL_SLEEP_INTERVAL;

// 函数声明
void initializeModules();
void checkEmergencyCondition();
void updateGPS();
void sendLoRaPacket(bool isEmergency);
void enterSleepMode();
void printSystemStatus();

void setup() {
    // 初始化串口
    Serial.begin(115200);
    delay(1000);
    
    Serial.println("========================================");
    Serial.println("ESP32 Rescue Beacon");
    Serial.print("Firmware Version: ");
    Serial.println(FIRMWARE_VERSION);
    Serial.print("Device ID: ");
    Serial.println(DEVICE_ID);
    Serial.println("========================================");
    
    // 初始化所有模块
    initializeModules();
    
    // 重置运动计时器
    lastMotionTime = millis();
    
    Serial.println("System ready!");
    Serial.println();
}

void loop() {
    // 更新LED状态
    ledCtrl.update();
    
    // 检查紧急条件
    checkEmergencyCondition();
    
    // 根据系统状态执行不同逻辑
    switch (systemState) {
        case STATE_NORMAL:
            handleNormalState();
            break;
            
        case STATE_EMERGENCY:
            handleEmergencyState();
            break;
            
        case STATE_TEST:
            handleTestState();
            break;
    }
}

void initializeModules() {
    Serial.println("Initializing modules...");
    
    // 初始化电源管理
    powerMan.begin();
    
    // 初始化LED控制
    ledCtrl.begin();
    ledCtrl.setMode(LED_MODE_BLINK_SLOW);  // 启动时慢闪
    
    // 初始化加速度计
    if (accel.begin()) {
        Serial.println("Accelerometer: OK");
    } else {
        Serial.println("Accelerometer: FAILED");
    }
    
    // 初始化GPS
    gps.begin();
    Serial.println("GPS: Initialized");
    
    // 初始化LoRa
    if (lora.begin()) {
        Serial.println("LoRa: OK");
    } else {
        Serial.println("LoRa: FAILED");
    }
    
    // 启动后等待一下
    delay(2000);
    
    // 关闭LED闪烁
    ledCtrl.off();
    
    Serial.println("Module initialization complete");
}

void checkEmergencyCondition() {
    // 读取加速度数据
    AccelData accelData;
    if (accel.readAccel(accelData)) {
        // 检查是否有运动
        if (accel.hasMotion()) {
            // 检测到运动，重置计时器
            lastMotionTime = millis();
            accel.resetStationaryTimer();
            
            // 如果在紧急模式下检测到运动，退出紧急模式
            if (systemState == STATE_EMERGENCY) {
                Serial.println("Motion detected - exiting emergency mode");
                systemState = STATE_NORMAL;
                currentSleepInterval = NORMAL_SLEEP_INTERVAL;
                ledCtrl.setEmergencyMode(false);
            }
        }
    }
    
    // 检查静止时间
    uint32_t stationaryDuration = accel.getStationaryDuration();
    Serial.printf("Stationary duration: %d seconds\n", stationaryDuration);
    
    // 如果静止超过阈值，进入紧急模式
    if (stationaryDuration >= STATIONARY_THRESHOLD && systemState == STATE_NORMAL) {
        Serial.println("Stationary timeout reached - entering emergency mode!");
        systemState = STATE_EMERGENCY;
        currentSleepInterval = EMERGENCY_SLEEP_INTERVAL;
        ledCtrl.setEmergencyMode(true);
    }
}

void handleNormalState() {
    static unsigned long lastWakeTime = millis();
    unsigned long currentTime = millis();
    
    // 检查是否需要执行任务
    if (currentTime - lastWakeTime >= 5000) {  // 每5秒检查一次
        lastWakeTime = currentTime;
        
        // 更新GPS
        updateGPS();
        
        // 发送LoRa数据包
        sendLoRaPacket(false);
        
        // 打印系统状态
        printSystemStatus();
        
        // 检查是否需要进入睡眠
        // 在实际应用中，这里会决定是否进入深度睡眠
        // 为了演示，我们保持运行状态
    }
}

void handleEmergencyState() {
    static unsigned long lastSendTime = 0;
    unsigned long currentTime = millis();
    
    // 在紧急模式下，更频繁地发送数据
    if (currentTime - lastSendTime >= 10000) {  // 每10秒发送一次（演示用）
        lastSendTime = currentTime;
        
        Serial.println("=== EMERGENCY MODE ===");
        
        // 更新GPS
        updateGPS();
        
        // 发送紧急LoRa数据包
        sendLoRaPacket(true);
        
        // LED爆闪
        ledCtrl.update();
    }
}

void handleTestState() {
    // 测试模式
    static unsigned long lastTestTime = 0;
    unsigned long currentTime = millis();
    
    if (currentTime - lastTestTime >= 1000) {
        lastTestTime = currentTime;
        
        // 测试加速度计
        AccelData data;
        if (accel.readAccel(data)) {
            Serial.printf("Accel: X=%.2fg, Y=%.2fg, Z=%.2fg, Mag=%.2fg\n",
                         data.x, data.y, data.z, data.magnitude);
        }
        
        // 测试电池电压
        uint16_t battery = powerMan.readBatteryVoltage();
        uint16_t solar = powerMan.readSolarVoltage();
        Serial.printf("Battery: %dmV, Solar: %dmV\n", battery, solar);
    }
}

void updateGPS() {
    Serial.println("Reading GPS data...");
    
    // 尝试读取GPS数据
    bool gpsSuccess = gps.readData();
    
    if (gpsSuccess && gps.hasFix()) {
        GPSData data = gps.getLatestData();
        Serial.println("GPS fix acquired!");
        Serial.printf("Latitude: %.6f, Longitude: %.6f\n", data.latitude, data.longitude);
        Serial.printf("Altitude: %.1fm, Speed: %.1fkm/h\n", data.altitude, data.speed);
        Serial.printf("Satellites: %d\n", data.satellites);
    } else {
        Serial.println("Waiting for GPS fix...");
        Serial.printf("Satellites visible: %d\n", gps.getSatellites());
    }
}

void sendLoRaPacket(bool isEmergency) {
    Serial.println("Preparing LoRa packet...");
    
    // 创建数据包
    LoRaPacket packet;
    
    // 复制设备ID
    strncpy(packet.device_id, DEVICE_ID, sizeof(packet.device_id) - 1);
    packet.device_id[sizeof(packet.device_id) - 1] = '\0';
    
    // 设置数据包类型
    packet.type = isEmergency ? 'S' : 'N';
    
    // 获取GPS数据
    GPSData gpsData = gps.getLatestData();
    if (gps.hasFix()) {
        packet.latitude = gpsData.latitude;
        packet.longitude = gpsData.longitude;
        packet.altitude = gpsData.altitude;
        packet.speed = gpsData.speed;
        packet.satellites = gpsData.satellites;
        packet.timestamp = gpsData.timestamp;
    } else {
        // 如果没有GPS定位，使用默认值
        packet.latitude = 0.0;
        packet.longitude = 0.0;
        packet.altitude = 0.0;
        packet.speed = 0.0;
        packet.satellites = 0;
        packet.timestamp = millis() / 1000;
    }
    
    // 获取电池电压
    packet.battery_voltage = powerMan.readBatteryVoltage();
    
    // 发送数据包
    Serial.printf("Sending %s packet...\n", isEmergency ? "EMERGENCY (SOS)" : "NORMAL");
    Serial.printf("Device: %s\n", packet.device_id);
    Serial.printf("Location: %.6f, %.6f\n", packet.latitude, packet.longitude);
    Serial.printf("Battery: %dmV\n", packet.battery_voltage);
    
    bool sendSuccess = false;
    
    // 紧急模式下使用CAD检测以避免碰撞
    if (isEmergency) {
        Serial.println("Using CAD (Channel Activity Detection) for emergency packet...");
        // 紧急模式下使用CAD，更多重试次数
        sendSuccess = lora.sendPacketWithCAD(packet, 10000, 5);
    } else {
        // 正常模式下也可以选择使用CAD
        Serial.println("Using CAD for reliable transmission...");
        sendSuccess = lora.sendPacketWithCAD(packet, 5000, 3);
        
        // 如果CAD发送失败，回退到普通发送
        if (!sendSuccess) {
            Serial.println("CAD send failed, falling back to normal send...");
            sendSuccess = lora.sendPacket(packet);
        }
    }
    
    if (sendSuccess) {
        Serial.println("LoRa packet sent successfully!");
    } else {
        Serial.println("Failed to send LoRa packet!");
    }
    
    Serial.println();
}

void printSystemStatus() {
    Serial.println("----------------------------------------");
    Serial.println("System Status:");
    
    // 系统状态
    const char* stateStr;
    switch (systemState) {
        case STATE_NORMAL:
            stateStr = "NORMAL";
            break;
        case STATE_EMERGENCY:
            stateStr = "EMERGENCY";
            break;
        case STATE_TEST:
            stateStr = "TEST";
            break;
        default:
            stateStr = "UNKNOWN";
            break;
    }
    Serial.printf("  State: %s\n", stateStr);
    
    // 静止时间
    Serial.printf("  Stationary duration: %d seconds\n", accel.getStationaryDuration());
    Serial.printf("  Emergency threshold: %d seconds\n", STATIONARY_THRESHOLD);
    
    // 电池状态
    uint16_t battery = powerMan.readBatteryVoltage();
    uint16_t solar = powerMan.readSolarVoltage();
    bool charging = powerMan.isCharging();
    
    Serial.printf("  Battery: %dmV\n", battery);
    Serial.printf("  Solar: %dmV\n", solar);
    Serial.printf("  Charging: %s\n", charging ? "Yes" : "No");
    
    // GPS状态
    Serial.printf("  GPS Fix: %s\n", gps.hasFix() ? "Yes" : "No");
    Serial.printf("  Satellites: %d\n", gps.getSatellites());
    
    Serial.println("----------------------------------------");
    Serial.println();
}

// 用于手动触发紧急模式的函数（可通过按钮调用）
void triggerEmergencyMode() {
    if (systemState != STATE_EMERGENCY) {
        Serial.println("Manual emergency trigger!");
        systemState = STATE_EMERGENCY;
        currentSleepInterval = EMERGENCY_SLEEP_INTERVAL;
        ledCtrl.setEmergencyMode(true);
    }
}

// 用于取消紧急模式的函数
void cancelEmergencyMode() {
    if (systemState == STATE_EMERGENCY) {
        Serial.println("Emergency mode cancelled");
        systemState = STATE_NORMAL;
        currentSleepInterval = NORMAL_SLEEP_INTERVAL;
        ledCtrl.setEmergencyMode(false);
        accel.resetStationaryTimer();
    }
}
