#include "accelerometer.h"

Accelerometer::Accelerometer() {
    _address = ACCEL_I2C_ADDR;
    _accelRange = ACCEL_FS_2G;
    _gyroRange = GYRO_FS_250DPS;
    _isInitialized = false;
    _lastMotionTime = 0;
    _accelOffsetX = 0;
    _accelOffsetY = 0;
    _accelOffsetZ = 0;
    
    updateAccelScale();
    updateGyroScale();
}

Accelerometer::~Accelerometer() {
    // 析构函数
}

bool Accelerometer::begin() {
    // 初始化I2C
    Wire.begin(ACCEL_SDA, ACCEL_SCL);
    
    // 检查设备是否连接
    if (!isConnected()) {
        Serial.println("Accelerometer not found!");
        return false;
    }
    
    // 复位设备
    writeRegister(MPU6050_REG_PWR_MGMT_1, 0x80);
    delay(100);
    
    // 唤醒设备
    writeRegister(MPU6050_REG_PWR_MGMT_1, 0x00);
    delay(10);
    
    // 设置时钟源为X轴陀螺仪
    writeRegister(MPU6050_REG_PWR_MGMT_1, 0x01);
    
    // 设置采样率分频器
    writeRegister(MPU6050_REG_SMPLRT_DIV, 0x00);
    
    // 配置低通滤波器
    writeRegister(MPU6050_REG_CONFIG, 0x03);
    
    // 设置加速度计量程
    setAccelRange(_accelRange);
    
    // 设置陀螺仪量程
    setGyroRange(_gyroRange);
    
    // 校准
    calibrate();
    
    // 重置静止计时器
    resetStationaryTimer();
    
    _isInitialized = true;
    
    Serial.print("Accelerometer initialized, ID: 0x");
    Serial.println(getDeviceID(), HEX);
    
    return true;
}

bool Accelerometer::readAccel(AccelData& data) {
    if (!_isInitialized) {
        return false;
    }
    
    uint8_t buffer[6];
    readRegisters(MPU6050_REG_ACCEL_XOUT_H, buffer, 6);
    
    data.rawX = (int16_t)((buffer[0] << 8) | buffer[1]) - _accelOffsetX;
    data.rawY = (int16_t)((buffer[2] << 8) | buffer[3]) - _accelOffsetY;
    data.rawZ = (int16_t)((buffer[4] << 8) | buffer[5]) - _accelOffsetZ;
    
    data.x = data.rawX * _accelScale;
    data.y = data.rawY * _accelScale;
    data.z = data.rawZ * _accelScale;
    
    data.magnitude = calculateMagnitude(data.x, data.y, data.z);
    
    // 检查运动
    if (hasMotion()) {
        _lastMotionTime = millis();
    }
    
    return true;
}

bool Accelerometer::readGyro(GyroData& data) {
    if (!_isInitialized) {
        return false;
    }
    
    uint8_t buffer[6];
    readRegisters(MPU6050_REG_GYRO_XOUT_H, buffer, 6);
    
    data.rawX = (int16_t)((buffer[0] << 8) | buffer[1]);
    data.rawY = (int16_t)((buffer[2] << 8) | buffer[3]);
    data.rawZ = (int16_t)((buffer[4] << 8) | buffer[5]);
    
    data.x = data.rawX * _gyroScale;
    data.y = data.rawY * _gyroScale;
    data.z = data.rawZ * _gyroScale;
    
    return true;
}

float Accelerometer::readTemperature() {
    if (!_isInitialized) {
        return 0.0;
    }
    
    uint8_t buffer[2];
    readRegisters(MPU6050_REG_TEMP_OUT_H, buffer, 2);
    
    int16_t rawTemp = (int16_t)((buffer[0] << 8) | buffer[1]);
    float temperature = (rawTemp / 340.0) + 36.53;
    
    return temperature;
}

bool Accelerometer::hasMotion() {
    AccelData data;
    readAccel(data);
    
    // 检查加速度变化是否超过阈值
    // 静止时总加速度应该接近1g（重力）
    float motion = abs(data.magnitude - 1.0);
    
    // 转换为mg
    float motionMg = motion * 1000.0;
    
    return motionMg > MOTION_THRESHOLD;
}

bool Accelerometer::isStationary() {
    return !hasMotion();
}

uint32_t Accelerometer::getStationaryDuration() {
    if (_lastMotionTime == 0) {
        return 0;
    }
    
    return (millis() - _lastMotionTime) / 1000;
}

void Accelerometer::resetStationaryTimer() {
    _lastMotionTime = millis();
}

void Accelerometer::configureMotionDetection(uint8_t threshold, uint8_t duration) {
    // 设置运动检测阈值
    writeRegister(MPU6050_REG_MOT_THR, threshold);
    
    // 设置运动检测持续时间
    writeRegister(MPU6050_REG_MOT_DUR, duration);
    
    // 配置运动检测控制
    writeRegister(MPU6050_REG_MOT_DETECT_CTRL, 0xC0);
    
    // 启用运动中断
    uint8_t intEnable = readRegister(MPU6050_REG_INT_ENABLE);
    writeRegister(MPU6050_REG_INT_ENABLE, intEnable | INT_EN_MOT);
}

void Accelerometer::configureZeroMotionDetection(uint8_t threshold, uint8_t duration) {
    // 设置静止检测阈值
    writeRegister(MPU6050_REG_ZRMOT_THR, threshold);
    
    // 设置静止检测持续时间
    writeRegister(MPU6050_REG_ZRMOT_DUR, duration);
    
    // 启用静止中断
    uint8_t intEnable = readRegister(MPU6050_REG_INT_ENABLE);
    writeRegister(MPU6050_REG_INT_ENABLE, intEnable | INT_EN_ZRMOT);
}

void Accelerometer::enableCycleMode() {
    // 配置电源管理1寄存器
    uint8_t pwrMgmt1 = readRegister(MPU6050_REG_PWR_MGMT_1);
    pwrMgmt1 &= ~0x07; // 清除CLKSEL位
    pwrMgmt1 |= 0x20;  // 设置LP_WAKE_CTRL位
    
    writeRegister(MPU6050_REG_PWR_MGMT_1, pwrMgmt1);
    
    // 配置电源管理2寄存器
    writeRegister(MPU6050_REG_PWR_MGMT_2, 0x07); // 仅启用加速度计
    
    // 设置低功耗加速度计ODR
    writeRegister(MPU6050_REG_LP_ACCEL_ODR, 0x03); // 1.25Hz
}

void Accelerometer::disableCycleMode() {
    uint8_t pwrMgmt1 = readRegister(MPU6050_REG_PWR_MGMT_1);
    pwrMgmt1 &= ~0x20; // 清除LP_WAKE_CTRL位
    writeRegister(MPU6050_REG_PWR_MGMT_1, pwrMgmt1);
}

void Accelerometer::sleep() {
    uint8_t pwrMgmt1 = readRegister(MPU6050_REG_PWR_MGMT_1);
    pwrMgmt1 |= 0x40; // 设置SLEEP位
    writeRegister(MPU6050_REG_PWR_MGMT_1, pwrMgmt1);
}

void Accelerometer::wakeup() {
    uint8_t pwrMgmt1 = readRegister(MPU6050_REG_PWR_MGMT_1);
    pwrMgmt1 &= ~0x40; // 清除SLEEP位
    writeRegister(MPU6050_REG_PWR_MGMT_1, pwrMgmt1);
}

bool Accelerometer::isConnected() {
    Wire.beginTransmission(_address);
    return Wire.endTransmission() == 0;
}

uint8_t Accelerometer::getDeviceID() {
    return readRegister(MPU6050_REG_WHO_AM_I);
}

void Accelerometer::setAccelRange(uint8_t range) {
    _accelRange = range;
    writeRegister(MPU6050_REG_ACCEL_CONFIG, range);
    updateAccelScale();
}

void Accelerometer::setGyroRange(uint8_t range) {
    _gyroRange = range;
    writeRegister(MPU6050_REG_GYRO_CONFIG, range);
    updateGyroScale();
}

void Accelerometer::calibrate() {
    Serial.println("Calibrating accelerometer...");
    
    // 读取多次数据取平均
    const int sampleCount = 100;
    int32_t sumX = 0, sumY = 0, sumZ = 0;
    
    for (int i = 0; i < sampleCount; i++) {
        uint8_t buffer[6];
        readRegisters(MPU6050_REG_ACCEL_XOUT_H, buffer, 6);
        
        sumX += (int16_t)((buffer[0] << 8) | buffer[1]);
        sumY += (int16_t)((buffer[2] << 8) | buffer[3]);
        sumZ += (int16_t)((buffer[4] << 8) | buffer[5]);
        
        delay(10);
    }
    
    // 计算偏移
    _accelOffsetX = sumX / sampleCount;
    _accelOffsetY = sumY / sampleCount;
    _accelOffsetZ = (sumZ / sampleCount) - (int16_t)(1.0 / _accelScale); // 减去重力
    
    Serial.print("Calibration complete. Offsets: X=");
    Serial.print(_accelOffsetX);
    Serial.print(", Y=");
    Serial.print(_accelOffsetY);
    Serial.print(", Z=");
    Serial.println(_accelOffsetZ);
}

void Accelerometer::writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(_address);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

uint8_t Accelerometer::readRegister(uint8_t reg) {
    Wire.beginTransmission(_address);
    Wire.write(reg);
    Wire.endTransmission(false);
    
    Wire.requestFrom(_address, (uint8_t)1);
    return Wire.read();
}

void Accelerometer::readRegisters(uint8_t reg, uint8_t* buffer, uint8_t length) {
    Wire.beginTransmission(_address);
    Wire.write(reg);
    Wire.endTransmission(false);
    
    Wire.requestFrom(_address, length);
    
    for (uint8_t i = 0; i < length; i++) {
        if (Wire.available()) {
            buffer[i] = Wire.read();
        }
    }
}

void Accelerometer::updateAccelScale() {
    switch (_accelRange) {
        case ACCEL_FS_2G:
            _accelScale = 2.0 / 32768.0;
            break;
        case ACCEL_FS_4G:
            _accelScale = 4.0 / 32768.0;
            break;
        case ACCEL_FS_8G:
            _accelScale = 8.0 / 32768.0;
            break;
        case ACCEL_FS_16G:
            _accelScale = 16.0 / 32768.0;
            break;
        default:
            _accelScale = 2.0 / 32768.0;
            break;
    }
}

void Accelerometer::updateGyroScale() {
    switch (_gyroRange) {
        case GYRO_FS_250DPS:
            _gyroScale = 250.0 / 32768.0;
            break;
        case GYRO_FS_500DPS:
            _gyroScale = 500.0 / 32768.0;
            break;
        case GYRO_FS_1000DPS:
            _gyroScale = 1000.0 / 32768.0;
            break;
        case GYRO_FS_2000DPS:
            _gyroScale = 2000.0 / 32768.0;
            break;
        default:
            _gyroScale = 250.0 / 32768.0;
            break;
    }
}

float Accelerometer::calculateMagnitude(float x, float y, float z) {
    return sqrt(x * x + y * y + z * z);
}
