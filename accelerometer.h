#ifndef ACCELEROMETER_H
#define ACCELEROMETER_H

#include <Arduino.h>
#include <Wire.h>
#include "config.h"

// MPU6050寄存器定义
#define MPU6050_ADDR 0x68
#define MPU6050_ADDR_ALT 0x69

#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_PWR_MGMT_2 0x6C
#define MPU6050_REG_SMPLRT_DIV 0x19
#define MPU6050_REG_CONFIG 0x1A
#define MPU6050_REG_GYRO_CONFIG 0x1B
#define MPU6050_REG_ACCEL_CONFIG 0x1C
#define MPU6050_REG_INT_PIN_CFG 0x37
#define MPU6050_REG_INT_ENABLE 0x38
#define MPU6050_REG_INT_STATUS 0x3A
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_ACCEL_XOUT_L 0x3C
#define MPU6050_REG_ACCEL_YOUT_H 0x3D
#define MPU6050_REG_ACCEL_YOUT_L 0x3E
#define MPU6050_REG_ACCEL_ZOUT_H 0x3F
#define MPU6050_REG_ACCEL_ZOUT_L 0x40
#define MPU6050_REG_TEMP_OUT_H 0x41
#define MPU6050_REG_TEMP_OUT_L 0x42
#define MPU6050_REG_GYRO_XOUT_H 0x43
#define MPU6050_REG_GYRO_XOUT_L 0x44
#define MPU6050_REG_GYRO_YOUT_H 0x45
#define MPU6050_REG_GYRO_YOUT_L 0x46
#define MPU6050_REG_GYRO_ZOUT_H 0x47
#define MPU6050_REG_GYRO_ZOUT_L 0x48
#define MPU6050_REG_USER_CTRL 0x6A
#define MPU6050_REG_FIFO_EN 0x23
#define MPU6050_REG_WHO_AM_I 0x75

// 运动检测相关寄存器
#define MPU6050_REG_MOT_THR 0x1F
#define MPU6050_REG_MOT_DUR 0x20
#define MPU6050_REG_ZRMOT_THR 0x21
#define MPU6050_REG_ZRMOT_DUR 0x22
#define MPU6050_REG_LP_ACCEL_ODR 0x1E
#define MPU6050_REG_MOT_DETECT_CTRL 0x69

// 加速度计量程
#define ACCEL_FS_2G 0x00
#define ACCEL_FS_4G 0x08
#define ACCEL_FS_8G 0x10
#define ACCEL_FS_16G 0x18

// 陀螺仪量程
#define GYRO_FS_250DPS 0x00
#define GYRO_FS_500DPS 0x08
#define GYRO_FS_1000DPS 0x10
#define GYRO_FS_2000DPS 0x18

// 中断配置
#define INT_ACTIVE_LOW 0x80
#define INT_OPEN_DRAIN 0x40
#define INT_LATCH_EN 0x20
#define INT_ANYRD_2CLEAR 0x10
#define INT_LEVEL_HIGH 0x00
#define INT_PUSH_PULL 0x00

// 中断使能
#define INT_EN_MOT 0x40
#define INT_EN_ZRMOT 0x20
#define INT_EN_FIFO_OFLOW 0x10
#define INT_EN_I2C_MST_INT 0x08
#define INT_EN_DATA_RDY 0x01

struct AccelData {
    int16_t rawX;
    int16_t rawY;
    int16_t rawZ;
    float x;           // 单位：g
    float y;
    float z;
    float magnitude;   // 总加速度大小
};

struct GyroData {
    int16_t rawX;
    int16_t rawY;
    int16_t rawZ;
    float x;           // 单位：度/秒
    float y;
    float z;
};

class Accelerometer {
public:
    Accelerometer();
    ~Accelerometer();
    
    // 初始化加速度计
    bool begin();
    
    // 读取加速度数据
    bool readAccel(AccelData& data);
    
    // 读取陀螺仪数据
    bool readGyro(GyroData& data);
    
    // 读取温度
    float readTemperature();
    
    // 检查是否有运动
    bool hasMotion();
    
    // 检查是否静止
    bool isStationary();
    
    // 获取静止持续时间（秒）
    uint32_t getStationaryDuration();
    
    // 重置静止计时器
    void resetStationaryTimer();
    
    // 配置运动检测
    void configureMotionDetection(uint8_t threshold = MOTION_THRESHOLD, 
                                    uint8_t duration = MOTION_DURATION);
    
    // 配置静止检测
    void configureZeroMotionDetection(uint8_t threshold = MOTION_THRESHOLD, 
                                        uint8_t duration = MOTION_DURATION);
    
    // 启用循环低功耗加速度计模式
    void enableCycleMode();
    
    // 禁用循环模式
    void disableCycleMode();
    
    // 进入睡眠模式
    void sleep();
    
    // 唤醒
    void wakeup();
    
    // 检查设备是否连接
    bool isConnected();
    
    // 获取设备ID
    uint8_t getDeviceID();
    
    // 设置加速度计量程
    void setAccelRange(uint8_t range);
    
    // 设置陀螺仪量程
    void setGyroRange(uint8_t range);
    
    // 校准加速度计
    void calibrate();

private:
    uint8_t _address;
    uint8_t _accelRange;
    uint8_t _gyroRange;
    float _accelScale;
    float _gyroScale;
    uint32_t _lastMotionTime;
    bool _isInitialized;
    
    // 加速度计偏移校准值
    int16_t _accelOffsetX;
    int16_t _accelOffsetY;
    int16_t _accelOffsetZ;
    
    // 写入寄存器
    void writeRegister(uint8_t reg, uint8_t value);
    
    // 读取寄存器
    uint8_t readRegister(uint8_t reg);
    
    // 读取多个寄存器
    void readRegisters(uint8_t reg, uint8_t* buffer, uint8_t length);
    
    // 更新加速度刻度
    void updateAccelScale();
    
    // 更新陀螺仪刻度
    void updateGyroScale();
    
    // 计算加速度大小
    float calculateMagnitude(float x, float y, float z);
};

#endif
