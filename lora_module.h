#ifndef LORA_MODULE_H
#define LORA_MODULE_H

#include <Arduino.h>
#include <SPI.h>
#include "config.h"

// LoRa寄存器定义
#define REG_FIFO 0x00
#define REG_OP_MODE 0x01
#define REG_FRF_MSB 0x06
#define REG_FRF_MID 0x07
#define REG_FRF_LSB 0x08
#define REG_PA_CONFIG 0x09
#define REG_FIFO_ADDR_PTR 0x0D
#define REG_FIFO_TX_BASE_ADDR 0x0E
#define REG_FIFO_RX_BASE_ADDR 0x0F
#define REG_FIFO_RX_CURRENT_ADDR 0x10
#define REG_IRQ_FLAGS 0x12
#define REG_RX_NB_BYTES 0x13
#define REG_MODEM_CONFIG_1 0x1D
#define REG_MODEM_CONFIG_2 0x1E
#define REG_PREAMBLE_MSB 0x20
#define REG_PREAMBLE_LSB 0x21
#define REG_PAYLOAD_LENGTH 0x22
#define REG_MODEM_CONFIG_3 0x26
#define REG_SYNC_WORD 0x39
#define REG_DIO_MAPPING_1 0x40
#define REG_VERSION 0x42
#define REG_DETECTION_OPTIMIZE 0x31
#define REG_DETECTION_THRESHOLD 0x37
#define REG_PA_DAC 0x4D

// 操作模式
#define MODE_LONG_RANGE_MODE 0x80
#define MODE_SLEEP 0x00
#define MODE_STDBY 0x01
#define MODE_TX 0x03
#define MODE_RX_CONTINUOUS 0x05
#define MODE_RX_SINGLE 0x06

// IRQ标志
#define IRQ_TX_DONE_MASK 0x08
#define IRQ_PAYLOAD_CRC_ERROR_MASK 0x20
#define IRQ_RX_DONE_MASK 0x40

class LoRaModule {
public:
    LoRaModule();
    ~LoRaModule();
    
    // 初始化LoRa模块
    bool begin();
    
    // 发送数据包
    bool sendPacket(const LoRaPacket& packet);
    
    // 发送原始数据
    bool sendData(const uint8_t* data, uint8_t length);
    
    // 设置频率
    void setFrequency(float frequency);
    
    // 设置扩频因子
    void setSpreadingFactor(int sf);
    
    // 设置带宽
    void setSignalBandwidth(long sbw);
    
    // 设置编码率
    void setCodingRate4(int denominator);
    
    // 设置前置码长度
    void setPreambleLength(long length);
    
    // 设置同步字
    void setSyncWord(int sw);
    
    // 启用CRC
    void enableCrc();
    
    // 禁用CRC
    void disableCrc();
    
    // 设置发射功率
    void setTxPower(int level);
    
    // 进入睡眠模式
    void sleep();
    
    // 进入待机模式
    void standby();
    
    // 检查是否忙碌
    bool isBusy();
    
    // 获取版本信息
    uint8_t getVersion();

private:
    int _ss;
    int _rst;
    int _dio0;
    long _frequency;
    int _spreadingFactor;
    long _signalBandwidth;
    int _codingRateDenominator;
    int _txPower;
    bool _crcEnabled;
    
    // SPI通信
    void beginPacket();
    void endPacket();
    
    // 写入寄存器
    void writeRegister(uint8_t reg, uint8_t value);
    
    // 读取寄存器
    uint8_t readRegister(uint8_t reg);
    
    // 写入缓冲区
    void writeBuffer(uint8_t reg, const uint8_t* buffer, uint8_t length);
    
    // 计算数据包校验和
    uint8_t calculatePacketChecksum(const LoRaPacket& packet);
    
    // 隐式头模式
    void implicitHeaderMode();
    
    // 显式头模式
    void explicitHeaderMode();
};

#endif
