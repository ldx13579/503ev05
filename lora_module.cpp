#include "lora_module.h"

LoRaModule::LoRaModule() {
    _ss = LORA_SS;
    _rst = LORA_RST;
    _dio0 = LORA_DIO0;
    _frequency = LORA_FREQUENCY;
    _spreadingFactor = LORA_SPREADING_FACTOR;
    _signalBandwidth = LORA_BANDWIDTH;
    _codingRateDenominator = LORA_CODING_RATE;
    _txPower = LORA_POWER;
    _crcEnabled = true;
    _backoffTime = 0;
    _cadRetries = 0;
}

LoRaModule::~LoRaModule() {
    // 析构函数
}

bool LoRaModule::begin() {
    // 初始化引脚
    pinMode(_ss, OUTPUT);
    pinMode(_rst, OUTPUT);
    pinMode(_dio0, INPUT);
    
    // 复位模块
    digitalWrite(_rst, LOW);
    delay(10);
    digitalWrite(_rst, HIGH);
    delay(10);
    
    // 初始化SPI
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, _ss);
    digitalWrite(_ss, HIGH);
    
    // 检查模块版本
    uint8_t version = getVersion();
    if (version == 0x00 || version == 0xFF) {
        Serial.println("LoRa module not found!");
        return false;
    }
    Serial.print("LoRa module version: 0x");
    Serial.println(version, HEX);
    
    // 进入睡眠模式以配置
    sleep();
    
    // 设置频率
    setFrequency(_frequency);
    
    // 设置扩频因子
    setSpreadingFactor(_spreadingFactor);
    
    // 设置带宽
    setSignalBandwidth(_signalBandwidth);
    
    // 设置编码率
    setCodingRate4(_codingRateDenominator);
    
    // 设置前置码长度
    setPreambleLength(8);
    
    // 设置同步字
    setSyncWord(LORA_SYNC_WORD);
    
    // 启用CRC
    enableCrc();
    
    // 设置发射功率
    setTxPower(_txPower);
    
    // 显式头模式
    explicitHeaderMode();
    
    // 进入待机模式
    standby();
    
    Serial.println("LoRa module initialized");
    return true;
}

bool LoRaModule::sendPacket(const LoRaPacket& packet) {
    // 创建数据包副本以便修改
    LoRaPacket txPacket = packet;
    
    // 计算校验和
    txPacket.checksum = calculatePacketChecksum(txPacket);
    
    // 发送数据包
    return sendData((const uint8_t*)&txPacket, sizeof(LoRaPacket));
}

bool LoRaModule::sendData(const uint8_t* data, uint8_t length) {
    // 等待模块空闲
    while (isBusy()) {
        delay(1);
    }
    
    // 进入待机模式
    standby();
    
    // 设置FIFO地址指针
    writeRegister(REG_FIFO_ADDR_PTR, 0);
    
    // 写入数据到FIFO
    writeBuffer(REG_FIFO, data, length);
    
    // 设置负载长度
    writeRegister(REG_PAYLOAD_LENGTH, length);
    
    // 配置DIO0为发送完成中断
    configureDIO0ForTX();
    
    // 进入发送模式
    writeRegister(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_TX);
    
    // 等待发送完成
    uint32_t startTime = millis();
    while ((readRegister(REG_IRQ_FLAGS) & IRQ_TX_DONE_MASK) == 0) {
        if (millis() - startTime > 5000) {
            Serial.println("LoRa send timeout!");
            return false;
        }
        delay(1);
    }
    
    // 清除中断标志
    writeRegister(REG_IRQ_FLAGS, IRQ_TX_DONE_MASK);
    
    // 进入待机模式
    standby();
    
    return true;
}

// ==================== CAD功能实现 ====================

bool LoRaModule::sendDataWithCAD(const uint8_t* data, uint8_t length, 
                                    uint32_t timeout, uint8_t maxRetries) {
    uint32_t startTime = millis();
    uint8_t retries = 0;
    
    Serial.println("Starting CAD-based transmission...");
    
    while (retries < maxRetries) {
        // 检查超时
        if (millis() - startTime > timeout) {
            Serial.println("CAD transmission timeout!");
            return false;
        }
        
        // 检测信道是否空闲
        Serial.print("Checking channel (attempt ");
        Serial.print(retries + 1);
        Serial.print(")... ");
        
        if (isChannelFree(1000)) {
            Serial.println("Channel is FREE");
            
            // 信道空闲，发送数据
            Serial.println("Transmitting data...");
            bool success = sendData(data, length);
            
            if (success) {
                Serial.println("Transmission successful!");
                _cadRetries = retries;
                return true;
            } else {
                Serial.println("Transmission failed, retrying...");
            }
        } else {
            Serial.println("Channel is BUSY");
            
            // 信道忙，等待一段时间后重试
            uint32_t backoff = calculateBackoffTime(retries);
            Serial.print("Waiting ");
            Serial.print(backoff);
            Serial.println("ms before retry...");
            delay(backoff);
        }
        
        retries++;
    }
    
    Serial.println("Max retries reached, transmission failed!");
    return false;
}

bool LoRaModule::sendPacketWithCAD(const LoRaPacket& packet, 
                                      uint32_t timeout, uint8_t maxRetries) {
    // 创建数据包副本以便修改
    LoRaPacket txPacket = packet;
    
    // 计算校验和
    txPacket.checksum = calculatePacketChecksum(txPacket);
    
    // 发送数据包（带CAD检测）
    return sendDataWithCAD((const uint8_t*)&txPacket, sizeof(LoRaPacket), 
                            timeout, maxRetries);
}

bool LoRaModule::startCAD() {
    // 等待模块空闲
    while (isBusy()) {
        delay(1);
    }
    
    // 进入待机模式
    standby();
    
    // 清除CAD相关的中断标志
    clearCADFlags();
    
    // 配置DIO0为CAD完成中断
    configureDIO0ForCAD();
    
    // 进入CAD模式
    writeRegister(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_CAD);
    
    return true;
}

bool LoRaModule::isCADDone() {
    // 检查CAD完成中断标志
    uint8_t irqFlags = readRegister(REG_IRQ_FLAGS);
    return (irqFlags & IRQ_CAD_DONE_MASK) != 0;
}

bool LoRaModule::isChannelDetected() {
    // 检查信道检测中断标志
    uint8_t irqFlags = readRegister(REG_IRQ_FLAGS);
    return (irqFlags & IRQ_CAD_DETECTED_MASK) != 0;
}

bool LoRaModule::waitCADComplete(uint32_t timeout) {
    uint32_t startTime = millis();
    
    while (!isCADDone()) {
        if (millis() - startTime > timeout) {
            Serial.println("CAD timeout!");
            return false;
        }
        delay(1);
    }
    
    return true;
}

bool LoRaModule::isChannelFree(uint32_t timeout) {
    // 启动CAD检测
    startCAD();
    
    // 等待CAD完成
    if (!waitCADComplete(timeout)) {
        // CAD超时，假设信道忙
        Serial.println("CAD timeout, assuming channel busy");
        return false;
    }
    
    // 检查是否检测到信道活动
    bool detected = isChannelDetected();
    
    // 清除中断标志
    clearCADFlags();
    
    // 返回待机模式
    standby();
    
    // 如果检测到信号，信道忙；否则信道空闲
    return !detected;
}

uint8_t LoRaModule::getModemStatus() {
    return readRegister(REG_MODEM_STAT);
}

bool LoRaModule::isSignalDetected() {
    uint8_t status = getModemStatus();
    return (status & MODEM_STAT_SIGNAL_DETECTED) != 0;
}

bool LoRaModule::isSignalSynced() {
    uint8_t status = getModemStatus();
    return (status & MODEM_STAT_SIGNAL_SYNCED) != 0;
}

// ==================== CAD辅助函数 ====================

void LoRaModule::clearCADFlags() {
    // 清除CAD相关的中断标志
    writeRegister(REG_IRQ_FLAGS, IRQ_CAD_DONE_MASK | IRQ_CAD_DETECTED_MASK);
}

void LoRaModule::configureDIO0ForCAD() {
    // 配置DIO0映射：CAD完成（00）
    uint8_t dioMapping = readRegister(REG_DIO_MAPPING_1);
    dioMapping &= ~0xC0;  // 清除DIO0映射位
    dioMapping |= 0x00;   // 设置为CAD完成
    writeRegister(REG_DIO_MAPPING_1, dioMapping);
}

void LoRaModule::configureDIO0ForTX() {
    // 配置DIO0映射：TX完成（01）
    uint8_t dioMapping = readRegister(REG_DIO_MAPPING_1);
    dioMapping &= ~0xC0;  // 清除DIO0映射位
    dioMapping |= 0x40;   // 设置为TX完成
    writeRegister(REG_DIO_MAPPING_1, dioMapping);
}

uint32_t LoRaModule::calculateBackoffTime(uint8_t retryCount) {
    // 指数退避算法
    // 基础延迟：100ms
    // 最大延迟：根据扩频因子和带宽计算的空中时间的倍数
    
    // 简化版：100ms * 2^retryCount，最大2000ms
    uint32_t baseDelay = 100;
    uint32_t maxDelay = 2000;
    
    uint32_t delay = baseDelay * (1 << retryCount);
    
    // 添加随机抖动（±20%）
    int jitter = random(-delay / 5, delay / 5);
    delay += jitter;
    
    // 确保不小于最小值
    if (delay < baseDelay) {
        delay = baseDelay;
    }
    
    // 确保不超过最大值
    if (delay > maxDelay) {
        delay = maxDelay;
    }
    
    return delay;
}

void LoRaModule::setFrequency(float frequency) {
    _frequency = frequency;
    
    uint64_t frf = ((uint64_t)frequency * (1 << 19)) / 32.0;
    
    writeRegister(REG_FRF_MSB, (uint8_t)(frf >> 16));
    writeRegister(REG_FRF_MID, (uint8_t)(frf >> 8));
    writeRegister(REG_FRF_LSB, (uint8_t)(frf >> 0));
}

void LoRaModule::setSpreadingFactor(int sf) {
    if (sf < 6) {
        sf = 6;
    } else if (sf > 12) {
        sf = 12;
    }
    
    _spreadingFactor = sf;
    
    if (sf == 6) {
        writeRegister(REG_MODEM_CONFIG_2, (readRegister(REG_MODEM_CONFIG_2) & 0x0F) | ((sf << 4) & 0xF0));
        writeRegister(REG_DETECTION_OPTIMIZE, 0xC5);
        writeRegister(REG_DETECTION_THRESHOLD, 0x0C);
    } else {
        writeRegister(REG_MODEM_CONFIG_2, (readRegister(REG_MODEM_CONFIG_2) & 0x0F) | ((sf << 4) & 0xF0));
        writeRegister(REG_DETECTION_OPTIMIZE, 0xC3);
        writeRegister(REG_DETECTION_THRESHOLD, 0x0A);
    }
}

void LoRaModule::setSignalBandwidth(long sbw) {
    int bw;
    
    if (sbw <= 7.8E3) {
        bw = 0;
    } else if (sbw <= 10.4E3) {
        bw = 1;
    } else if (sbw <= 15.6E3) {
        bw = 2;
    } else if (sbw <= 20.8E3) {
        bw = 3;
    } else if (sbw <= 31.25E3) {
        bw = 4;
    } else if (sbw <= 41.7E3) {
        bw = 5;
    } else if (sbw <= 62.5E3) {
        bw = 6;
    } else if (sbw <= 125E3) {
        bw = 7;
    } else if (sbw <= 250E3) {
        bw = 8;
    } else {
        bw = 9;
    }
    
    _signalBandwidth = sbw;
    
    writeRegister(REG_MODEM_CONFIG_1, (readRegister(REG_MODEM_CONFIG_1) & 0x0F) | (bw << 4));
}

void LoRaModule::setCodingRate4(int denominator) {
    if (denominator < 5) {
        denominator = 5;
    } else if (denominator > 8) {
        denominator = 8;
    }
    
    _codingRateDenominator = denominator;
    
    int cr = denominator - 4;
    
    writeRegister(REG_MODEM_CONFIG_1, (readRegister(REG_MODEM_CONFIG_1) & 0xF1) | (cr << 1));
}

void LoRaModule::setPreambleLength(long length) {
    writeRegister(REG_PREAMBLE_MSB, (uint8_t)(length >> 8));
    writeRegister(REG_PREAMBLE_LSB, (uint8_t)(length >> 0));
}

void LoRaModule::setSyncWord(int sw) {
    writeRegister(REG_SYNC_WORD, sw);
}

void LoRaModule::enableCrc() {
    _crcEnabled = true;
    writeRegister(REG_MODEM_CONFIG_2, readRegister(REG_MODEM_CONFIG_2) | 0x04);
}

void LoRaModule::disableCrc() {
    _crcEnabled = false;
    writeRegister(REG_MODEM_CONFIG_2, readRegister(REG_MODEM_CONFIG_2) & 0xFB);
}

void LoRaModule::setTxPower(int level) {
    if (level > 17) {
        if (level > 20) {
            level = 20;
        }
        level = level - 3;
        writeRegister(REG_PA_DAC, 0x87);
        writeRegister(REG_PA_CONFIG, 0xF0 | level);
    } else {
        if (level < 2) {
            level = 2;
        }
        writeRegister(REG_PA_DAC, 0x84);
        writeRegister(REG_PA_CONFIG, 0xF0 | level);
    }
    _txPower = level;
}

void LoRaModule::sleep() {
    writeRegister(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_SLEEP);
}

void LoRaModule::standby() {
    writeRegister(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_STDBY);
}

bool LoRaModule::isBusy() {
    return (readRegister(REG_OP_MODE) & 0x07) != MODE_STDBY;
}

uint8_t LoRaModule::getVersion() {
    return readRegister(REG_VERSION);
}

void LoRaModule::beginPacket() {
    standby();
    writeRegister(REG_FIFO_ADDR_PTR, 0);
}

void LoRaModule::endPacket() {
    writeRegister(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_TX);
    while ((readRegister(REG_IRQ_FLAGS) & IRQ_TX_DONE_MASK) == 0) {
        delay(1);
    }
    writeRegister(REG_IRQ_FLAGS, IRQ_TX_DONE_MASK);
}

void LoRaModule::writeRegister(uint8_t reg, uint8_t value) {
    digitalWrite(_ss, LOW);
    SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    SPI.transfer(reg | 0x80);
    SPI.transfer(value);
    SPI.endTransaction();
    digitalWrite(_ss, HIGH);
}

uint8_t LoRaModule::readRegister(uint8_t reg) {
    digitalWrite(_ss, LOW);
    SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    SPI.transfer(reg & 0x7F);
    uint8_t value = SPI.transfer(0x00);
    SPI.endTransaction();
    digitalWrite(_ss, HIGH);
    return value;
}

void LoRaModule::writeBuffer(uint8_t reg, const uint8_t* buffer, uint8_t length) {
    digitalWrite(_ss, LOW);
    SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    SPI.transfer(reg | 0x80);
    for (uint8_t i = 0; i < length; i++) {
        SPI.transfer(buffer[i]);
    }
    SPI.endTransaction();
    digitalWrite(_ss, HIGH);
}

uint8_t LoRaModule::calculatePacketChecksum(const LoRaPacket& packet) {
    uint8_t checksum = 0;
    const uint8_t* ptr = (const uint8_t*)&packet;
    
    // 计算除了checksum字段之外的所有字节的异或
    for (size_t i = 0; i < sizeof(LoRaPacket) - 1; i++) {
        checksum ^= ptr[i];
    }
    
    return checksum;
}

void LoRaModule::implicitHeaderMode() {
    writeRegister(REG_MODEM_CONFIG_1, readRegister(REG_MODEM_CONFIG_1) | 0x01);
}

void LoRaModule::explicitHeaderMode() {
    writeRegister(REG_MODEM_CONFIG_1, readRegister(REG_MODEM_CONFIG_1) & 0xFE);
}
