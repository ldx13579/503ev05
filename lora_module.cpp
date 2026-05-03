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
