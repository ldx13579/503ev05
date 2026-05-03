#include "gps_module.h"

// 句子类型枚举
enum SentenceType {
    SENTENCE_UNKNOWN = 0,
    SENTENCE_GGA = 1,     // 定位信息
    SENTENCE_RMC = 2,     // 推荐最小定位信息
    SENTENCE_GSA = 3,     // 卫星状态
    SENTENCE_GSV = 4,     // 卫星信息
    SENTENCE_VTG = 5      // 速度信息
};

GPSModule::GPSModule() {
    _gpsSerial = &Serial2;
    _hasFix = false;
    _satellites = 0;
    _dateTimeValid = false;
    
    // 初始化最新数据
    _latestData.valid = false;
    _latestData.latitude = 0.0;
    _latestData.longitude = 0.0;
    _latestData.altitude = 0.0;
    _latestData.speed = 0.0;
    _latestData.course = 0.0;
    _latestData.satellites = 0;
    _latestData.timestamp = 0;
    _latestData.hour = 0;
    _latestData.minute = 0;
    _latestData.second = 0;
    _latestData.day = 0;
    _latestData.month = 0;
    _latestData.year = 0;
    
    // 初始化上次有效数据
    _lastValidData = _latestData;
}

GPSModule::~GPSModule() {
    // 析构函数
}

void GPSModule::begin() {
    // 初始化串口
    _gpsSerial->begin(GPS_BAUDRATE, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    
    // 尝试加载上次保存的定位数据
    GPSData savedData;
    if (loadSavedPosition(savedData) && savedData.valid) {
        Serial.println("Loading saved position for assisted GPS...");
        Serial.printf("Saved position: %.6f, %.6f\n", savedData.latitude, savedData.longitude);
        Serial.printf("Saved time: %04d-%02d-%02d %02d:%02d:%02d\n",
                     savedData.year, savedData.month, savedData.day,
                     savedData.hour, savedData.minute, savedData.second);
        
        // 注入辅助定位数据
        injectAssistData(
            savedData.latitude, savedData.longitude, savedData.altitude,
            savedData.year, savedData.month, savedData.day,
            savedData.hour, savedData.minute, savedData.second
        );
    }
    
    // 配置GPS模块
    configureLowPower();
    
    Serial.println("GPS module initialized");
}

bool GPSModule::readData(uint32_t timeout) {
    uint32_t startTime = millis();
    String sentence = "";
    bool gotImportantData = false;
    
    while (millis() - startTime < timeout) {
        if (_gpsSerial->available()) {
            char c = _gpsSerial->read();
            
            if (c == '$') {
                // 新句子开始
                sentence = "$";
            } else if (c == '\n') {
                // 句子结束
                if (sentence.length() > 0) {
                    // 移除可能的回车符
                    if (sentence.charAt(sentence.length() - 1) == '\r') {
                        sentence.remove(sentence.length() - 1);
                    }
                    
                    // 解析句子（优化版）
                    if (parseNMEASentence(sentence)) {
                        gotImportantData = true;
                    }
                }
                sentence = "";
            } else {
                sentence += c;
            }
        }
    }
    
    // 如果获取了重要数据且有完整的日期时间，统一更新时间戳
    if (gotImportantData && hasCompleteDateTime()) {
        updateTimestamp();
    }
    
    return _hasFix && gotImportantData;
}

GPSData GPSModule::getLatestData() {
    return _latestData;
}

bool GPSModule::hasFix() {
    return _hasFix;
}

uint8_t GPSModule::getSatellites() {
    return _satellites;
}

void GPSModule::enable() {
    // 发送命令启用GPS
    sendCommand("$PMTK161,0*28"); // 唤醒
}

void GPSModule::disable() {
    // 发送命令禁用GPS以节省功耗
    sendCommand("$PMTK161,1*29"); // 睡眠
}

void GPSModule::sendCommand(const char* command) {
    _gpsSerial->println(command);
    Serial.print("Sent GPS command: ");
    Serial.println(command);
}

void GPSModule::configureLowPower() {
    // 配置GPS为低功耗模式
    // 只启用必要的NMEA句子：GGA和RMC
    sendCommand("$PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*28");
    
    // 设置更新率为1Hz
    setUpdateRate(1);
    
    // 启用省电模式
    sendCommand("$PMTK225,2*26");
}

void GPSModule::setUpdateRate(uint8_t rate) {
    // 计算配置命令
    uint8_t ms = 1000 / rate;
    char command[32];
    sprintf(command, "$PMTK220,%d*", ms * 10);
    
    // 计算校验和
    uint8_t checksum = 0;
    for (int i = 1; command[i] != '*'; i++) {
        checksum ^= command[i];
    }
    
    // 添加校验和
    char fullCommand[32];
    sprintf(fullCommand, "%s%02X", command, checksum);
    
    // 发送命令
    sendCommand(fullCommand);
}

// ==================== 新增的辅助定位功能 ====================

bool GPSModule::injectAssistData(float latitude, float longitude, float altitude,
                                  uint16_t year, uint8_t month, uint8_t day,
                                  uint8_t hour, uint8_t minute, uint8_t second,
                                  uint32_t timeAccuracy) {
    Serial.println("Injecting assist data to GPS module...");
    
    // 注意：不同GPS模块的辅助定位命令不同
    // 这里使用MTK协议（适用于NEO-6M等模块）
    
    // PMTK 740: 时间同步命令
    // 格式: $PMTK740,<UTC Year>,<UTC Month>,<UTC Day>,<UTC Hour>,<UTC Min>,<UTC Sec>,<UTC Milli Sec>,<Time Acc>*<Checksum>
    char timeCmd[128];
    sprintf(timeCmd, "PMTK740,%d,%d,%d,%d,%d,%d,0,%d",
            year, month, day, hour, minute, second, timeAccuracy);
    
    char fullTimeCmd[128];
    buildPMTKCommand(fullTimeCmd, timeCmd, sizeof(fullTimeCmd));
    sendCommand(fullTimeCmd);
    
    // PMTK 741: 位置辅助命令
    // 格式: $PMTK741,<Lat>,<Long>,<Alt>,<Time Acc>*<Checksum>
    // 注意：位置需要以10^7倍的整数形式发送
    int32_t latInt = (int32_t)(latitude * 10000000);
    int32_t lonInt = (int32_t)(longitude * 10000000);
    int32_t altInt = (int32_t)(altitude * 100);
    
    char posCmd[128];
    sprintf(posCmd, "PMTK741,%ld,%ld,%ld,%d",
            latInt, lonInt, altInt, timeAccuracy);
    
    char fullPosCmd[128];
    buildPMTKCommand(fullPosCmd, posCmd, sizeof(fullPosCmd));
    sendCommand(fullPosCmd);
    
    Serial.println("Assist data injected");
    return true;
}

void GPSModule::savePosition() {
    // 保存当前有效定位数据
    if (_hasFix && _latestData.valid) {
        _lastValidData = _latestData;
        Serial.println("Position saved for next startup");
        Serial.printf("Saved: %.6f, %.6f\n", _lastValidData.latitude, _lastValidData.longitude);
    }
}

bool GPSModule::loadSavedPosition(GPSData& data) {
    // 这里模拟从非易失性存储加载
    // 在实际应用中，可以使用EEPROM或Preferences库
    if (_lastValidData.valid) {
        data = _lastValidData;
        return true;
    }
    
    // 如果没有保存的数据，返回false
    return false;
}

bool GPSModule::hasCompleteDateTime() {
    // 检查是否有完整的日期时间信息
    return (_latestData.year > 0 &&
            _latestData.month >= 1 && _latestData.month <= 12 &&
            _latestData.day >= 1 && _latestData.day <= 31 &&
            _latestData.hour <= 23 &&
            _latestData.minute <= 59 &&
            _latestData.second <= 59);
}

void GPSModule::updateTimestamp() {
    // 统一更新时间戳 - 确保时标与定位数据同步
    // 只有在有完整的日期时间信息时才更新
    
    if (hasCompleteDateTime()) {
        _latestData.timestamp = convertToTimestamp(
            _latestData.hour, _latestData.minute, _latestData.second,
            _latestData.day, _latestData.month, _latestData.year
        );
        _dateTimeValid = true;
        
        Serial.printf("Timestamp updated: %u\n", _latestData.timestamp);
    }
}

GPSData GPSModule::getLastValidPosition() {
    return _lastValidData;
}

bool GPSModule::hasValidChecksum(const String& sentence) {
    return validateChecksum(sentence);
}

int GPSModule::identifySentenceType(const String& sentence) {
    // 先识别句子类型，无需校验和
    // 这样可以避免因校验缺失而丢弃全部语句
    
    if (sentence.length() < 6) {
        return SENTENCE_UNKNOWN;
    }
    
    // 检查常见的句子类型
    // 格式: $[TalkerID][SentenceType],...
    // TalkerID: GP(GPS), GL(GLONASS), GN(GNSS)等
    
    // 提取句子类型（第3-5个字符，跳过$和TalkerID）
    String sentenceType = sentence.substring(3, 6);
    
    if (sentenceType == "GGA") {
        return SENTENCE_GGA;
    } else if (sentenceType == "RMC") {
        return SENTENCE_RMC;
    } else if (sentenceType == "GSA") {
        return SENTENCE_GSA;
    } else if (sentenceType == "GSV") {
        return SENTENCE_GSV;
    } else if (sentenceType == "VTG") {
        return SENTENCE_VTG;
    }
    
    return SENTENCE_UNKNOWN;
}

void GPSModule::buildPMTKCommand(char* buffer, const char* payload, int bufferSize) {
    // 构建PMTK命令（添加$前缀、*和校验和）
    
    // 计算校验和
    uint8_t checksum = 0;
    for (int i = 0; payload[i] != '\0'; i++) {
        checksum ^= payload[i];
    }
    
    // 构建完整命令
    snprintf(buffer, bufferSize, "$%s*%02X", payload, checksum);
}

// ==================== 优化的NMEA解析流程 ====================

bool GPSModule::parseNMEASentence(String sentence) {
    // 优化版解析流程：
    // 1. 先识别句子类型（无需校验和）
    // 2. 检查校验和
    // 3. 根据校验和结果决定如何解析
    
    // 第一步：识别句子类型
    int sentenceType = identifySentenceType(sentence);
    
    if (sentenceType == SENTENCE_UNKNOWN) {
        // 未知句子类型，直接丢弃
        return false;
    }
    
    // 第二步：检查校验和
    bool checksumValid = hasValidChecksum(sentence);
    
    if (!checksumValid) {
        // 校验和无效，但我们仍然可以尝试解析关键数据
        // 至少记录有数据到达
        Serial.print("Checksum invalid for sentence type: ");
        switch (sentenceType) {
            case SENTENCE_GGA: Serial.println("GGA"); break;
            case SENTENCE_RMC: Serial.println("RMC"); break;
            case SENTENCE_GSA: Serial.println("GSA"); break;
            case SENTENCE_GSV: Serial.println("GSV"); break;
            default: Serial.println("OTHER"); break;
        }
        
        // 对于重要句子，即使校验和无效也尝试解析（可选）
        // 但在实际应用中，建议只使用校验和有效的数据
    }
    
    // 第三步：根据句子类型解析
    // 即使校验和无效，也可以尝试解析（用于调试或数据恢复）
    bool parseResult = false;
    
    switch (sentenceType) {
        case SENTENCE_GGA:
            parseResult = parseGGA(sentence, checksumValid);
            break;
        case SENTENCE_RMC:
            parseResult = parseRMC(sentence, checksumValid);
            break;
        case SENTENCE_GSA:
            parseResult = parseGSA(sentence, checksumValid);
            break;
        case SENTENCE_GSV:
            parseResult = parseGSV(sentence, checksumValid);
            break;
        default:
            break;
    }
    
    // 如果解析成功且有定位，保存位置供下次启动使用
    if (parseResult && _hasFix && checksumValid) {
        savePosition();
    }
    
    return parseResult && checksumValid;  // 只有校验和有效的才认为是真正成功
}

// ==================== 更新的解析函数（带校验和状态） ====================

bool GPSModule::parseGGA(String sentence, bool checksumValid) {
    // 分割字段
    int fieldCount = 1;
    int fields[15]; // 存储字段位置
    fields[0] = 0;
    
    for (int i = 0; i < sentence.length(); i++) {
        if (sentence.charAt(i) == ',' || sentence.charAt(i) == '*') {
            fields[fieldCount] = i + 1;
            fieldCount++;
            if (fieldCount >= 15) break;
        }
    }
    
    if (fieldCount < 10) {
        return false;
    }
    
    // 如果校验和有效，才更新定位数据
    // 时间可以即使在校验和无效时也更新（用于粗略时间同步）
    
    // 解析时间（即使校验和无效也可以尝试）
    String timeStr = sentence.substring(fields[1], fields[2] - 1);
    if (timeStr.length() >= 6) {
        _latestData.hour = timeStr.substring(0, 2).toInt();
        _latestData.minute = timeStr.substring(2, 4).toInt();
        _latestData.second = timeStr.substring(4, 6).toInt();
    }
    
    // 只有校验和有效时才更新定位数据
    if (checksumValid) {
        // 解析纬度
        String latStr = sentence.substring(fields[2], fields[3] - 1);
        String latDir = sentence.substring(fields[3], fields[4] - 1);
        if (latStr.length() > 0 && latDir.length() > 0) {
            _latestData.latitude = convertToDegrees(latStr, latDir);
        }
        
        // 解析经度
        String lonStr = sentence.substring(fields[4], fields[5] - 1);
        String lonDir = sentence.substring(fields[5], fields[6] - 1);
        if (lonStr.length() > 0 && lonDir.length() > 0) {
            _latestData.longitude = convertToDegrees(lonStr, lonDir);
        }
        
        // 解析定位质量
        String fixQuality = sentence.substring(fields[6], fields[7] - 1);
        _hasFix = (fixQuality.toInt() > 0);
        
        // 解析卫星数量
        String satStr = sentence.substring(fields[7], fields[8] - 1);
        _satellites = satStr.toInt();
        _latestData.satellites = _satellites;
        
        // 解析海拔
        String altStr = sentence.substring(fields[9], fields[10] - 1);
        _latestData.altitude = altStr.toFloat();
        
        // 注意：时间戳不再这里更新，而是在统一的updateTimestamp()中更新
        // 这样确保时标与定位数据同步
        
        // 标记数据有效（只有在校验和有效时）
        _latestData.valid = _hasFix;
    }
    
    return true;
}

bool GPSModule::parseRMC(String sentence, bool checksumValid) {
    // 分割字段
    int fieldCount = 1;
    int fields[15];
    fields[0] = 0;
    
    for (int i = 0; i < sentence.length(); i++) {
        if (sentence.charAt(i) == ',' || sentence.charAt(i) == '*') {
            fields[fieldCount] = i + 1;
            fieldCount++;
            if (fieldCount >= 15) break;
        }
    }
    
    if (fieldCount < 10) {
        return false;
    }
    
    // 解析时间（即使校验和无效也可以尝试）
    String timeStr = sentence.substring(fields[1], fields[2] - 1);
    if (timeStr.length() >= 6) {
        _latestData.hour = timeStr.substring(0, 2).toInt();
        _latestData.minute = timeStr.substring(2, 4).toInt();
        _latestData.second = timeStr.substring(4, 6).toInt();
    }
    
    // 只有校验和有效时才更新定位数据
    if (checksumValid) {
        // 解析状态
        String status = sentence.substring(fields[2], fields[3] - 1);
        _hasFix = (status == "A");
        
        // 解析纬度
        String latStr = sentence.substring(fields[3], fields[4] - 1);
        String latDir = sentence.substring(fields[4], fields[5] - 1);
        if (latStr.length() > 0 && latDir.length() > 0) {
            _latestData.latitude = convertToDegrees(latStr, latDir);
        }
        
        // 解析经度
        String lonStr = sentence.substring(fields[5], fields[6] - 1);
        String lonDir = sentence.substring(fields[6], fields[7] - 1);
        if (lonStr.length() > 0 && lonDir.length() > 0) {
            _latestData.longitude = convertToDegrees(lonStr, lonDir);
        }
        
        // 解析速度（节转换为公里/小时）
        String speedStr = sentence.substring(fields[7], fields[8] - 1);
        _latestData.speed = speedStr.toFloat() * 1.852;
        
        // 解析航向
        String courseStr = sentence.substring(fields[8], fields[9] - 1);
        _latestData.course = courseStr.toFloat();
        
        // 解析日期（RMC句子包含日期，这很重要！）
        String dateStr = sentence.substring(fields[9], fields[10] - 1);
        if (dateStr.length() >= 6) {
            _latestData.day = dateStr.substring(0, 2).toInt();
            _latestData.month = dateStr.substring(2, 4).toInt();
            _latestData.year = dateStr.substring(4, 6).toInt() + 2000;
        }
        
        // 注意：时间戳不再这里更新，而是在统一的updateTimestamp()中更新
        
        // 标记数据有效
        _latestData.valid = _hasFix;
    }
    
    return true;
}

bool GPSModule::parseGSA(String sentence, bool checksumValid) {
    // GSA句子包含卫星状态信息
    // 即使校验和无效，也可以提取基本信息
    return true;
}

bool GPSModule::parseGSV(String sentence, bool checksumValid) {
    // GSV句子包含卫星详细信息
    return true;
}

// ==================== 保留的辅助函数 ====================

float GPSModule::convertToDegrees(String coordinate, String direction) {
    // 坐标格式：ddmm.mmmm 或 dddmm.mmmm
    int decimalPos = coordinate.indexOf('.');
    
    if (decimalPos == -1) {
        return 0.0;
    }
    
    // 提取度分
    String minutes = coordinate.substring(decimalPos - 2);
    String degrees = coordinate.substring(0, decimalPos - 2);
    
    float deg = degrees.toFloat();
    float min = minutes.toFloat();
    
    float result = deg + min / 60.0;
    
    // 根据方向调整符号
    if (direction == "S" || direction == "W") {
        result = -result;
    }
    
    return result;
}

uint8_t GPSModule::calculateChecksum(String sentence) {
    uint8_t checksum = 0;
    
    // 从$之后开始，到*之前结束
    for (int i = 1; i < sentence.length(); i++) {
        if (sentence.charAt(i) == '*') {
            break;
        }
        checksum ^= sentence.charAt(i);
    }
    
    return checksum;
}

bool GPSModule::validateChecksum(String sentence) {
    int starPos = sentence.indexOf('*');
    
    if (starPos == -1 || starPos + 2 >= sentence.length()) {
        // 没有校验和或校验和不完整
        return false;
    }
    
    // 提取句子中的校验和
    String checksumStr = sentence.substring(starPos + 1, starPos + 3);
    uint8_t receivedChecksum = strtoul(checksumStr.c_str(), NULL, 16);
    
    // 计算校验和
    uint8_t calculatedChecksum = calculateChecksum(sentence);
    
    return receivedChecksum == calculatedChecksum;
}

uint32_t GPSModule::convertToTimestamp(uint8_t hour, uint8_t minute, uint8_t second,
                                         uint8_t day, uint8_t month, uint16_t year) {
    // 简化的Unix时间戳计算（从2000年1月1日开始）
    
    if (year < 2000) {
        year += 2000;
    }
    
    // 计算从2000年1月1日到现在的天数
    uint32_t days = 0;
    
    // 计算年天数
    for (uint16_t y = 2000; y < year; y++) {
        if ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0) {
            days += 366;
        } else {
            days += 365;
        }
    }
    
    // 计算月天数
    uint8_t monthDays[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    for (uint8_t m = 0; m < month - 1; m++) {
        days += monthDays[m];
    }
    
    // 闰年2月加1天
    if (month > 2 && ((year % 4 == 0 && year % 100 != 0) || year % 400 == 0)) {
        days += 1;
    }
    
    // 加上日期
    days += day - 1;
    
    // 转换为秒
    uint32_t timestamp = days * 86400 + hour * 3600 + minute * 60 + second;
    
    // 加上从1970到2000的秒数
    timestamp += 946684800;
    
    return timestamp;
}
