#include "gps_module.h"

GPSModule::GPSModule() {
    _gpsSerial = &Serial2;
    _hasFix = false;
    _satellites = 0;
    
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
}

GPSModule::~GPSModule() {
    // 析构函数
}

void GPSModule::begin() {
    // 初始化串口
    _gpsSerial->begin(GPS_BAUDRATE, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    
    // 配置GPS模块
    configureLowPower();
    
    Serial.println("GPS module initialized");
}

bool GPSModule::readData(uint32_t timeout) {
    uint32_t startTime = millis();
    String sentence = "";
    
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
                    
                    // 解析句子
                    if (parseNMEASentence(sentence)) {
                        // 成功解析了重要句子
                        if (_hasFix) {
                            return true;
                        }
                    }
                }
                sentence = "";
            } else {
                sentence += c;
            }
        }
    }
    
    return _hasFix;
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
}

void GPSModule::configureLowPower() {
    // 配置GPS为低功耗模式
    // 只启用必要的NMEA句子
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

bool GPSModule::parseNMEASentence(String sentence) {
    // 验证校验和
    if (!validateChecksum(sentence)) {
        return false;
    }
    
    // 检查句子类型
    if (sentence.startsWith("$GPGGA") || sentence.startsWith("$GNGGA")) {
        return parseGGA(sentence);
    } else if (sentence.startsWith("$GPRMC") || sentence.startsWith("$GNRMC")) {
        return parseRMC(sentence);
    } else if (sentence.startsWith("$GPGSA") || sentence.startsWith("$GNGSA")) {
        return parseGSA(sentence);
    } else if (sentence.startsWith("$GPGSV") || sentence.startsWith("$GNGSV")) {
        return parseGSV(sentence);
    }
    
    return false;
}

bool GPSModule::parseGGA(String sentence) {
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
    
    // 解析时间
    String timeStr = sentence.substring(fields[1], fields[2] - 1);
    if (timeStr.length() >= 6) {
        _latestData.hour = timeStr.substring(0, 2).toInt();
        _latestData.minute = timeStr.substring(2, 4).toInt();
        _latestData.second = timeStr.substring(4, 6).toInt();
    }
    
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
    
    // 更新时间戳
    _latestData.timestamp = convertToTimestamp(
        _latestData.hour, _latestData.minute, _latestData.second,
        _latestData.day, _latestData.month, _latestData.year
    );
    
    // 标记数据有效
    _latestData.valid = _hasFix;
    
    return true;
}

bool GPSModule::parseRMC(String sentence) {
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
    
    // 解析时间
    String timeStr = sentence.substring(fields[1], fields[2] - 1);
    if (timeStr.length() >= 6) {
        _latestData.hour = timeStr.substring(0, 2).toInt();
        _latestData.minute = timeStr.substring(2, 4).toInt();
        _latestData.second = timeStr.substring(4, 6).toInt();
    }
    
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
    
    // 解析日期
    String dateStr = sentence.substring(fields[9], fields[10] - 1);
    if (dateStr.length() >= 6) {
        _latestData.day = dateStr.substring(0, 2).toInt();
        _latestData.month = dateStr.substring(2, 4).toInt();
        _latestData.year = dateStr.substring(4, 6).toInt() + 2000;
    }
    
    // 更新时间戳
    _latestData.timestamp = convertToTimestamp(
        _latestData.hour, _latestData.minute, _latestData.second,
        _latestData.day, _latestData.month, _latestData.year
    );
    
    // 标记数据有效
    _latestData.valid = _hasFix;
    
    return true;
}

bool GPSModule::parseGSA(String sentence) {
    // GSA句子包含卫星状态信息
    return true;
}

bool GPSModule::parseGSV(String sentence) {
    // GSV句子包含卫星详细信息
    return true;
}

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
    // 注意：这不是完整的Unix时间戳计算，但对于一般应用足够
    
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
