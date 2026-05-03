#ifndef GPS_MODULE_H
#define GPS_MODULE_H

#include <Arduino.h>
#include <HardwareSerial.h>
#include "config.h"

struct GPSData {
    bool valid;           // 数据是否有效
    float latitude;       // 纬度
    float longitude;      // 经度
    float altitude;       // 海拔（米）
    float speed;          // 速度（公里/小时）
    float course;         // 航向（度）
    uint8_t satellites;   // 卫星数量
    uint32_t timestamp;   // Unix时间戳
    uint8_t hour;         // 小时
    uint8_t minute;       // 分钟
    uint8_t second;       // 秒
    uint8_t day;          // 日
    uint8_t month;        // 月
    uint16_t year;        // 年
};

class GPSModule {
public:
    GPSModule();
    ~GPSModule();
    
    // 初始化GPS模块
    void begin();
    
    // 读取GPS数据
    bool readData(uint32_t timeout = GPS_READ_TIMEOUT);
    
    // 获取最新的GPS数据
    GPSData getLatestData();
    
    // 检查是否有固定定位
    bool hasFix();
    
    // 获取卫星数量
    uint8_t getSatellites();
    
    // 启用GPS模块
    void enable();
    
    // 禁用GPS模块（节省功耗）
    void disable();
    
    // 发送NMEA命令到GPS模块
    void sendCommand(const char* command);
    
    // 配置GPS模块为低功耗模式
    void configureLowPower();
    
    // 配置GPS模块更新率
    void setUpdateRate(uint8_t rate);
    
    // 辅助定位功能：注入参考位置和时间偏差
    bool injectAssistData(float latitude, float longitude, float altitude,
                          uint16_t year, uint8_t month, uint8_t day,
                          uint8_t hour, uint8_t minute, uint8_t second,
                          uint32_t timeAccuracy = 100);
    
    // 保存当前定位到非易失性存储（模拟）
    void savePosition();
    
    // 加载上次保存的定位数据
    bool loadSavedPosition(GPSData& data);
    
    // 检查是否有完整的日期时间信息
    bool hasCompleteDateTime();
    
    // 统一更新时间戳（确保时标与定位数据同步）
    void updateTimestamp();
    
    // 获取上次有效定位
    GPSData getLastValidPosition();
    
    // 检查句子是否有有效的校验和
    bool hasValidChecksum(const String& sentence);
    
    // 识别句子类型（无需校验和）
    int identifySentenceType(const String& sentence);

private:
    HardwareSerial* _gpsSerial;
    GPSData _latestData;
    GPSData _lastValidData;  // 上次有效定位数据
    bool _hasFix;
    uint8_t _satellites;
    bool _dateTimeValid;  // 日期时间是否完整有效
    
    // 解析NMEA句子（优化版：先识别类型，再校验和）
    bool parseNMEASentence(String sentence);
    
    // 解析GGA句子（定位信息）
    bool parseGGA(String sentence, bool checksumValid);
    
    // 解析RMC句子（推荐最小定位信息）
    bool parseRMC(String sentence, bool checksumValid);
    
    // 解析GSA句子（卫星状态）
    bool parseGSA(String sentence, bool checksumValid);
    
    // 解析GSV句子（卫星信息）
    bool parseGSV(String sentence, bool checksumValid);
    
    // 转换NMEA坐标格式为度数
    float convertToDegrees(String coordinate, String direction);
    
    // 计算校验和
    uint8_t calculateChecksum(String sentence);
    
    // 验证校验和
    bool validateChecksum(String sentence);
    
    // 将GPS时间转换为Unix时间戳
    uint32_t convertToTimestamp(uint8_t hour, uint8_t minute, uint8_t second, 
                                  uint8_t day, uint8_t month, uint16_t year);
    
    // 构建PMTK命令（带校验和）
    void buildPMTKCommand(char* buffer, const char* payload, int bufferSize);
};

#endif
