#ifndef CONFIG_H
#define CONFIG_H

// 系统配置
#define FIRMWARE_VERSION "1.0.0"
#define DEVICE_ID "ESP32_RESCUE_BEACON_001"

// 低功耗配置
#define NORMAL_SLEEP_INTERVAL 300  // 正常模式下睡眠5分钟（300秒）
#define EMERGENCY_SLEEP_INTERVAL 120  // 紧急模式下睡眠2分钟（120秒）
#define STATIONARY_THRESHOLD 1800  // 静止30分钟（1800秒）后进入紧急模式

// GPS模块配置（串口）
#define GPS_RX_PIN 16
#define GPS_TX_PIN 17
#define GPS_BAUDRATE 9600
#define GPS_READ_TIMEOUT 5000  // GPS读取超时时间5秒

// LoRa模块配置（SPI）
#define LORA_SCK 5
#define LORA_MISO 19
#define LORA_MOSI 27
#define LORA_SS 18
#define LORA_RST 14
#define LORA_DIO0 26
#define LORA_FREQUENCY 433.0  // 433MHz频率
#define LORA_SPREADING_FACTOR 12  // 扩频因子，越大传输距离越远
#define LORA_BANDWIDTH 125E3  // 带宽125kHz
#define LORA_CODING_RATE 8  // 编码率4/8
#define LORA_SYNC_WORD 0x12  // 同步字
#define LORA_POWER 20  // 发射功率20dBm

// 加速度计配置（I2C）
#define ACCEL_SDA 21
#define ACCEL_SCL 22
#define ACCEL_I2C_ADDR 0x68  // MPU6050默认地址
#define MOTION_THRESHOLD 50  // 运动检测阈值（mg）
#define MOTION_DURATION 1  // 运动检测持续时间（秒）

// LED配置
#define LED_PIN 2  // 板载LED，用于测试
#define EMERGENCY_LED_PIN 4  // 外部红色高亮LED
#define LED_BRIGHTNESS 255  // LED亮度（0-255）
#define LED_FLASH_FREQUENCY 5  // 紧急模式下LED闪烁频率（Hz）
#define LED_FLASH_DURATION 1000  // LED闪烁持续时间（毫秒）

// 太阳能充电监测（可选）
#define SOLAR_PIN 34  // 太阳能电池板电压检测引脚
#define BATTERY_PIN 35  // 电池电压检测引脚

// LoRa数据包结构
struct LoRaPacket {
  char device_id[32];
  char type;  // 'N' - 正常，'S' - SOS
  float latitude;
  float longitude;
  float altitude;
  float speed;
  uint8_t satellites;
  uint32_t timestamp;
  uint16_t battery_voltage;
  uint8_t checksum;
};

// 系统状态
enum SystemState {
  STATE_NORMAL = 0,
  STATE_EMERGENCY = 1,
  STATE_TEST = 2
};

#endif
