# ESP32 户外救援信标

## 项目概述

这是一个基于ESP32的户外救援信标系统，设计用于在紧急情况下发送救援信号和位置信息。该系统具有低功耗设计、GPS定位、LoRa远程通信、加速度计运动检测等功能。

## 主要功能

### 1. 低功耗设计
- 支持深度睡眠模式，大幅降低待机功耗
- 定时唤醒机制，正常模式下每5分钟唤醒一次
- 可配置的睡眠间隔

### 2. GPS定位
- 支持NMEA协议解析
- 定时获取位置坐标（纬度、经度、海拔）
- 速度和卫星数量监测
- 低功耗模式配置

### 3. LoRa远程通信
- 采用SX1276/78 LoRa模块
- 433MHz频率（可配置）
- 高扩频因子（SF12）实现远距离传输（可达5公里）
- 数据包包含：设备ID、位置信息、速度、电池电压、状态类型

### 4. 加速度计运动检测
- 使用MPU6050六轴传感器
- 实时监测运动状态
- 静止超过30分钟自动触发紧急模式
- 检测到运动自动退出紧急模式

### 5. LED爆闪指示
- 支持多种LED模式：常亮、慢闪、快闪、爆闪、SOS模式
- 紧急模式下自动开启高频爆闪
- 可调亮度控制

### 6. 太阳能充电监测
- 电池电压监测
- 太阳能电池板电压监测
- 充电状态检测

## 工作模式

### 正常模式
- 每5分钟唤醒一次
- 获取GPS坐标
- 通过LoRa发送位置数据
- 进入深度睡眠

### 紧急模式
- 触发条件：加速度计检测到静止超过30分钟
- 每2分钟发送一次求救信号
- LED高频爆闪
- 数据包标记为SOS类型
- 检测到运动自动退出紧急模式

## 硬件连接

### ESP32引脚分配

| 功能模块 | ESP32引脚 | 说明 |
|---------|----------|------|
| GPS TX | GPIO17 (TX2) | GPS模块接收 |
| GPS RX | GPIO16 (RX2) | GPS模块发送 |
| LoRa SCK | GPIO5 | SPI时钟 |
| LoRa MISO | GPIO19 | SPI数据输入 |
| LoRa MOSI | GPIO27 | SPI数据输出 |
| LoRa SS | GPIO18 | 片选 |
| LoRa RST | GPIO14 | 复位 |
| LoRa DIO0 | GPIO26 | 中断 |
| Accel SDA | GPIO21 | I2C数据 |
| Accel SCL | GPIO22 | I2C时钟 |
| LED | GPIO2 | 板载LED |
| Emergency LED | GPIO4 | 紧急LED |
| Battery ADC | GPIO34 (ADC1_CH6) | 电池电压检测 |
| Solar ADC | GPIO35 (ADC1_CH7) | 太阳能电压检测 |

### 硬件组件清单
- ESP32开发板
- GPS模块（如NEO-6M）
- LoRa模块（如SX1276/78）
- MPU6050加速度计/陀螺仪
- 红色高亮LED
- 太阳能电池板
- 锂电池（3.7V）
- 充电管理模块

## 软件架构

### 文件结构
```
├── config.h              # 系统配置文件
├── power_management.h    # 电源管理头文件
├── power_management.cpp  # 电源管理实现
├── gps_module.h          # GPS模块头文件
├── gps_module.cpp        # GPS模块实现
├── lora_module.h         # LoRa模块头文件
├── lora_module.cpp       # LoRa模块实现
├── accelerometer.h       # 加速度计头文件
├── accelerometer.cpp     # 加速度计实现
├── led_control.h         # LED控制头文件
├── led_control.cpp       # LED控制实现
└── rescue_beacon.ino     # 主程序
```

### 核心模块说明

#### 1. 电源管理模块 (PowerManagement)
- 深度睡眠/轻度睡眠控制
- 定时器唤醒配置
- 电池/太阳能电压监测
- 外设电源管理

#### 2. GPS模块 (GPSModule)
- 串口通信管理
- NMEA协议解析（GGA、RMC、GSA、GSV）
- 坐标格式转换
- 低功耗模式配置

#### 3. LoRa模块 (LoRaModule)
- SPI通信
- 射频参数配置（频率、扩频因子、带宽、编码率）
- 数据包发送
- 低功耗控制

#### 4. 加速度计模块 (Accelerometer)
- I2C通信
- 加速度/陀螺仪数据读取
- 运动检测算法
- 静止计时
- 传感器校准

#### 5. LED控制模块 (LEDControl)
- PWM亮度控制
- 多种闪烁模式
- SOS摩尔斯码
- 紧急爆闪

## 配置参数

可在 `config.h` 中修改以下参数：

### 低功耗配置
```cpp
#define NORMAL_SLEEP_INTERVAL 300      // 正常模式睡眠5分钟
#define EMERGENCY_SLEEP_INTERVAL 120   // 紧急模式睡眠2分钟
#define STATIONARY_THRESHOLD 1800      // 静止30分钟触发紧急模式
```

### LoRa配置
```cpp
#define LORA_FREQUENCY 433.0           // 工作频率
#define LORA_SPREADING_FACTOR 12       // 扩频因子（越大传输越远）
#define LORA_BANDWIDTH 125E3           // 带宽
#define LORA_CODING_RATE 8              // 编码率
#define LORA_POWER 20                   // 发射功率（dBm）
```

### 运动检测配置
```cpp
#define MOTION_THRESHOLD 50             // 运动检测阈值（mg）
```

## LoRa数据包格式

```cpp
struct LoRaPacket {
  char device_id[32];      // 设备ID
  char type;               // 数据包类型：'N'-正常，'S'-SOS
  float latitude;          // 纬度
  float longitude;         // 经度
  float altitude;          // 海拔（米）
  float speed;             // 速度（公里/小时）
  uint8_t satellites;      // 卫星数量
  uint32_t timestamp;      // Unix时间戳
  uint16_t battery_voltage; // 电池电压（mV）
  uint8_t checksum;        // 校验和
};
```

## 编译和上传

### 开发环境
- Arduino IDE 或 PlatformIO
- ESP32 Arduino Core

### 依赖库
- Wire库（I2C）
- SPI库
- HardwareSerial库

### 上传步骤
1. 打开 `rescue_beacon.ino`
2. 选择正确的ESP32开发板
3. 选择正确的串口
4. 编译并上传

## 使用说明

### 首次使用
1. 连接所有硬件组件
2. 上传固件
3. 打开串口监视器（115200波特率）
4. 观察初始化过程
5. 等待GPS定位（首次可能需要几分钟）

### 正常运行
- 系统会自动进入正常模式
- 每5分钟获取一次GPS并发送LoRa数据包
- LED在启动时慢闪，正常运行时关闭

### 紧急模式触发
- 系统静止超过30分钟自动触发
- LED开始高频爆闪
- 每2分钟发送一次SOS数据包
- 移动设备可自动退出紧急模式

## 低功耗优化建议

1. **使用深度睡眠**：当前演示版本保持运行，实际应用中应启用深度睡眠
2. **GPS功耗优化**：只在需要时开启GPS，获取定位后立即关闭
3. **LoRa功耗优化**：发送完成后立即进入睡眠模式
4. **关闭不需要的外设**：WiFi、蓝牙等在不需要时关闭
5. **使用低功耗传感器**：选择支持低功耗模式的传感器

## 接收机开发

为了接收救援信标的信号，需要开发对应的LoRa接收机：
- 使用相同的LoRa模块和参数配置
- 解析LoRaPacket数据包
- 显示位置信息
- 触发警报

## 注意事项

1. **GPS定位时间**：首次定位可能需要较长时间，请确保在开阔地带
2. **LoRa传输距离**：实际传输距离受环境影响，开阔地带可达5公里
3. **电池寿命**：低功耗模式下可运行数周，具体取决于电池容量
4. **太阳能充电**：确保太阳能电池板朝向正确，以便有效充电
5. **防水设计**：户外使用时需要做好防水处理

## 许可证

本项目采用MIT许可证，详见LICENSE文件。

## 贡献

欢迎提交Issue和Pull Request来改进这个项目。