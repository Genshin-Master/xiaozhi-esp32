// IMU901.h — 单一定义的头文件，包含中文注释的常量、枚举与数据结构
#pragma once

#include <cstdint>
#include <cstddef>
#include <vector>
#include <functional>
#include <string>
#include <mutex>
#include <memory>
#include <atomic>
#include <type_traits>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include "../face/FaceProtocol/ByteStream.h"

#define IMU901_SENSTA_RECEIVE_EVENT (1 << 0)                 // 传感器校准状态（SENSTA，寄存器 0x02）读回
#define IMU901_GYRO_FULL_SCALE_RANGE_RECEIVE_EVENT (1 << 1)  // 陀螺仪满量程（GYROFSR，寄存器 0x03）读回或写回确认
#define IMU901_ACCEL_FULL_SCALE_RANGE_RECEIVE_EVENT (1 << 2) // 加速度计满量程（ACCFSR，寄存器 0x04）读回或写回确认
#define IMU901_GYRO_BW_RECEIVE_EVENT (1 << 3)                // 陀螺仪带宽（GYROBW，寄存器 0x05）读回/写回
#define IMU901_ACCEL_BW_RECEIVE_EVENT (1 << 4)               // 加速度计带宽（ACCBW，寄存器 0x06）读回/写回
#define IMU901_BAUD_RECEIVE_EVENT (1 << 5)                   // UART 波特率（BAUD，寄存器 0x07）读回/写回
#define IMU901_RETURNSET_RECEIVE_EVENT (1 << 6)              // 回传内容使能（RETURNSET，寄存器 0x08）读回/写回
#define IMU901_RETURNRATE_RECEIVE_EVENT (1 << 7)             // 回传速率（RETURNRATE，寄存器 0x0A）读回/写回
#define IMU901_ALG_RECEIVE_EVENT (1 << 8)                    // 算法选择（ALG，寄存器 0x0B）读回/写回
#define IMU901_ASM_RECEIVE_EVENT (1 << 9)                    // 安装方向（ASM，寄存器 0x0C）读回/写回
#define IMU901_GAUCAL_RECEIVE_EVENT (1 << 10)                // 陀螺仪自校准开关（GAUCAL，寄存器 0x0D）读回/写回
#define IMU901_LED_STATE_RECEIVE_EVENT (1 << 11)             // LED 状态（LEDOFF，寄存器 0x0F）读回或写回确认
// 合并端口模式事件位为一个，以节省 EventGroup bit 位（D0..D3 的读回/写回确认都设置此位）
#define IMU901_PORT_MODE_RECEIVE_EVENT (1 << 12) // 端口模式（D0MODE..D3MODE，寄存器 0x10..0x13）读回或写回确认
// 将 BAUCAL 事件位调整到可用范围（< 24 位）；原定义 (1<<25) 会触发 FreeRTOS 断言
#define IMU901_BAUCAL_RECEIVE_EVENT (1 << 13)             // 气压计自校准开关（BAUCAL，寄存器 0x0E）读回/写回
#define IMU901_PORT_D1_PWM_PULSE_RECEIVE_EVENT (1 << 14)  // 端口 D1 PWM 脉宽（D1PULSE，寄存器 0x16）读回或写回确认
#define IMU901_PORT_D3_PWM_PULSE_RECEIVE_EVENT (1 << 15)  // 端口 D3 PWM 脉宽（D3PULSE，寄存器 0x1A）读回或写回确认
#define IMU901_PORT_D1_PWM_PERIOD_RECEIVE_EVENT (1 << 16) // 端口 D1 PWM 周期（D1PERIOD，寄存器 0x1F）读回或写回确认
#define IMU901_PORT_D3_PWM_PERIOD_RECEIVE_EVENT (1 << 17) // 端口 D3 PWM 周期（D3PERIOD，寄存器 0x23）读回或写回确认
#define IMU901_ATTITUDE_DATA_RECEIVE_EVENT (1 << 20)      // 主动上报：姿态角数据（UPLOAD ID 0x01）收到事件
#define IMU901_QUAT_DATA_RECEIVE_EVENT (1 << 21)          // 主动上报：四元数数据（UPLOAD ID 0x02）收到事件
#define IMU901_GYRO_ACCE_DATA_RECEIVE_EVENT (1 << 22)     // 主动上报：陀螺仪与加速度计数据（UPLOAD ID 0x03）收到事件
#define IMU901_MAGNETOMETER_DATA_RECEIVE_EVENT (1 << 23)  // 主动上报：磁力计数据（UPLOAD ID 0x04）收到事件
// 注意：EventGroup 仅支持低 24 位，避免使用 1<<24 及以上；将 BARO 事件位放到 1<<19
#define IMU901_BAROMETER_DATA_RECEIVE_EVENT (1 << 19) // 主动上报：气压计数据（UPLOAD ID 0x05）收到事件

// 主动上传帧位掩码
#define IMU901_UPLOAD_ATTITUDE_BIT (1 << 0)     // 姿态角数据
#define IMU901_UPLOAD_QUAT_BIT (1 << 1)         // 四元数数据
#define IMU901_UPLOAD_GYRO_ACCE_BIT (1 << 2)    // 陀螺仪与加速度计数据
#define IMU901_UPLOAD_MAGNETOMETER_BIT (1 << 3) // 磁力计数据
#define IMU901_UPLOAD_BAROMETER_BIT (1 << 4)    // 气压计数据
#define IMU901_UPLOAD_PORT_BIT (1 << 5)         // 端口/IO 数据
#define IMU901_UPLOAD_ANO_TC_BIT (1 << 6)       // 匿名科创站数据

/**
 * @file IMU901.h
 * @brief ATK-MS901M/IMU901 的 C++ 事件驱动驱动头文件（由 atk_ms901m.c 移植）
 *
 * 本文件以 C++ 风格重新定义了与原始 C 头 `atk_ms901m.h` 等价的常量、
 * 枚举和数据结构，并声明了使用 `IByteStream` 的事件驱动解析器类
 * `IMU901`。所有数据结构与原 C 定义语义保持一致，注释均为中文说明。
 */

class IMU901
{
public:
    using Handler = std::function<void(const std::vector<uint8_t> &payload)>;

    // 最大数据长度（与原 C 宏 ATK_MS901M_FRAME_DAT_MAX_SIZE 对应）
    static constexpr size_t FRAME_DAT_MAX_SIZE = 28;

    // 主动上传帧 ID（传感器主动上报的帧类型）
    enum class UploadFrameId : uint8_t
    {
        ATTITUDE = 0x01,  /* 姿态角（roll/pitch/yaw） */
        QUAT = 0x02,      /* 四元数 */
        GYRO_ACCE = 0x03, /* 陀螺仪与加速度计数据 */
        MAG = 0x04,       /* 磁力计 */
        BARO = 0x05,      /* 气压计 */
        PORT = 0x06       /* 端口/IO 数据 */
    };

    // 应答 / 寄存器帧 ID（设备对寄存器读写或配置的响应/命令 ID）
    enum class RegFrameId : uint8_t
    {
        REG_SAVE = 0x00,       /* ( W) 保存当前配置到 Flash */
        REG_SENCAL = 0x01,     /* ( W) 设置传感器校准 */
        REG_SENSTA = 0x02,     /* (R ) 读取传感器校准状态 */
        REG_GYROFSR = 0x03,    /* (R/W) 设置陀螺仪量程 */
        REG_ACCFSR = 0x04,     /* (R/W) 设置加速度计量程 */
        REG_GYROBW = 0x05,     /* (R/W) 设置陀螺仪带宽 */
        REG_ACCBW = 0x06,      /* (R/W) 设置加速度计带宽 */
        REG_BAUD = 0x07,       /* (R/W) 设置 UART 通讯波特率 */
        REG_RETURNSET = 0x08,  /* (R/W) 设置回传内容 */
        REG_RETURNSET2 = 0x09, /* (R/W) 设置回传内容2（保留） */
        REG_RETURNRATE = 0x0A, /* (R/W) 设置回传速率 */
        REG_ALG = 0x0B,        /* (R/W) 设置算法 */
        REG_ASM = 0x0C,        /* (R/W) 设置安装方向 */
        REG_GAUCAL = 0x0D,     /* (R/W) 设置陀螺仪自校准开关 */
        REG_BAUCAL = 0x0E,     /* (R/W) 设置气压计自校准开关 */
        REG_LEDOFF = 0x0F,     /* (R/W) 设置 LED 开关 */
        REG_D0MODE = 0x10,     /* (R/W) 设置端口 D0 模式 */
        REG_D1MODE = 0x11,     /* (R/W) 设置端口 D1 模式 */
        REG_D2MODE = 0x12,     /* (R/W) 设置端口 D2 模式 */
        REG_D3MODE = 0x13,     /* (R/W) 设置端口 D3 模式 */
        REG_D1PULSE = 0x16,    /* (R/W) 设置端口 D1 PWM 高电平脉宽 */
        REG_D3PULSE = 0x1A,    /* (R/W) 设置端口 D3 PWM 高电平脉宽 */
        REG_D1PERIOD = 0x1F,   /* (R/W) 设置端口 D1 PWM 周期 */
        REG_D3PERIOD = 0x23,   /* (R/W) 设置端口 D3 PWM 周期 */
        REG_RESET = 0x7F       /* ( W) 恢复默认设置 */
    };

    // 帧类型（上报 / 应答 标识）
    enum class FrameIdType : uint8_t
    {
        UPLOAD = 0, /* 设备主动上报帧 */
        ACK = 1     /* 设备对命令/寄存器操作的应答帧 */
    };

    /* --- 数据结构体（中文注释说明字段含义） --- */
    /**
     * 姿态角（单位：度）
     *  roll: 横滚角
     *  pitch: 俯仰角
     *  yaw: 偏航角（航向）
     */
    struct AttitudeData
    {
        float roll;
        float pitch;
        float yaw;
    };

    /**
     * 四元数表示（用于姿态表示与旋转计算）
     *  q0..q3: 四元数分量
     */
    struct QuaternionData
    {
        float q0;
        float q1;
        float q2;
        float q3;
    };

    /**
     * 陀螺仪数据
     *  raw: 原始整数读数（x,y,z）
     *  x,y,z: 标度或转换后的角速度数值（单位依设备配置，通常为 deg/s）
     */
    struct GyroData
    {
        struct Raw_t
        {
            int16_t x;
            int16_t y;
            int16_t z;
        } raw;
        float x;
        float y;
        float z;
    };

    /**
     * 加速度计数据
     *  raw: 原始整数读数（x,y,z）
     *  x,y,z: 标度或转换后的加速度数值（单位通常为 m/s^2 或 g）
     */
    struct AccelData
    {
        struct Raw_t
        {
            int16_t x;
            int16_t y;
            int16_t z;
        } raw;
        float x;
        float y;
        float z;
    };

    /**
     * 磁力计数据
     *  x,y,z: 磁力计三轴读数
     *  temperature: 温度（如果设备返回该字段）
     */
    struct MagnetometerData
    {
        int16_t x;
        int16_t y;
        int16_t z;
        float temperature;
    };

    /**
     * 气压计数据
     *  pressure: 气压值（单位与设备定义一致，通常为 Pa）
     *  altitude: 计算或返回的高度（米）
     *  temperature: 温度（摄氏度）
     */
    struct BarometerData
    {
        int32_t pressure;
        int32_t altitude;
        float temperature;
    };

    // 确保下面将用于 std::atomic<T> 的聚合类型是 trivially copyable
    static_assert(std::is_trivially_copyable_v<AttitudeData>, "AttitudeData must be trivially copyable to use std::atomic");
    static_assert(std::is_trivially_copyable_v<QuaternionData>, "QuaternionData must be trivially copyable to use std::atomic");
    static_assert(std::is_trivially_copyable_v<GyroData>, "GyroData must be trivially copyable to use std::atomic");
    static_assert(std::is_trivially_copyable_v<AccelData>, "AccelData must be trivially copyable to use std::atomic");
    static_assert(std::is_trivially_copyable_v<MagnetometerData>, "MagnetometerData must be trivially copyable to use std::atomic");
    static_assert(std::is_trivially_copyable_v<BarometerData>, "BarometerData must be trivially copyable to use std::atomic");

    /**
     * 端口/IO 数据
     *  d0..d3: 四个通道的数值（ADC 或数字读数，依端口模式而定）
     */
    struct PortData
    {
        uint16_t d0;
        uint16_t d1;
        uint16_t d2;
        uint16_t d3;
    };

    /**
     * @brief GYRO满量程范围（FSR）枚举
     *
     */
    enum class GyroFsrRange : uint8_t
    {
        FSR_250DPS = 0x00,  /* 陀螺仪：250 度每秒 */
        FSR_500DPS = 0x01,  /* 陀螺仪：500 度每秒 */
        FSR_1000DPS = 0x02, /* 陀螺仪：1000 度每秒 */
        FSR_2000DPS = 0x03, /* 陀螺仪：2000 度每秒 */
    };

    /**
     * @brief ACC满量程范围（FSR）枚举
     *
     */
    enum class AccelFsrRange : uint8_t
    {
        FSR_2G = 0x00,  /* 加速度计：±2g */
        FSR_4G = 0x01,  /* 加速度计：±4g */
        FSR_8G = 0x02,  /* 加速度计：±8g */
        FSR_16G = 0x03, /* 加速度计：±16g */
    };

    /**
     * @brief 陀螺仪带宽枚举
     *
     */
    enum class GyroBandwidth : uint8_t
    {
        BW_176HZ = 0x00, /* 陀螺仪带宽：176Hz */
        BW_92HZ = 0x01,  /* 陀螺仪带宽：92Hz */
        BW_41HZ = 0x02,  /* 陀螺仪带宽：41Hz */
        BW_20HZ = 0x03,  /* 陀螺仪带宽：20Hz */
        BW_10HZ = 0x04,  /* 陀螺仪带宽：10Hz */
        BW_5HZ = 0x05,   /* 陀螺仪带宽：5Hz */
    };

    /**
     * @brief 加速度计带宽枚举
     *
     */
    enum class AccelBandwidth : uint8_t
    {
        BW_218HZ = 0x00, /* 加速度计带宽：218Hz */
        BW_99HZ = 0x01,  /* 加速度计带宽：99Hz */
        BW_44HZ = 0x02,  /* 加速度计带宽：44Hz */
        BW_21HZ = 0x03,  /* 加速度计带宽：21Hz */
        BW_10HZ = 0x04,  /* 加速度计带宽：10Hz */
        BW_5HZ = 0x05,   /* 加速度计带宽：5Hz */
    };
    /**
     * @brief 波特率枚举
     *
     */
    enum class BaudRate : uint8_t
    {
        BAUD_921600 = 0x00, /* 波特率：921600 bps */
        BAUD_460800 = 0x01, /* 波特率：460800 bps */
        BAUD_256000 = 0x02, /* 波特率：256000 bps */
        BAUD_230400 = 0x03, /* 波特率：230400 bps */
        BAUD_115200 = 0x04, /* 波特率：115200 bps */
        BAUD_57600 = 0x05,  /* 波特率：57600 bps */
        BAUD_38400 = 0x06,  /* 波特率：38400 bps */
        BAUD_19200 = 0x07,  /* 波特率：19200 bps */
        BAUD_9600 = 0x08,   /* 波特率：9600 bps */
        BAUD_4800 = 0x09,   /* 波特率：4800 bps */
        BAUD_2400 = 0x0A    /* 波特率：2400 bps */
    };

    /**
     * @brief 算法选择枚举
     *
     */
    enum class Algorithm : uint8_t
    {
        ALG_IMU6 = 0x00, /* 6轴 */
        ALG_IMU9 = 0x01, /* 9轴 */
    };

    /**
     * @brief 安装方向枚举
     *
     */
    enum class AssemblyDirection : uint8_t
    {
        ASM_HORIZONTAL = 0x00, /* 水平安装 */
        ASM_VERTICAL = 0x01,   /* 垂直安装 */
    };

    /**
     * @brief 校准类型
     * CALIBRATE_ACCEL: 加速度计校准
     * CALIBRATE_GYRO: 陀螺仪校准
     * CALIBRATE_MAG: 磁力计校准
     */
    enum class CalibrateType : uint8_t
    {
        CALIBRATE_ACCEL = 0x00, /* 加速度计校准 */
        CALIBRATE_MAG = 0x01,   /* 磁力计校准 */
        CALIBRATE_BARO = 0x02   /* 气压计0高度设定 */
    };

    /** LED 状态：注意设备原始定义中 0x00/0x01 的含义（保留原注释） */
    enum class LedState : uint8_t
    {
        ON = 0x00, /* ATK-MS901M: 0x00 表示 LED 灯关闭（原 C 头注释） */
        OFF = 0x01 /* ATK-MS901M: 0x01 表示 LED 灯打开（原 C 头注释） */
    };
    /** 端口标识：D0..D3 */
    enum class Port_t : uint8_t
    {
        D0 = 0x00, /* 端口 D0 */
        D1 = 0x01, /* 端口 D1 */
        D2 = 0x02, /* 端口 D2 */
        D3 = 0x03  /* 端口 D3 */
    };
    /** 端口模式（与原 C 定义对应）
     *  ANALOG_INPUT: 模拟输入
     *  INPUT: 数字输入
     *  OUTPUT_HIGH: 输出数字高电平
     *  OUTPUT_LOW: 输出数字低电平
     *  OUTPUT_PWM: 输出 PWM
     */
    enum class PortMode : uint8_t
    {
        ANALOG_INPUT = 0x00, /* 模拟输入 */
        INPUT = 0x01,        /* 数字输入 */
        OUTPUT_HIGH = 0x02,  /* 输出高电平 */
        OUTPUT_LOW = 0x03,   /* 输出低电平 */
        OUTPUT_PWM = 0x04    /* PWM 输出 */
    };
    /**
     * 统一使用长名枚举以避免命名冲突与歧义：
     *  - GyroFsrRange / AccelFsrRange
     *  - GyroBandwidth / AccelBandwidth
     *  - BaudRate
     *  - Algorithm / AssemblyDirection
     *  新增：ReturnRateRange / OnOffState（替换原短名枚举）
     */
    enum class ReturnRateRange : uint8_t
    {
        RATE_250HZ = 0x00, /* 回传速率：250Hz */
        RATE_200HZ = 0x01, /* 回传速率：200Hz */
        RATE_125HZ = 0x02, /* 回传速率：125Hz */
        RATE_100HZ = 0x03, /* 回传速率：100Hz */
        RATE_50HZ = 0x04,  /* 回传速率：50Hz */
        RATE_20HZ = 0x05,  /* 回传速率：20Hz */
        RATE_10HZ = 0x06,  /* 回传速率：10Hz */
        RATE_5HZ = 0x07,   /* 回传速率：5Hz */
        RATE_2HZ = 0x08,   /* 回传速率：2Hz */
        RATE_1HZ = 0x09    /* 回传速率：1Hz */
    };
    enum class BaroAutoCalState : uint8_t
    {
        OFF = 0x00,
        ON = 0x01
    };
    /** 通用错误码（对应原 C 宏）
     *  EOK: 无错误
     *  ERROR: 错误
     *  EINVAL: 参数错误
     *  ETIMEOUT: 超时
     */
    enum class ErrorCode : uint8_t
    {
        OK = 0,
        ERROR = 1,
        INVALID = 2,
        TIMEOUT = 3
    };

public:
    explicit IMU901(IByteStream &io, uint32_t timeout_ms = 200);
    // 拥有 I/O 的构造，IMU901 全权管理 I/O 生命周期
    explicit IMU901(std::unique_ptr<IByteStream> io, uint32_t timeout_ms = 200);
    ~IMU901();

    /**
     * 启动驱动：绑定底层 `IByteStream` 的字节到达回调，开始解析
     * 返回 true 表示绑定成功
     */
    ErrorCode start();
    /** 停止驱动并解绑回调 */
    void stop();

    /**
     * 注册主动上传帧的处理器：当解析到指定 upload `frame_id` 时按注册顺序调用对应 handler
     * 例如：`ATTITUDE/QUAT/GYRO_ACCE` 等上报帧
     */
    void upLoadOn(uint8_t frame_id, Handler h);
    /**
     * 注册应答/寄存器帧的处理器：当解析到指定 ack `frame_id`（如寄存器响应）时调用
     * 例如：寄存器读写的返回帧（REG_*）
     */
    void ACKOn(uint8_t frame_id, Handler h);

    /* ----- FSR (full-scale range) 访问器（线程安全） ----- */
    // 获取当前选中 FSR 的物理值（线程安全）

    // 操作函数-主动上报帧（按 upload id）
    AttitudeData getAttitudeData() const { return attitude_data_.load(); }
    QuaternionData getQuaternionData() const { return quaternion_data_.load(); }
    GyroData getGyroData() const { return gyro_data_.load(); }
    AccelData getAccelData() const { return accel_data_.load(); }
    MagnetometerData getMagnetometerData() const { return magnetometer_data_.load(); }
    BarometerData getBarometerData() const { return barometer_data_.load(); }

    /* ----- 寄存器操作 API（按寄存器号升序分组，每组按 read->set 顺序） ----- */
    // REG_SAVE (0x00)
    ErrorCode saveCurrentConfig();

    // REG_SENCAL (0x01)
    ErrorCode setIMUCalibration(CalibrateType type);

    // REG_SENSTA (0x02)
    ErrorCode readSensorCalibrationStatus(bool *ready);

    // REG_GYROFSR (0x03) / REG_ACCFSR (0x04)
    uint16_t currentGyroFsrValue() const { return gyro_fsr_table_[static_cast<size_t>(gyro_idx_.load())]; }
    uint8_t currentAccelFsrValue() const { return acc_fsr_table_[static_cast<size_t>(acc_idx_.load())]; }
    // 写接口：设置陀螺仪/加速度计满量程（同步，使用枚举）
    ErrorCode setGyroFsr(GyroFsrRange fsr);
    ErrorCode setAccelFsr(AccelFsrRange fsr);
    /**
     * @brief 异步请求读取陀螺仪满量程索引（发送读命令，不阻塞等待返回）
     *
     * 寄存器: REG_GYROFSR (0x03)
     * 函数仅发送读命令，实际读取结果由 ACK 回包的 handler 更新内部原子索引。
     * @return ErrorCode 写入底层 IO 成功返回 OK，否则返回 ERROR
     */
    ErrorCode requestGyroFsr();

    /**
     * @brief 异步请求读取加速度计满量程索引（发送读命令，不阻塞等待返回）
     *
     * 寄存器: REG_ACCFSR (0x04)
     * 函数仅发送读命令，实际读取结果由 ACK 回包的 handler 更新内部原子索引。
     * @return ErrorCode 写入底层 IO 成功返回 OK，否则返回 ERROR
     */
    ErrorCode requestAccelFsr();

    // REG_GYROBW (0x05)
    ErrorCode readGyroBandwidth(uint8_t *idx);
    uint8_t currentGyroBandwidthValue() const { return gyro_bw_table_[static_cast<size_t>(gyro_bw_idx_.load())]; }
    ErrorCode setGyroBandwidth(GyroBandwidth bw);

    // REG_ACCBW (0x06)
    ErrorCode readAccelBandwidth(uint8_t *idx);
    uint8_t currentAccelBandwidthValue() const { return acc_bw_table_[static_cast<size_t>(acc_bw_idx_.load())]; }
    ErrorCode setAccelBandwidth(AccelBandwidth bw);

    // REG_BAUD (0x07)
    ErrorCode readBaudIndex(uint8_t *idx);
    /**
     * @brief 返回当前波特率的物理值（单位：bps）
     * 使用 `baud_idx_` 索引 `baud_table_` 获得实际波特率数值
     */
    uint32_t currentBaudValue() const { return baud_table_[static_cast<size_t>(baud_idx_.load())]; }
    ErrorCode setBaudIndex(BaudRate idx);

    // REG_RETURNSET (0x08)
    ErrorCode readReturnSet(uint8_t *value);
    /**
     * @brief 返回当前回传设置字节（无需 IO，直接读取缓存）
     */
    uint8_t currentReturnSetValue() const { return returnset_value_.load(); }
    ErrorCode setReturnSet(uint8_t value);

    // REG_RETURNRATE (0x0A)
    ErrorCode readReturnRate(uint8_t *idx);
    /**
     * @brief 返回当前回传速率的物理值（单位：Hz）
     * 使用 `returnrate_idx_` 索引 `returnrate_table_` 获得实际发送频率
     */
    uint16_t currentReturnRateValue() const { return returnrate_table_[static_cast<size_t>(returnrate_idx_.load())]; }
    ErrorCode setReturnRate(ReturnRateRange idx);

    // REG_ALG (0x0B)
    ErrorCode readAlgIndex(uint8_t *idx);
    /**
     * @brief 返回当前算法索引对应的可读名称（无需 IO）
     * @return const char* 指向静态字符串表的只读名称
     */
    std::string currentAlgName() const
    {
        auto i = static_cast<size_t>(alg_idx_.load());
        return (i < sizeof(alg_name_table_) / sizeof(alg_name_table_[0])) ? std::string(alg_name_table_[i]) : std::string("UNKNOWN");
    }
    uint8_t currentAlgIndex() const { return alg_idx_.load(); }
    ErrorCode setAlgIndex(Algorithm idx);

    // REG_ASM (0x0C)
    ErrorCode readAsmIndex(uint8_t *idx);
    /**
     * @brief 返回当前安装方向索引对应的可读名称（无需 IO）
     * @return const char* 指向静态字符串表的只读名称
     */
    std::string currentAsmName() const
    {
        auto i = static_cast<size_t>(asm_idx_.load());
        return (i < sizeof(asm_name_table_) / sizeof(asm_name_table_[0])) ? std::string(asm_name_table_[i]) : std::string("UNKNOWN");
    }
    uint8_t currentAsmIndex() const { return asm_idx_.load(); }
    ErrorCode setAsmIndex(AssemblyDirection idx);

    // REG_GAUCAL (0x0D)
    ErrorCode readGyroAutoCal(uint8_t *state);
    ErrorCode setGyroAutoCal(BaroAutoCalState state);

    // REG_BAUCAL (0x0E)
    ErrorCode readBaroAutoCal(uint8_t *state);
    ErrorCode setBaroAutoCal(BaroAutoCalState state);

    // REG_LEDOFF (0x0F)
    LedState getLedState() const { return led_state_.load(); }
    ErrorCode setLedState(LedState state);

    // REG_D0MODE..REG_D3MODE (0x10..0x13)
    PortMode getPortMode(Port_t port) const;
    ErrorCode setPortMode(Port_t port, PortMode mode);

    // REG_D1PULSE/REG_D3PULSE (0x16/0x1A)
    uint16_t getPortD1PwmPulse() const { return port_d1_pwm_pulse_.load(); }
    uint16_t getPortD3PwmPulse() const { return port_d3_pwm_pulse_.load(); }
    ErrorCode setPortPwmPulse(Port_t port, uint16_t pulse);

    // REG_D1PERIOD/REG_D3PERIOD (0x1F/0x23)
    uint16_t getPortD1PwmPeriod() const { return port_d1_pwm_period_.load(); }
    uint16_t getPortD3PwmPeriod() const { return port_d3_pwm_period_.load(); }
    ErrorCode setPortPwmPeriod(Port_t port, uint16_t period);

private:
    // 字节到达回调（由 IByteStream 调用）
    void onBytes(const uint8_t *data, size_t len);
    // 重置解析器状态机到初始状态
    void resetParser();
    // 处理完整且校验通过的帧（head_h: 高字节，id: 帧 id，dat: 数据负载）
    void handleCompleteFrame(uint8_t head_h, uint8_t id, const std::vector<uint8_t> &dat);
    void ACKHandleRegister(void);
    void upLoadHandleRegister(void);

    /**
     * 发送寄存器读/写帧（接口不做重试；如果需要阻塞等待回复，可实现同步封装）
     */
    bool sendReadReg(uint8_t id);
    bool sendWriteReg(uint8_t id, const uint8_t *data, size_t len);

private:
    IByteStream &io_;
    // 当使用拥有构造时持有 I/O；否则为空
    std::unique_ptr<IByteStream> io_owned_{};

    // 等待事件组的超时（毫秒），可通过构造函数配置
    uint32_t timeout_ms_{200};

    std::mutex mutex_;
    EventGroupHandle_t event_group_handle_;
    struct Entry
    {
        uint8_t id;
        Handler h;
    };
    // 单独维护主动上传帧与应答帧的 handler 列表
    std::vector<Entry> upload_handlers_;
    std::vector<Entry> ack_handlers_;

    // 解析器状态机（参考原 atk_ms901m.c）
    enum class State
    {
        WAIT_HEAD_L,
        WAIT_HEAD_H,
        WAIT_ID,
        WAIT_LEN,
        WAIT_DAT,
        WAIT_SUM
    };
    State st_ = State::WAIT_HEAD_L;
    uint8_t frame_head_l_ = 0;
    uint8_t frame_head_h_ = 0;
    uint8_t frame_id_ = 0;
    uint8_t frame_len_ = 0;
    std::vector<uint8_t> frame_dat_;
    uint8_t frame_checksum_ = 0;
    size_t dat_index_ = 0;

    /* ----- 私有：FSR 表与当前索引（由类封装，线程安全） ----- */
    // 陀螺仪 FSR 表（单位：dps）
    static const uint16_t gyro_fsr_table_[4];
    // 加速度计 FSR 表（单位：G）
    static const uint8_t acc_fsr_table_[4];
    // 陀螺仪带宽表（单位：手册没说，大概是Hz）
    static const uint8_t gyro_bw_table_[6];
    // 加速度计带宽表（单位：Hz）
    static const uint8_t acc_bw_table_[6];
    // UART 波特率映射表（索引 -> bps）
    static const uint32_t baud_table_[11];
    // 回传速率映射表（索引 -> Hz）
    static const uint16_t returnrate_table_[10];
    // 算法索引名称表（索引 -> 可读名称）
    static const char *alg_name_table_[2];
    // 安装方向索引名称表（索引 -> 可读名称）
    static const char *asm_name_table_[2];
    // 使用原子索引替代 mutex 保护的复合结构，读写为无锁原子操作
    std::atomic<uint8_t> gyro_idx_{0};
    std::atomic<uint8_t> acc_idx_{0};
    std::atomic<LedState> led_state_{LedState::OFF};
    std::atomic<PortMode> port_d0_mode_{PortMode::ANALOG_INPUT};
    std::atomic<PortMode> port_d1_mode_{PortMode::ANALOG_INPUT};
    std::atomic<PortMode> port_d2_mode_{PortMode::ANALOG_INPUT};
    std::atomic<PortMode> port_d3_mode_{PortMode::ANALOG_INPUT};
    std::atomic<uint16_t> port_d1_pwm_pulse_{0};  // D1 PWM 脉宽(ns)
    std::atomic<uint16_t> port_d3_pwm_pulse_{0};  // D3 PWM 脉宽(ns)
    std::atomic<uint16_t> port_d1_pwm_period_{0}; // D1 PWM 周期(ns)
    std::atomic<uint16_t> port_d3_pwm_period_{0}; // D3 PWM 周期(ns)
    // 额外寄存器状态备份（由 ACK 回包填充）
    std::atomic<uint8_t> gyro_bw_idx_{0}; // 陀螺仪带宽索引
    std::atomic<uint8_t> acc_bw_idx_{0};  // 加速度计带宽索引
    std::atomic<uint8_t> baud_idx_{0};    // 波特率索引
    std::atomic<uint8_t> returnset_value_{0};
    std::atomic<uint8_t> returnrate_idx_{0};
    std::atomic<uint8_t> alg_idx_{0};
    std::atomic<uint8_t> asm_idx_{0};
    std::atomic<uint8_t> gauc_al_{0};                                                     // 陀螺仪自校准开关
    std::atomic<uint8_t> bauc_al_{0};                                                     // 气压计自校准开关
    std::atomic<uint8_t> sensta_status_{0};                                               // 传感器校准状态位掩码
    std::atomic<AttitudeData> attitude_data_{AttitudeData{0.0f, 0.0f, 0.0f}};             // 姿态角数据(roll, pitch, yaw)(单位：度)
    std::atomic<QuaternionData> quaternion_data_{QuaternionData{1.0f, 0.0f, 0.0f, 0.0f}}; // 四元数数据(w, x, y, z)
    std::atomic<GyroData> gyro_data_{GyroData{{0, 0, 0}, 0.0f, 0.0f, 0.0f}};              // 陀螺仪数据(raw, x, y, z)(单位：deg/s)
    std::atomic<AccelData> accel_data_{AccelData{{0, 0, 0}, 0.0f, 0.0f, 0.0f}};           // 加速度计数据(raw, x, y, z)(单位：g)
    std::atomic<MagnetometerData> magnetometer_data_{MagnetometerData{0, 0, 0, 0.0f}};    // 磁力计数据(x,y,z,温度)
    std::atomic<BarometerData> barometer_data_{BarometerData{0, 0, 0.0f}};                // 气压计数据(气压(Pa), 高度(m), 温度(°C))
};
