#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "SMS_STS.hh"
#include "IMU901.h"
#include "PID_Algorithm.h"
#include "../FaceProtocol/UartByteStreamEspIdf.h"
#include "../FT_Lib/UartTransport.hh"
#include "neck_pose_lut.h"
#include "sdkconfig.h"

/**
 * @brief 三轴颈部控制器：Yaw 使用舵机编码器，Pitch/Roll 使用 IMU901 姿态角。
 *
 * 该类封装了舵机总线、IMU、PID 调参以及 FreeRTOS 任务循环，提供线程安全的姿态目标设置、
 * 当前姿态读取与控制开关接口，可直接嵌入上层应用执行自动脚本或实时指令。
 */
class INT_Neck_Control
{
public:
    /**
     * @brief 单个舵机通道的标定参数。
     */
    struct ServoChannel
    {
        uint8_t id = 1;          ///< 舵机 ID。
        int min_ticks = 1365;    ///< 机械下限脉冲。
        int max_ticks = 2730;    ///< 机械上限脉冲。
        int center_ticks = 2048; ///< 中心位置脉冲。
    };

    /**
     * @brief 某轴 PID 参数组。
     */
    struct AxisPidConfig
    {
        float kp = 3.0f;                 ///< 比例增益。
        float ki = 0.2f;                 ///< 积分增益。
        float kd = 0.05f;                ///< 微分增益。
        float derivative_tau = 0.005f;   ///< 微分一阶滤波时间常数。
        float anti_windup_gain = 0.050f; ///< 反积分饱和增益。
    };

    /**
     * @brief 舵机串口总线配置。
     */
    struct ServoBusConfig
    {
        uart_port_t port = UART_NUM_2; ///< 使用的 UART 端口。
                                       // 正点原子
#ifdef CONFIG_BOARD_TYPE_XIANGJIA_CHAT_WAVESHARE_P4_DEV_KIT
        gpio_num_t tx_pin = GPIO_NUM_5; ///< TX 引脚。
        gpio_num_t rx_pin = GPIO_NUM_4; ///< RX 引脚。
#else
        gpio_num_t tx_pin = GPIO_NUM_28; ///< TX 引脚。
        gpio_num_t rx_pin = GPIO_NUM_29; ///< RX 引脚。
#endif
        int baud_rate = 115200;    ///< 波特率。
        int rx_buffer = 512;       ///< UART 接收缓冲。
        int tx_buffer = 512;       ///< UART 发送缓冲。
        int write_timeout_ms = 20; ///< 写超时时间。
        int read_timeout_ms = 20;  ///< 读超时时间。
    };

    /**
     * @brief 姿态表示（单位：度）。
     */
    struct Pose
    {
        float yaw_deg = 0.0f;   ///< 偏航角。
        float pitch_deg = 0.0f; ///< 俯仰角。
        float roll_deg = 0.0f;  ///< 横滚角。
    };

    /**
     * @brief 控制器整体配置。
     */
    struct Config
    {
        uint16_t loop_period_ms = 10;                               ///< 控制周期（ms）。
        ServoChannel yaw_channel{1, 1365, 2730, 2048};              ///< 偏航舵机标定。
        ServoChannel pitch_left{2, 1550, 2500, 2025};               ///< 左俯仰舵机标定。
        ServoChannel pitch_right{3, 1550, 2500, 2025};              ///< 右俯仰舵机标定。
        AxisPidConfig pitch_pid{0.50f, 0.01f, 0.01f, 0.00f, 0.00f}; ///< 俯仰 PID。
        AxisPidConfig roll_pid{0.50f, 0.01f, 0.01f, 0.00f, 0.00f};  ///< 横滚 PID。
        ServoBusConfig servo_bus;                                   ///< 舵机总线配置。
        UartByteStreamEspIdf::Config imu_uart{                      ///< IMU 串口配置。
                                              .port = UART_NUM_4,
#ifdef CONFIG_BOARD_TYPE_XIANGJIA_CHAT_WAVESHARE_P4_DEV_KIT
                                              .tx_io = GPIO_NUM_21,
                                              .rx_io = GPIO_NUM_20,
#else

                                              .tx_io = 17,
                                              .rx_io = 20,
#endif
                                              .baud = 115200,
                                              .rx_buffer_size = 2048,
                                              .tx_buffer_size = 1024,
                                              .task_name = "imu_uart_rx",
                                              .task_stack = 4096,
                                              .task_prio = 8};
        uint32_t imu_timeout_ms = 200;                           ///< IMU 接收超时。
        uint16_t servo_speed = 500;                              ///< 舵机速度参数。
        uint8_t servo_acc = 30;                                  ///< 舵机加速度参数。
        uint16_t max_servo_diff = 475;                           ///< pitch/roll 双舵机允许的差值。
        float yaw_counts_per_deg = 1365.0f / 120.0f;             ///< 偏航角-脉冲换算（直接透传给舵机内部闭环）。
        Pose home_pose{};                                        ///< 上电复位姿态。
        float yaw_deadband_deg = 0.6f;                           ///< 偏航死区，用于抑制微振。
        float roll_offset_deg = 180.0f;                          ///< 横滚基准偏移。
        float roll_deadband_deg = 0.8f;                          ///< 横滚死区。
        const char *pose_lut_path = "/sdcard/neck/pose_lut.bin"; ///< 前馈查表文件。
        bool enable_pose_lut = true;                             ///< 是否尝试加载查表。
        // 前馈门控参数：大幅目标变更时优先查表快速对位，达标后再启用 PID 微调。
        bool ff_enable = true;             ///< 启用查表+PID 两阶段。
        float ff_trigger_delta_deg = 3.0f; ///< 触发前馈的目标-测量角度差阈值（任一轴超过即触发）。
        int ff_reach_window_ticks = 10;    ///< 判定“已到表中目标”的舵机位置窗口（ticks）。
        uint32_t ff_timeout_ms = 800;      ///< 前馈阶段最大持续时间，超时则回退到 PID。
    };

public:
    /**
     * @brief 通过给定周期创建控制器实例。
     * @param dt 控制周期（ms）。
     */
    explicit INT_Neck_Control(uint16_t dt = 10);
    ~INT_Neck_Control();

    /**
     * @brief 使用默认配置初始化（主要用于简单场景或快速测试）。
     */
    void init();
    /**
     * @brief 使用自定义配置初始化。
     * @param config 预设的硬件/参数配置。
     * @return ESP_OK 表示成功。
     */
    esp_err_t init(const Config &config);

    /**
     * @brief 一次性设置三个角度目标。
     * @param pose_deg 以度为单位的目标姿态。
     */
    void setTargetPose(const Pose &pose_deg);
    /**
     * @brief 单独设定偏航目标。
     * @param yaw_deg 偏航角（度）。
     */
    void setYawTarget(float yaw_deg);
    /**
     * @brief 单独设定俯仰目标。
     * @param pitch_deg 俯仰角（度）。
     */
    void setPitchTarget(float pitch_deg);
    /**
     * @brief 单独设定横滚目标。
     * @param roll_deg 横滚角（度）。
     */
    void setRollTarget(float roll_deg);
    /**
     * @brief 设定舵机移动速度（1~1000，对应舵机寄存器单位）。
     *        可在运行时调用，用于调节整体响应快慢。
     */
    void setServoSpeed(uint16_t speed);
    /**
     * @brief 读取 2/3 号舵机当前的指令 tick（非实时编码器）。
     * @return true 表示存在有效数值。
     */
    bool getServoTicksSnapshot(int &servo2_ticks, int &servo3_ticks) const;

    /**
     * @brief 获取当前的目标姿态（线程安全）。
     * @return 目标姿态（度）。
     */
    Pose getTargetPose() const;
    /**
     * @brief 获取当前测得的姿态。
     * @return 传感器/舵机融合后的姿态（度）。
     */
    Pose getCurrentPose() const;

    /**
     * @brief 启用/禁用控制输出。
     * @param enable false 时仅更新姿态，不发控制指令。
     */
    void enableControl(bool enable);
    /**
     * @brief 控制任务是否完成自检并进入运行状态。
     */
    bool isReady() const { return controller_ready_.load(); }
    /**
     * @brief 查表是否已成功加载。
     */
    bool hasPoseLookup() const { return pose_lut_loaded_; }
    const NeckPoseLookupTable &poseLookup() const { return pose_lut_; }

private:
    /**
     * @brief FreeRTOS 控制任务主体。
     */
    void loop();
    /**
     * @brief 初始化舵机总线与扭矩。
     */
    esp_err_t configureServoBus();
    /**
     * @brief 初始化 IMU901 传感器。
     */
    esp_err_t configureImu();
    /**
     * @brief 根据配置刷新 PID 对象。
     */
    void configurePids();
    /**
     * @brief 读取当前姿态并将舵机置于 home 位。
     */
    void homeAxes();
    /**
     * @brief 将最新姿态写入共享结构。
     */
    void updateCurrentPose(float yaw_deg, float pitch_deg, float roll_deg);
    /**
     * @brief 线程安全地复制目标姿态。
     */
    Pose copyTargetPose() const;
    /**
     * @brief 计算 PID 输出并发送增量命令。
     */
    void computeAndSendCommands(const Pose &target_pose, const IMU901::AttitudeData &att, int yaw_ticks);
    /**
     * @brief 将姿态目标裁剪到安全区间。
     */
    Pose clampPose(const Pose &pose) const;
    /**
     * @brief 向俯仰/横滚舵机批量写命令。
     */
    void writePitchRollServos(int servo2_ticks, int servo3_ticks);
    /**
     * @brief 给任意舵机下发位置指令。
     */
    void commandServo(int id, int position_ticks);
    /**
     * @brief 读取舵机当前脉冲位置。
     */
    int readServoPosition(uint8_t id);
    /**
     * @brief 将脉冲计数换算成偏航角度。
     */
    float ticksToYawDeg(int ticks) const;
    /**
     * @brief 将角度包络到 [-180, 180) 区间。
     */
    float wrapTo180(float angle_deg) const;
    /**
     * @brief 浮点裁剪工具。
     */
    float clampf(float value, float lo, float hi) const;
    /**
     * @brief 加锁工具函数，统一处理空指针。
     */
    bool lockNeckMutex(TickType_t timeout = portMAX_DELAY) const;
    /**
     * @brief 解锁互斥量。
     */
    void unlockNeckMutex() const;
    void loadPoseLookup();

private:
    enum class ControlPhase : uint8_t
    {
        PID = 0,
        FF_Slew = 1
    };
    struct FfState
    {
        int target2_ticks = 0;
        int target3_ticks = 0;
        TickType_t deadline = 0;
    };

    SemaphoreHandle_t neck_mutex_ = nullptr;          ///< 保护姿态/目标的互斥量。
    TaskHandle_t taskHandle_ = nullptr;               ///< 控制任务句柄。
    bool servo_uart_installed_ = false;               ///< UART 驱动是否已装载。
    std::unique_ptr<SMS_STS_Driver> servo_interface_; ///< 舵机驱动实例。
    std::unique_ptr<IMU901> imu_sensor_;              ///< IMU901 传感器。
    Config config_{};                                 ///< 当前配置快照。
    PID pitch_pid_{};                                 ///< 俯仰 PID。
    PID roll_pid_{};                                  ///< 横滚 PID。
    Pose target_pose_deg_{};                          ///< 目标姿态。
    Pose current_pose_deg_{};                         ///< 最新测量姿态。
    std::atomic<bool> controller_ready_{false};       ///< 控制任务是否准备就绪。
    std::atomic<bool> control_enabled_{true};         ///< 是否允许输出。
    std::atomic<uint16_t> servo_speed_{500};          ///< 当前舵机速度命令。
    uint16_t dt_ms_ = 10;                             ///< 默认周期。
    std::atomic<int> last_servo1_ticks_{2048};        ///< 最近一次偏航舵机位置。
    std::atomic<int> last_servo2_ticks_{2025};        ///< 左俯仰舵机位置。
    std::atomic<int> last_servo3_ticks_{2025};        ///< 右俯仰舵机位置。
    std::string pose_lut_path_{};                     ///< 查表文件路径。
    NeckPoseLookupTable pose_lut_{};                  ///< 姿态查表对象。
    bool pose_lut_loaded_ = false;                    ///< 查表是否可用。
    ControlPhase control_phase_ = ControlPhase::PID;  ///< 当前控制阶段。
    FfState ff_state_{};                              ///< 前馈阶段的目标与时限。
};
