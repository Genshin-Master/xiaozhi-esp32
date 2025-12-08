#include "INT_Neck_Control.h"

#include <algorithm>
#include <cmath>
#include "esp_check.h"
#include "esp_log.h"

namespace
{
    constexpr const char *TAG = "INT_Neck_Control";
    constexpr uint16_t kMinServoSpeed = 1;
    constexpr uint16_t kMaxServoSpeed = 1000;
    constexpr float kYawMinDeg = -60.0f;
    constexpr float kYawMaxDeg = 60.0f;
    constexpr float kPitchMinDeg = -25.0f;
    constexpr float kPitchMaxDeg = 25.0f;
    constexpr float kRollMinDeg = -18.0f;
    constexpr float kRollMaxDeg = 18.0f;

    inline int clampInt(int value, int lo, int hi)
    {
        if (value < lo)
            return lo;
        if (value > hi)
            return hi;
        return value;
    }
}

/**
 * @brief 构造函数，保存控制周期。
 */
INT_Neck_Control::INT_Neck_Control(uint16_t dt)
    : dt_ms_(dt ? dt : 10)
{
}

/**
 * @brief 析构函数，负责释放任务、IMU 与 UART 资源。
 */
INT_Neck_Control::~INT_Neck_Control()
{
    if (taskHandle_)
    {
        vTaskDelete(taskHandle_);
        taskHandle_ = nullptr;
    }

    if (imu_sensor_)
    {
        imu_sensor_->stop();
        imu_sensor_.reset();
    }

    servo_interface_.reset();

    if (servo_uart_installed_)
    {
        uart_driver_delete(config_.servo_bus.port);
        servo_uart_installed_ = false;
    }

    if (neck_mutex_)
    {
        vSemaphoreDelete(neck_mutex_);
        neck_mutex_ = nullptr;
    }
}

/**
 * @brief 使用默认配置进行初始化。
 */
void INT_Neck_Control::init()
{
    Config cfg;
    cfg.loop_period_ms = dt_ms_;
    esp_err_t err = init(cfg);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize neck control: %s", esp_err_to_name(err));
    }
}

/**
 * @brief 使用自定义配置进行初始化，创建控制任务。
 */
esp_err_t INT_Neck_Control::init(const Config &config)
{
    if (taskHandle_)
    {
        ESP_LOGW(TAG, "Neck control already initialized");
        return ESP_ERR_INVALID_STATE;
    }

    config_ = config;
    if (config_.loop_period_ms == 0)
        config_.loop_period_ms = dt_ms_;
    dt_ms_ = config_.loop_period_ms;

    pose_lut_path_ = (config_.pose_lut_path && config_.pose_lut_path[0] != '\0') ? config_.pose_lut_path : std::string{};
    pose_lut_loaded_ = false;

    uint16_t bounded_speed = std::min<uint16_t>(kMaxServoSpeed, std::max<uint16_t>(kMinServoSpeed, config_.servo_speed));
    servo_speed_.store(bounded_speed);
    config_.servo_speed = bounded_speed;

    if (!neck_mutex_)
    {
        neck_mutex_ = xSemaphoreCreateMutex();
        if (!neck_mutex_)
        {
            return ESP_ERR_NO_MEM;
        }
    }

    ESP_RETURN_ON_ERROR(configureServoBus(), TAG, "Failed to configure servo bus");
    ESP_RETURN_ON_ERROR(configureImu(), TAG, "Failed to configure IMU");
    loadPoseLookup();

    configurePids();
    target_pose_deg_ = clampPose(config_.home_pose);
    current_pose_deg_ = config_.home_pose;
    controller_ready_.store(false);

    BaseType_t created = xTaskCreate(
        [](void *ctx)
        {
            static_cast<INT_Neck_Control *>(ctx)->loop();
        },
        "neck_ctrl",
        4096,
        this,
        9,
        &taskHandle_);

    if (created != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create neck control task");
        taskHandle_ = nullptr;
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Neck control initialized (period=%u ms)", config_.loop_period_ms);
    return ESP_OK;
}

/**
 * @brief 线程安全地设置新的姿态目标。
 */
void INT_Neck_Control::setTargetPose(const Pose &pose_deg)
{
    Pose bounded = clampPose(pose_deg);
    if (!neck_mutex_)
    {
        target_pose_deg_ = bounded;
        return;
    }

    if (!lockNeckMutex())
    {
        ESP_LOGE(TAG, "Failed to lock neck mutex in setTargetPose");
        return;
    }

    target_pose_deg_ = bounded;
    unlockNeckMutex();
}

/**
 * @brief 设置偏航目标，内部复用 setTargetPose。
 */
void INT_Neck_Control::setYawTarget(float yaw_deg)
{
    Pose pose = getTargetPose();
    pose.yaw_deg = yaw_deg;
    setTargetPose(pose);
}

void INT_Neck_Control::setPitchTarget(float pitch_deg)
{
    Pose pose = getTargetPose();
    pose.pitch_deg = pitch_deg;
    setTargetPose(pose);
}

void INT_Neck_Control::setRollTarget(float roll_deg)
{
    Pose pose = getTargetPose();
    pose.roll_deg = roll_deg;
    setTargetPose(pose);
}

void INT_Neck_Control::setServoSpeed(uint16_t speed)
{
    uint16_t bounded = std::min<uint16_t>(kMaxServoSpeed, std::max<uint16_t>(kMinServoSpeed, speed));
    servo_speed_.store(bounded);
    config_.servo_speed = bounded;
}

bool INT_Neck_Control::getServoTicksSnapshot(int &servo2_ticks, int &servo3_ticks) const
{
    servo2_ticks = last_servo2_ticks_.load();
    servo3_ticks = last_servo3_ticks_.load();
    return servo2_ticks > 0 && servo3_ticks > 0;
}

/**
 * @brief 获取目标姿态（线程安全）。
 */
INT_Neck_Control::Pose INT_Neck_Control::getTargetPose() const
{
    if (!neck_mutex_)
    {
        return target_pose_deg_;
    }

    if (!lockNeckMutex())
    {
        ESP_LOGE(TAG, "Failed to lock neck mutex in getTargetPose");
        return target_pose_deg_;
    }

    Pose pose = target_pose_deg_;
    unlockNeckMutex();
    return pose;
}

/**
 * @brief 获取当前姿态（由实时控制循环更新）。
 */
INT_Neck_Control::Pose INT_Neck_Control::getCurrentPose() const
{
    if (!neck_mutex_)
    {
        return current_pose_deg_;
    }

    if (!lockNeckMutex())
    {
        ESP_LOGE(TAG, "Failed to lock neck mutex in getCurrentPose");
        return current_pose_deg_;
    }

    Pose pose = current_pose_deg_;
    unlockNeckMutex();
    return pose;
}

/**
 * @brief 启停控制输出，便于安全调试或标定。
 */
void INT_Neck_Control::enableControl(bool enable)
{
    control_enabled_.store(enable);
}

/**
 * @brief 控制任务主体：周期性读取传感器并输出指令。
 */
void INT_Neck_Control::loop()
{
    ESP_LOGI(TAG, "Neck control loop running");
    homeAxes();
    controller_ready_.store(true);

    const TickType_t period = pdMS_TO_TICKS(config_.loop_period_ms);
    TickType_t last_wake = xTaskGetTickCount();

    while (true)
    {
        vTaskDelayUntil(&last_wake, period);

        if (!servo_interface_ || !imu_sensor_)
        {
            continue;
        }

        auto att = imu_sensor_->getAttitudeData();
        int yaw_ticks = readServoPosition(config_.yaw_channel.id);
        if (yaw_ticks < 0)
        {
            yaw_ticks = last_servo1_ticks_.load();
        }

        float yaw_deg = ticksToYawDeg(yaw_ticks);
        float roll_relative = wrapTo180(att.roll - config_.roll_offset_deg);
        updateCurrentPose(yaw_deg, att.pitch, roll_relative);

        if (!control_enabled_.load())
        {
            continue;
        }

        Pose target = copyTargetPose();
        computeAndSendCommands(target, att, yaw_ticks);
    }
}

/**
 * @brief 初始化 UART 驱动并打开舵机扭矩。
 */
esp_err_t INT_Neck_Control::configureServoBus()
{
    const auto &bus = config_.servo_bus;
    if (!servo_uart_installed_)
    {
        uart_config_t uart_cfg{};
        uart_cfg.baud_rate = bus.baud_rate;
        uart_cfg.data_bits = UART_DATA_8_BITS;
        uart_cfg.parity = UART_PARITY_DISABLE;
        uart_cfg.stop_bits = UART_STOP_BITS_1;
        uart_cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
        uart_cfg.source_clk = UART_SCLK_DEFAULT;

        ESP_RETURN_ON_ERROR(uart_driver_install(bus.port, bus.rx_buffer, bus.tx_buffer, 0, nullptr, 0), TAG, "uart_driver_install failed");
        ESP_RETURN_ON_ERROR(uart_param_config(bus.port, &uart_cfg), TAG, "uart_param_config failed");
        ESP_RETURN_ON_ERROR(uart_set_pin(bus.port, bus.tx_pin, bus.rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE), TAG, "uart_set_pin failed");

        servo_uart_installed_ = true;
    }

    ft::servo::UartTransport::Config transport_cfg{};
    transport_cfg.port = bus.port;
    transport_cfg.writeTimeoutMs = bus.write_timeout_ms;
    transport_cfg.readTimeoutMs = bus.read_timeout_ms;

    auto transport = std::make_unique<ft::servo::UartTransport>(transport_cfg);
    servo_interface_ = std::make_unique<SMS_STS_Driver>(std::move(transport));

    servo_interface_->enable_torque(config_.yaw_channel.id, 1);
    servo_interface_->enable_torque(config_.pitch_left.id, 1);
    servo_interface_->enable_torque(config_.pitch_right.id, 1);

    return ESP_OK;
}

/**
 * @brief 创建 IMU 字节流并启动 IMU901。
 */
esp_err_t INT_Neck_Control::configureImu()
{
    std::unique_ptr<IByteStream> stream = std::make_unique<UartByteStreamEspIdf>(config_.imu_uart);
    imu_sensor_ = std::make_unique<IMU901>(std::move(stream), config_.imu_timeout_ms);
    auto ec = imu_sensor_->start();
    if (ec != IMU901::ErrorCode::OK)
    {
        ESP_LOGE(TAG, "IMU901 start failed (%d)", static_cast<int>(ec));
        return ESP_FAIL;
    }
    return ESP_OK;
}

/**
 * @brief 根据配置刷新 PID 参数、限幅与采样时间。
 */
void INT_Neck_Control::configurePids()
{
    const float sample_time = static_cast<float>(config_.loop_period_ms) / 1000.0f;

    const float pitch_limit = static_cast<float>(config_.pitch_left.max_ticks - config_.pitch_left.center_ticks);
    const float roll_limit = static_cast<float>(config_.pitch_right.max_ticks - config_.pitch_right.center_ticks);

    auto setup_pid = [sample_time](PID &pid, const AxisPidConfig &cfg, float limit)
    {
        pid.setTunings(cfg.kp, cfg.ki, cfg.kd);
        pid.setSampleTime(sample_time);
        pid.setDerivativeFilter(cfg.derivative_tau);
        pid.setAntiWindupGain(cfg.anti_windup_gain);
        pid.setOutputLimits(-limit, limit);
        pid.setIntegralLimits(-limit, limit);
        pid.setMode(PID::Mode::Automatic);
        pid.setOutput(0.0f);
    };

    setup_pid(pitch_pid_, config_.pitch_pid, pitch_limit);
    setup_pid(roll_pid_, config_.roll_pid, roll_limit);
}

/**
 * @brief 将舵机移动到 home 位并重置 PID 内部状态。
 */
void INT_Neck_Control::homeAxes()
{
    int yaw_ticks = readServoPosition(config_.yaw_channel.id);
    if (yaw_ticks < 0)
        yaw_ticks = config_.yaw_channel.center_ticks;

    IMU901::AttitudeData att = imu_sensor_ ? imu_sensor_->getAttitudeData() : IMU901::AttitudeData{};
    float pitch_measure = att.pitch;
    float pitch_setpoint = config_.home_pose.pitch_deg;
    pitch_pid_.reset(pitch_measure, pitch_setpoint);

    float roll_measure = wrapTo180(att.roll - config_.roll_offset_deg);
    float roll_setpoint = config_.home_pose.roll_deg;
    roll_pid_.reset(roll_measure, roll_setpoint);

    last_servo1_ticks_.store(yaw_ticks);
    last_servo2_ticks_.store(config_.pitch_left.center_ticks);
    last_servo3_ticks_.store(config_.pitch_right.center_ticks);

    updateCurrentPose(ticksToYawDeg(yaw_ticks), att.pitch, wrapTo180(att.roll - config_.roll_offset_deg));
}

/**
 * @brief 将最新姿态写入共享变量。
 */
void INT_Neck_Control::updateCurrentPose(float yaw_deg, float pitch_deg, float roll_deg)
{
    if (!neck_mutex_)
    {
        current_pose_deg_.yaw_deg = yaw_deg;
        current_pose_deg_.pitch_deg = pitch_deg;
        current_pose_deg_.roll_deg = roll_deg;
        return;
    }

    if (!lockNeckMutex())
    {
        ESP_LOGE(TAG, "Failed to lock neck mutex in updateCurrentPose");
        return;
    }

    current_pose_deg_.yaw_deg = yaw_deg;
    current_pose_deg_.pitch_deg = pitch_deg;
    current_pose_deg_.roll_deg = roll_deg;
    unlockNeckMutex();
}

INT_Neck_Control::Pose INT_Neck_Control::copyTargetPose() const
{
    return getTargetPose();
}

/**
 * @brief 计算 PID 输出并向舵机发送增量命令。
 */
void INT_Neck_Control::computeAndSendCommands(const Pose &target_pose, const IMU901::AttitudeData &att, int yaw_ticks)
{
    const float pitch_limit = static_cast<float>(config_.pitch_left.max_ticks - config_.pitch_left.center_ticks);
    const float roll_limit = static_cast<float>(config_.pitch_right.max_ticks - config_.pitch_right.center_ticks);

    float yaw_setpoint = target_pose.yaw_deg * config_.yaw_counts_per_deg + config_.yaw_channel.center_ticks;

    float pitch_measure = att.pitch;
    float pitch_setpoint = target_pose.pitch_deg;
    float pitch_output = pitch_pid_.compute(pitch_setpoint, pitch_measure);
    pitch_output = clampf(pitch_output, -pitch_limit, pitch_limit);

    float roll_measure = wrapTo180(att.roll - config_.roll_offset_deg);
    float roll_setpoint = target_pose.roll_deg;
    float roll_output = roll_pid_.compute(roll_setpoint, roll_measure);
    roll_output = clampf(roll_output, -roll_limit, roll_limit);

    int servo1 = clampInt(static_cast<int>(std::lround(yaw_setpoint)),
                          config_.yaw_channel.min_ticks, config_.yaw_channel.max_ticks);

    int servo2 = 0;
    int servo3 = 0;

    // 两阶段控制：大跳变 -> 前馈快速对位；到位后 -> PID 微调
    const bool ff_possible = (config_.ff_enable && config_.enable_pose_lut && pose_lut_loaded_);

    auto start_ff_if_needed = [&]()
    {
        if (!ff_possible || control_phase_ != ControlPhase::PID)
            return false;
        const float d_pitch = std::fabs(pitch_setpoint - pitch_measure);
        const float d_roll = std::fabs(roll_setpoint - roll_measure);
        if (d_pitch < config_.ff_trigger_delta_deg && d_roll < config_.ff_trigger_delta_deg) // 改变不够大，不触发前馈
            return false;
        NeckPoseLookupTable::QueryResult ff{};
        if (!pose_lut_.interpolate(pitch_setpoint, roll_setpoint, ff))
            return false;
        ff_state_.target2_ticks = clampInt(static_cast<int>(ff.servo2_ticks),
                                           config_.pitch_left.min_ticks, config_.pitch_left.max_ticks);
        ff_state_.target3_ticks = clampInt(static_cast<int>(ff.servo3_ticks),
                                           config_.pitch_right.min_ticks, config_.pitch_right.max_ticks);
        ff_state_.deadline = xTaskGetTickCount() + pdMS_TO_TICKS(config_.ff_timeout_ms);
        control_phase_ = ControlPhase::FF_Slew;
        ESP_LOGI(TAG, "FF slew start: pitch=%.1f roll=%.1f -> s2=%d s3=%d", pitch_setpoint, roll_setpoint, ff_state_.target2_ticks, ff_state_.target3_ticks);
        // 冻结积分：重置 PID，避免切换瞬间的冲击
        pitch_pid_.reset(pitch_measure, pitch_setpoint);
        roll_pid_.reset(roll_measure, roll_setpoint);
        return true;
    };

    if (control_phase_ == ControlPhase::PID)
    {
        // 尚未进入 FF：尝试按阈值触发 FF
        (void)start_ff_if_needed();
    }

    if (control_phase_ == ControlPhase::FF_Slew)
    {
        // 直接对位到查表目标
        servo2 = ff_state_.target2_ticks;
        servo3 = ff_state_.target3_ticks;

        // 到位判定：读反馈（失败则退化为使用最后指令值）
        int pos2 = readServoPosition(static_cast<uint8_t>(config_.pitch_left.id));
        int pos3 = readServoPosition(static_cast<uint8_t>(config_.pitch_right.id));
        if (pos2 < 0)
            pos2 = last_servo2_ticks_.load();
        if (pos3 < 0)
            pos3 = last_servo3_ticks_.load();

        const int win = std::max(1, config_.ff_reach_window_ticks);
        const bool reached = (std::abs(pos2 - ff_state_.target2_ticks) <= win) &&
                             (std::abs(pos3 - ff_state_.target3_ticks) <= win);
        const bool timeout = (xTaskGetTickCount() > ff_state_.deadline);
        if (reached || timeout)
        {
            control_phase_ = ControlPhase::PID;
            if (timeout)
                ESP_LOGW(TAG, "FF slew timeout, fall back to PID");
            else
                ESP_LOGI(TAG, "FF slew done, enable PID fine-tune");
            // 切回 PID 前再对齐一次 PID 内部状态
            pitch_pid_.reset(pitch_measure, pitch_setpoint);
            roll_pid_.reset(roll_measure, roll_setpoint);
        }
    }

    if (control_phase_ == ControlPhase::PID)
    {
        // 基于 PID 的增量更新（相对上次位置）。
        float delta2_f = pitch_output + roll_output;
        float delta3_f = -pitch_output + roll_output;
        int prev_servo2 = last_servo2_ticks_.load();
        int prev_servo3 = last_servo3_ticks_.load();
        servo2 = clampInt(prev_servo2 + static_cast<int>(std::lround(delta2_f)),
                          config_.pitch_left.min_ticks, config_.pitch_left.max_ticks);
        servo3 = clampInt(prev_servo3 + static_cast<int>(std::lround(delta3_f)),
                          config_.pitch_right.min_ticks, config_.pitch_right.max_ticks);
    }

    int delta2 = servo2 - config_.pitch_left.center_ticks;
    int delta3 = servo3 - config_.pitch_right.center_ticks;
    int sum_delta = delta2 + delta3;
    if (sum_delta > static_cast<int>(config_.max_servo_diff) && sum_delta > 0)
    {
        float scale = static_cast<float>(config_.max_servo_diff) / static_cast<float>(sum_delta);
        delta2 = static_cast<int>(std::lround(delta2 * scale));
        delta3 = static_cast<int>(std::lround(delta3 * scale));
        servo2 = clampInt(config_.pitch_left.center_ticks + delta2, config_.pitch_left.min_ticks, config_.pitch_left.max_ticks);
        servo3 = clampInt(config_.pitch_right.center_ticks + delta3, config_.pitch_right.min_ticks, config_.pitch_right.max_ticks);
    }
    // 如果偏航舵机没有变化，就不发送命令，减轻总线负担
    int prev_servo1 = last_servo1_ticks_.load();
    if (servo1 != prev_servo1)
    {
        commandServo(config_.yaw_channel.id, servo1);
        last_servo1_ticks_.store(servo1);
    }

    commandServo(config_.pitch_left.id, servo2);
    commandServo(config_.pitch_right.id, servo3);
    servo_interface_->register_write_action();

    last_servo2_ticks_.store(servo2);
    last_servo3_ticks_.store(servo3);
}

/**
 * @brief 单个舵机发位移命令。
 */
void INT_Neck_Control::commandServo(int id, int position_ticks)
{
    if (!servo_interface_)
        return;
    uint16_t speed = servo_speed_.load();
    servo_interface_->register_write_position_ex(static_cast<uint8_t>(id), static_cast<int16_t>(position_ticks), speed, config_.servo_acc);
}

void INT_Neck_Control::writePitchRollServos(int servo2_ticks, int servo3_ticks)
{
    commandServo(config_.pitch_left.id, servo2_ticks);
    commandServo(config_.pitch_right.id, servo3_ticks);
}

/**
 * @brief 读取舵机当前位置（带一次重试）。
 */
int INT_Neck_Control::readServoPosition(uint8_t id)
{
    if (!servo_interface_)
        return -1;
    int pos = servo_interface_->read_position(id);
    if (pos < 0)
    {
        if (servo_interface_->feedback(id) > 0)
        {
            pos = servo_interface_->read_position(-1);
        }
    }
    return pos;
}

/**
 * @brief 脉冲到角度的换算。
 */
float INT_Neck_Control::ticksToYawDeg(int ticks) const
{
    return static_cast<float>(ticks - config_.yaw_channel.center_ticks) / config_.yaw_counts_per_deg;
}

/**
 * @brief 将角度包络到 [-180,180) 区间，避免渐增。
 */
float INT_Neck_Control::wrapTo180(float angle_deg) const
{
    while (angle_deg > 180.0f)
        angle_deg -= 360.0f;
    while (angle_deg <= -180.0f)
        angle_deg += 360.0f;
    return angle_deg;
}

/**
 * @brief 简单的浮点裁剪函数。
 */
float INT_Neck_Control::clampf(float value, float lo, float hi) const
{
    if (value < lo)
        return lo;
    if (value > hi)
        return hi;
    return value;
}

INT_Neck_Control::Pose INT_Neck_Control::clampPose(const Pose &pose) const
{
    Pose bounded = pose;
    bounded.yaw_deg = clampf(bounded.yaw_deg, kYawMinDeg, kYawMaxDeg);
    bounded.pitch_deg = clampf(bounded.pitch_deg, kPitchMinDeg, kPitchMaxDeg);
    bounded.roll_deg = clampf(bounded.roll_deg, kRollMinDeg, kRollMaxDeg);
    return bounded;
}

/**
 * @brief 工具函数：加锁互斥量。
 */
bool INT_Neck_Control::lockNeckMutex(TickType_t timeout) const
{
    if (!neck_mutex_)
    {
        return false;
    }
    return xSemaphoreTake(neck_mutex_, timeout) == pdTRUE;
}

/**
 * @brief 工具函数：解锁互斥量。
 */
void INT_Neck_Control::unlockNeckMutex() const
{
    if (!neck_mutex_)
    {
        return;
    }
    xSemaphoreGive(neck_mutex_);
}

void INT_Neck_Control::loadPoseLookup()
{
    pose_lut_.clear();
    pose_lut_loaded_ = false;

    if (!config_.enable_pose_lut)
    {
        ESP_LOGI(TAG, "Pose lookup disabled via config");
        return;
    }

    if (pose_lut_path_.empty())
    {
        ESP_LOGW(TAG, "Pose lookup path is empty, skip loading");
        return;
    }

    esp_err_t err = pose_lut_.loadFromFile(pose_lut_path_.c_str());
    if (err == ESP_OK)
    {
        pose_lut_loaded_ = true;
        ESP_LOGI(TAG, "Pose lookup loaded from %s", pose_lut_path_.c_str());
    }
    else
    {
        ESP_LOGW(TAG, "Pose lookup unavailable (%s): %s", pose_lut_path_.c_str(), esp_err_to_name(err));
    }
}
