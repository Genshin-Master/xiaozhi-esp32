#include "APP_Face_TargetTracking.h"

#include <cmath>

#include "esp_log.h"

namespace
{
    constexpr const char *TAG = "FaceTargetTracker";

    inline float clampf_local(float value, float lo, float hi)
    {
        if (value < lo)
            return lo;
        if (value > hi)
            return hi;
        return value;
    }
}

// 提供无参配置构造，委托到完整版构造函数。
FaceTargetTracker::FaceTargetTracker(INT_Neck_Control &neck)
    : FaceTargetTracker(neck, Config{})
{
}

// Construct tracker and normalize configuration defaults so the runtime loop can assume
// valid centers、归一化分母与初始姿态，不依赖外部额外初始化流程。
FaceTargetTracker::FaceTargetTracker(INT_Neck_Control &neck, const Config &config)
    : neck_(neck), config_(config)
{
    if (config_.frame_width_px > 0.0f && config_.center_x_px <= 0.0f)
    {
        config_.center_x_px = config_.frame_width_px * 0.5f;
    }
    if (config_.frame_height_px > 0.0f && config_.center_y_px <= 0.0f)
    {
        config_.center_y_px = config_.frame_height_px * 0.5f;
    }
    if (config_.norm_div_x <= 0.0f)
    {
        config_.norm_div_x = (config_.frame_width_px > 0.0f) ? config_.frame_width_px : 1.0f;
    }
    if (config_.norm_div_y <= 0.0f)
    {
        config_.norm_div_y = (config_.frame_height_px > 0.0f) ? config_.frame_height_px : 1.0f;
    }

    sample_mutex_ = xSemaphoreCreateMutex();
    config_mutex_ = xSemaphoreCreateMutex();
    commanded_pose_ = neck_.getTargetPose();
}

// 停止后台任务并释放互斥量，确保无人继续驱动脖子控制器。
FaceTargetTracker::~FaceTargetTracker()
{
    stop();

    if (sample_mutex_)
    {
        vSemaphoreDelete(sample_mutex_);
        sample_mutex_ = nullptr;
    }
    if (config_mutex_)
    {
        vSemaphoreDelete(config_mutex_);
        config_mutex_ = nullptr;
    }
}

// 创建 FreeRTOS 周期任务，开始消费目标检测并驱动 INT_Neck_Control。
esp_err_t FaceTargetTracker::start()
{
    if (task_handle_) // 已经在运行
    {
        return ESP_ERR_INVALID_STATE;
    }
    if (!sample_mutex_ || !config_mutex_)
    {
        return ESP_ERR_NO_MEM;
    }

    UartByteStreamEspIdf::Config io_cfg = {};
    io_cfg.port = UART_NUM_3;
    io_cfg.tx_io = GPIO_NUM_30;
    io_cfg.rx_io = GPIO_NUM_31;

    auto stream = std::make_unique<UartByteStreamEspIdf>(io_cfg);
    protocol_ = std::make_unique<FaceProtocol>(std::move(stream));
    // 注册一个接收回调，用以接收来自目标检测模块传回的坐标，8字节，小端序，uint16_t x, uint16_t y
    protocol_->on(0x07, [this](const std::vector<uint8_t> &params) -> bool
                  {
        if (params.size() != 4)
            return false;
        uint16_t x = static_cast<uint16_t>(params[0]) | (static_cast<uint16_t>(params[1]) << 8);
        uint16_t y = static_cast<uint16_t>(params[2]) | (static_cast<uint16_t>(params[3]) << 8);
        updateDetection(static_cast<float>(x), static_cast<float>(y), true);
        ESP_LOGD(TAG, "Received target position: x=%u, y=%u", x, y);
        return true; });

    // 启动协议（内部会绑定回调并启动底层 ByteStream）

    if (!protocol_->start())
    {
        ESP_LOGE(TAG, "Failed to start FaceProtocol");
    }

    running_.store(true);
    errx_ema_ = 0.0f;
    erry_ema_ = 0.0f;
    prev_errx_sign_ = 0;
    prev_erry_sign_ = 0;
    busy_until_tick_ = 0;
    commanded_pose_ = neck_.getTargetPose();

    BaseType_t ok = xTaskCreate(TaskEntry, "face_tracker", 4096, this, 6, &task_handle_);
    if (ok != pdPASS)
    {
        running_.store(false);
        task_handle_ = nullptr;
        protocol_->stop();
        ESP_LOGE(TAG, "Failed to create tracker task");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Face target tracker started (period=%ums)", copyConfig().loop_period_ms);
    return ESP_OK;
}

// 请求任务退出并阻塞等待句柄被 runTask 清理，保证可安全重启。
void FaceTargetTracker::stop()
{
    if (!task_handle_)
    {
        running_.store(false);
        return;
    }

    running_.store(false);
    while (task_handle_ != nullptr)
    {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// 便捷重载：直接用裸 x/y/状态更新待处理的检测数据。
void FaceTargetTracker::updateDetection(float x_px, float y_px, bool has_target)
{
    Detection det{x_px, y_px, has_target};
    updateDetection(det);
}

// 将最新检测写入缓冲（线程安全），任务循环每周期读取一次。
void FaceTargetTracker::updateDetection(const Detection &detection)
{
    if (!sample_mutex_)
    {
        return;
    }
    if (xSemaphoreTake(sample_mutex_, portMAX_DELAY) != pdTRUE)
    {
        return;
    }

    if (detection.has_target)
    {
        pending_sample_.x_px = detection.x_px;
        pending_sample_.y_px = detection.y_px;
        pending_sample_.has_target = true;
        sample_valid_ = true;
    }
    else
    {
        sample_valid_ = false;
    }

    xSemaphoreGive(sample_mutex_);
}

// 动态调整画面中心坐标，便于摄像头配置改变后重新对齐。
void FaceTargetTracker::setFrameCenter(float cx_px, float cy_px)
{
    if (!config_mutex_)
        return;
    if (xSemaphoreTake(config_mutex_, portMAX_DELAY) != pdTRUE)
        return;

    config_.center_x_px = cx_px;
    config_.center_y_px = cy_px;

    xSemaphoreGive(config_mutex_);
}

// 设置 x/y 死区，避免目标在中心附近抖动时触发微小动作。
void FaceTargetTracker::setDeadzone(float dx_px, float dy_px)
{
    if (!config_mutex_)
        return;
    if (xSemaphoreTake(config_mutex_, portMAX_DELAY) != pdTRUE)
        return;

    config_.deadzone_x_px = (dx_px >= 0.0f) ? dx_px : 0.0f;
    config_.deadzone_y_px = (dy_px >= 0.0f) ? dy_px : 0.0f;

    xSemaphoreGive(config_mutex_);
}

// 设置自适应增益上下限，使控制灵敏度可在运行期整定。
void FaceTargetTracker::setGainRange(float kx_min, float kx_max, float ky_min, float ky_max)
{
    if (!config_mutex_)
        return;
    if (xSemaphoreTake(config_mutex_, portMAX_DELAY) != pdTRUE)
        return;

    if (kx_min < 0.0f)
        kx_min = 0.0f;
    if (ky_min < 0.0f)
        ky_min = 0.0f;
    if (kx_max < kx_min)
        kx_max = kx_min + 0.001f;
    if (ky_max < ky_min)
        ky_max = ky_min + 0.001f;

    config_.gain_x_min = kx_min;
    config_.gain_x_max = kx_max;
    config_.gain_y_min = ky_min;
    config_.gain_y_max = ky_max;

    xSemaphoreGive(config_mutex_);
}

// 拷贝一份当前配置，供调试或外部模块读取。
FaceTargetTracker::Config FaceTargetTracker::getConfigSnapshot() const
{
    return copyConfig();
}

// FreeRTOS 任务入口：桥接 C 风格回调与类成员循环函数。
void FaceTargetTracker::TaskEntry(void *arg)
{
    auto *self = static_cast<FaceTargetTracker *>(arg);
    self->runTask();
    self->task_handle_ = nullptr;
    self->running_.store(false);
    vTaskDelete(nullptr);
}

// 核心控制循环：复刻 head_tracker 的自适应增益+滞后逻辑并驱动脖子。
void FaceTargetTracker::runTask()
{
    // 初始抓取配置，决定周期与中心等参数
    Config cfg = copyConfig();
    TickType_t period = pdMS_TO_TICKS(cfg.loop_period_ms);
    TickType_t last_wake = xTaskGetTickCount();

    while (running_.load())
    {
        // 固定周期调度，保持控制环时间一致
        vTaskDelayUntil(&last_wake, period);

        TickType_t now = xTaskGetTickCount();
        // busy_until_tick_ 用于模仿原 C 版的动作保持时间，未到期直接跳过
        if (busy_until_tick_ != 0 && now < busy_until_tick_)
        {
            continue;
        }

        Sample sample;
        // 若没有新的检测快照则等待下一周期
        if (!fetchSample(sample))
        {
            continue;
        }
        if (!sample.has_target)
        {
            continue;
        }

        // 每次使用最新配置，允许运行时调参
        cfg = copyConfig();

        // 计算人脸相对画面中心的像素偏差
        float err_x = sample.x_px - cfg.center_x_px;
        float err_y = sample.y_px - cfg.center_y_px;

        // 死区抑制中心附近的小幅抖动
        if (std::fabs(err_x) <= cfg.deadzone_x_px)
            err_x = 0.0f;
        if (std::fabs(err_y) <= cfg.deadzone_y_px)
            err_y = 0.0f;
        if (err_x == 0.0f && err_y == 0.0f)
        {
            continue;
        }

        // 归一化误差，方便自适应增益基于 [-1,1] 范围调度
        float norm_ex = clampf(err_x / cfg.norm_div_x, -1.0f, 1.0f);
        float norm_ey = clampf(err_y / cfg.norm_div_y, -1.0f, 1.0f);

        // 指数滑动平均过滤突发噪声，用于平滑增益调节
        errx_ema_ = errx_ema_ + cfg.ema_alpha * (norm_ex - errx_ema_);
        erry_ema_ = erry_ema_ + cfg.ema_alpha * (norm_ey - erry_ema_);

        auto computeSign = [](float value) -> int
        {
            constexpr float kEps = 0.0005f;
            if (value > kEps)
                return 1;
            if (value < -kEps)
                return -1;
            return 0;
        };

        // 当误差符号在相邻周期改变时视为振荡，用于增益阻尼
        int sign_ex = computeSign(norm_ex);
        int sign_ey = computeSign(norm_ey);
        bool oscillate_x = (sign_ex != 0 && prev_errx_sign_ != 0 && sign_ex != prev_errx_sign_);
        bool oscillate_y = (sign_ey != 0 && prev_erry_sign_ != 0 && sign_ey != prev_erry_sign_);
        prev_errx_sign_ = sign_ex;
        prev_erry_sign_ = sign_ey;

        // 根据平滑误差在最小和最大增益间插值，误差越大动作越快
        float base_kx = cfg.gain_x_min + (cfg.gain_x_max - cfg.gain_x_min) * std::fabs(errx_ema_);
        float base_ky = cfg.gain_y_min + (cfg.gain_y_max - cfg.gain_y_min) * std::fabs(erry_ema_);
        // 发生振荡时使用阻尼系数降低增益
        float kx_eff = base_kx * (oscillate_x ? cfg.oscillation_damping : 1.0f);
        float ky_eff = base_ky * (oscillate_y ? cfg.oscillation_damping : 1.0f);

        if (kx_eff < cfg.gain_x_min)
            kx_eff = cfg.gain_x_min;
        if (ky_eff < cfg.gain_y_min)
            ky_eff = cfg.gain_y_min;

        // 将像素误差映射到颈部姿态增量并夹紧至安全范围
        commanded_pose_.yaw_deg = clampf(commanded_pose_.yaw_deg + (-kx_eff * err_x), cfg.yaw_min_deg, cfg.yaw_max_deg);
        commanded_pose_.pitch_deg = clampf(commanded_pose_.pitch_deg + (-ky_eff * err_y), cfg.pitch_min_deg, cfg.pitch_max_deg);

        // 模仿 C 版本：误差越大(总运动时间)时间hold越长，避免频繁反复
        float mag = std::fabs(err_x) / 5.0f;
        float mag_y = std::fabs(err_y) / 3.0f;
        if (mag_y > mag)
            mag = mag_y;
        if (mag > 200.0f)
            mag = 200.0f;
        uint16_t hold_ms = static_cast<uint16_t>(200.0f + mag * 4.0f);
        busy_until_tick_ = now + pdMS_TO_TICKS(hold_ms);
        // 下发新的姿态指令，INT_Neck_Control 自行调度舵机
        neck_.setServoSpeed(500);             // 速度
        neck_.setTargetPose(commanded_pose_); // 位置

        // Debug 追踪用于调参
        ESP_LOGD(TAG, "track ex=%.1f ey=%.1f kx=%.3f ky=%.3f yaw=%.2f pitch=%.2f oscX=%d oscY=%d",
                 err_x, err_y, kx_eff, ky_eff, commanded_pose_.yaw_deg, commanded_pose_.pitch_deg,
                 static_cast<int>(oscillate_x), static_cast<int>(oscillate_y));
    }
}

// 读取配置互斥量，返回线程安全的快照。
FaceTargetTracker::Config FaceTargetTracker::copyConfig() const
{
    if (!config_mutex_)
    {
        return config_;
    }
    if (xSemaphoreTake(config_mutex_, portMAX_DELAY) != pdTRUE)
    {
        return config_;
    }

    Config snapshot = config_;
    xSemaphoreGive(config_mutex_);
    return snapshot;
}

// 如果存在尚未消费的检测，则拷贝并清空标记，避免过期命令冲突。
bool FaceTargetTracker::fetchSample(Sample &out)
{
    if (!sample_mutex_)
    {
        return false;
    }
    if (xSemaphoreTake(sample_mutex_, portMAX_DELAY) != pdTRUE)
    {
        return false;
    }

    bool has_sample = sample_valid_;
    if (has_sample)
    {
        out = pending_sample_;
        sample_valid_ = false;
    }

    xSemaphoreGive(sample_mutex_);
    return has_sample;
}

// 小工具：统一浮点夹紧的实现，便于单测与静态分析。
float FaceTargetTracker::clampf(float value, float lo, float hi) const
{
    return clampf_local(value, lo, hi);
}
