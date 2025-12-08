// Face target tracking module
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "Neck/INT_Neck_Control.h"
#include "board.h"

#ifdef __cplusplus

/**
 * @brief 将 head_tracker.c 的自适应控制逻辑迁移到 C++，用于驱动 INT_Neck_Control。
 */
class FaceTargetTracker
{
public:
    struct Config
    {
        uint16_t loop_period_ms = 100;   ///< 控制循环周期。
        float frame_width_px = 1920.0f;  /// 视频帧宽度（像素）。
        float frame_height_px = 1080.0f; /// 视频帧高度（像素）。
        float center_x_px = 960.0f;
        float center_y_px = 540.0f;
        float deadzone_x_px = 20.0f; ///< 水平死区，用于抑制微振。
        float deadzone_y_px = 10.0f; ///< 垂直死区，用于抑制微振。
        float gain_x_min = 0.01f;
        float gain_x_max = 0.06f; ///< 水平增益范围。
        float gain_y_min = 0.02f;
        float gain_y_max = 0.16f;   ///< 垂直增益范围。
        float norm_div_x = 1920.0f; ///< 归一化分母。
        float norm_div_y = 1080.0f;
        float yaw_min_deg = -50.0f;        ///< 偏航角限制。
        float yaw_max_deg = 50.0f;         ///< 偏航角限制。
        float pitch_min_deg = -20.0f;      ///< 俯仰角限制。
        float pitch_max_deg = 20.0f;       ///< 俯仰角限制。
        float oscillation_damping = 0.55f; ///< 振荡时的阻尼系数。
        float ema_alpha = 0.05f;           ///< 指数移动平均滤波系数。

        // MQTT 参数（用于接收 K230 坐标上报）
        int mqtt_connect_id = 1;                                      ///< 连接槽位，避免与主协议冲突。
        int mqtt_keepalive = 60;                                      ///< keepalive 秒。
        int mqtt_port = 8883;                                         ///< 端口，8883 为 SSL。
        std::string mqtt_host = "ya7d1fda.ala.cn-hangzhou.emqxsl.cn"; ///< 服务器地址。
        std::string mqtt_client_id = "110";                           ///< 客户端 ID。
        std::string mqtt_username = "esp32";                          ///< 用户名。
        std::string mqtt_password = "123123";                         ///< 密码。
        std::string mqtt_sub_topic = "k230_to_esp";                   ///< 订阅主题。
        std::string mqtt_pub_topic = "esp_to_k230";                   ///< 发布主题。
    };

    struct Detection
    {
        float x_px = 0.0f;
        float y_px = 0.0f;
        // 不再使用 has_target 标志，始终按固定周期计算
    };

    FaceTargetTracker(INT_Neck_Control &neck);
    FaceTargetTracker(INT_Neck_Control &neck, const Config &config);
    ~FaceTargetTracker();

    esp_err_t start();
    void stop();

    void updateDetection(float x_px, float y_px, bool has_target);
    void updateDetection(const Detection &detection);

    void setFrameCenter(float cx_px, float cy_px);
    void setDeadzone(float dx_px, float dy_px);
    void setGainRange(float kx_min, float kx_max, float ky_min, float ky_max);

    Config getConfigSnapshot() const;

private:
    struct Sample
    {
        float x_px = 0.0f;
        float y_px = 0.0f;
    };

    static void TaskEntry(void *arg);
    void runTask();

    // MQTT 辅助：连接与重连计划
    void connectMqttOrSchedule();
    void scheduleMqttReconnect(uint32_t delay_ms);
    static void MqttReconnectTimerCb(void *arg);

    Config copyConfig() const;
    bool fetchSample(Sample &out);
    float clampf(float value, float lo, float hi) const;

    INT_Neck_Control &neck_;
    std::unique_ptr<Mqtt> mqtt_;
    esp_timer_handle_t mqtt_reconnect_timer_ = nullptr;
    std::atomic<bool> running_{false};
    Config config_{};
    TaskHandle_t task_handle_ = nullptr;
    SemaphoreHandle_t sample_mutex_ = nullptr; // 用于保护样本数据的互斥锁
    SemaphoreHandle_t config_mutex_ = nullptr; // 用于保护配置数据的互斥锁
    Sample pending_sample_{};
    bool sample_valid_ = false;

    float errx_ema_ = 0.0f;
    float erry_ema_ = 0.0f;
    int prev_errx_sign_ = 0;
    int prev_erry_sign_ = 0;

    INT_Neck_Control::Pose commanded_pose_{};
    TickType_t busy_until_tick_ = 0;
};

#endif // __cplusplus
