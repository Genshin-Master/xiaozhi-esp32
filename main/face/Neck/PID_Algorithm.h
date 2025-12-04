/**
 * @file PID_Algorithm.h
 * @brief 通用 PID 控制器（并行式），纯算法实现、与硬件无关。
 *
 * 本类实现经典并行式 PID：u = Kp·e + Ki·∫e·dt + Kd·de/dt。
 *
 * 特性概览：
 * - 支持“测量微分（PI-D）”与“误差微分”两种微分策略，默认 PI-D 以降低噪声敏感度；
 * - 支持微分项一阶低通滤波（tau>0 启用，0 关闭）；
 * - 抗积分饱和：默认夹紧（Clamping），或通过回算增益 kAw 启用 Back-calculation；
 * - 输出与积分分别限幅；
 * - 支持手动/自动模式、正/反作用方向；
 * - 固定采样周期 Ts（秒），内部基于 Ts 完成积分与微分计算。
 *
 * 使用建议：
 * - 调度层须以固定周期调用 compute()；
 * - 角度外环建议启用 PI-D 并设置合适微分滤波常数 tau；
 * - 出现饱和时建议启用抗积分饱和，避免风up。
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus

/**
 * @class PID
 * @brief 通用并行式 PID 控制器。
 *
 * 该类不涉及具体执行器与传感器，仅实现 PID 数字控制律。Ki 的单位为 1/s，Kd 的单位为 s，
 * 与多数成熟 PID 库一致。通过 setDirection() 可配置正/反作用；通过 setMode() 可切换手动/自动模式。
 */
class PID
{
public:
    /**
     * @brief 控制器工作模式。
     * - Manual：手动模式，compute() 将直接返回上次输出（或 setOutput() 指定的输出），不更新内部状态；
     * - Automatic：自动模式，compute() 按 PID 公式计算输出并更新状态。
     */
    enum class Mode
    {
        Manual = 0,
        Automatic = 1
    };
    /**
     * @brief 作用方向。
     * - Direct：正作用，误差正时输出增加；
     * - Reverse：反作用，误差正时输出减少。
     */
    enum class Direction
    {
        Direct = 0,
        Reverse = 1
    };

    /**
     * @brief 构造函数（并行式参数）。
     * @param kp 比例系数 Kp
     * @param ki 积分系数 Ki（单位 1/s）
     * @param kd 微分系数 Kd（单位 s）
     * @param sampleTimeSec 采样周期 Ts（秒），应与调用 compute() 的周期一致
     */
    PID(float kp = 0.0f, float ki = 0.0f, float kd = 0.0f, float sampleTimeSec = 0.01f);

    /**
     * @brief 计算控制输出。
     * @param setpoint 期望值（设定）
     * @param measurement 实际测量值
     * @return 饱和后的控制输出（受 setOutputLimits() 限制）
     * @note 当模式为 Manual 时，直接返回当前保存的输出，不更新内部状态。
     */
    float compute(float setpoint, float measurement);

    /** @brief 设置并行式 PID 参数（Kp、Ki、Kd）。 */
    void setTunings(float kp, float ki, float kd);
    /** @brief 设置采样周期 Ts（秒）。 */
    void setSampleTime(float sampleTimeSec);
    /** @brief 设置输出限幅 [minOut, maxOut]。 */
    void setOutputLimits(float minOut, float maxOut);
    /** @brief 设置积分项限幅 [minI, maxI]。 */
    void setIntegralLimits(float minI, float maxI);
    /** @brief 设置工作模式（手动/自动）。 */
    void setMode(Mode m);
    /** @brief 设置作用方向（正/反）。 */
    void setDirection(Direction d);
    /**
     * @brief 选择微分项的输入来源。
     * @param enable true 表示对“测量值”微分（PI-D，默认，更抗噪），false 表示对“误差”微分（经典 PID）。
     */
    void setDerivativeOnMeasurement(bool enable);
    /**
     * @brief 设置微分项一阶低通滤波时间常数 tau（秒）。
     * @param tauSec tau=0 关闭滤波；tau>0 时，d_filt[k] = a·d_filt[k-1] + (1-a)·d_raw
     *               其中 a = tau/(tau+Ts)，Ts 为采样周期。
     */
    void setDerivativeFilter(float tauSec);
    /**
     * @brief 设置抗积分饱和回算增益 kAw。
     * @param kAw kAw>0 启用 Back-calculation（integrator = integNew + kAw·(uSat - u)）；
     *            kAw=0 使用 Clamping 策略（饱和且同向时冻结积分）。
     */
    void setAntiWindupGain(float kAw);

    /**
     * @brief 重置内部状态（积分、微分滤波器、前一采样误差/测量）。
     * @param measurement 当前测量值（用于避免首次微分抖动）
     * @param setpoint 当前设定值（用于初始化前一误差）
     */
    void reset(float measurement = 0.0f, float setpoint = 0.0f);
    /**
     * @brief 手动设置当前输出值（常用于 Manual 模式或切换模式时的对齐）。
     */
    void setOutput(float output);

    /** @brief 获取最近一次计算后的输出（已限幅）。 */
    float getOutput() const { return output_; }
    /** @brief 获取 Kp。 */
    float getKp() const { return kp_; }
    /** @brief 获取 Ki（1/s）。 */
    float getKi() const { return ki_; }
    /** @brief 获取 Kd（s）。 */
    float getKd() const { return kd_; }
    /** @brief 获取采样周期 Ts（秒）。 */
    float getSampleTime() const { return Ts_; }
    /** @brief 获取当前模式（手动/自动）。 */
    Mode getMode() const { return mode_; }
    /** @brief 获取当前作用方向（正/反）。 */
    Direction getDirection() const { return dir_; }

private:
    // —— 配置 ——
    float kp_;
    float ki_;
    float kd_;
    float Ts_; ///< 采样周期 [s]
    float outMin_;
    float outMax_;
    float iMin_;
    float iMax_;
    Mode mode_;
    Direction dir_;
    bool dOnMeasurement_; ///< true 表示微分作用于测量（PI-D）
    float tauD_;          ///< 微分低通时间常数 [s]
    float kAw_;           ///< 抗积分饱和回算增益（0 则为 Clamping）

    // —— 状态 ——
    float integrator_;      ///< 积分器状态
    float dTermFilt_;       ///< 微分项滤波器状态
    float prevErrorSigned_; ///< 上一采样误差（带符号）
    float prevMeasurement_; ///< 上一采样测量值
    bool firstRun_;         ///< 是否首次运行
    float output_;          ///< 最近一次输出
};

#endif // __cplusplus
