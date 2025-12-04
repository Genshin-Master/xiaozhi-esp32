/**
 * @file PID_Algorithm.cc
 * @brief 通用 PID 控制器实现文件。
 *
 * 实现内容包括：
 * - 并行式 PID 计算（比例、积分、微分）；
 * - 微分作用对象可选（测量或误差），支持一阶低通滤波；
 * - 抗积分饱和（Clamping 或 Back-calculation）；
 * - 输出与积分限幅，手动/自动模式与正/反作用。
 */

#include "PID_Algorithm.h"

#ifdef __cplusplus

/**
 * @brief 本地浮点夹紧函数，避免对 C++17 的依赖。
 * @param v 待夹紧的值
 * @param lo 下限
 * @param hi 上限
 * @return 夹紧到区间 [lo, hi] 后的值
 */
static inline float clampf(float v, float lo, float hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

PID::PID(float kp, float ki, float kd, float sampleTimeSec)
    : kp_(kp), ki_(ki), kd_(kd), Ts_(sampleTimeSec > 0.0f ? sampleTimeSec : 0.01f),
      outMin_(-1.0f), outMax_(1.0f), iMin_(-1.0f), iMax_(1.0f),
      mode_(Mode::Automatic), dir_(Direction::Direct),
      dOnMeasurement_(true), tauD_(0.0f), kAw_(0.0f),
      integrator_(0.0f), dTermFilt_(0.0f), prevErrorSigned_(0.0f), prevMeasurement_(0.0f),
      firstRun_(true), output_(0.0f)
{
}

void PID::setTunings(float kp, float ki, float kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void PID::setSampleTime(float sampleTimeSec)
{
    if (sampleTimeSec > 0.0f)
    {
        Ts_ = sampleTimeSec;
    }
}

void PID::setOutputLimits(float minOut, float maxOut)
{
    if (maxOut <= minOut)
        return;
    outMin_ = minOut;
    outMax_ = maxOut;
    // 同步夹紧当前输出
    output_ = clampf(output_, outMin_, outMax_);
}

void PID::setIntegralLimits(float minI, float maxI)
{
    if (maxI <= minI)
        return;
    iMin_ = minI;
    iMax_ = maxI;
    // 同步夹紧当前积分
    integrator_ = clampf(integrator_, iMin_, iMax_);
}

void PID::setMode(Mode m)
{
    if (mode_ == m)
        return;
    mode_ = m;
    if (mode_ == Mode::Automatic)
    {
        // 自动模式首个周期避免微分突变
        firstRun_ = true;
    }
}

void PID::setDirection(Direction d)
{
    dir_ = d;
}

void PID::setDerivativeOnMeasurement(bool enable)
{
    dOnMeasurement_ = enable;
}

void PID::setDerivativeFilter(float tauSec)
{
    tauD_ = (tauSec >= 0.0f) ? tauSec : 0.0f;
}

void PID::setAntiWindupGain(float kAw)
{
    kAw_ = (kAw >= 0.0f) ? kAw : 0.0f;
}

void PID::reset(float measurement, float setpoint)
{
    integrator_ = 0.0f;
    dTermFilt_ = 0.0f;
    prevMeasurement_ = measurement;
    float sign = (dir_ == Direction::Direct) ? 1.0f : -1.0f;
    prevErrorSigned_ = sign * (setpoint - measurement);
    firstRun_ = true;
}

void PID::setOutput(float output)
{
    output_ = clampf(output, outMin_, outMax_);
}

/**
 * @brief 执行一次 PID 计算。
 *
 * 计算顺序：
 * 1) 计算带方向的误差 errorSigned；
 * 2) 计算比例项 P；
 * 3) 计算微分原始项（对测量或误差），并按 tau 进行一阶低通；
 * 4) 预测积分项增量（基于 Ts）；
 * 5) 合成未饱和输出 u，并做输出饱和得到 uSat；
 * 6) 按回算或夹紧策略处理积分抗饱和并限幅；
 * 7) 更新状态并返回最终输出。
 *
 * @param setpoint 设定值（同测量量纲，例如角度/角速度）
 * @param measurement 测量值（同 setpoint 量纲）
 * @return 饱和后的控制输出，范围受 setOutputLimits() 约束
 * @note 当模式为 Manual 时，本函数直接返回当前输出，不更新内部状态。
 */
float PID::compute(float setpoint, float measurement)
{
    if (mode_ == Mode::Manual)
    {
        return output_;
    }

    const float sign = (dir_ == Direction::Direct) ? 1.0f : -1.0f;
    const float errorSigned = sign * (setpoint - measurement);

    // 比例项
    const float pTerm = kp_ * errorSigned;

    // 微分项（原始）
    float dRaw = 0.0f;
    if (firstRun_)
    {
        // 首次运行避免微分突变
        prevMeasurement_ = measurement;
        prevErrorSigned_ = errorSigned;
        firstRun_ = false;
    }

    if (dOnMeasurement_)
    {
        // PI-D：对测量值微分
        const float dInput = (measurement - prevMeasurement_) / Ts_;
        dRaw = -kd_ * sign * dInput;
    }
    else
    {
        // 经典 PID：对误差微分
        const float dErr = (errorSigned - prevErrorSigned_) / Ts_;
        dRaw = kd_ * dErr;
    }

    // 微分一阶低通
    float dTerm = dRaw;
    if (tauD_ > 0.0f)
    {
        const float a = tauD_ / (tauD_ + Ts_); // 0..1
        dTermFilt_ = a * dTermFilt_ + (1.0f - a) * dRaw;
        dTerm = dTermFilt_;
    }

    // 积分（预测值）
    const float integPrev = integrator_;
    float integNew = integrator_ + (ki_ * errorSigned * Ts_);

    // 未饱和控制量
    float u = pTerm + integNew + dTerm;

    // 输出饱和
    const float uSat = clampf(u, outMin_, outMax_);

    // 抗积分饱和
    if (kAw_ > 0.0f)
    {
        // 回算法
        integrator_ = integNew + kAw_ * (uSat - u);
    }
    else
    {
        // 夹紧法：若饱和且误差驱动继续饱和，则丢弃本次积分
        const bool saturatedHigh = (u > outMax_);
        const bool saturatedLow = (u < outMin_);
        if ((saturatedHigh && errorSigned > 0.0f) || (saturatedLow && errorSigned < 0.0f))
        {
            integrator_ = integPrev;
        }
        else
        {
            integrator_ = integNew;
        }
    }

    // 限制积分自身范围
    integrator_ = clampf(integrator_, iMin_, iMax_);

    // 更新状态
    prevMeasurement_ = measurement;
    prevErrorSigned_ = errorSigned;

    // 合成最终输出
    u = pTerm + integrator_ + dTerm;
    output_ = clampf(u, outMin_, outMax_);
    return output_;
}

#endif // __cplusplus
