/*
 * IMU901.cc
 * Event-driven C++ driver for ATK-MS901M (IMU901)
 */
#include "IMU901.h"
#include <algorithm>
#include <esp_log.h>
#include <mutex>
#include <stdexcept>
#include <atomic>

static const char *TAG = "IMU901";

// Frame headers from C driver
static constexpr uint8_t FRAME_HEAD_L = 0x55u;
static constexpr uint8_t FRAME_HEAD_UPLOAD_H = 0x55u; // 主动上传
static constexpr uint8_t FRAME_HEAD_ACK_H = 0xAFu;    // 应答/寄存器读写

// ----- 参数表定义 -----
const uint16_t IMU901::gyro_fsr_table_[4] = {250, 500, 1000, 2000};
const uint8_t IMU901::acc_fsr_table_[4] = {2, 4, 8, 16};
const uint8_t IMU901::gyro_bw_table_[6] = {176, 92, 41, 20, 10, 5};
const uint8_t IMU901::acc_bw_table_[6] = {218, 99, 45, 21, 10, 5};
// 常见波特率索引表(bps)
const uint32_t IMU901::baud_table_[11] = {921600, 460800, 256000, 230400, 115200, 57600, 38400, 19200, 9600, 4800, 2400};
// 常见回传速率索引表（Hz）
const uint16_t IMU901::returnrate_table_[10] = {250, 200, 125, 100, 50, 20, 10, 5, 2, 1};

// 算法索引名称表（请根据手册调整为精确名称）
const char *IMU901::alg_name_table_[2] = {"IMU6", "IMU9"};

// 安装方向索引名称表（请根据手册调整为精确含义）
const char *IMU901::asm_name_table_[2] = {"horizontal", "vertical"};

// 小端两字节转 int16 的宏（无边界检查，调用方应保证可用字节）
// 注意：参数 `p` 应当是指向至少 2 字节有效内存的指针；且避免传入有副作用的表达式。
#define LE_TO_INT16_PTR(p) ((int16_t)((uint16_t)((p)[0]) | ((uint16_t)((p)[1]) << 8)))

// 小端四字节转 int32 的宏（无边界检查，调用方应保证可用字节）
// 注意：参数 `p` 应当是指向至少 4 字节有效内存的指针；且避免传入有副作用的表达式。
#define LE_TO_INT32_PTR(p) ((int32_t)((uint32_t)((p)[0]) | ((uint32_t)((p)[1]) << 8) | ((uint32_t)((p)[2]) << 16) | ((uint32_t)((p)[3]) << 24)))

static constexpr float kInt16ToDeg = 180.0f / 32768.0f;

/**
 * @brief Construct a new IMU901 object
 *
 * @param io 引用的字节流接口，用于读写底层串口/IO
 * @param timeout_ms 同步读等待超时时间（毫秒）
 */
IMU901::IMU901(IByteStream &io, uint32_t timeout_ms) : io_(io), timeout_ms_(timeout_ms)
{
    event_group_handle_ = xEventGroupCreate();
}

// 拥有 I/O 的构造：保存 unique_ptr 并将引用绑定到 io_
IMU901::IMU901(std::unique_ptr<IByteStream> io, uint32_t timeout_ms) : io_(*io), io_owned_(std::move(io)), timeout_ms_(timeout_ms)
{
    event_group_handle_ = xEventGroupCreate();
}

/**
 * @brief Destroy the IMU901 object
 *
 * 停止 IO 并释放相关资源
 */
IMU901::~IMU901() { stop(); }

/**
 * @brief 启动驱动并注册帧处理回调
 *
 * 注册 ACK 与主动上报的处理器，并把字节流的回调指向本驱动的解析函数。
 * 获取当前 FSR 设置，等待接收完成以确保驱动就绪。
 * @return true 如果底层 IO 成功启动
 * @return false 否则
 */
IMU901::ErrorCode IMU901::start()
{
    ACKHandleRegister();
    upLoadHandleRegister();

    io_.setOnBytes([this](const uint8_t *d, size_t n)
                   { onBytes(d, n); });
    resetParser();

    if (!io_.start())
    {
        ESP_LOGE(TAG, "Failed to start underlying IByteStream");
        return ErrorCode::ERROR;
    }

    // 确保事件组存在（若构造时未成功创建或后来被释放）
    if (event_group_handle_ == nullptr)
    {
        ESP_LOGE(TAG, "event group not created");
        return ErrorCode::ERROR;
    }

    // 设置算法为9轴
    readAlgIndex(nullptr);

    if (currentAlgName() != "IMU9")
    {
        ESP_LOGI(TAG, "Current algorithm is %s, switching to IMU9", currentAlgName().c_str());

        if (setAlgIndex(Algorithm::ALG_IMU9) != ErrorCode::OK)
        {
            ESP_LOGE(TAG, "Failed to set algorithm to IMU9");
            return ErrorCode::ERROR;
        }
        else
        {
            ESP_LOGI(TAG, "Algorithm set to IMU9 successfully, reboot the IMU to take effect");
        }
    }
    else
    {
        ESP_LOGI(TAG, "Current algorithm is already IMU9");
    }

    // 水平安装
    readAsmIndex(nullptr);
    if (currentAsmName() != "horizontal")
    {
        ESP_LOGI(TAG, "Current assembly direction is %s, switching to horizontal", currentAsmName().c_str());
        if (setAsmIndex(AssemblyDirection::ASM_HORIZONTAL) != ErrorCode::OK)
        {
            ESP_LOGE(TAG, "Failed to set assembly direction to horizontal");
            return ErrorCode::ERROR;
        }
        else
        {
            ESP_LOGI(TAG, "Assembly direction set to horizontal successfully, reboot the IMU to take effect");
        }
    }
    else
    {
        ESP_LOGI(TAG, "Current assembly direction is already horizontal");
    }

    // 设置回传速率为100Hz
    if (setReturnRate(ReturnRateRange::RATE_100HZ) != ErrorCode::OK)
    {
        ESP_LOGE(TAG, "Failed to set return rate to 100Hz");
        return ErrorCode::ERROR;
    }

    // 设备主动返回内容设置
    uint8_t set = 0x00;
    set |= IMU901_UPLOAD_ATTITUDE_BIT;
    if (setReturnSet(set) != ErrorCode::OK)
    {
        ESP_LOGE(TAG, "Failed to set return content %02X", set);
        return ErrorCode::ERROR;
    }
    else
    {
        ESP_LOGI(TAG, "Return content set to %02X", set);
    }

    // 主动请求设备返回当前 FSR 设置
    requestGyroFsr();
    requestAccelFsr();

    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_GYRO_FULL_SCALE_RANGE_RECEIVE_EVENT | IMU901_ACCEL_FULL_SCALE_RANGE_RECEIVE_EVENT, pdTRUE, pdTRUE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & (IMU901_GYRO_FULL_SCALE_RANGE_RECEIVE_EVENT | IMU901_ACCEL_FULL_SCALE_RANGE_RECEIVE_EVENT)) !=
        (IMU901_GYRO_FULL_SCALE_RANGE_RECEIVE_EVENT | IMU901_ACCEL_FULL_SCALE_RANGE_RECEIVE_EVENT))
    {
        ESP_LOGE(TAG, "Timeout waiting for FSR settings");
        return ErrorCode::TIMEOUT;
    }

    // 保存设置到Flash
    if (saveCurrentConfig() != ErrorCode::OK)
    {
        ESP_LOGE(TAG, "Failed to send save settings command");
        return ErrorCode::ERROR;
    }

    return ErrorCode::OK;
}

/**
 * @brief 停止驱动并释放资源
 *
 * 删除事件组并停止底层 IO。
 */
void IMU901::stop()
{
    vEventGroupDelete(event_group_handle_);
    io_.stop();
}

/**
 * @brief 注册主动上报帧的处理函数
 *
 * @param frame_id 帧 ID（UploadFrameId）
 * @param h 处理函数，接收解析后的负载数据
 */
void IMU901::upLoadOn(uint8_t frame_id, Handler h)
{
    std::lock_guard<std::mutex> lk(mutex_);
    upload_handlers_.push_back({frame_id, std::move(h)});
}

/**
 * @brief 注册 ACK/寄存器应答帧的处理函数
 *
 * @param frame_id 帧 ID（RegFrameId）
 * @param h 处理函数，接收解析后的负载数据
 */
void IMU901::ACKOn(uint8_t frame_id, Handler h)
{
    std::lock_guard<std::mutex> lk(mutex_);
    ack_handlers_.push_back({frame_id, std::move(h)});
}

/**
 * @brief 发送读取寄存器的命令帧
 *
 * 按协议构造只含一个字节数据长度的读帧并写入底层 IO。
 * @param id 要读取的寄存器 ID
 * @return true 写入成功
 * @return false 写入失败
 */
bool IMU901::sendReadReg(uint8_t id)
{
    // 构造读寄存器帧：55 AF (id|0x80) len=1 data=0 checksum
    uint8_t buf[7];
    buf[0] = FRAME_HEAD_L;
    buf[1] = FRAME_HEAD_ACK_H;
    buf[2] = (uint8_t)(id | 0x80u);
    buf[3] = 1;
    buf[4] = 0;
    buf[5] = buf[0] + buf[1] + buf[2] + buf[3] + buf[4];
    return io_.write(buf, 6, timeout_ms_);
}

/**
 * @brief 发送写寄存器的命令帧
 *
 * 按协议构造写帧并写入底层 IO。
 * @param id 要写入的寄存器 ID
 * @param data 指向待写入字节的缓冲区
 * @param len 待写入字节数，必须在 1..FRAME_DAT_MAX_SIZE 之间
 * @return true 写入成功
 * @return false 参数或写入失败
 */
bool IMU901::sendWriteReg(uint8_t id, const uint8_t *data, size_t len)
{
    if (len == 0 || len > IMU901::FRAME_DAT_MAX_SIZE)
        return false;
    std::vector<uint8_t> buf;
    buf.reserve(2 + 2 + len + 1);
    buf.push_back(FRAME_HEAD_L);
    buf.push_back(FRAME_HEAD_ACK_H);
    buf.push_back((uint8_t)id);
    buf.push_back((uint8_t)len);
    for (size_t i = 0; i < len; ++i)
        buf.push_back(data[i]);
    uint8_t sum = 0;
    for (size_t i = 0; i < buf.size(); ++i)
        sum += buf[i];
    buf.push_back(sum);
    return io_.write(buf.data(), buf.size(), timeout_ms_);
}

/**
 * @brief 重置帧解析器状态机
 *
 * 将解析状态回到等待帧头的初始状态，并清空相关缓存。
 */
void IMU901::resetParser()
{
    st_ = State::WAIT_HEAD_L;
    frame_head_l_ = 0;
    frame_head_h_ = 0;
    frame_id_ = 0;
    frame_len_ = 0;
    frame_dat_.clear();
    frame_checksum_ = 0;
    dat_index_ = 0;
}

/**
 * @brief 分发已完整接收并校验通过的帧到相应处理器
 *
 * @param head_h 高位帧头（用于区分 ACK 或 upload）
 * @param id 帧 ID
 * @param dat 负载字节向量
 */
void IMU901::handleCompleteFrame(uint8_t head_h, uint8_t id, const std::vector<uint8_t> &dat)
{
    // 校验长度上限已在解析时保证；根据帧头决定分发到 upload_handlers_ 或 ack_handlers_
    std::vector<Entry> snap;
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (head_h == FRAME_HEAD_UPLOAD_H)
        {
            snap = upload_handlers_;
        }
        else if (head_h == FRAME_HEAD_ACK_H)
        {
            snap = ack_handlers_;
        }
        else
        {
            // 未知高位帧头，忽略
            return;
        }
    }
    for (auto &e : snap)
    {
        if (e.id == id)
        {
            e.h(dat);
            break;
        }
    }
}

/**
 * @brief 字节流回调：喂给解析状态机逐字节解析帧
 *
 * 状态机确保帧头、长度和校验和正确后调用 handleCompleteFrame 分发。
 * @param data 输入字节缓冲
 * @param len 缓冲长度
 */
void IMU901::onBytes(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i)
    {
        uint8_t b = data[i];
        switch (st_)
        {
        case State::WAIT_HEAD_L:
            if (b == FRAME_HEAD_L)
            {
                frame_head_l_ = b;
                frame_checksum_ = b;
                st_ = State::WAIT_HEAD_H;
            }
            break;
        case State::WAIT_HEAD_H:
            if (b == FRAME_HEAD_UPLOAD_H || b == FRAME_HEAD_ACK_H)
            {
                frame_head_h_ = b;
                frame_checksum_ += b;
                st_ = State::WAIT_ID;
            }
            else
            {
                st_ = State::WAIT_HEAD_L;
            }
            break;
        case State::WAIT_ID:
            frame_id_ = b;
            frame_checksum_ += b;
            st_ = State::WAIT_LEN;
            break;
        case State::WAIT_LEN:
            if (b > IMU901::FRAME_DAT_MAX_SIZE)
            {
                // illegal len, reset
                st_ = State::WAIT_HEAD_L;
            }
            else
            {
                frame_len_ = b;
                frame_checksum_ += b;
                frame_dat_.clear();
                dat_index_ = 0;
                if (frame_len_ == 0)
                {
                    st_ = State::WAIT_SUM;
                }
                else
                {
                    st_ = State::WAIT_DAT;
                }
            }
            break;
        case State::WAIT_DAT:
            frame_dat_.push_back(b);
            frame_checksum_ += b;
            dat_index_++;
            if (dat_index_ >= frame_len_)
            {
                st_ = State::WAIT_SUM;
            }
            break;
        case State::WAIT_SUM:
            if (b == frame_checksum_)
            {
                // 完整且校验成功的帧
                handleCompleteFrame(frame_head_h_, frame_id_, frame_dat_);
            }
            // 无论是否校验成功，都重置准备下一帧
            resetParser();
            break;
        }
    }
}

// 按寄存器号升序实现：
/**
 * @brief 将当前配置保存到 IMU（写寄存器）
 *
 * 寄存器: REG_SAVE (0x00)
 *
 * @return IMU901::ErrorCode
 */
IMU901::ErrorCode IMU901::saveCurrentConfig()
{
    uint8_t data = 0x00;
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_SAVE), &data, 1))
    {
        return IMU901::ErrorCode::ERROR;
    }
    // SAVE 为只写指令，设备通常不回报确认帧；因此只要写成功即返回 OK
    return IMU901::ErrorCode::OK;
}

/**
 * @brief 启动 IMU 的传感器标定（写寄存器）
 *
 * 寄存器: REG_SENCAL (0x01)
 * 0x00 表示启动加速度计校准
 *
 * @return IMU901::ErrorCode
 */
// REG_SENCAL (0x01)
IMU901::ErrorCode IMU901::setIMUCalibration(CalibrateType type)
{
    uint8_t data = 0x00;
    switch (type)
    {
    case CalibrateType::CALIBRATE_ACCEL:
        data = 0x00;
        break;
    case CalibrateType::CALIBRATE_MAG:
        data = 0x01;
        break;
    case CalibrateType::CALIBRATE_BARO:
        data = 0x02;
        break;
    default:
        return IMU901::ErrorCode::ERROR;
    }

    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_SENCAL), &data, 1))
    {
        return IMU901::ErrorCode::ERROR;
    }
    // SENCAL 写指令通常无需要等待应答，直接返回
    return IMU901::ErrorCode::OK;
}

/**
 * @brief 读取传感器校准状态（读寄存器）
 *
 * 寄存器: REG_SENSTA (0x02)
 * 返回单字节状态，bit0 表示加速度计校准完成，bit2 表示陀螺仪校准完成。
 * 本函数为同步读：发送读命令并等待 ACK 后填充 out 参数。
 *
 * @param ready 若非空，写入是否已校准（根据具体状态位判定）
 * @return IMU901::ErrorCode
 */
// REG_SENSTA (0x02)
IMU901::ErrorCode IMU901::readSensorCalibrationStatus(bool *ready)
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_SENSTA)))
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_SENSTA_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_SENSTA_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;
    if (ready)
    {
        *ready = (sensta_status_.load() == 0x07u); // bit0 表示加速度计校准完成，bit1 表示磁力计校准完成，bit2 表示陀螺仪校准完成
    }
    return IMU901::ErrorCode::OK;
}

// REG_GYROFSR (0x03) 与 REG_ACCFSR (0x04) 的值通过 atomic getter 返回（见 header）
/**
 * @brief 异步发送读取陀螺仪满量程（REG_GYROFSR, 0x03）的命令帧
 *
 * 该函数仅发送读命令并立即返回；收到 ACK 后内部的 ACK 处理器会
 * 更新 `gyro_idx_`，后续可通过 `currentGyroFsrValue()` 读取物理值。
 */
IMU901::ErrorCode IMU901::requestGyroFsr()
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_GYROFSR)))
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

// REG_GYROFSR (0x03) - 设置陀螺仪满量程（同步）
IMU901::ErrorCode IMU901::setGyroFsr(IMU901::GyroFsrRange fsr)
{
    uint8_t idx = static_cast<uint8_t>(fsr);
    size_t gyro_fsr_count = sizeof(IMU901::gyro_fsr_table_) / sizeof(IMU901::gyro_fsr_table_[0]);
    if (idx >= gyro_fsr_count)
        return IMU901::ErrorCode::INVALID;

    uint8_t data = idx;
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_GYROFSR), &data, 1))
        return IMU901::ErrorCode::ERROR;
    // 写后主动读一次，等待 ACK 并刷新缓存
    if (requestGyroFsr() != IMU901::ErrorCode::OK)
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_GYRO_FULL_SCALE_RANGE_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_GYRO_FULL_SCALE_RANGE_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;

    if (gyro_idx_.load() != idx)
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

/**
 * @brief 异步发送读取加速度计满量程（REG_ACCFSR, 0x04）的命令帧
 *
 * 该函数仅发送读命令并立即返回；收到 ACK 后内部的 ACK 处理器会
 * 更新 `acc_idx_`，后续可通过 `currentAccelFsrValue()` 读取物理值。
 */
IMU901::ErrorCode IMU901::requestAccelFsr()
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_ACCFSR)))
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

// REG_ACCFSR (0x04) - 设置加速度计满量程（同步）
IMU901::ErrorCode IMU901::setAccelFsr(IMU901::AccelFsrRange afr)
{
    uint8_t idx = static_cast<uint8_t>(afr);
    size_t acc_fsr_count = sizeof(IMU901::acc_fsr_table_) / sizeof(IMU901::acc_fsr_table_[0]);
    if (idx >= acc_fsr_count)
        return IMU901::ErrorCode::INVALID;

    uint8_t data = idx;
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_ACCFSR), &data, 1))
        return IMU901::ErrorCode::ERROR;
    // 写后主动读一次，等待 ACK 并刷新缓存
    if (requestAccelFsr() != IMU901::ErrorCode::OK)
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_ACCEL_FULL_SCALE_RANGE_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_ACCEL_FULL_SCALE_RANGE_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;

    if (acc_idx_.load() != idx)
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

/**
 * @brief 读取陀螺仪带宽索引（读寄存器）
 *
 * 寄存器: REG_GYROBW (0x05)
 * @param idx 若非空，写入带宽索引值
 * @return IMU901::ErrorCode
 */
// REG_GYROBW (0x05)
IMU901::ErrorCode IMU901::readGyroBandwidth(uint8_t *idx)
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_GYROBW)))
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_GYRO_BW_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_GYRO_BW_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;
    if (idx)
        *idx = gyro_bw_idx_.load();
    return IMU901::ErrorCode::OK;
}

// REG_GYROBW (0x05) - 设置陀螺仪带宽（同步）
IMU901::ErrorCode IMU901::setGyroBandwidth(IMU901::GyroBandwidth bw)
{
    uint8_t idx = static_cast<uint8_t>(bw);
    size_t gyro_bw_count = sizeof(IMU901::gyro_bw_table_) / sizeof(IMU901::gyro_bw_table_[0]);
    if (idx >= gyro_bw_count)
        return IMU901::ErrorCode::INVALID;

    uint8_t data = idx;
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_GYROBW), &data, 1))
        return IMU901::ErrorCode::ERROR;
    // 写后主动读一次，等待 ACK 并刷新缓存
    {
        IMU901::ErrorCode ec = readGyroBandwidth(nullptr);
        if (ec != IMU901::ErrorCode::OK)
            return ec;
    }

    if (gyro_bw_idx_.load() != idx)
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

/**
 * @brief 读取加速度计带宽索引（读寄存器）
 *
 * 寄存器: REG_ACCBW (0x06)
 * @param idx 若非空，写入带宽索引值
 * @return IMU901::ErrorCode
 */
// REG_ACCBW (0x06)
IMU901::ErrorCode IMU901::readAccelBandwidth(uint8_t *idx)
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_ACCBW)))
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_ACCEL_BW_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_ACCEL_BW_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;
    if (idx)
        *idx = acc_bw_idx_.load();
    return IMU901::ErrorCode::OK;
}

// REG_ACCBW (0x06) - 设置加速度计带宽（同步）
IMU901::ErrorCode IMU901::setAccelBandwidth(IMU901::AccelBandwidth bw)
{
    uint8_t idx = static_cast<uint8_t>(bw);
    size_t acc_bw_count = sizeof(IMU901::acc_bw_table_) / sizeof(IMU901::acc_bw_table_[0]);
    if (idx >= acc_bw_count)
        return IMU901::ErrorCode::INVALID;

    uint8_t data = idx;
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_ACCBW), &data, 1))
        return IMU901::ErrorCode::ERROR;
    // 写后主动读一次，等待 ACK 并刷新缓存
    {
        IMU901::ErrorCode ec = readAccelBandwidth(nullptr);
        if (ec != IMU901::ErrorCode::OK)
            return ec;
    }

    if (acc_bw_idx_.load() != idx)
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

/**
 * @brief 读取波特率索引（读寄存器）
 *
 * 寄存器: REG_BAUD (0x07)
 * @param idx 若非空，写入当前波特率索引
 * @return IMU901::ErrorCode
 */
// REG_BAUD (0x07)
IMU901::ErrorCode IMU901::readBaudIndex(uint8_t *idx)
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_BAUD)))
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_BAUD_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_BAUD_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;
    if (idx)
        *idx = baud_idx_.load();
    return IMU901::ErrorCode::OK;
}

// REG_BAUD (0x07) - 设置波特率索引（同步）
IMU901::ErrorCode IMU901::setBaudIndex(IMU901::BaudRate baud)
{
    // BaudRate enum in header maps to literal baud values starting at 0x01..0x0B.
    // The device uses 0-based index into baud_table_, so convert: ui_idx = enum_value - 1
    uint8_t enum_val = static_cast<uint8_t>(baud);
    if (enum_val == 0)
        return IMU901::ErrorCode::INVALID;
    uint8_t ui_idx = static_cast<uint8_t>(enum_val - 1);
    size_t baud_count = sizeof(IMU901::baud_table_) / sizeof(IMU901::baud_table_[0]);
    if (ui_idx >= baud_count)
        return IMU901::ErrorCode::INVALID;

    uint8_t data = ui_idx;
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_BAUD), &data, 1))
        return IMU901::ErrorCode::ERROR;
    // 写后主动读一次，等待 ACK 并刷新缓存
    {
        IMU901::ErrorCode ec = readBaudIndex(nullptr);
        if (ec != IMU901::ErrorCode::OK)
            return ec;
    }

    if (baud_idx_.load() != ui_idx)
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

/**
 * @brief 读取回传设置（读寄存器）
 *
 * 寄存器: REG_RETURNSET (0x08)
 * @param value 若非空，写入回传设置字节
 * @return IMU901::ErrorCode
 */
// REG_RETURNSET (0x08)
IMU901::ErrorCode IMU901::readReturnSet(uint8_t *value)
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_RETURNSET)))
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_RETURNSET_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_RETURNSET_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;
    if (value)
        *value = returnset_value_.load();
    return IMU901::ErrorCode::OK;
}

// REG_RETURNSET (0x08) - 设置回传内容字节（同步）
IMU901::ErrorCode IMU901::setReturnSet(uint8_t value)
{
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_RETURNSET), &value, 1))
        return IMU901::ErrorCode::ERROR;

    IMU901::ErrorCode ec = readReturnSet(nullptr);
    if (ec != IMU901::ErrorCode::OK)
        return ec;

    if (returnset_value_.load() != value)
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

/**
 * @brief 读取回传速率索引（读寄存器）
 *
 * 寄存器: REG_RETURNRATE (0x0A)
 * @param idx 若非空，写入回传速率索引
 * @return IMU901::ErrorCode
 */
// REG_RETURNRATE (0x0A)
IMU901::ErrorCode IMU901::readReturnRate(uint8_t *idx)
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_RETURNRATE)))
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_RETURNRATE_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_RETURNRATE_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;
    if (idx)
        *idx = returnrate_idx_.load();
    return IMU901::ErrorCode::OK;
}

// REG_RETURNRATE (0x0A) - 设置回传速率索引（同步）
IMU901::ErrorCode IMU901::setReturnRate(IMU901::ReturnRateRange idx)
{
    uint8_t ui_idx = static_cast<uint8_t>(idx);
    size_t rr_count = sizeof(IMU901::returnrate_table_) / sizeof(IMU901::returnrate_table_[0]);
    if (ui_idx >= rr_count)
        return IMU901::ErrorCode::INVALID;

    uint8_t data = ui_idx;
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_RETURNRATE), &data, 1))
        return IMU901::ErrorCode::ERROR;

    IMU901::ErrorCode ec = readReturnRate(nullptr);
    if (ec != IMU901::ErrorCode::OK)
        return ec;

    if (returnrate_idx_.load() != ui_idx)
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

/**
 * @brief 读取算法索引（读寄存器）
 *
 * 寄存器: REG_ALG (0x0B)
 * @param idx 若非空，写入算法索引
 * @return IMU901::ErrorCode
 */
// REG_ALG (0x0B)
IMU901::ErrorCode IMU901::readAlgIndex(uint8_t *idx)
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_ALG)))
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_ALG_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_ALG_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;
    if (idx)
        *idx = alg_idx_.load();
    return IMU901::ErrorCode::OK;
}

// REG_ALG (0x0B) - 设置算法索引（同步）
IMU901::ErrorCode IMU901::setAlgIndex(IMU901::Algorithm idx)
{
    uint8_t ui_idx = static_cast<uint8_t>(idx);
    size_t alg_count = sizeof(alg_name_table_) / sizeof(alg_name_table_[0]);
    if (ui_idx >= alg_count)
        return IMU901::ErrorCode::INVALID;

    uint8_t data = ui_idx;
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_ALG), &data, 1))
        return IMU901::ErrorCode::ERROR;
    // 写后主动读一次，等待 ACK 并刷新缓存
    {
        IMU901::ErrorCode ec = readAlgIndex(nullptr);
        if (ec != IMU901::ErrorCode::OK)
            return ec;
    }

    if (alg_idx_.load() != ui_idx)
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

/**
 * @brief 读取安装方向索引（读寄存器）
 *
 * 寄存器: REG_ASM (0x0C)
 * @param idx 若非空，写入安装方向索引
 * @return IMU901::ErrorCode
 */
// REG_ASM (0x0C)
IMU901::ErrorCode IMU901::readAsmIndex(uint8_t *idx)
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_ASM)))
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_ASM_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_ASM_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;
    if (idx)
        *idx = asm_idx_.load();
    return IMU901::ErrorCode::OK;
}

// REG_ASM (0x0C) - 设置安装方向索引（同步）
IMU901::ErrorCode IMU901::setAsmIndex(IMU901::AssemblyDirection idx)
{
    uint8_t ui_idx = static_cast<uint8_t>(idx);
    size_t asm_count = sizeof(asm_name_table_) / sizeof(asm_name_table_[0]);
    if (ui_idx >= asm_count)
        return IMU901::ErrorCode::INVALID;

    uint8_t data = ui_idx;
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_ASM), &data, 1))
        return IMU901::ErrorCode::ERROR;
    // 写后主动读一次，等待 ACK 并刷新缓存
    {
        IMU901::ErrorCode ec = readAsmIndex(nullptr);
        if (ec != IMU901::ErrorCode::OK)
            return ec;
    }

    if (asm_idx_.load() != ui_idx)
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

/**
 * @brief 读取陀螺仪自校准状态（读寄存器）
 *
 * 寄存器: REG_GAUCAL (0x0D)
 * @param state 若非空，写入自校准状态字节
 * @return IMU901::ErrorCode
 */
// REG_GAUCAL (0x0D)
IMU901::ErrorCode IMU901::readGyroAutoCal(uint8_t *state)
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_GAUCAL)))
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_GAUCAL_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_GAUCAL_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;
    if (state)
        *state = gauc_al_.load();
    return IMU901::ErrorCode::OK;
}

// REG_GAUCAL (0x0D) - 设置陀螺仪自校准（同步）
IMU901::ErrorCode IMU901::setGyroAutoCal(IMU901::BaroAutoCalState state)
{
    uint8_t data = static_cast<uint8_t>(state);
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_GAUCAL), &data, 1))
        return IMU901::ErrorCode::ERROR;
    // 写后使用 read* 函数内部等待事件
    {
        IMU901::ErrorCode ec = readGyroAutoCal(nullptr);
        if (ec != IMU901::ErrorCode::OK)
            return ec;
    }
    if (gauc_al_.load() != data)
        return IMU901::ErrorCode::ERROR;
    return IMU901::ErrorCode::OK;
}

// REG_BAUCAL (0x0E)
IMU901::ErrorCode IMU901::readBaroAutoCal(uint8_t *state)
{
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_BAUCAL)))
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_BAUCAL_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_BAUCAL_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;
    if (state)
        *state = bauc_al_.load();
    return IMU901::ErrorCode::OK;
}
// REG_BAUCAL (0x0E) - 设置气压计自校准（同步）
IMU901::ErrorCode IMU901::setBaroAutoCal(IMU901::BaroAutoCalState state)
{
    uint8_t data = static_cast<uint8_t>(state);
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_BAUCAL), &data, 1))
    {
        return IMU901::ErrorCode::ERROR;
    }
    // 写后使用 read* 函数内部等待事件
    {
        IMU901::ErrorCode ec = readBaroAutoCal(nullptr);
        if (ec != IMU901::ErrorCode::OK)
            return ec;
    }
    if (bauc_al_.load() != data)
        return IMU901::ErrorCode::ERROR;

    return IMU901::ErrorCode::OK;
}

/**
 * @brief 设置 LED 状态（写寄存器并等待 ACK）
 *
 * 寄存器: REG_LEDOFF (0x0F)
 * @param state LED 状态枚举
 * @return IMU901::ErrorCode
 */
// REG_LEDOFF (0x0F)
IMU901::ErrorCode IMU901::setLedState(IMU901::LedState state)
{
    uint8_t data = static_cast<uint8_t>(state);
    if (!sendWriteReg(static_cast<uint8_t>(RegFrameId::REG_LEDOFF), &data, 1))
    {
        return IMU901::ErrorCode::ERROR;
    }
    // 写后主动读一次，依赖 read* 内部等待事件
    // 若设备支持读取 LED 状态，则发送读命令确认；否则直接校验原子缓存
    if (!sendReadReg(static_cast<uint8_t>(RegFrameId::REG_LEDOFF)))
        return IMU901::ErrorCode::ERROR;
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, IMU901_LED_STATE_RECEIVE_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & IMU901_LED_STATE_RECEIVE_EVENT) == 0)
        return IMU901::ErrorCode::TIMEOUT;
    if (led_state_.load() != state)
        return IMU901::ErrorCode::ERROR;

    return IMU901::ErrorCode::OK;
}

/**
 * @brief 获取端口模式
 *
 * 对应寄存器: REG_D0MODE..REG_D3MODE (0x10..0x13)
 * @param port Port_t 枚举
 * @return IMU901::PortMode
 */
// REG_D0MODE..REG_D3MODE (0x10..0x13)
IMU901::PortMode IMU901::getPortMode(Port_t port) const
{
    switch (port)
    {
    case Port_t::D0:
        return port_d0_mode_.load();
    case Port_t::D1:
        return port_d1_mode_.load();
    case Port_t::D2:
        return port_d2_mode_.load();
    case Port_t::D3:
        return port_d3_mode_.load();
    default:
        return PortMode::ANALOG_INPUT; // 默认返回，实际不会到达
    }
}

/**
 * @brief 设置端口模式并等待设备 ACK
 *
 * 对应寄存器: REG_D0MODE..REG_D3MODE (0x10..0x13)
 * @param port 要设置的端口
 * @param mode 目标模式
 * @return IMU901::ErrorCode
 */
IMU901::ErrorCode IMU901::setPortMode(Port_t port, PortMode mode)
{
    uint8_t reg_id = 0xFF;
    EventBits_t wait_bit = IMU901_PORT_MODE_RECEIVE_EVENT;

    switch (port)
    {
    case Port_t::D0:
        reg_id = static_cast<uint8_t>(RegFrameId::REG_D0MODE);
        break;
    case Port_t::D1:
        reg_id = static_cast<uint8_t>(RegFrameId::REG_D1MODE);
        break;
    case Port_t::D2:
        reg_id = static_cast<uint8_t>(RegFrameId::REG_D2MODE);
        break;
    case Port_t::D3:
        reg_id = static_cast<uint8_t>(RegFrameId::REG_D3MODE);
        break;
    default:
        return IMU901::ErrorCode::INVALID;
    }

    uint8_t data = static_cast<uint8_t>(mode);
    if (!sendWriteReg(reg_id, &data, 1))
    {
        return IMU901::ErrorCode::ERROR;
    }
    // 写后主动读该寄存器，等待在 read 内部完成
    if (!sendReadReg(reg_id))
    {
        return IMU901::ErrorCode::ERROR;
    }
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, wait_bit, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & wait_bit) == 0)
    {
        return IMU901::ErrorCode::TIMEOUT;
    }

    // 校验实际载入的端口模式
    PortMode actual;
    switch (port)
    {
    case Port_t::D0:
        actual = port_d0_mode_.load();
        break;
    case Port_t::D1:
        actual = port_d1_mode_.load();
        break;
    case Port_t::D2:
        actual = port_d2_mode_.load();
        break;
    case Port_t::D3:
        actual = port_d3_mode_.load();
        break;
    default:
        return IMU901::ErrorCode::INVALID;
    }

    if (actual != mode)
    {
        return IMU901::ErrorCode::ERROR;
    }

    return IMU901::ErrorCode::OK;
}

/**
 * @brief 设置端口 PWM 脉宽并等待 ACK
 *
 * 对应寄存器: REG_D1PULSE (0x16) / REG_D3PULSE (0x1A)
 * @param port 仅支持 D1 或 D3
 * @param pulse 脉宽值 (16-bit)
 * @return IMU901::ErrorCode
 */
// REG_D1PULSE/REG_D3PULSE (0x16/0x1A)
IMU901::ErrorCode IMU901::setPortPwmPulse(Port_t port, uint16_t pulse)
{
    uint8_t reg_id = 0xFF;
    EventBits_t wait_bit = 0;

    if (port == Port_t::D1)
    {
        reg_id = static_cast<uint8_t>(RegFrameId::REG_D1PULSE);
        wait_bit = IMU901_PORT_D1_PWM_PULSE_RECEIVE_EVENT;
    }
    else if (port == Port_t::D3)
    {
        reg_id = static_cast<uint8_t>(RegFrameId::REG_D3PULSE);
        wait_bit = IMU901_PORT_D3_PWM_PULSE_RECEIVE_EVENT;
    }
    else
    {
        return IMU901::ErrorCode::INVALID;
    }

    uint8_t data[2];
    data[0] = static_cast<uint8_t>(pulse & 0xFFu);
    data[1] = static_cast<uint8_t>((pulse >> 8) & 0xFFu);

    if (!sendWriteReg(reg_id, data, 2))
    {
        return IMU901::ErrorCode::ERROR;
    }
    // 写后主动读该寄存器，等待在 read 内部完成
    if (!sendReadReg(reg_id))
    {
        return IMU901::ErrorCode::ERROR;
    }
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, wait_bit, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & wait_bit) == 0)
    {
        return IMU901::ErrorCode::TIMEOUT;
    }

    uint16_t actual = 0;
    if (port == Port_t::D1)
    {
        actual = port_d1_pwm_pulse_.load();
    }
    else
    {
        actual = port_d3_pwm_pulse_.load();
    }

    if (actual != pulse)
    {
        return IMU901::ErrorCode::ERROR;
    }

    return IMU901::ErrorCode::OK;
}

/**
 * @brief 设置端口 PWM 周期并等待 ACK
 *
 * 对应寄存器: REG_D1PERIOD (0x1F) / REG_D3PERIOD (0x23)
 * @param port 仅支持 D1 或 D3
 * @param period 周期值 (16-bit)
 * @return IMU901::ErrorCode
 */
// REG_D1PERIOD/REG_D3PERIOD (0x1F/0x23)
IMU901::ErrorCode IMU901::setPortPwmPeriod(Port_t port, uint16_t period)
{
    uint8_t reg_id = 0xFF;
    EventBits_t wait_bit = 0;

    if (port == Port_t::D1)
    {
        reg_id = static_cast<uint8_t>(RegFrameId::REG_D1PERIOD);
        wait_bit = IMU901_PORT_D1_PWM_PERIOD_RECEIVE_EVENT;
    }
    else if (port == Port_t::D3)
    {
        reg_id = static_cast<uint8_t>(RegFrameId::REG_D3PERIOD);
        wait_bit = IMU901_PORT_D3_PWM_PERIOD_RECEIVE_EVENT;
    }
    else
    {
        return IMU901::ErrorCode::INVALID;
    }

    uint8_t data[2];
    data[0] = static_cast<uint8_t>(period & 0xFFu);
    data[1] = static_cast<uint8_t>((period >> 8) & 0xFFu);

    if (!sendWriteReg(reg_id, data, 2))
    {
        return IMU901::ErrorCode::ERROR;
    }
    // 写后主动读该寄存器，等待在 read 内部完成
    if (!sendReadReg(reg_id))
    {
        return IMU901::ErrorCode::ERROR;
    }
    EventBits_t bits = xEventGroupWaitBits(event_group_handle_, wait_bit, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms_));
    if ((bits & wait_bit) == 0)
    {
        return IMU901::ErrorCode::TIMEOUT;
    }

    uint16_t actual = 0;
    if (port == Port_t::D1)
    {
        actual = port_d1_pwm_period_.load();
    }
    else
    {
        actual = port_d3_pwm_period_.load();
    }

    if (actual != period)
    {
        return IMU901::ErrorCode::ERROR;
    }

    return IMU901::ErrorCode::OK;
}

void IMU901::ACKHandleRegister()
{
    // 按寄存器号升序注册 ACK 处理器（便于维护）

    /* REG_SENSTA (0x02) - 传感器校准状态 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_SENSTA), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_SENSTA");
                return;
            }
            uint8_t status = payload[0];
            sensta_status_.store(status);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_SENSTA_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Sensor calibration status: 0x%02X", status); });

    /* REG_GYROFSR (0x03) - 陀螺仪满量程 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_GYROFSR), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_GYROFSR");
                return;
            }
            uint8_t fsr = payload[0];
            size_t gyro_fsr_count = sizeof(IMU901::gyro_fsr_table_) / sizeof(IMU901::gyro_fsr_table_[0]);
            if (fsr >= gyro_fsr_count)
            {
                ESP_LOGW(TAG, "Invalid gyro fsr index: %u (max %u)", fsr, (unsigned)gyro_fsr_count - 1);
                return;
            }
            gyro_idx_.store(fsr);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_GYRO_FULL_SCALE_RANGE_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Gyro Full Scale Range: %u", fsr); });

    /* REG_ACCFSR (0x04) - 加速度计满量程 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_ACCFSR), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_ACCFSR");
                return;
            }
            uint8_t fsr = payload[0];
            size_t acc_fsr_count = sizeof(IMU901::acc_fsr_table_) / sizeof(IMU901::acc_fsr_table_[0]);
            if (fsr >= acc_fsr_count)
            {
                ESP_LOGW(TAG, "Invalid accel fsr index: %u (max %u)", fsr, (unsigned)acc_fsr_count - 1);
                return;
            }
            acc_idx_.store(fsr);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_ACCEL_FULL_SCALE_RANGE_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Accel Full Scale Range: %u", fsr); });

    /* REG_GYROBW (0x05) - 陀螺仪带宽 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_GYROBW), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_GYROBW");
                return;
            }
            uint8_t idx = payload[0];
            size_t gyro_bw_count = sizeof(IMU901::gyro_bw_table_) / sizeof(IMU901::gyro_bw_table_[0]);
            if (idx >= gyro_bw_count)
            {
                ESP_LOGW(TAG, "Invalid gyro bw idx: %u (max %u)", idx, (unsigned)gyro_bw_count - 1);
                return;
            }
            gyro_bw_idx_.store(idx);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_GYRO_BW_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Gyro bandwidth idx: %u", idx); });

    /* REG_ACCBW (0x06) - 加速度计带宽 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_ACCBW), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_ACCBW");
                return;
            }
            uint8_t idx = payload[0];
            size_t acc_bw_count = sizeof(IMU901::acc_bw_table_) / sizeof(IMU901::acc_bw_table_[0]);
            if (idx >= acc_bw_count)
            {
                ESP_LOGW(TAG, "Invalid accel bw idx: %u (max %u)", idx, (unsigned)acc_bw_count - 1);
                return;
            }
            acc_bw_idx_.store(idx);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_ACCEL_BW_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Accel bandwidth idx: %u", idx); });

    /* REG_BAUD (0x07) - 波特率 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_BAUD), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_BAUD");
                return;
            }
            uint8_t idx = payload[0];
            size_t baud_count = sizeof(IMU901::baud_table_) / sizeof(IMU901::baud_table_[0]);
            if (idx >= baud_count)
            {
                ESP_LOGW(TAG, "Invalid baud idx: %u (max %u)", idx, (unsigned)baud_count - 1);
                return;
            }
            baud_idx_.store(idx);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_BAUD_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Baud idx: %u", idx); });

    /* REG_RETURNSET (0x08) - 回传设置 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_RETURNSET), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_RETURNSET");
                return;
            }
            uint8_t v = payload[0];
            returnset_value_.store(v);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_RETURNSET_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "ReturnSet value: 0x%02X", v); });

    /* REG_RETURNRATE (0x0A) - 回传速率 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_RETURNRATE), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_RETURNRATE");
                return;
            }
            uint8_t idx = payload[0];
            size_t rr_count = sizeof(IMU901::returnrate_table_) / sizeof(IMU901::returnrate_table_[0]);
            if (idx >= rr_count)
            {
                ESP_LOGW(TAG, "Invalid returnrate idx: %u (max %u)", idx, (unsigned)rr_count - 1);
                return;
            }
            returnrate_idx_.store(idx);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_RETURNRATE_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "ReturnRate idx: %u", idx); });

    /* REG_ALG (0x0B) - 算法选择 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_ALG), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_ALG");
                return;
            }
            uint8_t v = payload[0];
            size_t alg_count = (sizeof(alg_name_table_) / sizeof(alg_name_table_[0]));
            if (v >= alg_count)
            {
                ESP_LOGW(TAG, "Invalid ALG idx: %u (max %u)", v, (unsigned)alg_count - 1);
                return;
            }
            alg_idx_.store(v);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_ALG_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "ALG idx: %u", v); });

    /* REG_ASM (0x0C) - 安装方向 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_ASM), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_ASM");
                return;
            }
            uint8_t v = payload[0];
            size_t asm_count = (sizeof(asm_name_table_) / sizeof(asm_name_table_[0]));
            if (v >= asm_count)
            {
                ESP_LOGW(TAG, "Invalid ASM idx: %u (max %u)", v, (unsigned)asm_count - 1);
                return;
            }
            asm_idx_.store(v);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_ASM_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "ASM idx: %u", v); });

    /* REG_GAUCAL (0x0D) - 陀螺仪自校准 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_GAUCAL), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_GAUCAL");
                return;
            }
            uint8_t v = payload[0];
            if (v > 1)
            {
                ESP_LOGW(TAG, "Invalid GAUCAL value: %u (expected 0 or 1)", v);
                return;
            }
            gauc_al_.store(v);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_GAUCAL_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "GAUCAL: %u", v); });

    /* REG_BAUCAL (0x0E) - 气压计自校准 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_BAUCAL), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_BAUCAL");
                return;
            }
            uint8_t v = payload[0];
            if (v > 1)
            {
                ESP_LOGW(TAG, "Invalid BAUCAL value: %u (expected 0 or 1)", v);
                return;
            }
            bauc_al_.store(v);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_BAUCAL_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "BAUCAL: %u", v); });

    /* REG_LEDOFF (0x0F) - LED 状态 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_LEDOFF), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_LEDOFF");
                return;
            }
            LedState state = static_cast<LedState>(payload[0]);
            led_state_.store(state);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_LED_STATE_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "LED State: %s", state == LedState::ON ? "ON" : "OFF"); });

    /* REG_D0MODE..REG_D3MODE (0x10..0x13) - 端口模式 */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_D0MODE), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_D0MODE");
                return;
            }
            uint8_t mode = payload[0];
            port_d0_mode_.store(static_cast<PortMode>(mode));
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_PORT_MODE_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Port D0 Mode: %u", mode); });

    ACKOn(static_cast<uint8_t>(RegFrameId::REG_D1MODE), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_D1MODE");
                return;
            }
            uint8_t mode = payload[0];
            port_d1_mode_.store(static_cast<PortMode>(mode));
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_PORT_MODE_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Port D1 Mode: %u", mode); });

    ACKOn(static_cast<uint8_t>(RegFrameId::REG_D2MODE), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_D2MODE");
                return;
            }
            uint8_t mode = payload[0];
            port_d2_mode_.store(static_cast<PortMode>(mode));
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_PORT_MODE_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Port D2 Mode: %u", mode); });

    ACKOn(static_cast<uint8_t>(RegFrameId::REG_D3MODE), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 1)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_D3MODE");
                return;
            }
            uint8_t mode = payload[0];
            port_d3_mode_.store(static_cast<PortMode>(mode));
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_PORT_MODE_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Port D3 Mode: %u", mode); });

    /* REG_D1PULSE (0x16) */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_D1PULSE), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 2)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_D1PULSE");
                return;
            }
            uint16_t pulse = static_cast<uint16_t>(payload[0]) | (static_cast<uint16_t>(payload[1]) << 8);
            port_d1_pwm_pulse_.store(pulse);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_PORT_D1_PWM_PULSE_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Port D1 PWM Pulse: %u", pulse); });

    /* REG_D3PULSE (0x1A) */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_D3PULSE), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 2)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_D3PULSE");
                return;
            }
            uint16_t pulse = static_cast<uint16_t>(payload[0]) | (static_cast<uint16_t>(payload[1]) << 8);
            port_d3_pwm_pulse_.store(pulse);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_PORT_D3_PWM_PULSE_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Port D3 PWM Pulse: %u", pulse); });

    /* REG_D1PERIOD (0x1F) */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_D1PERIOD), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 2)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_D1PERIOD");
                return;
            }
            uint16_t period = static_cast<uint16_t>(payload[0]) | (static_cast<uint16_t>(payload[1]) << 8);
            port_d1_pwm_period_.store(period);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_PORT_D1_PWM_PERIOD_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Port D1 PWM Period: %u", period); });

    /* REG_D3PERIOD (0x23) */
    ACKOn(static_cast<uint8_t>(RegFrameId::REG_D3PERIOD), [this](const std::vector<uint8_t> &payload)
          {
            if (payload.size() != 2)
            {
                ESP_LOGW(TAG, "Invalid payload size for REG_D3PERIOD");
                return;
            }
            uint16_t period = static_cast<uint16_t>(payload[0]) | (static_cast<uint16_t>(payload[1]) << 8);
            port_d3_pwm_period_.store(period);
            if (event_group_handle_)
            {
                xEventGroupSetBits(event_group_handle_, IMU901_PORT_D3_PWM_PERIOD_RECEIVE_EVENT);
            }
            ESP_LOGI(TAG, "Port D3 PWM Period: %u", period); });
}

void IMU901::upLoadHandleRegister()
{
    /*IMU901姿态角数据*/
    upLoadOn(static_cast<uint8_t>(UploadFrameId::ATTITUDE), [this](const std::vector<uint8_t> &payload)
             {
                 if (payload.size() != 6)
                 {
                     ESP_LOGW(TAG, "Invalid payload size for UPLOAD_ATTITUDE");
                     return;
                 }
                 // 使用内联函数解析小端 int16 并用预计算缩放因子转换为度
                 float roll = static_cast<float>(LE_TO_INT16_PTR(&payload[0])) * kInt16ToDeg;
                 float pitch = static_cast<float>(LE_TO_INT16_PTR(&payload[2])) * kInt16ToDeg;
                 float yaw = static_cast<float>(LE_TO_INT16_PTR(&payload[4])) * kInt16ToDeg;
                 attitude_data_.store(AttitudeData{roll, pitch, yaw});
                 if (event_group_handle_)
                 {
                     xEventGroupSetBits(event_group_handle_, IMU901_ATTITUDE_DATA_RECEIVE_EVENT);
                 }
                 // 主动上传的姿态角数据日志打印已注释，避免频繁打印占用过多资源
                 //  ESP_LOGI(TAG, "Attitude Data - Roll: %.2f, Pitch: %.2f, Yaw: %.2f", roll, pitch, yaw);
             });

    /*IMU901四元数数据*/
    upLoadOn(static_cast<uint8_t>(UploadFrameId::QUAT), [this](const std::vector<uint8_t> &payload)
             {
                 if (payload.size() != 8)
                 {
                     ESP_LOGW(TAG, "Invalid payload size for UPLOAD_QUATERNION");
                     return;
                 }
                 // 使用内联函数解析小端 int16 并转换为浮点数四元数分量
                 float w = static_cast<float>(LE_TO_INT16_PTR(&payload[0])) / 32768.0f;
                 float x = static_cast<float>(LE_TO_INT16_PTR(&payload[2])) / 32768.0f;
                 float y = static_cast<float>(LE_TO_INT16_PTR(&payload[4])) / 32768.0f;
                 float z = static_cast<float>(LE_TO_INT16_PTR(&payload[6])) / 32768.0f;
                 quaternion_data_.store(QuaternionData{w, x, y, z});
                 if (event_group_handle_)
                 {
                     xEventGroupSetBits(event_group_handle_, IMU901_QUAT_DATA_RECEIVE_EVENT);
                 }
                 // 主动上传的四元数数据日志打印已注释，避免频繁打印占用过多资源
                 // ESP_LOGI(TAG, "Quaternion Data - w: %.4f, x: %.4f, y: %.4f, z: %.4f", w, x, y, z);
             });

    /*IMU901陀螺仪与加速度计数据*/
    upLoadOn(static_cast<uint8_t>(UploadFrameId::GYRO_ACCE), [this](const std::vector<uint8_t> &payload)
             {
                 if (payload.size() != 12)
                 {
                     ESP_LOGW(TAG, "Invalid payload size for UPLOAD_GYRO_ACCE");
                     return;
                 }
                 // 使用内联函数解析小端 int16 并转换为浮点数
                 GyroData gyro;
                 gyro.raw.x = LE_TO_INT16_PTR(&payload[6]);
                 gyro.raw.y = LE_TO_INT16_PTR(&payload[8]);
                 gyro.raw.z = LE_TO_INT16_PTR(&payload[10]);
                 gyro.x = static_cast<float>(gyro.raw.x) / 32768.0f * currentGyroFsrValue();
                 gyro.y = static_cast<float>(gyro.raw.y) / 32768.0f * currentGyroFsrValue();
                 gyro.z = static_cast<float>(gyro.raw.z) / 32768.0f * currentGyroFsrValue();

                 AccelData accel;
                 accel.raw.x = LE_TO_INT16_PTR(&payload[0]);
                 accel.raw.y = LE_TO_INT16_PTR(&payload[2]);
                 accel.raw.z = LE_TO_INT16_PTR(&payload[4]);
                 accel.x = static_cast<float>(accel.raw.x) / 32768.0f * currentAccelFsrValue(); // 假设单位为 g
                 accel.y = static_cast<float>(accel.raw.y) / 32768.0f * currentAccelFsrValue();
                 accel.z = static_cast<float>(accel.raw.z) / 32768.0f * currentAccelFsrValue();

                gyro_data_.store(gyro);
                accel_data_.store(accel);
                if (event_group_handle_)
                {
                    xEventGroupSetBits(event_group_handle_, IMU901_GYRO_ACCE_DATA_RECEIVE_EVENT);
                } });

    /*IMU901磁力计数据*/
    upLoadOn(static_cast<uint8_t>(UploadFrameId::MAG), [this](const std::vector<uint8_t> &payload)
             {
                 if (payload.size() != 8)
                 {
                     ESP_LOGW(TAG, "Invalid payload size for UPLOAD_MAGNETOMETER");
                     return;
                 }
                 MagnetometerData mag;
                 mag.x = LE_TO_INT16_PTR(&payload[0]);
                 mag.y = LE_TO_INT16_PTR(&payload[2]);
                 mag.z = LE_TO_INT16_PTR(&payload[4]);
                 // 温度数据假设为 0.0f，实际应用中可能需要根据具体协议调整
                 mag.temperature = static_cast<float>(LE_TO_INT16_PTR(&payload[6]) / 100.0f);
                magnetometer_data_.store(mag);
                if (event_group_handle_)
                {
                    xEventGroupSetBits(event_group_handle_, IMU901_MAGNETOMETER_DATA_RECEIVE_EVENT);
                } });

    /*IMU901气压计数据*/
    upLoadOn(static_cast<uint8_t>(UploadFrameId::BARO), [this](const std::vector<uint8_t> &payload)
             {
                 if (payload.size() != 10)
                 {
                     ESP_LOGW(TAG, "Invalid payload size for UPLOAD_BAROMETER");
                     return;
                 }
                 BarometerData baro;
                 baro.pressure = LE_TO_INT32_PTR(&payload[0]);
                 baro.altitude = LE_TO_INT32_PTR(&payload[4]);
                 baro.temperature = static_cast<float>(LE_TO_INT16_PTR(&payload[8]) / 100.0f); // °C
                barometer_data_.store(baro);
                if (event_group_handle_)
                {
                    xEventGroupSetBits(event_group_handle_, IMU901_BAROMETER_DATA_RECEIVE_EVENT);
                } });
}
