#include <string.h>
#include <cmath>

#include "esp_log.h"

#include "SCSLib/SCS.h"
#include "SCSLib/SCSCL.h"
#include "APP_Face_Ctrl.h"

#define TAG "APP_Face_Ctrl"

// ServoInput类实现
ServoInput::ServoInput(uint8_t id, uint16_t position, uint16_t speed, uint16_t time)
    : id(id), position(position), speed(speed), time(time)
{
}

// ServoStatus类实现
ServoStatus::ServoStatus(uint8_t id)
    : id(id), position(0), speed(0), load(0), voltage(0), temperature(0), moveStatus(0)
{
}

void ServoStatus::updateInfo()
{
    int pos = 0, spd = 0, ld = 0, volt = 0, temp = 0, move = 0, torque = 0;

    // 尝试获取舵机反馈信息
    FeedBack(id);
    if (!getLastError())
    {
        position = ReadPos(-1);
        speed = ReadSpeed(-1);
        load = ReadLoad(-1);
        voltage = ReadVoltage(-1);
        temperature = ReadTemper(-1);
        moveStatus = ReadMove(-1);
    }
    else
    {
        ESP_LOGE(TAG, "ID:%d, FeedBack err,code = %d", id, getLastError());
        ESP_LOGI(TAG, "进行单独信息读取");

        // 单独信息读取
        pos = ReadPos(id);
        if (!getLastError())
        {
            position = pos;
            ESP_LOGI(TAG, "ID:%d,Servo position:%d", id, pos);
        }
        else
        {
            ESP_LOGE(TAG, "ID:%d,read position err,code = %d", id, getLastError());
        }

        volt = ReadVoltage(id);
        if (!getLastError())
        {
            voltage = volt;
            ESP_LOGI(TAG, "ID:%d,Servo Voltage:%d", id, volt);
        }
        else
        {
            ESP_LOGE(TAG, "ID:%d,read Voltage err,code = %d", id, getLastError());
        }

        temp = ReadTemper(id);
        if (!getLastError())
        {
            temperature = temp;
            ESP_LOGI(TAG, "ID:%d,Servo temperature:%d", id, temp);
        }
        else
        {
            ESP_LOGE(TAG, "ID:%d,read temperature err,code = %d", id, getLastError());
        }

        spd = ReadSpeed(id);
        if (!getLastError())
        {
            speed = spd;
            ESP_LOGI(TAG, "ID:%d,Servo Speed:%d", id, spd);
        }
        else
        {
            ESP_LOGE(TAG, "ID:%d,read Speed err,code = %d", id, getLastError());
        }

        ld = ReadLoad(id);
        if (!getLastError())
        {
            load = ld;
            ESP_LOGI(TAG, "ID:%d,Servo Load:%d", id, ld);
        }
        else
        {
            ESP_LOGE(TAG, "ID:%d,read Load err,code = %d", id, getLastError());
        }

        move = ReadMove(id);
        if (!getLastError())
        {
            moveStatus = move;
            ESP_LOGI(TAG, "ID:%d,Servo Move:%d", id, move);
        }
        else
        {
            ESP_LOGE(TAG, "ID:%d,read Move err,code = %d", id, getLastError());
        }
    }

    torque = ReadTorque(id);
    if (!getLastError())
    {
        torqueState = static_cast<TorqueState>(torque);
        ESP_LOGD(TAG, "ID:%d,Servo Torque:%d", id, torque);
    }
    else
    {
        ESP_LOGE(TAG, "ID:%d,read Torque err,code = %d", id, getLastError());
    }
}

// FaceController类实现 - 单例模式
FaceController &FaceController::getInstance()
{
    static FaceController instance;
    return instance;
}

FaceController::FaceController()
{
    // 预分配内存，避免动态内存分配
    inputs.reserve(ENGINE_NUM);
    statusList.reserve(ENGINE_NUM);
    taskHandle = nullptr;
    uart_mutex = xSemaphoreCreateMutex();
    xSemaphoreGive(uart_mutex); // 初始化互斥量，确保其可用

    // 初始化容器
    for (int i = 0; i < ENGINE_NUM; ++i)
    {
        inputs.push_back(ServoInput(i + 1, 0, DEFAULT_SPEED, DEFAULT_TIME));
        statusList.push_back(ServoStatus(i + 1));
    }
}

void FaceController::init()
{
    setEnd(1); // SCS舵机为大端存储结构

    // 初始化舵机状态
    for (int i = 0; i < ENGINE_NUM; ++i)
    {
        statusList[i].setPosition(0);
        statusList[i].setSpeed(0);
        statusList[i].setLoad(0);
        statusList[i].setVoltage(0);
        statusList[i].setTemperature(0);
        statusList[i].setMoveStatus(0);
    }

    // 刷新舵机信息
    // refreshInfo();

    // 初始化输入
    for (int i = 0; i < ENGINE_NUM; ++i)
    {
        inputs[i].setId(i + 1);
        inputs[i].setPosition(statusList[i].getPosition());
        inputs[i].setSpeed(DEFAULT_SPEED);
        inputs[i].setTime(DEFAULT_TIME);
    }
    // 创建FreeRTOS任务
    // 注意：ESP-IDF中栈大小单位是字节，不是字（与原版FreeRTOS不同）
    taskHandle = nullptr;

    xTaskCreate([](void *pvParameters)
                { FaceController::getInstance().FaceController_Loop(); }, "FaceController_Loop", 4096, NULL, 5, &taskHandle);
}

void FaceController::refreshInfo()
{

    for (int i = 0; i < ENGINE_NUM; ++i)
    {
        xSemaphoreTake(uart_mutex, portMAX_DELAY); // 获取互斥量
        statusList[i].updateInfo();
        xSemaphoreGive(uart_mutex); // 释放互斥量
    }
}

void FaceController::setServo(uint8_t servoId)
{
    if (servoId > 0 && servoId <= ENGINE_NUM)
    {
        int index = servoId - 1;
        statusList[index].setTorqueState(TORQUE_ON);
        RegWritePos(
            inputs[index].getId(),
            inputs[index].getPosition(),
            inputs[index].getTime(),
            inputs[index].getSpeed());
    }
}

void FaceController::setServoPosition(const uint8_t servoId[], const float position[], const uint8_t servoIdN, bool isAction)
{
    if (servoIdN > 0 && servoIdN <= ENGINE_NUM)
    {
        for (int i = 0; i < servoIdN; ++i)
        {
            if (servoId[i] > 0 && servoId[i] <= ENGINE_NUM)
            {
                float limited_position = Limt(position[i], 0.0f, 1.0f);
                inputs[servoId[i] - 1].setNorPosition(limited_position);
                uint16_t max_pos_ = max_pos[servoId[i] - 1];
                uint16_t min_pos_ = min_pos[servoId[i] - 1];
                uint16_t position_ = min_pos_ + static_cast<uint16_t>(roundf(limited_position * (max_pos_ - min_pos_)));
                inputs[servoId[i] - 1].setPosition(position_);
            }
            else
            {
                ESP_LOGE(TAG, "Invalid servoId: %d", servoId[i]);
            }
        }

        if (isAction)
        {
            // 获取当前互斥量
            if (xSemaphoreTake(uart_mutex, portMAX_DELAY) == pdTRUE)
            {
                // 发送舵机指令
                for (int i = 0; i < servoIdN; ++i)
                {
                    setServo(servoId[i]);
                }
                RegWriteAction();           // 发送执行动作信号
                xSemaphoreGive(uart_mutex); // 释放互斥量
            }
            else
            {
                ESP_LOGE(TAG, "Failed to take uart_mutex");
            }
        }
    }
    else
    {
        ESP_LOGE(TAG, "Invalid servoIdN: %d", servoIdN);
    }
}

void FaceController::setServoSpeed(const uint8_t servoId[], const uint16_t speed[], const uint8_t servoIdN, bool isAction)
{
    if (servoIdN > 0 && servoIdN <= ENGINE_NUM)
    {
        for (int i = 0; i < servoIdN; ++i)
        {
            if (servoId[i] > 0 && servoId[i] <= ENGINE_NUM)
            {
                inputs[servoId[i] - 1].setSpeed(speed[i]);
            }
            else
            {
                ESP_LOGE(TAG, "Invalid servoId: %d", servoId[i]);
            }
        }

        if (isAction)
        {
            // 获取当前互斥量
            if (xSemaphoreTake(uart_mutex, portMAX_DELAY) == pdTRUE)
            {
                // 发送舵机指令
                for (int i = 0; i < servoIdN; ++i)
                {
                    setServo(servoId[i]);
                }
                RegWriteAction();           // 发送执行动作信号
                xSemaphoreGive(uart_mutex); // 释放互斥量
            }
            else
            {
                ESP_LOGE(TAG, "Failed to take uart_mutex");
            }
        }
    }
    else
    {
        ESP_LOGE(TAG, "Invalid servoIdN: %d", servoIdN);
    }
}

void FaceController::setServoTime(const uint8_t servoId[], const uint16_t time[], const uint8_t servoIdN, bool isAction)
{
    if (servoIdN > 0 && servoIdN <= ENGINE_NUM)
    {
        for (int i = 0; i < servoIdN; ++i)
        {
            if (servoId[i] > 0 && servoId[i] <= ENGINE_NUM)
            {
                inputs[servoId[i] - 1].setTime(time[i]);
            }
            else
            {
                ESP_LOGE(TAG, "Invalid servoId: %d", servoId[i]);
            }
        }

        if (isAction)
        {
            // 获取当前互斥量
            if (xSemaphoreTake(uart_mutex, portMAX_DELAY) == pdTRUE)
            {
                for (int i = 0; i < servoIdN; ++i)
                {
                    setServo(servoId[i]); // 发送指令
                }
                RegWriteAction();           // 发送执行动作信号
                xSemaphoreGive(uart_mutex); // 释放互斥量
            }
            else
            {
                ESP_LOGE(TAG, "Failed to take uart_mutex");
            }
        }
    }
    else
    {
        ESP_LOGE(TAG, "Invalid servoIdN: %d", servoIdN);
    }
}

void FaceController::setServoTorque(const uint8_t servoId[], const TorqueState torque[], const uint8_t servoIdN)
{
    if (servoIdN > 0 && servoIdN <= ENGINE_NUM)
    {
        for (int i = 0; i < servoIdN; ++i)
        {
            // 获取当前互斥量
            if (xSemaphoreTake(uart_mutex, portMAX_DELAY) == pdTRUE)
            {
                if (servoId[i] > 0 && servoId[i] <= ENGINE_NUM)
                {
                    if (torque[i] == TORQUE_OFF || torque[i] == TORQUE_ON || torque[i] == TORQUE_DAMP)
                    {
                        EnableTorque(servoId[i], torque[i]);
                        statusList[servoId[i] - 1].setTorqueState(torque[i]);
                    }
                    else
                    {
                        ESP_LOGE(TAG, "Invalid torque state: %d for servoId: %d", torque[i], servoId[i]);
                    }
                }
                else
                {
                    ESP_LOGE(TAG, "Invalid servoId: %d", servoId[i]);
                }
                xSemaphoreGive(uart_mutex); // 释放互斥量
            }
        }
    }
    else
    {
        ESP_LOGE(TAG, "Invalid servoIdN: %d", servoIdN);
    }
}

ServoStatus &FaceController::getServoStatus(uint8_t servoId, bool isrefresh)
{
    static ServoStatus dummy(0); // 用于无效索引时返回
    if (servoId > 0 && servoId <= ENGINE_NUM)
    {
        if (isrefresh)
        {
            statusList[servoId - 1].updateInfo();
        }
        return statusList[servoId - 1];
    }
    return dummy;
}

ServoInput &FaceController::getServoInput(uint8_t servoId)
{
    static ServoInput dummy(0); // 用于无效索引时返回
    if (servoId > 0 && servoId <= ENGINE_NUM)
    {
        return inputs[servoId - 1];
    }
    return dummy;
}

void FaceController::FaceController_Loop()
{
    // TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        refreshInfo(); // 刷新舵机信息

        vTaskDelay(pdMS_TO_TICKS(5000)); // 每5s执行一次
    }
}
