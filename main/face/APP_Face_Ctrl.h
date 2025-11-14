#ifndef __APP_FACE_CTRL_H__
#define __APP_FACE_CTRL_H__

#include <stdint.h>
#include <stdlib.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <vector>

#define Limt(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))

// 常量定义
const int ENGINE_NUM = 30; // 舵机数量
const uint16_t DEFAULT_SPEED = 1000;
const uint16_t DEFAULT_TIME = 0;

extern const uint16_t max_pos[30]; // 最大位置数组
extern const uint16_t min_pos[30]; // 最小位置数组

// 力矩状态枚举
typedef enum
{
    TORQUE_OFF = 0,
    TORQUE_ON = 1,
    TORQUE_DAMP = 2 // 阻尼模式
} TorqueState;

// 舵机输入类:用于存储舵机的输入信息
class ServoInput
{
public:
    ServoInput(uint8_t id = 0, uint16_t position = 0, uint16_t speed = DEFAULT_SPEED, uint16_t time = DEFAULT_TIME);

    // Getters
    uint8_t getId() const { return id; }
    uint16_t getPosition() const { return position; }
    float getNorPosition() const { return nor_position; }
    uint16_t getSpeed() const { return speed; }
    uint16_t getTime() const { return time; }

    // Setters
    void setId(uint8_t id) { this->id = id; }
    void setPosition(uint16_t position) { this->position = position; }
    void setNorPosition(float nor_position) { this->nor_position = nor_position; }
    void setSpeed(uint16_t speed) { this->speed = speed; }
    void setTime(uint16_t time) { this->time = time; }

private:
    uint8_t id;         // 舵机ID
    uint16_t position;  // 目标位置
    float nor_position; // 归一化位置 0.0~1.0
    uint16_t speed;     // 速度
    uint16_t time;      // 时间
};

// 舵机状态类：用于存储舵机的状态信息
class ServoStatus
{
public:
    ServoStatus(uint8_t id = 0);

    // 更新舵机信息
    void updateInfo();

    // Getters
    uint8_t getId() const { return id; }
    int getPosition() const { return position; }
    int getSpeed() const { return speed; }
    int getLoad() const { return load; }
    int getVoltage() const { return voltage; }
    int getTemperature() const { return temperature; }
    int getMoveStatus() const { return moveStatus; }
    TorqueState getTorqueState() const { return torqueState; }

    // Setters
    void setId(uint8_t id) { this->id = id; }
    void setPosition(int position) { this->position = position; }
    void setSpeed(int speed) { this->speed = speed; }
    void setLoad(int load) { this->load = load; }
    void setVoltage(int voltage) { this->voltage = voltage; }
    void setTemperature(int temperature) { this->temperature = temperature; }
    void setMoveStatus(int moveStatus) { this->moveStatus = moveStatus; }
    void setTorqueState(TorqueState torqueState) { this->torqueState = torqueState; }

private:
    uint8_t id;              // 舵机ID
    int position;            // 当前位置
    int speed;               // 当前速度
    int load;                // 当前负载
    int voltage;             // 当前电压
    int temperature;         // 当前温度
    int moveStatus;          // 当前运动状态
    TorqueState torqueState; // 力矩状态
};

// 面部表情控制器类（单例模式）
class FaceController
{
public:
    // 获取单例实例
    static FaceController &getInstance();

    // 初始化控制器
    void init();

    // 运行控制器
    void FaceController_Loop();

    // 刷新舵机信息(Servo -> MCU)
    void refreshInfo();

    // 设置舵机目标位置
    void setServoPosition(const uint8_t servoId[], const float position[], const uint8_t servoIdN, bool isAction = true);

    // 设置舵机速度
    void setServoSpeed(const uint8_t servoId[], const uint16_t speed[], const uint8_t servoIdN, bool isAction = true);

    // 设置舵机运行时间
    void setServoTime(const uint8_t servoId[], const uint16_t time[], const uint8_t servoIdN, bool isAction = true);

    // 设置舵机力矩
    void setServoTorque(const uint8_t servoId[], const TorqueState torque[], const uint8_t servoIdN);

    // 获取舵机状态
    ServoStatus &getServoStatus(uint8_t servoId, bool isrefresh = false);

    // 获取舵机输入
    ServoInput &getServoInput(uint8_t servoId);

    // 获取任务句柄
    TaskHandle_t getTaskHandle() const { return taskHandle; }

private:
    // 私有构造函数和赋值运算符（单例模式）
    FaceController();
    FaceController(const FaceController &) = delete;
    FaceController &operator=(const FaceController &) = delete;

    // 发送舵机指令（MCU -> Servo）
    void setServo(uint8_t servoId);

    // 存储数据的成员变量

    std::vector<ServoStatus> statusList; // 舵机状态
    std::vector<ServoInput> inputs;      // 舵机输入
    TaskHandle_t taskHandle;
    SemaphoreHandle_t uart_mutex; // 串口互斥量，防止读写冲突
};

#endif /* __APP_FACE_CTRL_H__ */
