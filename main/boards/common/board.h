#ifndef BOARD_H
#define BOARD_H

#include <http.h>
#include <web_socket.h>
#include <mqtt.h>
#include <udp.h>
#include <string>
#include <network_interface.h>

#include "led/led.h"
#include "backlight.h"
#include "camera.h"
#include "assets.h"

void *create_board();
class AudioCodec;
class Display;
class Board
{
private:
    Board(const Board &) = delete;            // 禁用拷贝构造函数
    Board &operator=(const Board &) = delete; // 禁用赋值操作

protected:
    Board();
    std::string GenerateUuid();

    // 软件生成的设备唯一标识
    std::string uuid_;

public:
    static Board &GetInstance()
    {
        static Board *instance = static_cast<Board *>(create_board());
        return *instance;
    }

    virtual ~Board() = default;
    virtual std::string GetBoardType() = 0;
    virtual std::string GetUuid() { return uuid_; }
    virtual Backlight *GetBacklight() { return nullptr; }
    virtual Led *GetLed();
    virtual AudioCodec *GetAudioCodec() = 0;
    virtual bool GetTemperature(float &esp32temp);
    virtual Display *GetDisplay();
    virtual Camera *GetCamera();
    virtual NetworkInterface *GetNetwork() = 0;
    virtual void StartNetwork() = 0;
    virtual const char *GetNetworkStateIcon() = 0;
    virtual bool GetBatteryLevel(int &level, bool &charging, bool &discharging);
    virtual std::string GetSystemInfoJson();
    virtual void SetPowerSaveMode(bool enabled) = 0;
    virtual std::string GetBoardJson() = 0;
    virtual std::string GetDeviceStatusJson() = 0;
    virtual Assets *GetAssets();
    // 板级控制：可选的外置功放（经 EXIO 控制）使能。默认无操作。
    // 需要该能力的具体板卡应覆写该方法。
    virtual void SetExternalPAEnable(bool /*enabled*/) {}
    virtual int GetFaceUartNum() const { return 0; }
};

#define DECLARE_BOARD(BOARD_CLASS_NAME) \
    void *create_board()                \
    {                                   \
        return new BOARD_CLASS_NAME();  \
    }

/* C 端 API 在 board_c_api.cc 中实现，这里不再提供定义 */

#endif // BOARD_H
