#include "ml307_board.h"
// #include "wifi_board.h"
#include "codecs/es8388_audio_codec.h"
#include "codecs/usb_audio_codec.h"
#include "display/display.h"
#include "application.h"
#include "button.h"
#include "sdkconfig.h"
#include "config.h"
#include "boards/common/i2c_device.h"
#include "assets/lang_config.h"

#include <esp_log.h>

#include <wifi_station.h>

#include "settings.h"

#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include <driver/uart.h>
#include "esp_ldo_regulator.h"
#include <dirent.h>
#include <sys/stat.h>
#include <string>
#include <memory>
#include <cstring>
#include <errno.h>
#define TAG "xiangjiachat-zhendianyuanzhi-p4"

class XL9555 : public I2cDevice
{
public:
    XL9555(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : I2cDevice(i2c_bus, addr)
    {
        WriteReg(0x06, 0x00);
        WriteReg(0x07, 0xf8);
    }

    void SetOutputState(uint8_t bit, uint8_t level)
    {
        uint16_t data;
        int index = bit;

        if (bit < 8)
        {
            data = ReadReg(0x02);
        }
        else
        {
            data = ReadReg(0x03);
            index -= 8;
        }
        ESP_LOGI(TAG, "read data=0x%02x, bit=%d, level=%d", data, bit, level);
        data = (data & ~(1 << index)) | (level << index);

        if (bit < 8)
        {
            WriteReg(0x02, data);
        }
        else
        {
            WriteReg(0x03, data);
        }
        ESP_LOGI(TAG, "write data=0x%02x", data);
    }

    bool GetInputState(uint8_t bit)
    {
        uint16_t data;
        int index = bit;

        if (bit < 8)
        {
            data = ReadReg(0x00);
        }
        else
        {
            data = ReadReg(0x01);
            index -= 8;
        }

        return (data & (1 << index)) != 0;
    }
};

class ES8388CMD_Test : public I2cDevice
{
public:
    // 单例接口
    static ES8388CMD_Test *Init(i2c_master_bus_handle_t i2c_bus, uint8_t addr)
    {
        if (!instance_)
        {
            instance_ = new ES8388CMD_Test(i2c_bus, addr);
        }
        return instance_;
    }

    static ES8388CMD_Test *Instance()
    {
        return instance_;
    }

    ES8388CMD_Test(const ES8388CMD_Test &) = delete;
    ES8388CMD_Test &operator=(const ES8388CMD_Test &) = delete;

    // 逐寄存器读一遍（调试用）
    void DumpRegs()
    {
        for (int i = 0; i < 0x36; i++)
        {
            uint8_t val = ReadReg(i);
            ESP_LOGI(TAG, "reg[0x%02x] = 0x%02x", i, val);
        }
    }

    // 重置命令序列游标
    void Reset() { cursor_ = 0; }

    // 是否已发送完全部命令
    bool Done() const { return cursor_ >= Count(); }

    // 触发一次：发送队列中的下一条命令（写或读校验）
    // 返回：true=已执行一条；false=已完成或发生错误
    bool StepNext()
    {
        if (Done())
        {
            ESP_LOGI(TAG, "ES8388CMD_Test: all %u commands done", (unsigned)Count());
            return false;
        }

        const Cmd &c = kCmds_[cursor_];
        bool ok = true;
        if (c.type == OpType::Write)
        {
            WriteReg(c.reg, c.value);
            ESP_LOGI(TAG, "ES8388CMD_Test[%u]: WR reg=0x%02x val=0x%02x",
                     (unsigned)cursor_, c.reg, c.value);
        }
        else // Read
        {
            uint8_t val = ReadReg(c.reg);
            if (c.has_expected)
            {
                bool match = (val == c.expected);
                ESP_LOGI(TAG, "ES8388CMD_Test[%u]: RD reg=0x%02x -> 0x%02x (expect 0x%02x) %s",
                         (unsigned)cursor_, c.reg, val, c.expected, match ? "match" : "MISMATCH");
                ok = match;
            }
            else
            {
                ESP_LOGI(TAG, "ES8388CMD_Test[%u]: RD reg=0x%02x -> 0x%02x",
                         (unsigned)cursor_, c.reg, val);
            }
        }

        // 前进到下一条
        cursor_++;
        return ok;
    }

    // 当前游标（已执行条数）
    size_t Cursor() const { return cursor_; }
    // 总条数
    size_t Count() const;

private:
    enum class OpType : uint8_t
    {
        Write,
        Read
    };
    struct Cmd
    {
        OpType type;
        uint8_t reg;
        uint8_t value;     // 写入值；读时忽略
        bool has_expected; // 读操作是否带期望值
        uint8_t expected;  // 期望读值（可用于校验）
    };

    // 命令序列声明（类外定义）
    static const Cmd kCmds_[];
    size_t cursor_ = 0;

    // 私有构造：通过 Init 创建
    ES8388CMD_Test(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : I2cDevice(i2c_bus, addr) {}
    static ES8388CMD_Test *instance_;
};

// 命令序列定义（按 CSV 顺序）
const ES8388CMD_Test::Cmd ES8388CMD_Test::kCmds_[] = {
    // 0 .. 8
    {ES8388CMD_Test::OpType::Write, 0x06, 0x81, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x01, 0x50, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x02, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x35, 0xA0, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x37, 0xD0, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x39, 0xD0, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x08, 0x01, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x04, 0xC0, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x00, 0x12, false, 0},
    // 9 .. 17
    {ES8388CMD_Test::OpType::Write, 0x17, 0x18, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x18, 0x02, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x26, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x27, 0x90, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x2A, 0x90, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x2B, 0x80, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x2D, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x1B, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x1A, 0x00, false, 0},
    // 18 .. 22
    {ES8388CMD_Test::OpType::Write, 0x2E, 0x1E, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x2F, 0x1E, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x30, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x31, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x04, 0x3C, false, 0},
    // 23 .. 31
    {ES8388CMD_Test::OpType::Write, 0x03, 0xFF, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x09, 0xBB, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x0A, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x0B, 0x02, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x0C, 0x0C, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x0D, 0x02, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x10, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x11, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x03, 0x09, false, 0},
    // 32 .. 42（读回+确认写）
    {ES8388CMD_Test::OpType::Read, 0x0C, 0x00, true, 0x0C},
    {ES8388CMD_Test::OpType::Write, 0x0C, 0x0C, false, 0},
    {ES8388CMD_Test::OpType::Read, 0x17, 0x00, true, 0x18},
    {ES8388CMD_Test::OpType::Write, 0x17, 0x18, false, 0},
    {ES8388CMD_Test::OpType::Read, 0x0C, 0x00, true, 0x0C},
    {ES8388CMD_Test::OpType::Write, 0x0C, 0x0C, false, 0},
    {ES8388CMD_Test::OpType::Read, 0x17, 0x00, true, 0x18},
    {ES8388CMD_Test::OpType::Write, 0x17, 0x18, false, 0},
    {ES8388CMD_Test::OpType::Read, 0x2B, 0x00, true, 0x80},
    {ES8388CMD_Test::OpType::Write, 0x2B, 0x80, false, 0},
    {ES8388CMD_Test::OpType::Read, 0x2B, 0x00, true, 0x80},
    // 43 .. 48
    {ES8388CMD_Test::OpType::Write, 0x03, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x04, 0x3C, false, 0},
    {ES8388CMD_Test::OpType::Read, 0x19, 0x00, true, 0x04},
    {ES8388CMD_Test::OpType::Write, 0x19, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x09, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x09, 0x88, false, 0},
    // 49 .. 56（再次读回确认）
    {ES8388CMD_Test::OpType::Read, 0x0C, 0x00, true, 0x0C},
    {ES8388CMD_Test::OpType::Write, 0x0C, 0x0C, false, 0},
    {ES8388CMD_Test::OpType::Read, 0x17, 0x00, true, 0x18},
    {ES8388CMD_Test::OpType::Write, 0x17, 0x18, false, 0},
    {ES8388CMD_Test::OpType::Read, 0x0C, 0x00, true, 0x0C},
    {ES8388CMD_Test::OpType::Write, 0x0C, 0x0C, false, 0},
    {ES8388CMD_Test::OpType::Read, 0x17, 0x00, true, 0x18},
    {ES8388CMD_Test::OpType::Write, 0x17, 0x18, false, 0},
    // 57 .. 66（音量拉低→回零；模拟音量设定）
    {ES8388CMD_Test::OpType::Write, 0x1B, 0xB8, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x1A, 0xB8, false, 0},
    {ES8388CMD_Test::OpType::Read, 0x19, 0x00, true, 0x00},
    {ES8388CMD_Test::OpType::Write, 0x19, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x1B, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x1A, 0x00, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x2E, 0x1E, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x2F, 0x1E, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x30, 0x1E, false, 0},
    {ES8388CMD_Test::OpType::Write, 0x31, 0x1E, false, 0},
};

size_t ES8388CMD_Test::Count() const { return sizeof(kCmds_) / sizeof(kCmds_[0]); }
ES8388CMD_Test *ES8388CMD_Test::instance_ = nullptr;

// class XiangJiaChat_ZhenDianYuanZhi_P4 : public WifiBoard
class XiangJiaChat_ZhenDianYuanZhi_P4 : public Ml307Board
{
private:
    Button boot_button_;
    // Button volume_up_button_;
    // Button volume_down_button_;
    i2c_master_bus_handle_t i2c_bus_;
    NoDisplay *display_;
    XL9555 *xl9555_ = nullptr;
    ES8388CMD_Test *es8388_cmd_ = nullptr; // ES8388 I2C 命令逐步发送器
    sdmmc_card_t *card = NULL;
    const char *mount_point = MOUNT_POINT;

    // (USB UAC 初始化逻辑已迁移至 UsbAudioCodec 模块)

    // 递归打印 base_path 下的所有文件（相对 base_path 的路径）
    static void ListFilesRecursive(const char *base_path, const char *rel_path)
    {
        const bool has_rel = (rel_path && rel_path[0] != '\0');
        std::string current = has_rel ? (std::string(base_path) + "/" + rel_path) : std::string(base_path);

        DIR *dir = opendir(current.c_str());
        if (!dir)
        {
            ESP_LOGW("sdmmc", "opendir failed: %s (errno=%d)", current.c_str(), errno);
            return;
        }

        struct dirent *ent;
        while ((ent = readdir(dir)) != nullptr)
        {
            const char *name = ent->d_name;
            if (strcmp(name, ".") == 0 || strcmp(name, "..") == 0)
                continue;

            std::string rel = has_rel ? (std::string(rel_path) + "/" + name) : std::string(name);
            std::string full = std::string(base_path) + "/" + rel;

            struct stat st;
            if (stat(full.c_str(), &st) == 0)
            {
                if (S_ISDIR(st.st_mode))
                {
                    // 目录：递归进入
                    ListFilesRecursive(base_path, rel.c_str());
                }
                else if (S_ISREG(st.st_mode))
                {
                    // 常规文件：打印相对路径
                    ESP_LOGI("sdmmc", "%s", rel.c_str());
                }
                else
                {
                    // 其他类型，同样打印
                    ESP_LOGI("sdmmc", "%s", rel.c_str());
                }
            }
            else
            {
                ESP_LOGW("sdmmc", "stat failed: %s (errno=%d)", full.c_str(), errno);
            }
        }
        closedir(dir);
    }

    void InitializeI2c()
    {
        // Initialize I2C peripheral
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = (i2c_port_t)I2C_NUM_0,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));
    }

    void InitializeXL9555()
    {
        xl9555_ = new XL9555(i2c_bus_, XL9555_I2C_ADDRESS);
    }

    void InitializeButtons()
    {
#ifdef CONFIG_ES8388_DEBUG_MODE
        boot_button_.OnClick([this]()
                             {
                                 // auto& app = Application::GetInstance();
                                 // app.ToggleChatState();
                                 StepEs8388Next(); });

        boot_button_.OnLongPress([this]()
                                 {
                                     // auto& app = Application::GetInstance();
                                     // app.ToggleChatState();
                                     ResetEs8388Seq(); });
#else
        boot_button_.OnClick([this]()
                             {
                                 auto& app = Application::GetInstance();
                                 app.ToggleChatState(); });
#endif
        // volume_up_button_.OnClick([this]()
        //                           {
        //     auto codec = GetAudioCodec();
        //     auto volume = codec->output_volume() + 10;
        //     if (volume > 100) {
        //         volume = 100;
        //     }
        //     codec->SetOutputVolume(volume);
        //     GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume/10)); });

        // volume_up_button_.OnLongPress([this]()
        //                               {
        //     GetAudioCodec()->SetOutputVolume(100);
        //     GetDisplay()->ShowNotification(Lang::Strings::MAX_VOLUME); });

        // volume_down_button_.OnClick([this]()
        //                             {
        //     auto codec = GetAudioCodec();
        //     auto volume = codec->output_volume() - 10;
        //     if (volume < 0) {
        //         volume = 0;
        //     }
        //     codec->SetOutputVolume(volume);
        //     GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume/10)); });

        // volume_down_button_.OnLongPress([this]()
        //                                 {
        //     GetAudioCodec()->SetOutputVolume(0);
        //     GetDisplay()->ShowNotification(Lang::Strings::MUTED); });
    }

    void InitializeSdmmc(void)
    {
        esp_err_t ret = ESP_OK;

        const char *sdmmc_tag = "sdmmc";

        static uint8_t sdmmc_mount_flag = 0x00;

        /* 防止多次调用这个函数初始化 */
        if (sdmmc_mount_flag == 0x01 && card != NULL)
        {
            ESP_LOGI(sdmmc_tag, "SD card already mounted.");
            return; /* 取消挂载 */
        }

        esp_vfs_fat_sdmmc_mount_config_t mount_config = {
            .format_if_mount_failed = false, /* 挂载FAT分区 */
            .max_files = 5,                  /* 打开分文件最大数量 */
            .allocation_unit_size = 2 * 1024 /* 分配单位大小 */
        };

        sdmmc_host_t sdmmc_host = SDMMC_HOST_DEFAULT(); /* SDMMC控制器默认设置,20MHz通信频率 */
        sdmmc_host.max_freq_khz = SDMMC_FREQ_HIGHSPEED; /* 设置速度最大值为40MHz */

        sdmmc_slot_config_t sdmmc_config = SDMMC_SLOT_CONFIG_DEFAULT(); /* SDMMC控制器硬件相关设置,总线宽度为4位 */
        sdmmc_config.width = 4;                                         /* SDMMC总线宽度为4 */
        sdmmc_config.clk = SDMMC_PIN_CLK;                               /* SDMMC的时钟引脚 */
        sdmmc_config.cmd = SDMMC_PIN_CMD;                               /* SDMMC的命令引脚 */
        sdmmc_config.d0 = SDMMC_PIN_D0;                                 /* SDMMC的数据0引脚 */
        sdmmc_config.d1 = SDMMC_PIN_D1;                                 /* SDMMC的数据1引脚 */
        sdmmc_config.d2 = SDMMC_PIN_D2;                                 /* SDMMC的数据2引脚 */
        sdmmc_config.d3 = SDMMC_PIN_D3;                                 /* SDMMC的数据3引脚 */
        sdmmc_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;          /* 内部弱上拉 */

        ret = esp_vfs_fat_sdmmc_mount(mount_point, &sdmmc_host, &sdmmc_config, &mount_config, &card); /* 挂载文件系统(内部会调用sdmmc_host_init_slot初始化SDMMC) */
        if (ret != ESP_OK)
        {
            if (ret == ESP_FAIL)
            {
                ESP_LOGE(sdmmc_tag, "Failed to mount filesystem. "
                                    "If you want the card to be formatted, set the EXAMPLE_FORMAT_IF_MOUNT_FAILED menuconfig option.");
            }
            else
            {
                ESP_LOGE(sdmmc_tag, "Failed to initialize the card (%s). "
                                    "Make sure SD card lines have pull-up resistors in place.",
                         esp_err_to_name(ret));
            }
            sdmmc_mount_flag = 0xFF;
            return;
        }

        /* 打印当前TF卡相关信息 */
        sdmmc_card_print_info(stdout, card);
        sdmmc_mount_flag = 0x01;
        ESP_LOGI(sdmmc_tag, "SD card mount to %s", mount_point);
        /* 打印挂载点下的所有文件（相对路径） */
        ESP_LOGI(sdmmc_tag, "Listing files under %s:", mount_point);
        ListFilesRecursive(mount_point, "");

        return;
    }

    void InitializeUart()
    {
        ESP_LOGI(TAG, "初始化串口...");

        uart_config_t uart_config = {
            .baud_rate = FACE_UART_BAUD_RATE,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .rx_flow_ctrl_thresh = 0,
            .source_clk = UART_SCLK_DEFAULT};

        // 配置串口参数
        ESP_ERROR_CHECK(uart_param_config(FACE_UART_PORT, &uart_config));

        // 设置串口引脚
        ESP_ERROR_CHECK(uart_set_pin(FACE_UART_PORT, FACE_UART_TX_PIN, FACE_UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

        // 安装串口驱动
        ESP_ERROR_CHECK(uart_driver_install(FACE_UART_PORT, FACE_UART_BUF_SIZE, FACE_UART_BUF_SIZE, 0, nullptr, 0));
    }

    void InitializeDisplay()
    {
        // Initialize display
        display_ = new NoDisplay();
    }

public:
    // XiangJiaChat_ZhenDianYuanZhi_P4() : boot_button_(BOOT_BUTTON_GPIO)
    XiangJiaChat_ZhenDianYuanZhi_P4() : Ml307Board(ML307_TX_PIN, ML307_RX_PIN),
                                        boot_button_(BOOT_BUTTON_GPIO)
    {
        InitializeDisplay();
        InitializeI2c();
#ifdef CONFIG_USE_EXIO_PA
        InitializeXL9555();
#endif

#ifdef CONFIG_ES8388_DEBUG_MODE
        // 初始化 ES8388 命令测试器（单例，与 ES8388 同一 I2C 总线与地址）
        ES8388CMD_Test::Init(i2c_bus_, 0x10);
        es8388_cmd_ = ES8388CMD_Test::Instance();
#endif
        InitializeButtons();
        InitializeSdmmc();
#ifdef CONFIG_FACE_EMO_ENABLE
        InitializeUart();
#endif
    }

    virtual AudioCodec *GetAudioCodec() override
    {
        // 注意：必须保证后端仅在第一次调用时构造，避免重复占用 I2S 通道
        static UsbAudioCodec audio_codec(
            std::unique_ptr<AudioCodec>(new Es8388AudioCodec(
                i2c_bus_,
                I2C_NUM_0,
                AUDIO_INPUT_SAMPLE_RATE,
                AUDIO_OUTPUT_SAMPLE_RATE,
                AUDIO_I2S_GPIO_MCLK,
                AUDIO_I2S_GPIO_BCLK,
                AUDIO_I2S_GPIO_WS,
                AUDIO_I2S_GPIO_DOUT,
                AUDIO_I2S_GPIO_DIN,
                GPIO_NUM_NC,
                AUDIO_CODEC_ES8388_ADDR))); // 启用 USB UAC 主机支持

        return &audio_codec;
    }

    virtual Display *GetDisplay() override
    {
        return display_;
    }

    // 对外公开：触发一次，发送 CSV 队列中的下一条命令
    bool StepEs8388Next()
    {
        if (!es8388_cmd_)
            return false;
        return es8388_cmd_->StepNext();
    }

    // 对外公开：重置游标，从第一条开始
    void ResetEs8388Seq()
    {
        if (es8388_cmd_)
            es8388_cmd_->Reset();
    }

    // 对外公开：是否已完成全部命令
    bool Es8388SeqDone() const
    {
        return es8388_cmd_ ? es8388_cmd_->Done() : true;
    }

    virtual int GetFaceUartNum() const override
    {
        return FACE_UART_PORT;
    }

#ifdef CONFIG_USE_EXIO_PA
    virtual void SetExternalPAEnable(bool enabled) override
    {
        if (xl9555_)
        {
            xl9555_->SetOutputState(BOARD_EXIO_BIT, enabled ? BOARD_EXIO_PA_EN : !BOARD_EXIO_PA_EN);
        }
    }
#endif
};

DECLARE_BOARD(XiangJiaChat_ZhenDianYuanZhi_P4);
