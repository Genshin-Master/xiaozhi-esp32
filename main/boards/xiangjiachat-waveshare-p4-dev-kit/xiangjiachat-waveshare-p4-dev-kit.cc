#include "wifi_board.h"
#include "codecs/es8311_audio_codec.h"
#include "codecs/usb_audio_codec.h"
#include "application.h"
#include "display/display.h"
#include "button.h"
#include "config.h"

#include <wifi_station.h>
#include <esp_log.h>
#include <driver/i2c_master.h>
#include <driver/uart.h>
#include <driver/gpio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "esp_spiffs.h"
#include <iterator>
#include <dirent.h>
#include <errno.h>
#include <string.h>
#include <vector>

#define TAG "XiangjiaChatWaveshareP4DevKit"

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

class XiangjiaChatWaveshareP4DevKit : public WifiBoard
{
private:
    i2c_master_bus_handle_t i2c_bus_;
    Button boot_button_;
    NoDisplay *display_;
    sdmmc_card_t *card = NULL;
    const char *mount_point = MOUNT_POINT;

    void InitializeCodecI2c()
    {
        // Initialize I2C peripheral
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_1,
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

    void InitializeUart()
    {
        ESP_LOGI(TAG, "初始化串口1...");

        uart_config_t uart_config = {
            .baud_rate = UART_BAUD_RATE,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .rx_flow_ctrl_thresh = 0,
            .source_clk = UART_SCLK_DEFAULT};

        // 配置串口参数
        ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_config));

        // 设置串口引脚
        ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

        // 安装串口驱动
        ESP_ERROR_CHECK(uart_driver_install(UART_PORT, UART_BUF_SIZE, UART_BUF_SIZE, 0, nullptr, 0));
    }

    void InitializeSdmmc()
    {
        esp_err_t ret = ESP_OK;
        const char *sdmmc_tag = "sdmmc";
        static uint8_t sdmmc_mount_flag = 0x00;
        if (sdmmc_mount_flag == 0x01 && card != NULL)
        {
            ESP_LOGI(sdmmc_tag, "SD card already mounted.");
            return;
        }

        esp_vfs_fat_sdmmc_mount_config_t mount_config = {
            .format_if_mount_failed = false,
            .max_files = 5,
            .allocation_unit_size = 2 * 1024};

        sdmmc_host_t sdmmc_host = SDMMC_HOST_DEFAULT();
#ifdef CONFIG_IDF_TARGET_ESP32P4
        sdmmc_host.flags |= SDMMC_HOST_FLAG_ALLOC_ALIGNED_BUF;
#endif
        sdmmc_host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;
        sdmmc_host.slot = SDMMC_HOST_SLOT_0; // slot1由wifi占用

        {
            gpio_config_t io = {};
            io.pin_bit_mask = 1ULL << SD_PWR_GATE_GPIO;
            io.mode = GPIO_MODE_OUTPUT;
            io.pull_down_en = GPIO_PULLDOWN_DISABLE;
            io.pull_up_en = GPIO_PULLUP_DISABLE;
            io.intr_type = GPIO_INTR_DISABLE;
            gpio_config(&io);
            gpio_set_level(SD_PWR_GATE_GPIO, 1);
        }

        {
            sd_pwr_ctrl_ldo_config_t ldo_cfg = {
                .ldo_chan_id = 4,
            };
            sd_pwr_ctrl_handle_t pwr_ctrl_handle = NULL;
            esp_err_t ldo_ret = sd_pwr_ctrl_new_on_chip_ldo(&ldo_cfg, &pwr_ctrl_handle);
            if (ldo_ret == ESP_OK && pwr_ctrl_handle != NULL)
            {
                esp_err_t vret = sd_pwr_ctrl_set_io_voltage(pwr_ctrl_handle, 1800);
                if (vret != ESP_OK) {
                    ESP_LOGW(sdmmc_tag, "set SD IO voltage to 1.8V failed: %s", esp_err_to_name(vret));
                }
                sdmmc_host.pwr_ctrl_handle = pwr_ctrl_handle;
                ESP_LOGI(sdmmc_tag, "Enabled SD power via on-chip LDO (chan=%d)", (int)ldo_cfg.ldo_chan_id);
            }
            else
            {
                ESP_LOGW(sdmmc_tag, "Failed to enable on-chip LDO for SD (err=%s)", esp_err_to_name(ldo_ret));
            }
        }

        vTaskDelay(pdMS_TO_TICKS(5));
        gpio_set_level(SD_PWR_GATE_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(10));

        sdmmc_slot_config_t sdmmc_config = SDMMC_SLOT_CONFIG_DEFAULT();
        sdmmc_config.width = 4;
        sdmmc_config.clk = SDMMC_CLK_GPIO;
        sdmmc_config.cmd = SDMMC_CMD_GPIO;
        sdmmc_config.d0 = SDMMC_D0_GPIO;
        sdmmc_config.d1 = SDMMC_D1_GPIO;
        sdmmc_config.d2 = SDMMC_D2_GPIO;
        sdmmc_config.d3 = SDMMC_D3_GPIO;
        sdmmc_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

        ret = esp_vfs_fat_sdmmc_mount(mount_point, &sdmmc_host, &sdmmc_config, &mount_config, &card);
        if (ret != ESP_OK)
        {
            gpio_set_level(SD_PWR_GATE_GPIO, 1);
            return;
        }

        sdmmc_card_print_info(stdout, card);
        sdmmc_mount_flag = 0x01;
        ESP_LOGI(sdmmc_tag, "SD card mount to %s", mount_point);
        ESP_LOGI(sdmmc_tag, "Listing files under %s:", mount_point);
        ListFilesRecursive(mount_point, "");
    }

    void InitializeDisplay()
    {
        // Initialize display
        display_ = new NoDisplay();
    }

    void InitializeButtons()
    {

        boot_button_.OnClick([this]()
                             {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting && !WifiStation::GetInstance().IsConnected()) {
                ResetWifiConfiguration();
            }
            app.ToggleChatState(); });
    }

public:
    XiangjiaChatWaveshareP4DevKit() : boot_button_(BOOT_BUTTON_GPIO)
    {
        InitializeDisplay();
        InitializeCodecI2c();
        InitializeButtons();
        InitializeUart();
        InitializeSdmmc();
    }

    virtual AudioCodec *GetAudioCodec() override
    {
        static UsbAudioCodec audio_codec(
            std::unique_ptr<AudioCodec>(new Es8311AudioCodec(
                i2c_bus_,
                I2C_NUM_1,
                AUDIO_INPUT_SAMPLE_RATE,
                AUDIO_OUTPUT_SAMPLE_RATE,
                AUDIO_I2S_GPIO_MCLK,
                AUDIO_I2S_GPIO_BCLK,
                AUDIO_I2S_GPIO_WS,
                AUDIO_I2S_GPIO_DOUT,
                AUDIO_I2S_GPIO_DIN,
                AUDIO_CODEC_PA_PIN,
                AUDIO_CODEC_ES8311_ADDR)));
        return &audio_codec;
    }

    virtual Display *GetDisplay() override
    {
        return display_;
    }
};

DECLARE_BOARD(XiangjiaChatWaveshareP4DevKit);
