#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"

#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/spi_common.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_random.h>
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#if defined(LCD_TYPE_ILI9341_SERIAL)
#include "esp_lcd_ili9341.h"
#endif

#if defined(LCD_TYPE_GC9A01_SERIAL)
#include "esp_lcd_gc9a01.h"
static const gc9a01_lcd_init_cmd_t gc9107_lcd_init_cmds[] = {
    //  {cmd, { data }, data_size, delay_ms}
    {0xfe, (uint8_t[]){0x00}, 0, 0},
    {0xef, (uint8_t[]){0x00}, 0, 0},
    {0xb0, (uint8_t[]){0xc0}, 1, 0},
    {0xb1, (uint8_t[]){0x80}, 1, 0},
    {0xb2, (uint8_t[]){0x27}, 1, 0},
    {0xb3, (uint8_t[]){0x13}, 1, 0},
    {0xb6, (uint8_t[]){0x19}, 1, 0},
    {0xb7, (uint8_t[]){0x05}, 1, 0},
    {0xac, (uint8_t[]){0xc8}, 1, 0},
    {0xab, (uint8_t[]){0x0f}, 1, 0},
    {0x3a, (uint8_t[]){0x05}, 1, 0},
    {0xb4, (uint8_t[]){0x04}, 1, 0},
    {0xa8, (uint8_t[]){0x08}, 1, 0},
    {0xb8, (uint8_t[]){0x08}, 1, 0},
    {0xea, (uint8_t[]){0x02}, 1, 0},
    {0xe8, (uint8_t[]){0x2A}, 1, 0},
    {0xe9, (uint8_t[]){0x47}, 1, 0},
    {0xe7, (uint8_t[]){0x5f}, 1, 0},
    {0xc6, (uint8_t[]){0x21}, 1, 0},
    {0xc7, (uint8_t[]){0x15}, 1, 0},
    {0xf0,
    (uint8_t[]){0x1D, 0x38, 0x09, 0x4D, 0x92, 0x2F, 0x35, 0x52, 0x1E, 0x0C,
                0x04, 0x12, 0x14, 0x1f},
    14, 0},
    {0xf1,
    (uint8_t[]){0x16, 0x40, 0x1C, 0x54, 0xA9, 0x2D, 0x2E, 0x56, 0x10, 0x0D,
                0x0C, 0x1A, 0x14, 0x1E},
    14, 0},
    {0xf4, (uint8_t[]){0x00, 0x00, 0xFF}, 3, 0},
    {0xba, (uint8_t[]){0xFF, 0xFF}, 2, 0},
};
#endif

#define TAG "CompactWifiBoardLCD"

// ===== 双舵机（PCA9685 驱动板，I2C）：小智说话时随机摆动，空闲回中位 =====
class Pca9685ServoController {
public:
    Pca9685ServoController() {
#if SERVO_ENABLED
        ScanAllBuses();

        i2c_master_bus_config_t bus_cfg = {};
        bus_cfg.i2c_port = -1;  // 自动选 I2C 端口
        bus_cfg.sda_io_num = SERVO_I2C_SDA;
        bus_cfg.scl_io_num = SERVO_I2C_SCL;
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.flags.enable_internal_pullup = true;
        if (i2c_new_master_bus(&bus_cfg, &bus_) != ESP_OK) {
            ESP_LOGW(TAG, "Servo I2C bus init failed, servos disabled");
            return;
        }

        i2c_device_config_t dev_cfg = {};
        dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_cfg.device_address = SERVO_I2C_ADDR;
        dev_cfg.scl_speed_hz = 400 * 1000;
        dev_cfg.scl_wait_us = 0;
        dev_cfg.flags.disable_ack_check = 0;
        if (i2c_master_bus_add_device(bus_, &dev_cfg, &dev_) != ESP_OK) {
            ESP_LOGW(TAG, "PCA9685 add device failed, servos disabled");
            return;
        }

        esp_err_t probe = i2c_master_probe(bus_, SERVO_I2C_ADDR, 100);
        ESP_LOGI(TAG, "PCA9685 probe addr=0x%02X result=%d", SERVO_I2C_ADDR, probe);
        if (probe != ESP_OK) {
            ESP_LOGW(TAG, "PCA9685 not responding, servos disabled");
            return;
        }

        if (!InitPca9685()) {
            ESP_LOGW(TAG, "PCA9685 not responding, servos disabled");
            return;
        }
        ready_ = true;

        angle1_ = SERVO_NEUTRAL_DEG;
        angle2_ = SERVO_NEUTRAL_DEG;
        SetChannel(SERVO1_CHANNEL, angle1_);
        SetChannel(SERVO2_CHANNEL, angle2_);
        LogChannel(SERVO1_CHANNEL, "servo1");
        LogChannel(SERVO2_CHANNEL, "servo2");

        xTaskCreate(TaskLoop, "servo_ctrl", 4096, this, 5, &task_handle_);
#endif
    }

private:
    TaskHandle_t task_handle_ = nullptr;
    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t dev_ = nullptr;
    bool ready_ = false;
    int angle1_ = SERVO_NEUTRAL_DEG;
    int angle2_ = SERVO_NEUTRAL_DEG;
    int tick_ = 0;
    uint32_t write_err_ = 0;

    static constexpr uint8_t kMode1 = 0x00;
    static constexpr uint8_t kPrescale = 0xFE;
    static constexpr uint8_t kLed0OnL = 0x06;

    esp_err_t WriteReg(uint8_t reg, uint8_t value) {
        uint8_t buf[2] = {reg, value};
        return i2c_master_transmit(dev_, buf, 2, 100);
    }

    esp_err_t WriteRegs(uint8_t reg, const uint8_t* data, size_t len) {
        uint8_t* tx = (uint8_t*)malloc(len + 1);
        if (!tx) return ESP_ERR_NO_MEM;
        tx[0] = reg;
        memcpy(tx + 1, data, len);
        esp_err_t err = i2c_master_transmit(dev_, tx, len + 1, 100);
        free(tx);
        return err;
    }

    esp_err_t ReadReg(uint8_t reg, uint8_t* out) {
        return i2c_master_transmit_receive(dev_, &reg, 1, out, 1, 100);
    }

    bool InitPca9685() {
        uint8_t mode1 = 0;
        if (ReadReg(kMode1, &mode1) != ESP_OK) return false;
        WriteReg(kMode1, (uint8_t)(mode1 | 0x10));              // 置 SLEEP
        uint8_t prescale = (uint8_t)(25000000.0f / (4096.0f * 50.0f) + 0.5f) - 1;  // 50Hz
        WriteReg(kPrescale, prescale);
        WriteReg(kMode1, (uint8_t)((mode1 & ~0x10) | 0x20));    // 清 SLEEP，置自动递增
        vTaskDelay(pdMS_TO_TICKS(1));
        uint8_t mode1b = 0, pre = 0;
        ReadReg(kMode1, &mode1b);
        ReadReg(kPrescale, &pre);
        ESP_LOGI(TAG, "PCA9685 init MODE1=0x%02X PRESCALE=%u", mode1b, pre);
        return true;
    }

    void SetChannel(uint8_t ch, int angle) {
        if (!ready_) return;
        angle = std::min(std::max(angle, 0), 180);
        // 0.5ms~2.5ms 脉宽，50Hz 周期 20ms，12-bit(0~4095)
        float pulse_us = 500.0f + angle / 180.0f * 2000.0f;
        uint16_t off = (uint16_t)(pulse_us * 4096.0f / 20000.0f);
        uint8_t buf[4] = {0x00, 0x00, (uint8_t)(off & 0xFF), (uint8_t)(off >> 8)};
        esp_err_t err = WriteRegs(kLed0OnL + ch * 4, buf, 4);
        if (err != ESP_OK) {
            write_err_++;
            if (write_err_ <= 5 || write_err_ % 20 == 0) {
                ESP_LOGW(TAG, "PCA9685 write ch%d err=%d (count=%d)", ch, err, write_err_);
            }
        }
    }

    void LogChannel(uint8_t ch, const char* name) {
        uint8_t onL = 0, onH = 0, offL = 0, offH = 0;
        ReadReg(kLed0OnL + ch * 4, &onL);
        ReadReg(kLed0OnL + ch * 4 + 1, &onH);
        ReadReg(kLed0OnL + ch * 4 + 2, &offL);
        ReadReg(kLed0OnL + ch * 4 + 3, &offH);
        uint16_t off = (uint16_t)(offL | (offH << 8));
        ESP_LOGI(TAG, "%s ch%d ON=%u OFF=%u", name, ch, (uint16_t)(onL | (onH << 8)), off);
    }

    static void ScanAllBuses() {
        static const int kPins[] = {1, 2, 8, 9, 10, 11, 12, 13, 14, 17, 38, 39};
        for (int sda : kPins) {
            for (int scl : kPins) {
                if (sda == scl) continue;
                i2c_master_bus_config_t cfg = {};
                cfg.i2c_port = -1;
                cfg.sda_io_num = (gpio_num_t)sda;
                cfg.scl_io_num = (gpio_num_t)scl;
                cfg.clk_source = I2C_CLK_SRC_DEFAULT;
                cfg.glitch_ignore_cnt = 7;
                cfg.flags.enable_internal_pullup = true;
                i2c_master_bus_handle_t b = nullptr;
                if (i2c_new_master_bus(&cfg, &b) != ESP_OK) continue;
                if (i2c_master_probe(b, SERVO_I2C_ADDR, 15) == ESP_OK) {
                    ESP_LOGI(TAG, "I2C SCAN found 0x%02X on SDA=%d SCL=%d", SERVO_I2C_ADDR, sda, scl);
                    for (uint8_t a = 0x41; a <= 0x77; a++) {
                        if (i2c_master_probe(b, a, 15) == ESP_OK) {
                            ESP_LOGI(TAG, "I2C SCAN extra addr=0x%02X on SDA=%d SCL=%d", a, sda, scl);
                        }
                    }
                }
                i2c_del_master_bus(b);
            }
        }
        ESP_LOGI(TAG, "I2C SCAN done");
    }

    static int Approach(int cur, int target, int step) {
        if (cur < target) return std::min(cur + step, target);
        if (cur > target) return std::max(cur - step, target);
        return cur;
    }

    int RandomAngle() const {
        return SERVO_MIN_DEG + (esp_random() % (SERVO_MAX_DEG - SERVO_MIN_DEG + 1));
    }

    static void TaskLoop(void* arg) {
        auto* self = static_cast<Pca9685ServoController*>(arg);
        vTaskDelay(pdMS_TO_TICKS(3000));  // 等应用初始化完成
        int target1 = SERVO_NEUTRAL_DEG;
        int target2 = SERVO_NEUTRAL_DEG;

        while (true) {
            bool speaking = Application::GetInstance().GetDeviceState() == kDeviceStateSpeaking;

            if (speaking) {
                // 约每 3 个刷新周期换一次随机目标，避免每帧乱跳
                if (self->tick_ % 3 == 0) {
                    target1 = self->RandomAngle();
                    target2 = self->RandomAngle();
                }
                self->tick_++;
                self->angle1_ = Approach(self->angle1_, target1, SERVO_STEP_DEG);
                self->angle2_ = Approach(self->angle2_, target2, SERVO_STEP_DEG);
            } else {
                target1 = SERVO_NEUTRAL_DEG;
                target2 = SERVO_NEUTRAL_DEG;
                self->angle1_ = Approach(self->angle1_, target1, SERVO_STEP_DEG);
                self->angle2_ = Approach(self->angle2_, target2, SERVO_STEP_DEG);
            }

            self->SetChannel(SERVO1_CHANNEL, self->angle1_);
            self->SetChannel(SERVO2_CHANNEL, self->angle2_);
            vTaskDelay(pdMS_TO_TICKS(SERVO_MOVE_INTERVAL_MS));
        }
    }
};

class CompactWifiBoardLCD : public WifiBoard {
private:

    Button boot_button_;
    LcdDisplay* display_;

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        // 液晶屏控制IO初始化
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        // 初始化液晶屏驱动芯片
        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
#if defined(LCD_TYPE_ILI9341_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(panel_io, &panel_config, &panel));
#elif defined(LCD_TYPE_GC9A01_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(panel_io, &panel_config, &panel));
        gc9a01_vendor_config_t gc9107_vendor_config = {
            .init_cmds = gc9107_lcd_init_cmds,
            .init_cmds_size = sizeof(gc9107_lcd_init_cmds) / sizeof(gc9a01_lcd_init_cmd_t),
        };
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
#endif

        esp_lcd_panel_reset(panel);

        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
#ifdef  LCD_TYPE_GC9A01_SERIAL
        panel_config.vendor_config = &gc9107_vendor_config;
#endif
        display_ = new SpiLcdDisplay(panel_io, panel,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

    // 物联网初始化，添加对 AI 可见设备
    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
        static Pca9685ServoController servos;
    }

public:
    CompactWifiBoardLCD() :
        boot_button_(BOOT_BUTTON_GPIO) {
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeButtons();
        InitializeTools();
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            GetBacklight()->RestoreBrightness();
        }

    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
            return &backlight;
        }
        return nullptr;
    }
};

DECLARE_BOARD(CompactWifiBoardLCD);
