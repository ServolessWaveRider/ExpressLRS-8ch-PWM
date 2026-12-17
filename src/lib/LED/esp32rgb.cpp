#include "targets.h"
#include "esp32rgb.h"  // 类声明必须在 C2 的空实现之前可见

// C2 没有 I2S 外设，整份 I2S+DMA 驱动无法编译；改为空实现，
// 保持 devRGB 的接口不变（本板 LED 是 GPIO7 单色灯，不会实例化 WS2812）
#if defined(PLATFORM_ESP32) && !defined(PLATFORM_ESP32_C2)

#include <cstring>
#include "freertos/task.h"
#include "driver/i2s.h"
#include "esp32rgb.h"

constexpr auto I2S_NUM = I2S_NUM_0;

#if defined(CONFIG_IDF_TARGET_ESP32S2)
constexpr uint32_t SAMPLE_RATE = 375000;
constexpr int MCLK = 48000000;
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
constexpr auto SAMPLE_RATE = 800000U;
constexpr auto MCLK = 160000000;
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
constexpr auto SAMPLE_RATE = 800000U;
constexpr auto MCLK = 160000000;
#elif defined(CONFIG_IDF_TARGET_ESP32)
constexpr auto SAMPLE_RATE = 375000U;
constexpr auto MCLK = 48000000;
#endif

constexpr auto DMA_BUF_LEN = 1024;
constexpr auto DMA_BUF_COUNT = 2;
constexpr auto I2S_BITS_PER_RGB_BIT = I2S_BITS_PER_SAMPLE_16BIT;
constexpr auto BYTES_PER_LED = 24 * (I2S_BITS_PER_RGB_BIT / 8);
constexpr auto MAX_LEDS = (DMA_BUF_LEN * DMA_BUF_COUNT - 4) / BYTES_PER_LED;

ESP32LedDriver::ESP32LedDriver(const int count, const int pin) : num_leds(count), gpio_pin(pin)
{
    num_leds = std::min(count, MAX_LEDS);
    out_buffer_size = num_leds * BYTES_PER_LED;
    out_buffer = static_cast<uint16_t *>(heap_caps_malloc(out_buffer_size, MALLOC_CAP_DMA));
    memset(out_buffer, 0, out_buffer_size);
}

ESP32LedDriver::~ESP32LedDriver()
{
    heap_caps_free(out_buffer);
}

void ESP32LedDriver::Begin() const
{
    constexpr i2s_config_t i2s_config = {
        .mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_TX),
        .sample_rate = SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_RGB_BIT,
        .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = 0,
        .dma_buf_count = DMA_BUF_COUNT,
        .dma_buf_len = DMA_BUF_LEN,
        .use_apll = true,
        .tx_desc_auto_clear = true,
        .fixed_mclk = MCLK,
    };

    const i2s_pin_config_t pin_config = {
        .mck_io_num = I2S_PIN_NO_CHANGE,
        .bck_io_num = I2S_PIN_NO_CHANGE,
        .ws_io_num = I2S_PIN_NO_CHANGE,
        .data_out_num = gpio_pin,
        .data_in_num = I2S_PIN_NO_CHANGE,
    };

    i2s_driver_install(I2S_NUM, &i2s_config, 0, nullptr);
    delay(1); // without this it fails to boot and gets stuck!
    i2s_set_pin(I2S_NUM, &pin_config);
    i2s_zero_dma_buffer(I2S_NUM);
    i2s_stop(I2S_NUM);
}

void ESP32LedDriver::Show() const
{
    size_t bytes_written = 0;
    i2s_stop(I2S_NUM);
    if (i2s_write(I2S_NUM, out_buffer, out_buffer_size, &bytes_written, 0) == ESP_OK)
    {
        i2s_start(I2S_NUM);
    }
}

void ESP32LedDriver::ClearTo(const RgbColor color, const int first, const int last)
{
    for (auto i=first ; i<=std::max(last, num_leds-1); i++)
    {
        SetPixelColor(i, color);
    }
}


#if defined(CONFIG_IDF_TARGET_ESP32S2)
static const int bit_order[] = {0x40, 0x80, 0x10, 0x20, 0x04, 0x08, 0x01, 0x02};
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
static const int bit_order[] = {0x80, 0x40, 0x20, 0x10, 0x08, 0x04, 0x02, 0x01};
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
static const int bit_order[] = {0x80, 0x40, 0x20, 0x10, 0x08, 0x04, 0x02, 0x01};
#elif defined(CONFIG_IDF_TARGET_ESP32)
static const int bit_order[] = {0x80, 0x40, 0x20, 0x10, 0x08, 0x04, 0x02, 0x01};
#endif

void ESP32LedDriverGRB::SetPixelColor(const int indexPixel, const RgbColor color)
{
    if (indexPixel < num_leds)
    {
        const auto loc = indexPixel * 24;
        for(auto bit_pos = 0 ; bit_pos < 8 ; bit_pos++)
        {
            const auto bit = bit_order[bit_pos];
            out_buffer[loc + bit_pos + 0] = (color.G & bit) ? 0xFFE0 : 0xF000;
            out_buffer[loc + bit_pos + 8] = (color.R & bit) ? 0xFFE0 : 0xF000;
            out_buffer[loc + bit_pos + 16] = (color.B & bit) ? 0xFFE0 : 0xF000;
        }
    }
}

void ESP32LedDriverRGB::SetPixelColor(const int indexPixel, const RgbColor color)
{
    if (indexPixel < num_leds)
    {
        const auto loc = indexPixel * 24;
        for(auto bit_pos = 0 ; bit_pos < 8 ; bit_pos++)
        {
            const auto bit = bit_order[bit_pos];
            out_buffer[loc + bit_pos + 0] = (color.R & bit) ? 0xFFE0 : 0xF000;
            out_buffer[loc + bit_pos + 8] = (color.G & bit) ? 0xFFE0 : 0xF000;
            out_buffer[loc + bit_pos + 16] = (color.B & bit) ? 0xFFE0 : 0xF000;
        }
    }
}

#else // PLATFORM_ESP32_C2：无 I2S/RMT，用 UART1 TX 模拟 WS2812 时序

// 2.4Mbit/s UART：1 位 = 0.4167us，3 位 = 1.25us（WS2812 位周期）
//   0 -> 100 (0.4167us 高), 1 -> 110 (0.8333us 高)
// 每颗灯 24 位 -> 72 UART 位 -> 9 字节，GRB/RGB 由派生类决定。
#include "driver/uart.h"
#include "esp_rom_sys.h"

static constexpr uint32_t WS2812_UART_BAUD = 2400000;
static constexpr size_t BYTES_PER_LED_C2 = 9;
static constexpr size_t MAX_LEDS_C2 = 64;

static void ws2812_appendBit(uint8_t *buffer, size_t &bitPos, const bool one)
{
    // 三个 UART 位：1 -> 110, 0 -> 100；UART 空闲为高
    const uint8_t code = one ? 0b110 : 0b100;
    for (int i = 2; i >= 0; --i)
    {
        if (code & (1 << i))
            buffer[bitPos >> 3] |= (1 << (7 - (bitPos & 7)));
        ++bitPos;
    }
}

ESP32LedDriver::ESP32LedDriver(const int count, const int pin) : num_leds(count), gpio_pin(pin)
{
    num_leds = std::min(count, static_cast<int>(MAX_LEDS_C2));
    out_buffer_size = static_cast<size_t>(num_leds) * BYTES_PER_LED_C2;
    out_buffer = static_cast<uint8_t *>(calloc(out_buffer_size, 1));
}

ESP32LedDriver::~ESP32LedDriver()
{
    free(out_buffer);
    out_buffer = nullptr;
}

void ESP32LedDriver::Begin() const
{
    if (gpio_pin < 0 || out_buffer == nullptr)
        return;
    uart_config_t cfg = {};
    cfg.baud_rate = WS2812_UART_BAUD;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    uart_driver_install(UART_NUM_1, 0, out_buffer_size + 64, 0, nullptr, 0);
    uart_param_config(UART_NUM_1, &cfg);
    // 只接 TX，不接 RX（避免抢占主串口/serial1 的 RX 引脚）
    uart_set_pin(UART_NUM_1, gpio_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

void ESP32LedDriver::Show() const
{
    if (out_buffer == nullptr || gpio_pin < 0)
        return;
    uart_write_bytes(UART_NUM_1, reinterpret_cast<const char *>(out_buffer), out_buffer_size);
    // 复位码：>=50us 低电平（每 0x00 为 8 位 * 0.4167us = 3.33us）
    static constexpr uint8_t resetBytes[24] = {0};
    uart_write_bytes(UART_NUM_1, reinterpret_cast<const char *>(resetBytes), sizeof(resetBytes));
    uart_wait_tx_done(UART_NUM_1, 100 / portTICK_PERIOD_MS);
}

void ESP32LedDriver::ClearTo(const RgbColor color, const int first, const int last)
{
    const int begin = std::max(0, first);
    const int endPixel = std::min(num_leds, last);
    for (int i = begin; i < endPixel; ++i)
        SetPixelColor(i, color);
}

static void ws2812_setPixel(ESP32LedDriver &driver, uint8_t *out_buffer, const int num_leds,
                            const int indexPixel, const uint8_t c1, const uint8_t c2, const uint8_t c3)
{
    if (indexPixel < 0 || indexPixel >= num_leds || out_buffer == nullptr)
        return;
    uint8_t *led = out_buffer + static_cast<size_t>(indexPixel) * BYTES_PER_LED_C2;
    memset(led, 0, BYTES_PER_LED_C2);
    size_t bitPos = 0;
    const uint8_t colors[3] = {c1, c2, c3};
    for (int channel = 0; channel < 3; ++channel)
    {
        for (int bit = 7; bit >= 0; --bit)
            ws2812_appendBit(led, bitPos, colors[channel] & (1 << bit));
    }
}

void ESP32LedDriverGRB::SetPixelColor(const int indexPixel, const RgbColor color)
{
    ws2812_setPixel(*this, out_buffer, num_leds, indexPixel, color.G, color.R, color.B);
}

void ESP32LedDriverRGB::SetPixelColor(const int indexPixel, const RgbColor color)
{
    ws2812_setPixel(*this, out_buffer, num_leds, indexPixel, color.R, color.G, color.B);
}

#endif
