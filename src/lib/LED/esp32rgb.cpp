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

// 2.4Mbit/s UART：1 个线位 = 0.4167us，3 个线位 = 1.25us。
// 7N1 每帧共 9 个线位，恰好承载 3 个 WS2812 位；TX 反转后空闲为低。
// 每颗灯 24 位 -> 8 个 UART 字节。已在 ESP32-C2 + GPIO5 实机验证。
#include "driver/uart.h"
#include "hal/uart_types.h"

static constexpr uint32_t WS2812_UART_BAUD = 2400000;
static constexpr size_t BYTES_PER_LED_C2 = 8;
static constexpr size_t MAX_LEDS_C2 = 64;
static bool ws2812_uart_ready = false;

static uint8_t ws2812_encodeTriplet(const bool bits[3])
{
    // 三个 WS 位分别位于 start/d0/d1、d2/d3/d4、d5/d6/stop。
    // 正常 UART 位取反后，每个时隙为 100(0) 或 110(1)。
    uint8_t value = 0x12;
    for (int i = 0; i < 3; ++i)
    {
        if (!bits[i])
            value |= 1u << (3 * i);
    }
    return value;
}

ESP32LedDriver::ESP32LedDriver(const int count, const int pin) : num_leds(count), gpio_pin(pin)
{
    num_leds = std::max(0, std::min(count, static_cast<int>(MAX_LEDS_C2)));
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
    if (gpio_pin < 0 || out_buffer == nullptr || num_leds == 0)
        return;

    uart_config_t cfg = {};
    cfg.baud_rate = WS2812_UART_BAUD;
    cfg.data_bits = UART_DATA_7_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;

    // IDF 要求 RX buffer > UART_HW_FIFO_LEN；TX buffer 也必须为 0 或 > FIFO 长度。
    // Serial1 可能已经安装同一 UART，此时只重新配置，不能重复 install。
    esp_err_t result = ESP_OK;
    if (!uart_is_driver_installed(UART_NUM_1))
        result = uart_driver_install(UART_NUM_1, 256, std::max<size_t>(256, out_buffer_size + 64), 0, nullptr, 0);
    if (result == ESP_OK)
        result = uart_param_config(UART_NUM_1, &cfg);
    if (result == ESP_OK)
        result = uart_set_pin(UART_NUM_1, gpio_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (result == ESP_OK)
        result = uart_set_line_inverse(UART_NUM_1, UART_SIGNAL_TXD_INV);
    ws2812_uart_ready = result == ESP_OK;
}

void ESP32LedDriver::Show() const
{
    if (!ws2812_uart_ready || out_buffer == nullptr || gpio_pin < 0 || num_leds == 0)
        return;
    uart_write_bytes(UART_NUM_1, reinterpret_cast<const char *>(out_buffer), out_buffer_size);
    uart_wait_tx_done(UART_NUM_1, pdMS_TO_TICKS(100));
    // TX 反转后 UART 空闲为低，保持 80us 即满足 WS2812 reset。
    delayMicroseconds(80);
}

void ESP32LedDriver::ClearTo(const RgbColor color, const int first, const int last)
{
    const int begin = std::max(0, first);
    const int endPixel = std::max(last, num_leds - 1);
    for (int i = begin; i <= endPixel; ++i)
        SetPixelColor(i, color);
}

static void ws2812_setPixel(uint8_t *out_buffer, const int num_leds,
                            const int indexPixel, const uint8_t c1, const uint8_t c2, const uint8_t c3)
{
    if (indexPixel < 0 || indexPixel >= num_leds || out_buffer == nullptr)
        return;

    const uint8_t colors[3] = {c1, c2, c3};
    uint8_t *led = out_buffer + static_cast<size_t>(indexPixel) * BYTES_PER_LED_C2;
    memset(led, 0, BYTES_PER_LED_C2);
    for (size_t byteIndex = 0; byteIndex < BYTES_PER_LED_C2; ++byteIndex)
    {
        bool bits[3];
        for (int slot = 0; slot < 3; ++slot)
        {
            const size_t bitIndex = byteIndex * 3 + slot;
            bits[slot] = colors[bitIndex / 8] & (0x80 >> (bitIndex % 8));
        }
        led[byteIndex] = ws2812_encodeTriplet(bits);
    }
}

void ESP32LedDriverGRB::SetPixelColor(const int indexPixel, const RgbColor color)
{
    ws2812_setPixel(out_buffer, num_leds, indexPixel, color.G, color.R, color.B);
}

void ESP32LedDriverRGB::SetPixelColor(const int indexPixel, const RgbColor color)
{
    ws2812_setPixel(out_buffer, num_leds, indexPixel, color.R, color.G, color.B);
}

#endif
