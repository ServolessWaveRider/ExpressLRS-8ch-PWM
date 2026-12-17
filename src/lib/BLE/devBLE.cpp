#include "devBLE.h"

// C2 有 BLE 5.0，但 NimBLE 在 C2 上运行时会崩（实测）：
//  1) NimBLEDevice::setPower() -> esp_ble_tx_power_set -> ble_txpwr_set 解空指针
//     （MCAUSE=5 / MTVAL=0x18）。NimBLE-Arduino 给 ESP32-P4 加了跳过分支，没给 C2 加。
//  2) 绕过 1) 之后，GATT 构建时 NimBLEAttValue::append() 又崩（MTVAL=0xa0）。
//     空闲堆还有 102KB，不是简单 OOM；可疑点是 C2 预编译库的
//     CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE 只有 4096（C3 是 5120）。
// 两处都是上游缺口，修好之前 C2 不启用 BLE。详见 test-results/NIGHT-RESULTS.md。
#if defined(PLATFORM_ESP32) && (!defined(PLATFORM_ESP32_C2) || defined(C2_BLE_BENCH) || defined(C2_BLE_ENABLE))

#include "handset.h"
#include "crsf_protocol.h"
#include "POWERMGNT.h"
#include "hwTimer.h"
#include "logging.h"
#include "devButton.h"

#include <BleGamepad.h>
#include "esp32-hal-bt.h"
#include "esp_bt.h"
#include "esp_log.h"
#include "esp_system.h"

static BleGamepad *bleGamepad = nullptr;

#if defined(PLATFORM_ESP32_C2)
// 抓 panic 输出：ROM 的 printf 重定向到 RTC 内存，下次启动打出来（COM51 看不到 UART0）
RTC_NOINIT_ATTR static char g_panicBuf[1536];
RTC_NOINIT_ATTR static int g_panicLen;
RTC_NOINIT_ATTR static uint32_t g_panicMagic;
static void benchRomPutc(char c)
{
    if (g_panicMagic == 0x50A1C000u && g_panicLen >= 0 && g_panicLen < (int)sizeof(g_panicBuf) - 1)
        g_panicBuf[g_panicLen++] = c;
}
static void benchPanicCaptureStart()
{
    g_panicLen = 0;
    g_panicMagic = 0x50A1C000u;
    memset(g_panicBuf, 0, sizeof(g_panicBuf));
    ets_install_putc1((void (*)(char))benchRomPutc);
}
static void benchPanicCaptureReport()
{
    if (g_panicMagic == 0x50A1C000u && g_panicLen > 0)
    {
        g_panicBuf[g_panicLen < (int)sizeof(g_panicBuf) ? g_panicLen : (int)sizeof(g_panicBuf) - 1] = 0;
        DBGLN("PANIC[%d]: %s", g_panicLen, g_panicBuf);
    }
    g_panicLen = 0;
    g_panicMagic = 0;
}

extern "C" void bleBenchLog(const char *msg)
{
    DBGLN("BLELIB: %s", msg);
}

static int benchLogVprintf(const char *fmt, va_list args)
{
    char buf[220];
    vsnprintf(buf, sizeof(buf), fmt, args);
    DBGLN("ESPLOG: %s", buf);
    return (int)strlen(buf);
}
#endif

void BluetoothJoystickUpdateValues()
{
    if (bleGamepad->isConnected())
    {
        // map first 8 channels to axis
        int16_t data[8];
        for (uint8_t i = 0; i < 8; i++)
        {
            data[i] = map(ChannelData[i], CRSF_CHANNEL_VALUE_STD_MIN, CRSF_CHANNEL_VALUE_STD_MAX, bleGamepad->configuration.getAxesMin(), bleGamepad->configuration.getAxesMax());
        }
        bleGamepad->setAxes(data[0], data[1], data[4], data[5], data[2], data[3], data[6], data[7]);

        // map other 8 channels to buttons
        for (uint8_t i = 8; i < 16; i++)
        {
            if (ChannelData[i] >= CRSF_CHANNEL_VALUE_2000)
            {
                bleGamepad->press(i - 7);
            }
            else
            {
                bleGamepad->release(i - 7);
            }
        }

        // send BLE report
        bleGamepad->sendReport();
    }
}

void BluetoothJoystickBegin()
{
    // bleGamepad is null if it hasn't been started yet
    if (bleGamepad != nullptr) return;

    DBGLN("Starting BLE Joystick");

    POWERMGNT::setPower(MinPower);
    Radio.End();

    BleGamepadConfiguration gamepadConfig;
    gamepadConfig.setAutoReport(false);
    gamepadConfig.setControllerType(CONTROLLER_TYPE_JOYSTICK); // CONTROLLER_TYPE_JOYSTICK, CONTROLLER_TYPE_GAMEPAD (DEFAULT), CONTROLLER_TYPE_MULTI_AXIS
    gamepadConfig.setWhichAxes(true, true, true, true, true, true, true, true);	// Enable all axes
    gamepadConfig.setButtonCount(8);
    gamepadConfig.setHatSwitchCount(0);

    bleGamepad = new BleGamepad("ELRS Joystick", "ELRS", 100);
#if defined(PLATFORM_ESP32_C2)
    // C2 的预编译蓝牙库带 CONFIG_BT_LE_CONTROLLER_NPL_OS_PORTING_SUPPORT，NimBLE 主机
    // 通过 npl_funcs 表调用 NPL；该表只在 esp_bt_controller_init() 里由
    // npl_freertos_funcs_init() 填好。NimBLE-Arduino 自己在 IDF>=5 时不初始化控制器，
    // 所以必须先调 Arduino 的 btStart()，否则 npl_funcs=NULL，首次进临界区即崩。
    // setTXPowerLevel() 走 NimBLEDevice::setPower()，C2 上在 init 之前调用会解空指针
    // （ble_txpwr_set），台架这里直接跳过，用默认功率。
    esp_log_set_vprintf(benchLogVprintf);
    benchPanicCaptureStart();
    // 进 BLE 前必须停掉 TX 的 hwTimer：上游只在 BLE_device.event() 里停过一次，
    // 若之后遥控器 CRSF 连上（UARTconnected -> hwTimer::resume），定时器 ISR 会在
    // esp_bt_controller_init() 期间并发跑，实机表现为 btStart 内 panic 重启。
    hwTimer::stop();
    DBGLN("BLE: before btStart heap=%u", (unsigned)ESP.getFreeHeap());
    {
        esp_bt_controller_config_t btCfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
        DBGLN("BLE: ctl status0=%d heap=%u", (int)esp_bt_controller_get_status(), (unsigned)ESP.getFreeHeap());
        esp_err_t btr = esp_bt_controller_init(&btCfg);
        DBGLN("BLE: ctl init ret=%d status=%d heap=%u", (int)btr, (int)esp_bt_controller_get_status(), (unsigned)ESP.getFreeHeap());
        if (btr == ESP_OK)
        {
            btr = esp_bt_controller_enable(ESP_BT_MODE_BLE);
            DBGLN("BLE: ctl enable ret=%d status=%d heap=%u", (int)btr, (int)esp_bt_controller_get_status(), (unsigned)ESP.getFreeHeap());
        }
    }
    bleGamepad->begin(&gamepadConfig);
    DBGLN("BLE: begin returned heap=%u", (unsigned)ESP.getFreeHeap());
#else
    bleGamepad->setTXPowerLevel(9);
    bleGamepad->begin(&gamepadConfig);
#endif

    handset->setRCDataCallback(BluetoothJoystickUpdateValues);
}

static bool initialize()
{
#if defined(PLATFORM_ESP32_C2) && defined(DEBUG_LOG)
    DBGLN("BLE boot: reset_reason=%d", (int)esp_reset_reason());
    benchPanicCaptureReport();
#endif
    registerButtonFunction(ACTION_BLE_JOYSTICK, [](){
        setConnectionState(bleJoystick);
    });
    return true;
}

static int timeout()
{
    BluetoothJoystickBegin();
#if defined(PLATFORM_ESP32_C2) && defined(DEBUG_LOG) && (defined(C2_BLE_BENCH) || defined(C2_BLE_TEST_DIAG))
    {
        TaskHandle_t th = xTaskGetHandle("server");
        TaskHandle_t hh = xTaskGetHandle("nimble_host");
        int conns = (NimBLEDevice::getServer() != nullptr) ? (int)NimBLEDevice::getServer()->getConnectedCount() : -1;
        DBGLN("BLE diag: init=%d heap=%u srv=%d host=%d conns=%d",
              (int)NimBLEDevice::isInitialized(), (unsigned)ESP.getFreeHeap(),
              th != NULL ? 1 : 0, hh != NULL ? 1 : 0, conns);
    }
    return 1000;
#else
    return DURATION_NEVER;
#endif
}

static int event()
{
    if (connectionState == bleJoystick) {
        hwTimer::stop();
        return 200;
    }
    return DURATION_NEVER;
}

device_t BLE_device = {
    .initialize = initialize,
    .start = nullptr,
    .event = event,
    .timeout = timeout,
    .subscribe = EVENT_CONNECTION_CHANGED,
};

#endif
