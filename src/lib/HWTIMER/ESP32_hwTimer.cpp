#if defined(PLATFORM_ESP32)
#include "hwTimer.h"
#include "logging.h"

void (*hwTimer::callbackTick)() = nullptr;
void (*hwTimer::callbackTock)() = nullptr;

volatile bool hwTimer::running = false;
volatile bool hwTimer::isTick = false;

volatile uint32_t hwTimer::HWtimerInterval = TimerIntervalUSDefault;
volatile int32_t hwTimer::PhaseShift = 0;
volatile int32_t hwTimer::FreqOffset = 0;

// Internal implementation specific variables
static hw_timer_t *timer = NULL;
static portMUX_TYPE isrMutex = portMUX_INITIALIZER_UNLOCKED;

#if defined(TARGET_RX)
#define HWTIMER_TICKS_PER_US 5
#else
#define HWTIMER_TICKS_PER_US 1
#endif

// ---------------------------------------------------------------------------
// C2 定时器重编程：必须直接写寄存器
//
// Arduino core 3.x 的 timerAlarm() 内部是 gptimer_set_alarm_action()，它不在 IRAM
// （C2 的 sdkconfig 里 CONFIG_GPTIMER_CTRL_FUNC_IN_IRAM 未开启），而且会取驱动锁。
// 在 ISR 里调用它必定失败（实测日志："Timer Alarm Write failed, error num=258"），
// 于是 tick/tock 的半周期切换与相位调整全部失效 —— 表现为能偶尔收到包（靠 DIO1），
// 但链路 LQ 只有 30% 上下、始终稳不住。
//
// C2 每个 timer group 只有一个计数器（TIMG0/T0）。这里改为在 ISR 里直接写
// alarm_lo/alarm_hi 两个寄存器（timer_ll_set_alarm_value 就是纯寄存器写，ISR 安全），
// 自动重装由 init() 里一次 timerAlarm(..., true, 0) 在任务上下文设置好。
// ---------------------------------------------------------------------------
#if defined(PLATFORM_ESP32_C2)
#include "soc/timer_group_struct.h"
#include "hal/timer_ll.h"

#define C2_TIMER_IDX 0

static inline void ICACHE_RAM_ATTR setAlarmTicks(uint32_t ticks)
{
    timer_ll_set_alarm_value(&TIMERG0, C2_TIMER_IDX, ticks);
}
#define HWTIMER_SET_ALARM(ticks) setAlarmTicks(ticks)
#else
#define HWTIMER_SET_ALARM(ticks) timerAlarmWrite(timer, (ticks), true)
#endif

void ICACHE_RAM_ATTR hwTimer::init(void (*callbackTick)(), void (*callbackTock)())
{

    if (!timer)
    {
        hwTimer::callbackTick = callbackTick;
        hwTimer::callbackTock = callbackTock;
#if defined(PLATFORM_ESP32_C2)
        timer = timerBegin(1000000 * HWTIMER_TICKS_PER_US);
        timerAttachInterrupt(timer, hwTimer::callback);
        // 自动重装与 alarm 使能只在任务上下文设置这一次；之后的周期/相位调整
        // 全部由 ISR 直接写寄存器完成（见文件头说明）。
        timerAlarm(timer, (uint64_t)HWtimerInterval, true, 0);
        timer_ll_enable_auto_reload(&TIMERG0, C2_TIMER_IDX, true);
        timer_ll_enable_alarm(&TIMERG0, C2_TIMER_IDX, true);
#else
        timer = timerBegin(0, (APB_CLK_FREQ / 1000000 / HWTIMER_TICKS_PER_US), true);
        timerAttachInterrupt(timer, hwTimer::callback, true);
#endif
        DBGLN("hwTimer Init");
    }
}

void ICACHE_RAM_ATTR hwTimer::stop()
{
    if (timer && running)
    {
        running = false;
#if defined(PLATFORM_ESP32_C2)
        timerStop(timer);
#else
        timerAlarmDisable(timer);
#endif
        DBGLN("hwTimer stop");
    }
}

void ICACHE_RAM_ATTR hwTimer::resume()
{
    if (timer && !running)
    {
        // The timer must be restarted so that the new timerAlarmWrite() period is set.
        timerRestart(timer);
#if defined(TARGET_TX)
        HWTIMER_SET_ALARM(HWtimerInterval);
#else
        // We want the timer to fire tock() ASAP after enabling
        // tock() should always be the first event to maintain consistency
        isTick = false;
        // When using EDGE triggered timer, enabling the timer causes an edge so the interrupt
        // is fired immediately
        // Unlike the 8266 timer, the ESP32 timer can be started without delay.
        // It does not interrupt the currently running IsrCallback(), but triggers immediately once it has completed.
#if defined(PLATFORM_ESP32_C2)
        // 不要在 SX1280 RXdone ISR 内让首次 Tock 立即触发并执行 Radio.TXnb。
        // 推迟 300us（1500 ticks），等 GPIO ISR 退出后再跑首次 Tock；
        // 实测可修复 250Hz 1:2 时发 TLM 导致 RX 射频卡死、无法继续建链的问题。
        setAlarmTicks(1500);
#else
        timerAlarmWrite(timer, 0 * HWTIMER_TICKS_PER_US, true);
#endif
#endif
        running = true;
#if defined(PLATFORM_ESP32_C2)
        timerStart(timer);
#else
        timerAlarmEnable(timer);
#endif
        DBGLN("hwTimer resume");
    }
}

void ICACHE_RAM_ATTR hwTimer::updateInterval(uint32_t time)
{
    // timer should not be running when updateInterval() is called
    HWtimerInterval = time * HWTIMER_TICKS_PER_US;
    if (timer)
    {
        DBGLN("hwTimer interval: %d", time);
        HWTIMER_SET_ALARM(HWtimerInterval);
    }
}

void ICACHE_RAM_ATTR hwTimer::phaseShift(int32_t newPhaseShift)
{
    int32_t minTicks = -(HWtimerInterval >> 2);
    int32_t maxTicks = (HWtimerInterval >> 2);

    // Convert microseconds to ticks first, then clamp to the valid tick range
    int32_t newPhaseShiftTicks = newPhaseShift * HWTIMER_TICKS_PER_US;
    PhaseShift = constrain(newPhaseShiftTicks, minTicks, maxTicks);
}

void ICACHE_RAM_ATTR hwTimer::callback(void)
{
    if (running)
    {
        portENTER_CRITICAL_ISR(&isrMutex);
#if defined(TARGET_TX)
        callbackTock();
#else
        uint32_t NextInterval = (HWtimerInterval >> 1) + FreqOffset;
        if (hwTimer::isTick)
        {
            HWTIMER_SET_ALARM(NextInterval);
            hwTimer::callbackTick();
        }
        else
        {
            NextInterval += PhaseShift;
            HWTIMER_SET_ALARM(NextInterval);
            PhaseShift = 0;
            hwTimer::callbackTock();
        }
        hwTimer::isTick = !hwTimer::isTick;
#endif
        portEXIT_CRITICAL_ISR(&isrMutex);
    }
}

#endif
