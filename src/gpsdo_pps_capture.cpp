/* Optional TIM3 input capture. No RTOS calls or logging in callbacks. */
#include "gpsdo_config.h"
#include "gpsdo_pps_capture.h"

#ifdef GPSDO_PPS_CAPTURE
#include "gpsdo_pps_capture_core.h"
#include <Arduino.h>
#include "stm32f4xx_hal.h"

extern volatile uint32_t g_pps_ccr3;  // published by the existing TIM2 ISR

namespace {
constexpr uint32_t COUNTER_PERIOD = 65536u;
constexpr uint32_t WINDOW_US = 100u;
constexpr uint32_t FRESH_MS = 1500u;
// Distinct from the physical pair window: the LTIC ADC burst can defer IRQs.
constexpr uint32_t MAX_CAPTURE_LATENCY = COUNTER_PERIOD / 2u;
// Bound the CPU-cycle / timer-counter sampling skew.
constexpr uint32_t COARSE_TOLERANCE_CYCLES = 256u;

HardwareTimer *s_timer = nullptr;
uint32_t s_hz = 0, s_ratio = 0, s_window = 0;
PpsCaptureTracks s_tracks;
volatile uint32_t s_gps = 0;
volatile uint32_t s_overcaptures = 0, s_faults = 0;

void invalidate_timing() {
    ++s_faults;
    s_tracks.invalidate();
}

void on_capture(uint8_t ch) {
    const uint32_t entry_cycles = DWT->CYCCNT;
    const uint16_t captured = (uint16_t)(ch == 1 ? TIM3->CCR1 :
                                        ch == 2 ? TIM3->CCR2 : TIM3->CCR3);
    if (ch == 1) ++s_gps;
    else if (ch == 2) ++s_tracks.external.edges;
    else ++s_tracks.internal.edges;
    const uint32_t over = TIM3->SR & (TIM_SR_CC1OF | TIM_SR_CC2OF | TIM_SR_CC3OF);
    if (over) {
        // Reject ambiguous captures conservatively on both paths. Let each
        // channel's callback clear its own flag (HAL may dispatch several
        // channels from a single saved SR snapshot).
        const uint32_t own = over & (ch == 1 ? TIM_SR_CC1OF :
                                     ch == 2 ? TIM_SR_CC2OF : TIM_SR_CC3OF);
        if (own) TIM3->SR = ~own;
        ++s_overcaptures;
        s_tracks.invalidate();
        return;
    }
    // Bracket CNT with CPU-cycle reads so preemption while sampling is
    // detected. The cycle estimate is only an epoch check, not the delay.
    const uint32_t before = DWT->CYCCNT;
    const uint16_t counter = (uint16_t)TIM3->CNT;
    const uint32_t after = DWT->CYCCNT;
    PpsCaptureStamp stamp;
    if (after - before > COARSE_TOLERANCE_CYCLES ||
        after - entry_cycles > MAX_CAPTURE_LATENCY * s_ratio ||
        !pps_capture_stamp(captured, counter, before + (after - before) / 2u,
                           HAL_GetTick(), s_ratio, MAX_CAPTURE_LATENCY, stamp)) {
        invalidate_timing();
        return;
    }
    s_tracks.edge(ch, stamp, s_window, s_ratio, COARSE_TOLERANCE_CYCLES, FRESH_MS);
}
void on_gps() { on_capture(1); }
void on_utc() { on_capture(2); }
void on_internal() { on_capture(3); }

uint32_t tim3_clock_hz() {
    const uint32_t hclk = HAL_RCC_GetHCLKFreq();
    const uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    if (!pclk) return 0;
    // RM0383: TIMPRE selects the timer-clock multiplier on STM32F411.
    if (RCC->DCKCFGR & RCC_DCKCFGR_TIMPRE)
        return hclk / pclk <= 4u ? hclk : 4u * pclk;
    return hclk == pclk ? pclk : 2u * pclk;
}
} // namespace

bool gpsdo_pps_capture_begin() {
    if (s_timer) return s_hz != 0;
    const uint32_t hz = tim3_clock_hz();
    const uint32_t hclk = HAL_RCC_GetHCLKFreq();
    if (!hz || hclk % hz || !(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk)) return false;
    const uint32_t window = hz / (1000000u / WINDOW_US);
    if (!window || window >= COUNTER_PERIOD / 4u) return false;
    s_ratio = hclk / hz;
    s_window = window;
    s_hz = hz;

    static_assert(PIN_PPS_DIGITAL_GPS == PA6 && PIN_PPS_DIGITAL_UTC == PA7 &&
                  PIN_PPS_DIGITAL_INT == PB0,
                  "TIM3 capture uses PA6/PA7/PB0; review GPIO setup if pins change");
    s_timer = new HardwareTimer(TIM3);
    s_timer->setPrescaleFactor(1);
    s_timer->setOverflow(COUNTER_PERIOD, TICK_FORMAT);
    // Configure the channels without Arduino pin-map selection: PA7 also
    // has a TIM1 alternate function. Set AF2 and no pulls explicitly below.
    s_timer->setMode(1, TIMER_INPUT_CAPTURE_RISING);
    s_timer->setMode(2, TIMER_INPUT_CAPTURE_RISING);
    s_timer->setMode(3, TIMER_INPUT_CAPTURE_RISING);
    // No pulls, no analog mode, no output drive: PA7 may carry a 5 V PPS.
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {};
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &gpio);
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOB, &gpio);
    // All channels direct input, no digital filter or input prescaler.
    TIM3->CCMR1 &= ~(TIM_CCMR1_IC1F | TIM_CCMR1_IC2F |
                     TIM_CCMR1_IC1PSC | TIM_CCMR1_IC2PSC);
    TIM3->CCMR2 &= ~(TIM_CCMR2_IC3F | TIM_CCMR2_IC3PSC);
    s_timer->attachInterrupt(1, on_gps);
    s_timer->attachInterrupt(2, on_utc);
    s_timer->attachInterrupt(3, on_internal);
    s_timer->setInterruptPriority((1u << __NVIC_PRIO_BITS) - 1u, 0);
    s_timer->resume();
    // Only capture interrupts are needed; UIF may remain set harmlessly.
    TIM3->DIER &= ~TIM_DIER_UIE;
    // Do not silently use a different tick period if the core's timer
    // configuration changes. This feature is independent of discipline.
    if (TIM3->ARR != COUNTER_PERIOD - 1u || TIM3->PSC != 0u) {
        s_timer->pause();
        s_hz = 0;
        return false;
    }
    return true;
}

PpsCaptureStatus gpsdo_pps_capture_status() {
    PpsCaptureStatus result = {};
    // Expire pending samples and take a short, atomic snapshot of ISR state.
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    result.timer_hz = s_hz;
    result.gps_edges = s_gps;
    result.overcaptures = s_overcaptures;
    result.timing_faults = s_faults;
    const uint32_t now_ms = HAL_GetTick();
    s_tracks.expire(now_ms, FRESH_MS);
    result.external = s_tracks.external.status(now_ms, FRESH_MS);
    result.internal = s_tracks.internal.status(now_ms, FRESH_MS);
    __set_PRIMASK(primask);
    return result;
}
PpsCaptureMatch gpsdo_pps_capture_match(uint32_t tim2_capture) {
    PpsCaptureMatch result = {};
    if (!s_hz) return result;
    const uint32_t cpu_hz = s_hz * s_ratio;
    // Never read TIM2->CCR3 here: doing so could clear its capture flag.
    // Bracket the free-running counter with DWT reads and verify that the
    // ISR-published TIM2 capture still belongs to the voltage being sampled.
    const uint32_t before = DWT->CYCCNT;
    const uint32_t counter = TIM2->CNT;
    const uint32_t after = DWT->CYCCNT;
    const uint32_t now_ms = HAL_GetTick();
    PpsCaptureEpoch epoch;
    if (after - before > COARSE_TOLERANCE_CYCLES ||
        !pps_capture_tim2_epoch(tim2_capture, counter,
                                before + (after - before) / 2u, now_ms,
                                BASE_FREQ, cpu_hz, epoch)) return result;
    // Short atomic snapshot of both independent pair results. A new PPS
    // arriving before the snapshot invalidates this attempt, not discipline.
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_pps_ccr3 == tim2_capture) {
        result.timer_hz = s_hz;
        result.internal_ok = s_tracks.internal.match(epoch, cpu_hz, result.internal_ticks);
        result.external_ok = s_tracks.external.match(epoch, cpu_hz, result.external_ticks);
    }
    __set_PRIMASK(primask);
    return result;
}
#else
bool gpsdo_pps_capture_begin() { return false; }
PpsCaptureStatus gpsdo_pps_capture_status() { return {}; }
PpsCaptureMatch gpsdo_pps_capture_match(uint32_t) { return {}; }
#endif
