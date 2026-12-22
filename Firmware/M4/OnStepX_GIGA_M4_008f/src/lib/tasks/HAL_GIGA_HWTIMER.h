// GIGA M4 experimental hardware timer HAL, derived from HAL_STM32_HWTIMER.h.
// TIM15/16/17 are provisional exclusive reservations; verify both cores before upload.
#include "stm32h7xx_hal.h"
#include <atomic>
#include <cstdio>
#include <string>
static std::atomic<uint32_t> diagIRQ[3]{}, diagCB[3]{}, diagPeriod[3]{}, diagClock[3]{}, diagInit[3]{};
#define TIMER_RATE_MHZ 4L
#define TIMER_RATE_16MHZ_TICKS 4L

struct GigaTimer {
  TIM_TypeDef *reg;
  IRQn_Type irq;
  volatile uint16_t arr;
  volatile uint16_t reps;
  uint16_t count;
  bool active;
  uint32_t oldVector;
  uint32_t oldPriority;
};
static GigaTimer gigaTimers[] = {
  {TIM17, TIM17_IRQn, 3999, 0, 0, false, 0, 0},
  {TIM16, TIM16_IRQn, 3999, 0, 0, false, 0, 0},
  {TIM15, TIM15_IRQn, 3999, 0, 0, false, 0, 0}
};
#ifdef TASKS_HWTIMER4_ENABLE
#error "GIGA timer HAL currently supports three channels"
#endif
static uint32_t gigaLock() { uint32_t p = __get_PRIMASK(); __disable_irq(); return p; }
static void gigaUnlock(uint32_t p) { __set_PRIMASK(p); }
void HAL_HWTIMER_PREPARE_PERIOD(uint8_t num, unsigned long period) {
  if (num < 1 || num > 3) return;
  diagPeriod[num-1].store(period, std::memory_order_relaxed);
  uint32_t ticks = 4000, reps = 0;
  if (period && period <= 2144000000UL) {
    if (period < 16) period = 16;
    ticks = period / 4;
    reps = ticks / 65536 + 1;
    ticks /= reps;
  }
  uint32_t p = gigaLock();
  gigaTimers[num-1].arr = ticks - 1;
  gigaTimers[num-1].reps = reps;
  gigaUnlock(p);
}
static void gigaApply(GigaTimer &t) {
  uint32_t p = gigaLock();
  if (t.active) {
    t.reg->ARR = t.arr;
    if (t.reg->CNT > t.arr) t.reg->CNT = 0;
  }
  gigaUnlock(p);
}
static bool gigaInit(GigaTimer &t, uint8_t priority, void (*isr)()) {
  // Refuse to take over an already clocked peripheral. This is not a cross-core lock.
  uint32_t mask = t.reg == TIM17 ? RCC_APB2ENR_TIM17EN : t.reg == TIM16 ? RCC_APB2ENR_TIM16EN : RCC_APB2ENR_TIM15EN;
  unsigned idx = &t - gigaTimers;
  diagInit[idx].store(1);
  uint32_t p = gigaLock();
  if ((RCC->APB2ENR & mask) || NVIC_GetEnableIRQ(t.irq)) { gigaUnlock(p); return false; }
  // APB2 timer clock: TIMPRE=0 => PCLK2 or 2*PCLK2; TIMPRE=1 => HCLK or 4*PCLK2.
  uint32_t div = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE2) >> RCC_D2CFGR_D2PPRE2_Pos;
  uint32_t clk = HAL_RCC_GetPCLK2Freq();
  if (RCC->CFGR & RCC_CFGR_TIMPRE) clk *= div < 6 ? (div < 4 ? 1 : (1UL << (div-3))) : 4;
  else if (div >= 4) clk *= 2;
  diagClock[idx].store(clk);
  if (clk < 4000000UL || clk % 4000000UL || clk / 4000000UL > 65536UL) { gigaUnlock(p); return false; }
  RCC->APB2ENR |= mask; (void)RCC->APB2ENR;
  t.reg->CR1 = 0; t.reg->DIER = 0; t.reg->PSC = clk / 4000000UL - 1;
  t.reg->ARR = t.arr; t.reg->CNT = 0; t.reg->EGR = TIM_EGR_UG; t.reg->SR = 0;
  t.count = 0; t.active = true;
  t.oldVector = NVIC_GetVector(t.irq); t.oldPriority = NVIC_GetPriority(t.irq);
  NVIC_SetVector(t.irq, (uint32_t)(uintptr_t)isr);
  // Avoid the highest interrupt priorities; callbacks must remain ISR-safe.
  NVIC_SetPriority(t.irq, priority == 0 ? 5 : 6);
  NVIC_ClearPendingIRQ(t.irq); NVIC_EnableIRQ(t.irq);
  t.reg->DIER = TIM_DIER_UIE; t.reg->CR1 = TIM_CR1_CEN;
  diagInit[idx].store(2);
  gigaUnlock(p); return true;
}
static void gigaDone(GigaTimer &t) {
  uint32_t p = gigaLock();
  if (t.active) {
    t.reg->DIER = 0; t.reg->CR1 = 0; t.reg->SR = 0;
    NVIC_DisableIRQ(t.irq); NVIC_ClearPendingIRQ(t.irq);
    NVIC_SetVector(t.irq, t.oldVector); NVIC_SetPriority(t.irq, t.oldPriority);
    RCC->APB2ENR &= ~(t.reg == TIM17 ? RCC_APB2ENR_TIM17EN : t.reg == TIM16 ? RCC_APB2ENR_TIM16EN : RCC_APB2ENR_TIM15EN);
    t.active = false;
  }
  gigaUnlock(p);
}

#ifdef TASKS_HWTIMER1_ENABLE
void (*HAL_HWTIMER1_FUN)() = NULL;
#define HAL_HWTIMER1_SET_PERIOD() gigaApply(gigaTimers[0])
static void gigaISR1() {
  GigaTimer &t = gigaTimers[0];
  if (!(t.reg->SR & TIM_SR_UIF)) return;
  t.reg->SR = 0;
  diagIRQ[0].fetch_add(1, std::memory_order_relaxed);
  TASKS_HWTIMER1_PROFILER_PREFIX;
  if (t.reps && ++t.count >= t.reps) { t.count = 0; if (HAL_HWTIMER1_FUN) { diagCB[0].fetch_add(1, std::memory_order_relaxed); HAL_HWTIMER1_FUN(); } }
  else if (!t.reps) t.count = 0;
  HAL_HWTIMER1_SET_PERIOD();
  TASKS_HWTIMER1_PROFILER_SUFFIX;
}
bool HAL_HWTIMER1_INIT(uint8_t priority) { return gigaInit(gigaTimers[0], priority, gigaISR1); }
void HAL_HWTIMER1_DONE() { gigaDone(gigaTimers[0]); HAL_HWTIMER1_FUN = NULL; }
#endif

#ifdef TASKS_HWTIMER2_ENABLE
void (*HAL_HWTIMER2_FUN)() = NULL;
#define HAL_HWTIMER2_SET_PERIOD() gigaApply(gigaTimers[1])
static void gigaISR2() {
  GigaTimer &t = gigaTimers[1];
  if (!(t.reg->SR & TIM_SR_UIF)) return;
  t.reg->SR = 0;
  diagIRQ[1].fetch_add(1, std::memory_order_relaxed);
  TASKS_HWTIMER2_PROFILER_PREFIX;
  if (t.reps && ++t.count >= t.reps) { t.count = 0; if (HAL_HWTIMER2_FUN) { diagCB[1].fetch_add(1, std::memory_order_relaxed); HAL_HWTIMER2_FUN(); } }
  else if (!t.reps) t.count = 0;
  HAL_HWTIMER2_SET_PERIOD();
  TASKS_HWTIMER2_PROFILER_SUFFIX;
}
bool HAL_HWTIMER2_INIT(uint8_t priority) { return gigaInit(gigaTimers[1], priority, gigaISR2); }
void HAL_HWTIMER2_DONE() { gigaDone(gigaTimers[1]); HAL_HWTIMER2_FUN = NULL; }
#endif

#ifdef TASKS_HWTIMER3_ENABLE
void (*HAL_HWTIMER3_FUN)() = NULL;
#define HAL_HWTIMER3_SET_PERIOD() gigaApply(gigaTimers[2])
static void gigaISR3() {
  GigaTimer &t = gigaTimers[2];
  if (!(t.reg->SR & TIM_SR_UIF)) return;
  t.reg->SR = 0;
  diagIRQ[2].fetch_add(1, std::memory_order_relaxed);
  TASKS_HWTIMER3_PROFILER_PREFIX;
  if (t.reps && ++t.count >= t.reps) { t.count = 0; if (HAL_HWTIMER3_FUN) { diagCB[2].fetch_add(1, std::memory_order_relaxed); HAL_HWTIMER3_FUN(); } }
  else if (!t.reps) t.count = 0;
  HAL_HWTIMER3_SET_PERIOD();
  TASKS_HWTIMER3_PROFILER_SUFFIX;
}
bool HAL_HWTIMER3_INIT(uint8_t priority) { return gigaInit(gigaTimers[2], priority, gigaISR3); }
void HAL_HWTIMER3_DONE() { gigaDone(gigaTimers[2]); HAL_HWTIMER3_FUN = NULL; }
#endif

std::string gigaTimerDiag() {
  std::string out; char b[200];
  for (unsigned i=0;i<3;i++) {
    auto &t=gigaTimers[i];
    uint32_t p=gigaLock();
    bool active=t.active; unsigned psc=0,arr=0,rcr=0;
    if(active){psc=t.reg->PSC;arr=t.reg->ARR;rcr=t.reg->RCR;}
    unsigned reps=t.reps;
    gigaUnlock(p);
    snprintf(b,sizeof(b),"TIM%u init=%lu active=%u clk=%lu PSC=%u ARR=%u RCR=%u reps=%u period16=%lu irq=%lu cb=%lu\n",17-i,(unsigned long)diagInit[i].load(),(unsigned)active,(unsigned long)diagClock[i].load(),psc,arr,rcr,reps,(unsigned long)diagPeriod[i].load(),(unsigned long)diagIRQ[i].load(),(unsigned long)diagCB[i].load());
    out+=b;
  }
  return out;
}
