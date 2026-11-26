/*
    ChibiOS - Copyright (C) 2006-2026 Giovanni Di Sirio.

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
    You may obtain a copy of the License at

        http://www.apache.org/licenses/LICENSE-2.0

    Unless required by applicable law or agreed to in writing, software
    distributed under the License is distributed on an "AS IS" BASIS,
    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
    See the License for the specific language governing permissions and
    limitations under the License.
*/

/*
 * Kernel-only test application for the RISCV-QINGKE port on a CH32V205.
 *
 * No HAL is used. The system tick comes from the core SysTick, left free
 * running by the port as the realtime counter: the tick handler moves the
 * compare value forward. The RT and OSLIB test suites print into a RAM
 * buffer which is read back with a debug probe once the application has
 * parked itself, see the "status" word.
 */

#include "ch.h"
#include "hal.h"

#include "ch_test.h"
#include "rt_test_root.h"
#include "oslib_test_root.h"

#include "testlog.h"

/* The chip runs from the 8MHz internal oscillator after reset.*/
#define HCLK_FREQUENCY          8000000U
#define TICK_PERIOD             (HCLK_FREQUENCY / CH_CFG_ST_FREQUENCY)
#define TICK_MARGIN             16U

volatile struct test_log test_log __attribute__((section(".noinit"), used));

/*
 * RAM log stream. The suites print far more than fits in RAM, so the stream
 * works line by line and keeps only the lines that carry a verdict: test
 * case and sequence titles, results, and anything mentioning a failure.
 */
static char log_line[128];
static size_t log_line_len;

static bool log_line_is_wanted(void) {
  static const char * const keep[] = {
    "--- Test Case", "--- Result", "=== Test Sequence", "Final result",
    "*** ChibiOS", "*** Compiled", "--- Port Info", "--- Core Variant", "--- Compiler"
  };
  size_t i, j;

  for (i = 0; i < sizeof keep / sizeof keep[0]; i++) {
    for (j = 0; keep[i][j] != '\0'; j++) {
      if ((j >= log_line_len) || (log_line[j] != keep[i][j])) {
        break;
      }
    }
    if (keep[i][j] == '\0') {
      return true;
    }
  }
  for (i = 0; i + 4 <= log_line_len; i++) {
    if ((log_line[i] == 'F') && (log_line[i + 1] == 'A') &&
        (log_line[i + 2] == 'I') && (log_line[i + 3] == 'L')) {
      return true;
    }
  }
  return false;
}

static void log_char(uint8_t b) {
  size_t i;

  if (b == (uint8_t)'\r') {
    return;
  }
  if (b != (uint8_t)'\n') {
    if (log_line_len < sizeof log_line) {
      log_line[log_line_len++] = (char)b;
    }
    return;
  }
  if (log_line_is_wanted()) {
    if (test_log.length + log_line_len + 1U <= LOG_SIZE) {
      for (i = 0; i < log_line_len; i++) {
        test_log.text[test_log.length++] = log_line[i];
      }
      test_log.text[test_log.length++] = '\n';
    }
    else {
      test_log.dropped++;
    }
  }
  log_line_len = 0;
}

static size_t log_write(void *ip, const uint8_t *bp, size_t n) {
  size_t i;

  (void)ip;
  for (i = 0; i < n; i++) {
    log_char(bp[i]);
  }
  return n;
}

static size_t log_read(void *ip, uint8_t *bp, size_t n) {

  (void)ip;
  (void)bp;
  (void)n;
  return 0;
}

static msg_t log_put(void *ip, uint8_t b) {

  (void)ip;
  log_char(b);
  return MSG_OK;
}

static msg_t log_get(void *ip) {

  (void)ip;
  return MSG_RESET;
}

static const struct BaseSequentialStreamVMT log_vmt = {
  (size_t)0, log_write, log_read, log_put, log_get
};

static BaseSequentialStream log_stream = {&log_vmt};

/*
 * System tick, SysTick compare interrupt.
 */
CH_IRQ_HANDLER(Vector30) {
  uint32_t cmp, cnt, late;
  syssts_t sts;

  CH_IRQ_PROLOGUE();

  cmp  = QINGKE_STK(QINGKE_STK_CMP);
  late = QINGKE_STK(QINGKE_STK_CNT) - cmp;
  if (late > test_log.max_tick_late) {
    test_log.max_tick_late = late;
  }

  /* The match that caused this interrupt is acknowledged before the next
     one is armed, so that a match on the new compare value is never
     cleared.*/
  QINGKE_STK(QINGKE_STK_SR) = 0U;

  /* The compare is equality-only on a free running counter. After writing
     the next deadline the counter is sampled again: a deadline that is
     behind the counter, or too close to it to be sure of the match, is
     moved forward unless the match flag shows that it has been seen.*/
  cmp += TICK_PERIOD;
  while (true) {
    QINGKE_STK(QINGKE_STK_CMP) = cmp;
    cnt = QINGKE_STK(QINGKE_STK_CNT);
    if ((int32_t)(cmp - cnt) > (int32_t)TICK_MARGIN) {
      break;
    }
    if ((QINGKE_STK(QINGKE_STK_SR) & 1U) != 0U) {
      break;
    }
    cmp = cnt + TICK_PERIOD;
    test_log.ticks_rescheduled++;
  }
  test_log.ticks++;

  /* Deliberately through the status-saving API, which must take the kernel
     lock from an unlocked handler.*/
  sts = chSysGetStatusAndLockX();
  chSysTimerHandlerI();
  chSysRestoreStatusX(sts);

  CH_IRQ_EPILOGUE();
}

#if RISCV_QINGKE_SIMPLIFIED_PRIORITY == FALSE
/*
 * Fast interrupt storm: TIM2 update interrupt at about 20kHz, fast class,
 * routed through VTF channel 0. The handler shares nothing with the kernel.
 *
 * The period is a prime number of cycles, so the storm drifts across the
 * system tick instead of locking to it. Latency is measured against the
 * SysTick, which runs from the same clock: the time of the last timer update
 * is the SysTick count less the timer count, and updates are expected one
 * period apart. An update served late by more than a period, or not served
 * at all, shows as a slip of whole periods: it is counted and added to the
 * latency. The program counter preempted by each interrupt is recorded when
 * it falls in the kernel interrupt entry and exit code.
 */
#define FAST_PERIOD             397U

static uint32_t fast_expected;
static bool fast_running;

PORT_FAST_IRQ_HANDLER(tim2_fast_handler) {
  uint32_t now, latency, edge, pc;
  int32_t slip;

  now     = QINGKE_STK(QINGKE_STK_CNT);
  latency = TIM2_CNT;
  TIM2_INTFR = 0U;

  edge = now - latency;
  if (fast_running) {
    slip = (int32_t)(edge - fast_expected);
    while (slip > (int32_t)(FAST_PERIOD / 2U)) {
      slip    -= (int32_t)FAST_PERIOD;
      latency += FAST_PERIOD;
      test_log.fast_missed++;
    }
  }
  fast_running  = true;
  fast_expected = edge + FAST_PERIOD;
  if (latency > test_log.fast_max_latency) {
    test_log.fast_max_latency = latency;
  }
  test_log.fast_count++;

  __asm__ volatile ("csrr %0, mepc" : "=r" (pc));
  pc -= (uint32_t)__port_irq_entry;
  if (pc < COVER_SPAN) {
    test_log.cover[pc >> 6] |= 1U << ((pc >> 1) & 31U);
  }
}

static void fast_storm_start(void) {

  RCC_PB1PCENR  |= 1U;                      /* TIM2 clock enable.*/
  TIM2_CTLR1     = 0U;
  TIM2_PSC       = 0U;
  TIM2_ATRLR     = FAST_PERIOD - 1U;
  TIM2_CNT       = 0U;
  TIM2_INTFR     = 0U;
  TIM2_DMAINTENR = 1U;                      /* Update interrupt.*/
  qingke_irq_set_priority(TIM2_IRQ, 0x00U);
  qingke_irq_set_fast_vector(0U, TIM2_IRQ, tim2_fast_handler);
  qingke_irq_enable(TIM2_IRQ);
  TIM2_CTLR1     = 1U;                      /* Counter enable.*/
}
#endif /* RISCV_QINGKE_SIMPLIFIED_PRIORITY == FALSE */

static void tick_start(void) {

  QINGKE_STK(QINGKE_STK_SR)   = 0U;
  QINGKE_STK(QINGKE_STK_CMP)  = QINGKE_STK(QINGKE_STK_CNT) + TICK_PERIOD;
  QINGKE_STK(QINGKE_STK_CTLR) = QINGKE_STK(QINGKE_STK_CTLR) |
                                QINGKE_STK_CTLR_STIE;
  qingke_irq_enable(QINGKE_IRQ_SYSTICK);
}

/*
 * Records why the system stopped, called by chSysHalt() through the
 * CH_CFG_SYSTEM_HALT_HOOK defined in chconf.h.
 */
void test_halt_hook(const char *reason) {

  test_log.halt_reason = reason;
  test_log.status = 2U;
}

/*
 * Application entry point.
 */
int main(void) {
  uint32_t i;

  test_log.magic        = LOG_MAGIC;
  test_log.status       = 0U;
  test_log.rt_failed    = 0U;
  test_log.oslib_failed = 0U;
  test_log.length       = 0U;
  test_log.dropped      = 0U;
  test_log.ticks        = 0U;
  test_log.halt_reason  = NULL;
  test_log.max_tick_late     = 0U;
  test_log.ticks_rescheduled = 0U;
  test_log.fast_count        = 0U;
  test_log.fast_max_latency  = 0U;
  test_log.fast_missed       = 0U;
  test_log.cover_base        = (uint32_t)__port_irq_entry;
  for (i = 0U; i < COVER_WORDS; i++) {
    test_log.cover[i] = 0U;
  }
  test_log.selftest_step     = 0U;
  test_log.lockwin_hits      = 0U;
  test_log.lockwin_lost      = 0U;
  test_log.matrix_nested     = 0U;
  test_log.matrix_served     = 0U;
  test_log.thr_ran           = 0U;
  test_log.pend_order        = 0U;
  test_log.csr_flags         = 0U;
  test_log.nest_levels       = 0U;
  test_log.reserved          = 0U;

  chSysInit();
  tick_start();

  /* Checks specific to the port, before the fast interrupt storm starts.*/
  port_selftest();
#if RISCV_QINGKE_SIMPLIFIED_PRIORITY == FALSE
  fast_storm_start();
#endif

  /* Leaves time for a debug probe to finish talking to the chip after a
     reset before anything interesting happens.*/
  chThdSleepMilliseconds(500);

  test_log.rt_failed    = (uint32_t)test_execute(&log_stream, &rt_test_suite);
  test_log.oslib_failed = (uint32_t)test_execute(&log_stream,
                                                 &oslib_test_suite);

#if RISCV_QINGKE_SIMPLIFIED_PRIORITY == FALSE
  /* Twenty seconds of a thread woken by every tick over the idle thread:
     each wake up goes through the reschedule code of the interrupt exit
     while the fast interrupt storm drifts across it.*/
  for (i = 0U; i < 20000U; i++) {
    chThdSleep(1);
  }
#endif

  /* Parked with interrupts disabled: a probe can read the log safely.*/
  chSysDisable();
  test_log.status = 1U;
  while (true) {
  }
}
