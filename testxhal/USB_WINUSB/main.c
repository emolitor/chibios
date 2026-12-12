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
 * USB driver test driven by the host. The device has one vendor specific
 * interface and asks a Windows host for its WinUSB driver through Microsoft
 * OS 1.0 descriptors, so that a program on the host can use the endpoints
 * and send control requests without a driver of its own:
 *
 * - a bulk OUT and a bulk IN endpoint: what is received in one transfer is
 *   sent back in one transfer;
 * - an interrupt IN endpoint polled in every frame or microframe, a new
 *   report with a counter and the frame number is made available each time
 *   the previous one has been taken;
 * - vendor requests that make the device report its counters, detach from
 *   the bus and attach again, stop and start the driver, halt an endpoint
 *   and wake the host up, see the VREQ definitions;
 * - requests answered after a delay or with a data stage, for a host that
 *   gives up on a request, and probes of the controller (wake-up, detach
 *   while suspended or with a request not served, masked interrupt,
 *   register widths) whose results are read back with VREQ_GET_PROBE, and
 *   two more (a SETUP packet with a bulk IN completion pending, a suspend
 *   that follows a bus reset with the interrupt masked) read back with
 *   VREQ_GET_PROBE2;
 * - a thread that measures the time from each bus reset to the link being
 *   ready;
 * - once in a high speed test mode, entered on request of the host, the
 *   state of the lines as the controller reports it is sampled and left in
 *   RAM for a debug probe.
 */

#include <string.h>

#include "ch.h"
#include "hal.h"

/*===========================================================================*/
/* Device definitions.                                                       */
/*===========================================================================*/

#define BULK_EP                 1U
#define INTR_EP                 2U

/* With TEST_ISO_ENDPOINT set to TRUE the configuration also initializes an
   isochronous IN endpoint, not in the descriptors, which the driver must
   refuse: the device leaves the bus. With TEST_ISO_AS_INTR also set to TRUE
   the same endpoint is an interrupt one, which the driver must accept: the
   control of the first.*/
#if !defined(TEST_ISO_ENDPOINT)
#define TEST_ISO_ENDPOINT       FALSE
#endif
#if !defined(TEST_ISO_AS_INTR)
#define TEST_ISO_AS_INTR        FALSE
#endif
#define ISO_EP                  3U
#define ISO_SIZE                64U

#define BULK_SIZE_HS            512U
#define BULK_SIZE_FS            64U

/* The interrupt endpoint packet size is larger than the report: each report
   is a short packet.*/
#define REPORT_SIZE             8U
#define INTR_SIZE               16U

/* Largest transfer that is sent back plus one: a transfer ends with a packet
   shorter than the endpoint size, the buffer is never filled.*/
#define LOOP_BUFFER_SIZE        2048U

/* Vendor request that returns the Microsoft OS feature descriptors.*/
#define MSOS_VENDOR_CODE        0x20U

/*
 * Vendor requests to the device. Those without data are commands, executed
 * after their status stage, one at a time: a command is refused while the
 * previous one is being executed. VREQ_HALT and VREQ_DELAY_ACK are not
 * commands: the endpoint zero thread serves them itself before their status
 * stage, the latter after its delay, also while a command is being executed.
 */
#define VREQ_GET_COUNTERS       0x01U   /* IN, the counters structure.      */
#define VREQ_RECONNECT          0x02U   /* Time detached, ms, in wValue.    */
#define VREQ_RESTART            0x03U   /* Time stopped, ms, in wValue.     */
#define VREQ_HALT               0x04U   /* Endpoint address in wValue.      */
#define VREQ_WAKEUP_HOST        0x05U   /* Delay, ms, in wValue.            */
#define VREQ_GET_PROBE          0x06U   /* IN, the probe structure.         */
#define VREQ_SUSPEND_DETACH     0x07U   /* Time detached, ms, in wValue,
                                           wIndex 1: wake-up while detached.*/
#define VREQ_DELAY_REPLY        0x08U   /* IN, delay, ms, in wValue, first
                                           data byte in wIndex.             */
#define VREQ_DELAY_ACK          0x09U   /* Delay, ms, in wValue.            */
#define VREQ_PUT_DATA           0x0AU   /* OUT, delay, ms, in wValue.       */
#define VREQ_GET_DATA           0x0BU   /* IN, the last data received.      */
#define VREQ_MASK_IRQ           0x0CU   /* Time masked, ms, in wValue,
                                           wIndex 1: a packet is left on
                                           endpoint zero IN meanwhile.      */
#define VREQ_PROBE_DMA          0x0DU   /* Width of the DMA registers.      */
#define VREQ_DETACH_LATCHED     0x0EU   /* Detach with a request not served,
                                           time to wait for it, ms, in
                                           wValue.                          */
#define VREQ_MASK_BULK_IN       0x0FU   /* Time masked after the bulk IN
                                           transfer has completed, ms, in
                                           wValue.                          */
#define VREQ_GET_PROBE2         0x10U   /* IN, the probe2 structure.        */
#define VREQ_RESET_SUSPEND      0x11U   /* Attach with the interrupt masked
                                           until the bus is suspended, time
                                           to wait for that, s, in wValue,
                                           wIndex 1: the suspend flag is
                                           cleared before the interrupt is
                                           enabled.                         */
#define VREQ_RESET_TRACE        0x12U   /* Attach with the interrupt masked
                                           and record the controller state
                                           around the bus reset, time
                                           recorded after it, ms, in
                                           wValue.                          */
#define VREQ_GET_PROBE3         0x13U   /* IN, the probe3 structure.        */
#define VREQ_DETACH_RESET       0x14U   /* Attach with the interrupt masked
                                           and detach with the bus reset
                                           not served, time to wait for
                                           it, ms, in wValue.               */
#define VREQ_GET_PROBE4         0x15U   /* IN, the probe4 structure.        */

/* Largest data stage of the requests that carry data.*/
#define VREQ_DATA_SIZE          256U

/* Changes of the controller registers recorded by VREQ_MASK_IRQ.*/
#define PROBE_TRACE_SIZE        24U

/* Time detached by VREQ_DETACH_LATCHED, ms.*/
#define DETACH_LATCHED_MS       2000U

/* Longest wait of VREQ_MASK_BULK_IN for the host to read, ms.*/
#define MASK_BULK_IN_WAIT_MS    1000U

/* Time detached by VREQ_RESET_SUSPEND, before and after, ms.*/
#define RESET_SUSPEND_DETACH_MS 500U

/* Time the bus must stay suspended for VREQ_RESET_SUSPEND, ms.*/
#define RESET_SUSPEND_HOLD_MS   1000U

/* A result for something that did not happen.*/
#define PROBE_NEVER             0xFFFFFFFFU

/*
 * Bits of the detach_wake_ctrl result.
 */
#define DETACH_WAKE_CTRL_MASK   0x000000FFU     /* WAKE_CTRL 1ms after the
                                                   request.                 */
#define DETACH_WAKE_ASKED       (1U << 8)       /* A wake-up was requested. */
#define DETACH_WAKE_PASSED      (1U << 9)       /* The upper layer lets it
                                                   through: the two bits
                                                   that follow.             */
#define DETACH_WAKE_STATE       (1U << 10)      /* Upper layer suspended.   */
#define DETACH_WAKE_ENABLED     (1U << 11)      /* Remote wake-up enabled by
                                                   the host.                */
#define DETACH_WAKE_LLD         (1U << 12)      /* Suspended flag of the low
                                                   level driver, which does
                                                   nothing unless it is
                                                   set.                     */
#define DETACH_WAKE_FIRST_SHIFT 16U             /* WAKE_CTRL right after the
                                                   request, 8 bits.         */

/*
 * Bit of the mask_ep0_tx result, above the 8 bits of TX_CTRL.
 */
#define MASK_EP0_SKIPPED        (1U << 8)       /* The packet asked for was
                                                   not left: endpoint zero
                                                   was not idle.            */

/*
 * Bits of the build result: the options and the compiler of the image.
 */
#define BUILD_CHECKS            (1U << 0)       /* CH_DBG_ENABLE_CHECKS.    */
#define BUILD_FAST_IRQ          (1U << 1)       /* Fast interrupts mode of
                                                   the port.                */
#define BUILD_FULL_SPEED        (1U << 2)       /* Full speed only.         */
#define BUILD_SMALL_POOL        (1U << 3)       /* The endpoints do not fit
                                                   in the buffers pool.     */
#define BUILD_ASSERTS           (1U << 4)       /* CH_DBG_ENABLE_ASSERTS.   */
#define BUILD_STATE_CHECK       (1U << 5)       /* CH_DBG_SYSTEM_STATE_CHECK.*/
#define BUILD_STACK_CHECK       (1U << 6)       /* CH_DBG_ENABLE_STACK_CHECK.*/
#define BUILD_STATISTICS        (1U << 7)       /* CH_DBG_STATISTICS.       */
#define BUILD_GNUC_SHIFT        8U              /* __GNUC__, 8 bits.        */
#define BUILD_GNUC_MINOR_SHIFT  16U             /* __GNUC_MINOR__, 8 bits.  */
#define BUILD_ISA_2_0           (1U << 24)      /* The compiler has version
                                                   2.0 of the base
                                                   instruction set: the one
                                                   of MounRiver does, xPack
                                                   GCC has version 2.1.     */
#define BUILD_ISO_ENDPOINT      (1U << 25)      /* TEST_ISO_ENDPOINT.       */
#define BUILD_ISO_AS_INTR       (1U << 26)      /* TEST_ISO_AS_INTR.        */

/* Space that the endpoints take in the buffers pool of the driver at the
   highest speed of the image, the OUT buffer has the size of the larger
   direction.*/
#if TEST_ISO_ENDPOINT == TRUE
#define BUFFERS_ISO             ISO_SIZE
#else
#define BUFFERS_ISO             0U
#endif
#if CH32_USB_USBHS_HIGH_SPEED == TRUE
#define BUFFERS_NEEDED          ((2U * BULK_SIZE_HS) + INTR_SIZE + BUFFERS_ISO)
#else
#define BUFFERS_NEEDED          ((2U * BULK_SIZE_FS) + INTR_SIZE + BUFFERS_ISO)
#endif

/*===========================================================================*/
/* Results.                                                                  */
/*===========================================================================*/

#define COUNTERS_MAGIC          0x31545557U     /* "WUT1" */

/* Returned by VREQ_GET_COUNTERS, keep the layout.*/
struct counters {
  uint32_t                  magic;
  uint32_t                  resets;             /* Bus resets.              */
  uint32_t                  suspends;
  uint32_t                  wakeups;
  uint32_t                  configured;         /* Configuration events.    */
  uint32_t                  unconfigured;
  uint32_t                  state;              /* Driver state.            */
  uint32_t                  high_speed;         /* Link speed.              */
  uint32_t                  bulk_out;           /* Transfers received.      */
  uint32_t                  bulk_out_bytes;
  uint32_t                  bulk_in;            /* Transfers sent back.     */
  uint32_t                  reports;            /* Interrupt IN reports.    */
  uint32_t                  report_naks;        /* If the driver counts.    */
  uint32_t                  reconnects;         /* Commands executed.       */
  uint32_t                  restarts;
  uint32_t                  setups;             /* SETUP packets served.    */
};

static struct counters counters;

#define PROBE_MAGIC             0x32505557U     /* "WUP2" */

/* The controller registers at one moment of VREQ_MASK_IRQ.*/
struct probe_sample {
  uint16_t                  ms;                 /* Since the masking.       */
  uint8_t                   int_fg;
  uint8_t                   int_st;
  uint8_t                   mis_st;
  uint8_t                   ep0_rx;             /* Endpoint zero RX_CTRL.   */
  uint8_t                   ep0_tx;
  uint8_t                   bulk_rx;            /* Bulk endpoint RX_CTRL.   */
  uint8_t                   bulk_tx;
  uint8_t                   intr_tx;            /* Interrupt endpoint.      */
};

/* Returned by VREQ_GET_PROBE, keep the layout.*/
struct probe {
  uint32_t                  magic;
  /* Requests answered after a delay.*/
  uint32_t                  delayed;            /* Answered.                */
  uint32_t                  delayed_late;       /* Replaced before that.    */
  uint32_t                  delayed_aborted;    /* Replaced while answered. */
  uint32_t                  puts;               /* Data stages received.    */
  uint32_t                  put_size;           /* Size of the last one.    */
  /* Detach while suspended.*/
  uint32_t                  detach_state;       /* Driver state before it.  */
  uint32_t                  detach_wake_ctrl;   /* Wake-up request while
                                                   detached, see the
                                                   DETACH_WAKE bits. Zero
                                                   if none was asked for.   */
  /* Bus reset to link ready.*/
  uint32_t                  link_resets;        /* Resets measured.         */
  uint32_t                  link_timeouts;      /* No link within 100ms.    */
  uint32_t                  link_ms;            /* Last one.                */
  uint32_t                  link_loops;         /* Polls in that time.      */
  uint32_t                  link_ms_min;
  uint32_t                  link_ms_max;
  /* Remote wake-up, times since the request.*/
  uint32_t                  wake_requests;
  uint32_t                  wake_ctrl_ms;       /* WAKE_CTRL bit cleared.   */
  uint32_t                  wake_k_start_ms;    /* K state seen first.      */
  uint32_t                  wake_k_end_ms;      /* K state seen last.       */
  uint32_t                  wake_resumed_ms;    /* Driver not suspended.    */
  uint32_t                  wake_loops;         /* Polls...                 */
  uint32_t                  wake_ms;            /* ...in this time.         */
  /* DMA registers read back after writing ones.*/
  uint32_t                  dma_rx;
  uint32_t                  dma_tx;
  uint32_t                  max_len;
  /* Interrupt masked.*/
  uint32_t                  mask_ms;
  uint32_t                  mask_loops;
  uint32_t                  mask_changes;       /* Also those not recorded. */
  uint32_t                  mask_both;          /* Polls with a completion
                                                   pending on both the bulk
                                                   and interrupt endpoints. */
  uint32_t                  mask_ep0_tx;        /* Endpoint zero TX_CTRL at
                                                   the first poll with a
                                                   SETUP packet received,
                                                   with MASK_EP0_SKIPPED if
                                                   it applies. PROBE_NEVER
                                                   if none was received.    */
  /* Halt by the device.*/
  uint32_t                  halt_refused;       /* Endpoint busy, not
                                                   halted.                  */
  /* Stop and start.*/
  uint32_t                  stop_state;         /* Driver state after the
                                                   last stop.               */
  uint32_t                  ep0_released;       /* Stops that ended the wait
                                                   of the endpoint zero
                                                   thread.                  */
  /* Suspend and resume.*/
  uint32_t                  resume_rearmed;     /* Resumes that found the
                                                   interrupt endpoint idle
                                                   and started it again.    */
  /* Bus resets with a suspend as the event before.*/
  uint32_t                  resets_after_suspend;
  /* The image, see the BUILD bits.*/
  uint32_t                  build;
  /* Detach with a SETUP packet received and not served. The three samples
     are taken before the detach, after it and 50ms after the interrupt has
     been enabled again, in bits 0 to 7, 8 to 15 and 16 to 23.*/
  uint32_t                  latched_runs;       /* Times executed.          */
  uint32_t                  latched_ms;         /* Wait for the packet.     */
  uint32_t                  latched_rx;         /* Endpoint zero RX_CTRL.   */
  uint32_t                  latched_int_fg;     /* INT_FG.                  */
  uint32_t                  latched_setups;     /* SETUP packets served,
                                                   before the detach...     */
  uint32_t                  latched_setups_end; /* ...and at the end.       */
  struct probe_sample       trace[PROBE_TRACE_SIZE];
};

static struct probe probe;

#define PROBE2_MAGIC            0x33505557U     /* "WUP3" */

/* Returned by VREQ_GET_PROBE2, keep the layout.*/
struct probe2 {
  uint32_t                  magic;
  /* Interrupt masked with a bulk IN completion pending, see
     VREQ_MASK_BULK_IN. The values after the counts are those of the last
     run.*/
  uint32_t                  mbi_runs;           /* Times executed.          */
  uint32_t                  mbi_no_in;          /* The host did not read
                                                   within the wait.         */
  uint32_t                  mbi_hits;           /* A SETUP packet received
                                                   with the completion still
                                                   pending.                 */
  uint32_t                  mbi_wait_ms;        /* Wait for the host's read,
                                                   PROBE_NEVER if none.     */
  uint32_t                  mbi_loops;          /* Polls in the time masked
                                                   after it.                */
  uint32_t                  mbi_gap;            /* Polls before the SETUP
                                                   packet, PROBE_NEVER if
                                                   none.                    */
  uint32_t                  mbi_gap_min;        /* Smallest one.            */
  uint32_t                  mbi_regs;           /* At that poll: endpoint
                                                   zero RX_CTRL, TX_CTRL,
                                                   bulk TX_CTRL and INT_FG,
                                                   lowest byte first.       */
  uint32_t                  mbi_end;            /* The same when the
                                                   interrupt is enabled.    */
  /* Bus reset then suspend with the interrupt masked, see
     VREQ_RESET_SUSPEND. Times since the attach, PROBE_NEVER if it did not
     happen.*/
  uint32_t                  rs_runs;            /* Times executed.          */
  uint32_t                  rs_reset_ms;        /* Reset flag seen.         */
  uint32_t                  rs_active_ms;       /* Bus not suspended after
                                                   that.                    */
  uint32_t                  rs_suspend_ms;      /* Bus suspended after
                                                   that.                    */
  uint32_t                  rs_before;          /* Before the interrupt is
                                                   enabled: INT_FG, MIS_ST,
                                                   endpoint zero RX_CTRL,
                                                   lowest byte first.       */
  uint32_t                  rs_after;           /* 50ms later: INT_FG,
                                                   MIS_ST, the suspended
                                                   flag of the low level
                                                   driver, the state of the
                                                   driver.                  */
  uint32_t                  rs_resets;          /* Events counted in those
                                                   50ms: bus resets...      */
  uint32_t                  rs_suspends;        /* ...suspends...           */
  uint32_t                  rs_wakeups;         /* ...wake-ups...           */
  uint32_t                  rs_setups;          /* ...and SETUP packets
                                                   served.                  */
};

static struct probe2 probe2;

#define PROBE3_MAGIC            0x34505557U     /* "WUP4" */
#define PROBE3_FIRST            8U
#define PROBE3_CHANGES          40U

/* The link state bits of MIS_ST and the bus flags of INT_FG that
   VREQ_RESET_TRACE follows: SIE_FREE and the transfer and SOF flags change
   with every packet.*/
#define TRACE_MIS_MASK          (USBHS_MIS_ST_READY | USBHS_MIS_ST_SUSPEND | \
                                 USBHS_MIS_ST_SLEEP | USBHS_MIS_ST_SUSP_REQ | \
                                 USBHS_MIS_ST_HS_MOD)
#define TRACE_FG_MASK           (USBHS_INT_BUS_RST | USBHS_INT_SUSPEND |    \
                                 USBHS_INT_LINK_RDY)

/* The controller at one moment of VREQ_RESET_TRACE.*/
struct probe3_sample {
  uint32_t                  cycles;             /* HCLK cycles.             */
  uint8_t                   mis_st;
  uint8_t                   int_fg;
  uint16_t                  pad;
};

/* Returned by VREQ_GET_PROBE3, keep the layout.*/
struct probe3 {
  uint32_t                  magic;
  uint32_t                  runs;               /* Times executed.          */
  uint32_t                  hclk;               /* Cycles per second.       */
  uint32_t                  detached;           /* MIS_ST and INT_FG before
                                                   the attach, lowest byte
                                                   first.                   */
  uint32_t                  changes;            /* Also those not recorded. */
  uint32_t                  reset_cycles;       /* Attach to the reset
                                                   flag, PROBE_NEVER if
                                                   none.                    */
  /* Consecutive samples from the one that saw the reset flag, cycles since
     that one.*/
  struct probe3_sample      first[PROBE3_FIRST];
  /* Changes of the masked MIS_ST and INT_FG, cycles since the attach.*/
  struct probe3_sample      log[PROBE3_CHANGES];
};

static struct probe3 probe3;

#define PROBE4_MAGIC            0x35505557U     /* "WUP5" */

/* Returned by VREQ_GET_PROBE4, keep the layout. The INT_FG samples are
   taken before the detach, after it and 50ms after the interrupt has been
   enabled again, in bits 0 to 7, 8 to 15 and 16 to 23.*/
struct probe4 {
  uint32_t                  magic;
  uint32_t                  runs;               /* Times executed.          */
  uint32_t                  reset_ms;           /* Attach to the reset
                                                   flag, PROBE_NEVER if
                                                   none.                    */
  uint32_t                  int_fg;
  uint32_t                  resets;             /* Bus resets served from
                                                   the detach to the end of
                                                   the 50ms.                */
  uint32_t                  state;              /* Driver state then.       */
};

static struct probe4 probe4;

#define FAILURE_MAGIC           0x4C494146U     /* "FAIL" */

/* Which endpoint made the configuration fail, the controller as the
   configure hook left it, and what the endpoint zero thread sees afterwards.
   Read back through a debug probe in a single read, once the device has
   left the bus or has been configured (tests/read_usb_failure.py), keep the
   layout.*/
struct usb_failure {
  uint32_t                  magic;
  uint32_t                  build;              /* See the BUILD bits.      */
  /* Configure hook, its last run.*/
  uint32_t                  configures;         /* Runs.                    */
  uint32_t                  failed_ep;          /* First endpoint whose
                                                   initialization put the
                                                   driver in USB_ERROR, zero
                                                   if none.                 */
  uint32_t                  failed_mode;        /* Its ep_mode.             */
  uint32_t                  cfg_en;             /* UEP_TX_EN, UEP_RX_EN in
                                                   bits 16 to 31.           */
  uint32_t                  cfg_iso;            /* UEP_T_ISO, UEP_R_ISO in
                                                   bits 16 to 31.           */
  uint32_t                  cfg_ctrl;           /* CTRL, INT_EN in bits 8 to
                                                   15.                      */
  /* Endpoint zero thread, the last wait ended by a hardware failure.*/
  uint32_t                  returns;            /* Such waits.              */
  uint32_t                  state;              /* Driver state.            */
  uint32_t                  error;              /* State is USB_ERROR.      */
  uint32_t                  link_ready;         /* Link said to be ready.   */
  uint32_t                  configuration;
  uint32_t                  hw_failure_flag;    /* USB_FLAGS_HW_FAILURE in
                                                   the cached events.       */
  uint32_t                  ctrl;               /* CTRL, INT_EN in bits 8 to
                                                   15.                      */
};

static volatile struct usb_failure usb_failure __attribute__((used));

#if CH32_USB_USBHS_HIGH_SPEED == TRUE
/* What the controller reported during 200ms in a test mode, starting up to
   10ms after the entry. Read back through a debug probe, keep the layout.*/
struct test_mode_record {
  uint32_t                  done;               /* The rest is valid.       */
  uint32_t                  test_mode;          /* TEST_MODE register.      */
  uint32_t                  int_en;             /* INT_EN register.         */
  uint32_t                  samples;
  uint32_t                  sie_busy;           /* Samples, SIE not idle.   */
  uint32_t                  dp_high;            /* Samples, D+ high.        */
  uint32_t                  dm_high;            /* Samples, D- high.        */
  uint32_t                  ep1_len;            /* Endpoint registers.      */
  uint32_t                  ep4_len;
};

volatile struct test_mode_record usb_test_mode_record __attribute__((used));
#endif

/*===========================================================================*/
/* Descriptors.                                                              */
/*===========================================================================*/

static const uint8_t device_descriptor_data[18] = {
  18, USB_DESCRIPTOR_DEVICE,
  0x00, 0x02,                   /* USB version 2.00.*/
  0x00, 0x00, 0x00,             /* Class, subclass, protocol: interface.*/
  64,                           /* EP0 packet size.*/
  0x09, 0x12,                   /* Vendor, pid.codes.*/
  0x04, 0x00,                   /* Product, test device.*/
  0x00, 0x01,                   /* Release.*/
  1, 2, 0,                      /* Strings.*/
  1                             /* Configurations.*/
};

static const usb_descriptor_t device_descriptor = {
  sizeof device_descriptor_data, device_descriptor_data
};

#define CONFIGURATION_DATA(type, bulksize)                                  \
  {                                                                         \
    9, (type),                                                              \
    39, 0,                      /* Total length.*/                          \
    1,                          /* Interfaces.*/                            \
    1,                          /* Configuration value.*/                   \
    0,                          /* Name string.*/                           \
    0xA0,                       /* Attributes, bus powered, remote wake.*/  \
    50,                         /* Max power, 100mA.*/                      \
    9, USB_DESCRIPTOR_INTERFACE,                                            \
    0, 0,                       /* Interface number, alternate.*/           \
    3,                          /* Endpoints.*/                             \
    0xFF, 0x00, 0x00,           /* Vendor specific class.*/                 \
    0,                          /* Name string.*/                           \
    7, USB_DESCRIPTOR_ENDPOINT,                                             \
    BULK_EP,                    /* Endpoint address, OUT.*/                 \
    0x02,                       /* Attributes, bulk.*/                      \
    (uint8_t)((bulksize) & 0xFFU), (uint8_t)((bulksize) >> 8),              \
    0,                                                                      \
    7, USB_DESCRIPTOR_ENDPOINT,                                             \
    0x80U | BULK_EP,            /* Endpoint address, IN.*/                  \
    0x02,                       /* Attributes, bulk.*/                      \
    (uint8_t)((bulksize) & 0xFFU), (uint8_t)((bulksize) >> 8),              \
    0,                                                                      \
    7, USB_DESCRIPTOR_ENDPOINT,                                             \
    0x80U | INTR_EP,            /* Endpoint address, IN.*/                  \
    0x03,                       /* Attributes, interrupt.*/                 \
    INTR_SIZE, 0,               /* Packet size.*/                           \
    1                           /* Interval.*/                              \
  }

static const uint8_t fs_configuration_data[39] =
  CONFIGURATION_DATA(USB_DESCRIPTOR_CONFIGURATION, BULK_SIZE_FS);

static const usb_descriptor_t fs_configuration = {
  sizeof fs_configuration_data, fs_configuration_data
};

#if CH32_USB_USBHS_HIGH_SPEED == TRUE
/* Tells the host that the device also works at the other speed.*/
static const uint8_t qualifier_descriptor_data[10] = {
  10, USB_DESCRIPTOR_DEVICE_QUALIFIER,
  0x00, 0x02,                   /* USB version 2.00.*/
  0x00, 0x00, 0x00,             /* Class, subclass, protocol.*/
  64,                           /* EP0 packet size.*/
  1,                            /* Configurations.*/
  0
};

static const usb_descriptor_t qualifier_descriptor = {
  sizeof qualifier_descriptor_data, qualifier_descriptor_data
};

static const uint8_t hs_configuration_data[39] =
  CONFIGURATION_DATA(USB_DESCRIPTOR_CONFIGURATION, BULK_SIZE_HS);

static const usb_descriptor_t hs_configuration = {
  sizeof hs_configuration_data, hs_configuration_data
};

static const uint8_t fs_other_speed_data[39] =
  CONFIGURATION_DATA(USB_DESCRIPTOR_OTHER_SPEED_CFG, BULK_SIZE_FS);

static const usb_descriptor_t fs_other_speed = {
  sizeof fs_other_speed_data, fs_other_speed_data
};

static const uint8_t hs_other_speed_data[39] =
  CONFIGURATION_DATA(USB_DESCRIPTOR_OTHER_SPEED_CFG, BULK_SIZE_HS);

static const usb_descriptor_t hs_other_speed = {
  sizeof hs_other_speed_data, hs_other_speed_data
};
#endif /* CH32_USB_USBHS_HIGH_SPEED == TRUE */

static const uint8_t string0[] = {
  4, USB_DESCRIPTOR_STRING, 0x09, 0x04
};

static const uint8_t string1[] = {
  16, USB_DESCRIPTOR_STRING,
  'C', 0, 'h', 0, 'i', 0, 'b', 0, 'i', 0, 'O', 0, 'S', 0
};

static const uint8_t string2[] = {
  32, USB_DESCRIPTOR_STRING,
  'U', 0, 'S', 0, 'B', 0, ' ', 0, 'd', 0, 'r', 0, 'i', 0, 'v', 0,
  'e', 0, 'r', 0, ' ', 0, 't', 0, 'e', 0, 's', 0, 't', 0
};

static const usb_descriptor_t strings[] = {
  {sizeof string0, string0},
  {sizeof string1, string1},
  {sizeof string2, string2}
};

/* Microsoft OS descriptors, version 1.0: the string at index 0xEE names the
   vendor request that returns the feature descriptors.*/
static const uint8_t msos_string_data[18] = {
  18, USB_DESCRIPTOR_STRING,
  'M', 0, 'S', 0, 'F', 0, 'T', 0, '1', 0, '0', 0, '0', 0,
  MSOS_VENDOR_CODE, 0
};

static const usb_descriptor_t msos_string = {
  sizeof msos_string_data, msos_string_data
};

/* Extended compatible ID descriptor: the interface wants WinUSB.*/
static const uint8_t msos_compat_id[40] = {
  40, 0, 0, 0,                  /* Length.*/
  0x00, 0x01,                   /* Version 1.00.*/
  0x04, 0x00,                   /* Extended compat ID descriptor.*/
  1,                            /* Sections.*/
  0, 0, 0, 0, 0, 0, 0,
  0,                            /* Interface number.*/
  1,
  'W', 'I', 'N', 'U', 'S', 'B', 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0
};

/* Extended properties descriptor: registry values of the device. The
   interface identifier lets a program find the device, the others allow
   the host to suspend it while it is idle and the device to wake it up.*/
static const struct {
  const char                *name;
  const char                *string;            /* NULL for a number.       */
  uint32_t                  value;
} msos_properties[] = {
  {"DeviceInterfaceGUID", "{6E45736A-2B1B-4078-B772-B3AF2B6FDE1C}", 0U},
  {"DeviceIdleEnabled", NULL, 1U},
  {"DefaultIdleState", NULL, 1U},
  {"DefaultIdleTimeout", NULL, 1000U},
  {"UserSetDeviceIdleEnabled", NULL, 1U},
  {"SystemWakeEnabled", NULL, 1U}
};

static uint8_t msos_properties_data[448];
static size_t msos_properties_size;

static uint8_t *put_dword(uint8_t *p, uint32_t value) {

  *p++ = (uint8_t)value;
  *p++ = (uint8_t)(value >> 8);
  *p++ = (uint8_t)(value >> 16);
  *p++ = (uint8_t)(value >> 24);

  return p;
}

/* Stores a string as UTF-16 with its terminator, after its size in bytes
   in a field of the given width.*/
static uint8_t *put_string(uint8_t *p, const char *s, unsigned width) {
  size_t n = (strlen(s) + 1U) * 2U;

  if (width == 2U) {
    *p++ = (uint8_t)n;
    *p++ = (uint8_t)(n >> 8);
  }
  else {
    p = put_dword(p, (uint32_t)n);
  }
  do {
    *p++ = (uint8_t)*s;
    *p++ = 0U;
  } while (*s++ != '\0');

  return p;
}

static void msos_build_properties(void) {
  uint8_t *p = msos_properties_data + 10;
  unsigned i;

  for (i = 0U; i < (sizeof msos_properties / sizeof msos_properties[0]); i++) {
    uint8_t *sizep = p;

    p += 4;
    if (msos_properties[i].string != NULL) {
      p = put_dword(p, 1U);                     /* REG_SZ.*/
      p = put_string(p, msos_properties[i].name, 2U);
      p = put_string(p, msos_properties[i].string, 4U);
    }
    else {
      p = put_dword(p, 4U);                     /* REG_DWORD.*/
      p = put_string(p, msos_properties[i].name, 2U);
      p = put_dword(p, 4U);
      p = put_dword(p, msos_properties[i].value);
    }
    (void)put_dword(sizep, (uint32_t)(p - sizep));
  }
  msos_properties_size = (size_t)(p - msos_properties_data);

  p = put_dword(msos_properties_data, (uint32_t)msos_properties_size);
  *p++ = 0x00U;                                 /* Version 1.00.*/
  *p++ = 0x01U;
  *p++ = 0x05U;                                 /* Extended properties.*/
  *p++ = 0x00U;
  *p++ = (uint8_t)i;                            /* Sections.*/
  *p++ = 0U;
}

/*===========================================================================*/
/* Endpoints.                                                                */
/*===========================================================================*/

static uint8_t loop_buffer[LOOP_BUFFER_SIZE];
static uint8_t report[REPORT_SIZE];
static USBInEndpointState bulk_in_state, intr_in_state;
static USBOutEndpointState bulk_out_state;

/*
 * A transfer has been received: it is sent back. An empty one is sent back
 * as an empty packet.
 */
static void bulk_out_cb(hal_usb_driver_c *usbp, usbep_t ep) {
  size_t n = usbGetReceiveTransactionSizeX(usbp, ep);

  chSysLockFromISR();
  counters.bulk_out++;
  counters.bulk_out_bytes += (uint32_t)n;
  usbStartTransmitI(usbp, ep, loop_buffer, n);
  chSysUnlockFromISR();
}

/*
 * The transfer has been taken by the host: the next one is accepted.
 */
static void bulk_in_cb(hal_usb_driver_c *usbp, usbep_t ep) {

  chSysLockFromISR();
  counters.bulk_in++;
  usbStartReceiveI(usbp, ep, loop_buffer, sizeof loop_buffer);
  chSysUnlockFromISR();
}

/*
 * Makes the next report available: the number of reports taken so far, then
 * the frame number register of the controller as it is, the frame number in
 * bits 0 to 10 and the microframe number in bits 13 to 15.
 */
static void report_start_i(hal_usb_driver_c *usbp) {
  uint16_t frame = usbp->usbhs->FRAME_NO;

  memcpy(report, &counters.reports, 4U);
  memcpy(report + 4, &frame, 2U);
  usbStartTransmitI(usbp, INTR_EP, report, sizeof report);
}

static void intr_in_cb(hal_usb_driver_c *usbp, usbep_t ep) {

  (void)ep;

  chSysLockFromISR();
  counters.reports++;
  report_start_i(usbp);
  chSysUnlockFromISR();
}

/* The packet size of the bulk endpoints depends on the speed of the link,
   it is set when the device is configured.*/
static USBEndpointConfig bulk_config = {
  .ep_mode          = USB_EP_MODE_TYPE_BULK,
  .setup_cb         = NULL,
  .in_cb            = bulk_in_cb,
  .out_cb           = bulk_out_cb,
  .in_maxsize       = BULK_SIZE_FS,
  .out_maxsize      = BULK_SIZE_FS,
  .in_state         = &bulk_in_state,
  .out_state        = &bulk_out_state,
  .ep_buffers       = 1U,
  .setup_buf        = NULL
};

static const USBEndpointConfig intr_config = {
  .ep_mode          = USB_EP_MODE_TYPE_INTR,
  .setup_cb         = NULL,
  .in_cb            = intr_in_cb,
  .out_cb           = NULL,
  .in_maxsize       = INTR_SIZE,
  .out_maxsize      = 0U,
  .in_state         = &intr_in_state,
  .out_state        = NULL,
  .ep_buffers       = 1U,
  .setup_buf        = NULL
};

#if TEST_ISO_ENDPOINT == TRUE
static USBInEndpointState iso_in_state;

static const USBEndpointConfig iso_config = {
#if TEST_ISO_AS_INTR == TRUE
  .ep_mode          = USB_EP_MODE_TYPE_INTR,
#else
  .ep_mode          = USB_EP_MODE_TYPE_ISOC,
#endif
  .setup_cb         = NULL,
  .in_cb            = NULL,
  .out_cb           = NULL,
  .in_maxsize       = ISO_SIZE,
  .out_maxsize      = 0U,
  .in_state         = &iso_in_state,
  .out_state        = NULL,
  .ep_buffers       = 1U,
  .setup_buf        = NULL
};
#endif

/*===========================================================================*/
/* Commands executed after the status stage of their request.                */
/*===========================================================================*/

static binary_semaphore_t command_sem;
static uint8_t command_code;
static uint16_t command_value;
static uint16_t command_index;

/* Bus resets counted when the command was accepted.*/
static uint32_t command_resets;

/* A command has been accepted and is not finished: another one is refused
   and the parameters above do not change.*/
static bool command_pending;

/* Signalled by a bus reset, the link thread then measures the time the
   link takes to be ready.*/
static binary_semaphore_t link_sem;

/* Time of the last bus reset.*/
static systime_t link_start;

/* The last event notified was a suspend.*/
static bool suspend_last;

/* Data stage of VREQ_PUT_DATA, returned by VREQ_GET_DATA.*/
static uint8_t vreq_data[VREQ_DATA_SIZE];

/*===========================================================================*/
/* USB binder.                                                               */
/*===========================================================================*/

static hal_usb_binder_c test_binder;

static const usb_descriptor_t *test_get_descriptor(void *ip, uint8_t dtype,
                                                   uint8_t dindex,
                                                   uint16_t lang) {
#if CH32_USB_USBHS_HIGH_SPEED == TRUE
  hal_usb_binder_c *self = (hal_usb_binder_c *)ip;
  bool hs = usb_lld_is_high_speed(self->usbp);
#endif

  (void)ip;
  (void)lang;

  /* There is one of each descriptor except the strings.*/
  if ((dtype != USB_DESCRIPTOR_STRING) && (dindex != 0U)) {
    return NULL;
  }

  switch (dtype) {
  case USB_DESCRIPTOR_DEVICE:
    return &device_descriptor;
#if CH32_USB_USBHS_HIGH_SPEED == TRUE
  case USB_DESCRIPTOR_CONFIGURATION:
    return hs ? &hs_configuration : &fs_configuration;
  case USB_DESCRIPTOR_DEVICE_QUALIFIER:
    return &qualifier_descriptor;
  case USB_DESCRIPTOR_OTHER_SPEED_CFG:
    return hs ? &fs_other_speed : &hs_other_speed;
#else
  case USB_DESCRIPTOR_CONFIGURATION:
    return &fs_configuration;
#endif
  case USB_DESCRIPTOR_STRING:
    if (dindex < 3U) {
      return &strings[dindex];
    }
    if (dindex == 0xEEU) {
      return &msos_string;
    }
    break;
  default:
    break;
  }

  return NULL;
}

/*
 * Starts the traffic on the endpoints that are not busy.
 */
static void test_start_endpoints_i(hal_usb_driver_c *usbp) {

  if (((usbp->receiving | usbp->transmitting) &
       (uint16_t)(1U << BULK_EP)) == 0U) {
    usbStartReceiveI(usbp, BULK_EP, loop_buffer, sizeof loop_buffer);
  }
  if ((usbp->transmitting & (uint16_t)(1U << INTR_EP)) == 0U) {
    report_start_i(usbp);
  }
}

static void test_reset(void *ip) {

  counters.resets++;
  if (suspend_last) {
    suspend_last = false;
    probe.resets_after_suspend++;
  }
  link_start = chVTGetSystemTimeX();
  chBSemSignalI(&link_sem);
  __usbbnd_reset_impl(ip);
}

/*
 * Initializes an endpoint and records it if it is the first one that puts
 * the driver in USB_ERROR.
 */
static void test_init_endpoint_i(hal_usb_driver_c *usbp, usbep_t ep,
                                 const USBEndpointConfig *epcp) {
  bool failed;

  failed = (bool)(drvGetStateX(usbp) == USB_ERROR);
  usbInitEndpointI(usbp, ep, epcp);
  if (!failed && (drvGetStateX(usbp) == USB_ERROR) &&
      (usb_failure.failed_ep == 0U)) {
    usb_failure.failed_ep   = (uint32_t)ep;
    usb_failure.failed_mode = (uint32_t)epcp->ep_mode;
  }
}

static void test_configure(void *ip) {
  hal_usb_binder_c *self = (hal_usb_binder_c *)ip;
  const wch_usbhs_t *u = self->usbp->usbhs;
  bool hs = usb_lld_is_high_speed(self->usbp);

  counters.configured++;
  counters.high_speed    = hs ? 1U : 0U;
  bulk_config.in_maxsize  = hs ? BULK_SIZE_HS : BULK_SIZE_FS;
  bulk_config.out_maxsize = bulk_config.in_maxsize;
  test_init_endpoint_i(self->usbp, BULK_EP, &bulk_config);
  test_init_endpoint_i(self->usbp, INTR_EP, &intr_config);
#if TEST_ISO_ENDPOINT == TRUE
  test_init_endpoint_i(self->usbp, ISO_EP, &iso_config);
#endif
  usb_failure.cfg_en   = (uint32_t)u->UEP_TX_EN |
                         ((uint32_t)u->UEP_RX_EN << 16);
  usb_failure.cfg_iso  = (uint32_t)u->UEP_T_ISO |
                         ((uint32_t)u->UEP_R_ISO << 16);
  usb_failure.cfg_ctrl = (uint32_t)u->CTRL | ((uint32_t)u->INT_EN << 8);
  usb_failure.configures++;
  test_start_endpoints_i(self->usbp);
}

static void test_unconfigure(void *ip) {

  counters.unconfigured++;
  __usbbnd_unconfigure_impl(ip);
}

static void test_suspend(void *ip) {

  counters.suspends++;
  suspend_last = true;
  __usbbnd_suspend_impl(ip);
}

/*
 * The bus is active again after a suspend, which cancelled the transfers:
 * an interrupt endpoint found idle is the trace of that.
 */
static void test_wakeup(void *ip) {
  hal_usb_binder_c *self = (hal_usb_binder_c *)ip;

  counters.wakeups++;
  suspend_last = false;
  __usbbnd_wakeup_impl(ip);
  if (drvGetStateX(self->usbp) == USB_ACTIVE) {
    if ((self->usbp->transmitting & (uint16_t)(1U << INTR_EP)) == 0U) {
      probe.resume_rearmed++;
    }
    test_start_endpoints_i(self->usbp);
  }
}

/*
 * Sleeps for a time that comes from the host and can be zero.
 */
static void test_sleep(unsigned ms) {

  if (ms != 0U) {
    chThdSleepMilliseconds(ms);
  }
}

/*
 * Waits before a request is answered, for a host that gives up meanwhile
 * and sends the next request: that one then arrives before the answer is
 * started, or while it waits to be taken.
 */
static bool test_delay(hal_usb_driver_c *usbp, unsigned ms) {
  bool current;

  test_sleep(ms);
  chSysLock();
  current = usbEp0IsCurrentI(usbp);
  chSysUnlock();

  return current;
}

/*
 * Counts the outcome of a request answered after a delay.
 */
static msg_t test_delayed(msg_t msg, bool current) {

  if (msg == MSG_OK) {
    probe.delayed++;
  }
  else if (current) {
    probe.delayed_aborted++;
  }
  else {
    probe.delayed_late++;
  }

  return msg;
}

/*
 * Vendor requests.
 */
static msg_t test_setup(void *ip, bool *handledp) {
  hal_usb_binder_c *self = (hal_usb_binder_c *)ip;
  hal_usb_driver_c *usbp = self->usbp;
  const uint8_t *req = usbEp0GetRequestX(usbp);
  uint16_t value = (uint16_t)((uint16_t)req[2] | ((uint16_t)req[3] << 8));
  uint16_t index = (uint16_t)((uint16_t)req[4] | ((uint16_t)req[5] << 8));
  uint16_t length = (uint16_t)((uint16_t)req[6] | ((uint16_t)req[7] << 8));
  usbep_t ep;
  bool current, in, refused;
  msg_t msg;

  *handledp = true;

  /* Microsoft OS feature descriptors, first and only page.*/
  if (((req[0] & 0xFEU) == 0xC0U) && (req[1] == MSOS_VENDOR_CODE) &&
      (req[2] == 0U) && (req[5] == 0U)) {
    if (req[4] == 0x04U) {
      return usbEp0Reply(usbp, msos_compat_id, sizeof msos_compat_id);
    }
    if (req[4] == 0x05U) {
      return usbEp0Reply(usbp, msos_properties_data, msos_properties_size);
    }
  }

  /* The interface has its default setting only.*/
  if ((req[0] == 0x81U) && (req[1] == USB_REQ_GET_INTERFACE) &&
      (value == 0U) && (req[4] == 0U) && (req[5] == 0U) &&
      (drvGetStateX(usbp) == USB_ACTIVE)) {
    static const uint8_t setting = 0U;

    return usbEp0Reply(usbp, &setting, 1U);
  }

  if ((req[0] == 0xC0U) && (req[1] == VREQ_GET_COUNTERS)) {
    static struct counters reply;

    chSysLock();
    counters.state = (uint32_t)drvGetStateX(usbp);
#if CH32_USB_USBHS_NAK_STATISTICS == TRUE
    counters.report_naks = usbp->in_naks[INTR_EP];
#endif
    reply = counters;
    chSysUnlock();

    return usbEp0Reply(usbp, (const uint8_t *)&reply, sizeof reply);
  }

  /* The lock is for the link thread and the event hooks. The results of a
     command are complete once the command has ended.*/
  if ((req[0] == 0xC0U) && (req[1] == VREQ_GET_PROBE)) {
    static struct probe reply;

    chSysLock();
    reply = probe;
    chSysUnlock();

    return usbEp0Reply(usbp, (const uint8_t *)&reply, sizeof reply);
  }

  if ((req[0] == 0xC0U) && (req[1] == VREQ_GET_PROBE4)) {
    static struct probe4 reply4;

    chSysLock();
    reply4 = probe4;
    chSysUnlock();

    return usbEp0Reply(usbp, (const uint8_t *)&reply4, sizeof reply4);
  }

  if ((req[0] == 0xC0U) && (req[1] == VREQ_GET_PROBE3)) {
    static struct probe3 reply3;

    chSysLock();
    reply3 = probe3;
    chSysUnlock();

    return usbEp0Reply(usbp, (const uint8_t *)&reply3, sizeof reply3);
  }

  if ((req[0] == 0xC0U) && (req[1] == VREQ_GET_PROBE2)) {
    static struct probe2 reply2;

    chSysLock();
    reply2 = probe2;
    chSysUnlock();

    return usbEp0Reply(usbp, (const uint8_t *)&reply2, sizeof reply2);
  }

  /* The data counts up from the low byte of wIndex: an answer that reaches
     the wrong request is recognized by the host.*/
  if ((req[0] == 0xC0U) && (req[1] == VREQ_DELAY_REPLY) &&
      (length <= VREQ_DATA_SIZE)) {
    static uint8_t data[VREQ_DATA_SIZE];
    unsigned i;

    for (i = 0U; i < (unsigned)length; i++) {
      data[i] = (uint8_t)(index + i);
    }
    current = test_delay(usbp, value);

    return test_delayed(usbEp0Reply(usbp, data, length), current);
  }

  if ((req[0] == 0xC0U) && (req[1] == VREQ_GET_DATA)) {

    return usbEp0Reply(usbp, vreq_data, probe.put_size);
  }

  /* Nothing is returned by VREQ_GET_DATA after a data stage that failed,
     the buffer can have been written in part.*/
  if ((req[0] == 0x40U) && (req[1] == VREQ_PUT_DATA) && (length != 0U) &&
      (length <= VREQ_DATA_SIZE)) {
    probe.put_size = 0U;
    current = test_delay(usbp, value);
    msg = test_delayed(usbEp0Receive(usbp, vreq_data, length), current);
    if (msg == MSG_OK) {
      probe.puts++;
      probe.put_size = length;
    }

    return msg;
  }

  if ((req[0] == 0x40U) && (length == 0U)) {
    switch (req[1]) {
    case VREQ_DELAY_ACK:
      current = test_delay(usbp, value);

      return test_delayed(usbEp0Acknowledge(usbp), current);
    case VREQ_HALT:
      ep = (usbep_t)(value & 0x0FU);
      in = (bool)((value & 0x80U) != 0U);
      /* The endpoints of this device only: the number comes from the host
         and the stall functions do not check it in a release build.*/
      if (((value & 0xFF70U) != 0U) ||
          ((ep != BULK_EP) && ((ep != INTR_EP) || !in))) {
        break;
      }
      chSysLock();
      if (!usbEp0IsCurrentI(usbp)) {
        chSysUnlock();
        return MSG_RESET;
      }
      if (drvGetStateX(usbp) != USB_ACTIVE) {
        chSysUnlock();
        break;
      }
      /* An endpoint with a transfer in progress is not halted, the request
         is acknowledged all the same and the refusal is counted.*/
      if (in) {
        refused = usbStallTransmitI(usbp, ep);
      }
      else {
        refused = usbStallReceiveI(usbp, ep);
      }
      if (refused) {
        probe.halt_refused++;
      }
      chSysUnlock();

      return usbEp0Acknowledge(usbp);
    case VREQ_RECONNECT:
    case VREQ_RESTART:
    case VREQ_WAKEUP_HOST:
    case VREQ_SUSPEND_DETACH:
    case VREQ_MASK_IRQ:
    case VREQ_PROBE_DMA:
    case VREQ_DETACH_LATCHED:
    case VREQ_MASK_BULK_IN:
    case VREQ_RESET_SUSPEND:
    case VREQ_RESET_TRACE:
    case VREQ_DETACH_RESET:
      /* One command at a time, the host is told.*/
      if (command_pending) {
        break;
      }
      msg = usbEp0Acknowledge(usbp);
      if (msg == MSG_OK) {
        command_code    = req[1];
        command_value   = value;
        command_index   = index;
        command_resets  = counters.resets;
        command_pending = true;
        chBSemSignal(&command_sem);
      }

      return msg;
    default:
      break;
    }
  }

  *handledp = false;

  return HAL_RET_SUCCESS;
}

static const struct hal_usb_binder_vmt test_binder_vmt = {
  .dispose        = __usbbnd_dispose_impl,
  .bind           = __usbbnd_bind_impl,
  .unbind         = __usbbnd_unbind_impl,
  .get_descriptor = test_get_descriptor,
  .reset          = test_reset,
  .configure      = test_configure,
  .unconfigure    = test_unconfigure,
  .suspend        = test_suspend,
  .wakeup         = test_wakeup,
  .sof            = __usbbnd_sof_impl,
  .in             = __usbbnd_in_impl,
  .out            = __usbbnd_out_impl,
  .setup          = test_setup
};

/*===========================================================================*/
/* Threads.                                                                  */
/*===========================================================================*/

/*
 * Endpoint zero worker: waits for SETUP packets and serves them. While the
 * driver is stopped it waits for the driver to be started again: the first
 * wait that a stop ends is counted, the following ones return at once.
 */
static THD_WORKING_AREA(waEp0Thread, 768);
static THD_FUNCTION(Ep0Thread, arg) {
  bool stopped;

  (void)arg;
  chRegSetThreadName("usb-ep0");

  stopped = false;
  while (true) {
    bool handled;
    msg_t msg;

    msg = usbEp0WaitSetup(&USBD1);
    if (msg != MSG_OK) {
      driver_state_t state = drvGetStateX(&USBD1);

      if ((state == HAL_DRV_STATE_STOP) ||
          (state == HAL_DRV_STATE_STOPPING)) {
        if (!stopped) {
          stopped = true;
          probe.ep0_released++;
        }
      }
      else {
        stopped = false;
      }
      if (msg == HAL_RET_HW_FAILURE) {
        usb_failure.state         = (uint32_t)state;
        usb_failure.error         = (state == USB_ERROR) ? 1U : 0U;
        usb_failure.link_ready    = usb_lld_is_link_ready(&USBD1) ? 1U : 0U;
        usb_failure.configuration = (uint32_t)USBD1.configuration;
        usb_failure.hw_failure_flag =
            ((usbGetEventsX(&USBD1) & USB_FLAGS_HW_FAILURE) != 0U) ? 1U : 0U;
        usb_failure.ctrl = (uint32_t)USBD1.usbhs->CTRL |
                           ((uint32_t)USBD1.usbhs->INT_EN << 8);
        usb_failure.returns++;
      }
      if ((msg == HAL_RET_HW_FAILURE) || (state == HAL_DRV_STATE_STOP) ||
          (state == HAL_DRV_STATE_STOPPING) ||
          (state == HAL_DRV_STATE_STARTING)) {
        chThdSleepMilliseconds(10);
      }
      continue;
    }
    stopped = false;
    counters.setups++;

    handled = false;
    msg = usbEp0HandleStandardRequest(&USBD1, &handled);
    if (msg != MSG_OK) {
      continue;
    }
    if (!handled) {
      msg = usbBinderSetup(&test_binder, &handled);
      if (msg != MSG_OK) {
        continue;
      }
    }
    if (!handled) {
      usbEp0Stall(&USBD1);
    }
  }
}

/*
 * Starts the driver and attaches the device after the given time.
 */
static void test_start(unsigned ms) {
  msg_t msg;

  msg = drvStart(&USBD1, NULL);
  if (msg != HAL_RET_SUCCESS) {
    chSysHalt("USB start failed");
  }
  usbDisconnectBus(&USBD1);
  msg = usbBind(&USBD1, &test_binder);
  if (msg != HAL_RET_SUCCESS) {
    chSysHalt("USB bind failed");
  }
  test_sleep(ms);
  usbConnectBus(&USBD1);
}

/*
 * Time since a moment, in milliseconds.
 */
static uint32_t probe_elapsed(systime_t start) {

  return (uint32_t)TIME_I2MS(chTimeDiffX(start, chVTGetSystemTime()));
}

/*
 * Measures the time between a bus reset and the link being ready, the
 * speed is negotiated in between. The time starts in the reset hook. A
 * reset during a measurement starts it again: its time and its signal are
 * taken together, it is not measured a second time.
 */
static THD_WORKING_AREA(waLinkThread, 256);
static THD_FUNCTION(LinkThread, arg) {

  (void)arg;
  chRegSetThreadName("link");

  while (true) {
    systime_t start;
    uint32_t loops, ms;
    bool ready;

    chBSemWait(&link_sem);

    loops = 0U;
    do {
      chThdSleepMilliseconds(1);
      chSysLock();
      start = link_start;
      ready = usb_lld_is_link_ready(&USBD1);
      chBSemResetI(&link_sem, true);
      chSysUnlock();
      ms = probe_elapsed(start);
      loops++;
    } while (!ready && (ms < 100U));

    chSysLock();
    if (ready) {
      if ((probe.link_resets == 0U) || (ms < probe.link_ms_min)) {
        probe.link_ms_min = ms;
      }
      if (ms > probe.link_ms_max) {
        probe.link_ms_max = ms;
      }
      probe.link_resets++;
      probe.link_ms    = ms;
      probe.link_loops = loops;
    }
    else {
      probe.link_timeouts++;
    }
    chSysUnlock();
  }
}

/*
 * Asks for a remote wake-up and looks at what the controller and the lines
 * do during the next 60ms. A suspended device idles in the J state, D+
 * high: the resume signalling is the K state, D- high.
 */
static void probe_wakeup(void) {
  wch_usbhs_t *u = USBD1.usbhs;
  systime_t start;
  uint32_t loops, ms, ctrl_ms, k_start_ms, k_end_ms, resumed_ms;
  bool asked;

  loops      = 0U;
  ctrl_ms    = PROBE_NEVER;
  k_start_ms = PROBE_NEVER;
  k_end_ms   = PROBE_NEVER;
  resumed_ms = PROBE_NEVER;

  /* The request reaches the controller only from a suspended device that
     the host allowed to wake it up. Otherwise the bit is never set and
     nothing wakes the host up: the times of the bit being cleared and of
     the resume stay PROBE_NEVER, the state of the lines is recorded all
     the same.*/
  chSysLock();
  asked = (bool)((drvGetStateX(&USBD1) == USB_SUSPENDED) &&
                 ((USBD1.status & 2U) != 0U) && USBD1.suspended);
  chSysUnlock();

  start = chVTGetSystemTime();
  usbWakeupHost(&USBD1);
  do {
    uint16_t bus = u->BUS;
    uint8_t wake = u->WAKE_CTRL;

    ms = probe_elapsed(start);
    if (asked && (ctrl_ms == PROBE_NEVER) &&
        ((wake & USBHS_WAKE_CTRL_REMOTE_WKUP) == 0U)) {
      ctrl_ms = ms;
    }
    if ((bus & (USBHS_BUS_DP_ST | USBHS_BUS_DM_ST)) == USBHS_BUS_DM_ST) {
      if (k_start_ms == PROBE_NEVER) {
        k_start_ms = ms;
      }
      k_end_ms = ms;
    }
    if (asked && (resumed_ms == PROBE_NEVER) &&
        (drvGetStateX(&USBD1) != USB_SUSPENDED)) {
      resumed_ms = ms;
    }
    loops++;
  } while (ms < 60U);

  chSysLock();
  probe.wake_requests++;
  probe.wake_ctrl_ms    = ctrl_ms;
  probe.wake_k_start_ms = k_start_ms;
  probe.wake_k_end_ms   = k_end_ms;
  probe.wake_resumed_ms = resumed_ms;
  probe.wake_loops      = loops;
  probe.wake_ms         = ms;
  chSysUnlock();
}

/*
 * Reads back the DMA address and maximum length registers of an endpoint
 * that is not used after writing ones: the bits that exist.
 */
static void probe_dma(void) {
  wch_usbhs_t *u = USBD1.usbhs;
  uint32_t rx, tx, len;

  chSysLock();
  rx  = u->UEP_RX_DMA[6];
  tx  = u->UEP_TX_DMA[6];
  len = u->UEP_MAX_LEN[7];
  u->UEP_RX_DMA[6] = 0xFFFFFFFFU;
  u->UEP_TX_DMA[6] = 0xFFFFFFFFU;
  u->UEP_MAX_LEN[7] = 0xFFFFFFFFU;
  probe.dma_rx  = u->UEP_RX_DMA[6];
  probe.dma_tx  = u->UEP_TX_DMA[6];
  probe.max_len = u->UEP_MAX_LEN[7];
  u->UEP_RX_DMA[6] = rx;
  u->UEP_TX_DMA[6] = tx;
  u->UEP_MAX_LEN[7] = len;
  chSysUnlock();
}

/*
 * Keeps the interrupt of the controller masked for a time and records what
 * its registers do meanwhile: the completion of the first endpoint served
 * by the host stays pending, the question is what the controller answers
 * to the host on the other endpoints and on the same one after that.
 * On request an empty DATA1 packet is left on the IN direction of endpoint
 * zero, if the endpoint is idle: the driver has no packet there then. The
 * question is what the controller does with it when the next SETUP packet
 * arrives, which the driver cannot serve meanwhile. Nothing is restored,
 * the driver sets up endpoint zero again when it serves that packet.
 */
static void probe_mask(unsigned time, bool arm) {
  wch_usbhs_t *u = USBD1.usbhs;
  struct probe_sample s, last;
  systime_t start;
  uint32_t loops, changes, both, ep0_tx, skipped;

  loops   = 0U;
  changes = 0U;
  both    = 0U;
  ep0_tx  = PROBE_NEVER;
  skipped = 0U;
  memset(&last, 0, sizeof last);

  qingke_irq_disable(CH32_USBHS_NUMBER);
  if (arm) {
    /* Endpoint zero is idle while its thread waits for a SETUP packet and
       none has been received. With a request in progress the packet would
       replace an answer of the driver or be taken by the host as one, and
       a SETUP packet already received did not find it there: it is not
       left then, which is reported.*/
    chSysLock();
    if ((USBD1.ep0thread != NULL) &&
        (USBD1.ep0state == USB_EP0_STP_WAITING) &&
        ((u->UEP[0].RX_CTRL & USBHS_EP_DONE) == 0U)) {
      u->UEP[0].T_LEN   = 0U;
      u->UEP[0].TX_CTRL = (uint8_t)(USBHS_EP_KEEP_FLAGS | USBHS_EP_TOG_DATA1 |
                                    USBHS_EP_RES_ACK);
    }
    else {
      skipped = MASK_EP0_SKIPPED;
    }
    chSysUnlock();
  }
  start = chVTGetSystemTime();
  do {
    s.ms      = (uint16_t)probe_elapsed(start);
    s.int_fg  = u->INT_FG;
    s.int_st  = u->INT_ST;
    s.mis_st  = u->MIS_ST;
    s.ep0_rx  = u->UEP[0].RX_CTRL;
    s.ep0_tx  = u->UEP[0].TX_CTRL;
    s.bulk_rx = u->UEP[BULK_EP].RX_CTRL;
    s.bulk_tx = u->UEP[BULK_EP].TX_CTRL;
    s.intr_tx = u->UEP[INTR_EP].TX_CTRL;

    /* The interrupt status and the SIE state follow every token, they are
       recorded and do not make a change.*/
    if ((loops == 0U) || (s.int_fg != last.int_fg) ||
        (s.ep0_rx != last.ep0_rx) || (s.ep0_tx != last.ep0_tx) ||
        (s.bulk_rx != last.bulk_rx) || (s.bulk_tx != last.bulk_tx) ||
        (s.intr_tx != last.intr_tx)) {
      if (changes < PROBE_TRACE_SIZE) {
        probe.trace[changes] = s;
      }
      changes++;
      last = s;
    }
    if ((((s.bulk_rx | s.bulk_tx) & USBHS_EP_DONE) != 0U) &&
        ((s.intr_tx & USBHS_EP_DONE) != 0U)) {
      both++;
    }
    /* A SETUP packet only: the end of a request that was in progress when
       the interrupt was masked is a completion without the SETUP flag.*/
    if ((ep0_tx == PROBE_NEVER) &&
        ((s.ep0_rx & (USBHS_EP_DONE | USBHS_EP_R_SETUP_IS)) ==
         (USBHS_EP_DONE | USBHS_EP_R_SETUP_IS))) {
      ep0_tx = (uint32_t)s.ep0_tx | skipped;
    }
    loops++;
  } while ((unsigned)s.ms < time);

  /* The results are complete before a request can be served again.*/
  probe.mask_ms      = (uint32_t)s.ms;
  probe.mask_loops   = loops;
  probe.mask_changes = changes;
  probe.mask_both    = both;
  probe.mask_ep0_tx  = ep0_tx;
  qingke_irq_enable(CH32_USBHS_NUMBER);
}

/*
 * Detaches from the bus with a SETUP packet received and not served: the
 * interrupt of the controller is masked until the host has sent a request,
 * which the controller acknowledges by itself, then the device detaches.
 * The request belongs to a connection that has ended, the driver must not
 * serve it when the interrupt is enabled again. The host is attached to
 * again after DETACH_LATCHED_MS.
 */
static void probe_detach_latched(unsigned time) {
  wch_usbhs_t *u = USBD1.usbhs;
  systime_t start;
  uint32_t ms, waited, rx, fg, setups;
  uint8_t ctrl;

  qingke_irq_disable(CH32_USBHS_NUMBER);
  start  = chVTGetSystemTime();
  waited = PROBE_NEVER;
  while (true) {
    ctrl = u->UEP[0].RX_CTRL;
    ms   = probe_elapsed(start);
    if ((ctrl & (USBHS_EP_DONE | USBHS_EP_R_SETUP_IS)) ==
        (USBHS_EP_DONE | USBHS_EP_R_SETUP_IS)) {
      waited = ms;
      break;
    }
    if (ms >= (uint32_t)time) {
      break;
    }
    chThdSleepMilliseconds(1);
  }

  rx     = (uint32_t)ctrl;
  fg     = (uint32_t)u->INT_FG;
  setups = counters.setups;
  usbDisconnectBus(&USBD1);
  rx |= (uint32_t)u->UEP[0].RX_CTRL << 8;
  fg |= (uint32_t)u->INT_FG << 8;
  qingke_irq_enable(CH32_USBHS_NUMBER);

  /* The time for the driver and the endpoint zero thread to serve the
     packet, if the driver still does.*/
  chThdSleepMilliseconds(50);
  rx |= (uint32_t)u->UEP[0].RX_CTRL << 16;
  fg |= (uint32_t)u->INT_FG << 16;

  chSysLock();
  probe.latched_runs++;
  probe.latched_ms         = waited;
  probe.latched_rx         = rx;
  probe.latched_int_fg     = fg;
  probe.latched_setups     = setups;
  probe.latched_setups_end = counters.setups;
  chSysUnlock();

  chThdSleepMilliseconds(DETACH_LATCHED_MS - 50U);
  counters.reconnects++;
  usbConnectBus(&USBD1);
}

/*
 * A SETUP packet received while the completion of a bulk IN transfer is
 * pending. The host has sent a transfer to the bulk endpoint and has not
 * read the echo: the interrupt of the controller is masked, the host reads,
 * and the interrupt stays masked for the time asked for from that moment.
 * The host sends a control request in that time. The question is whether
 * the controller takes the SETUP packet with the completion pending and
 * whether the driver then serves both, which the host checks.
 */
static void probe_mask_bulk_in(unsigned time) {
  wch_usbhs_t *u = USBD1.usbhs;
  systime_t start;
  uint32_t ms, waited, loops, gap, regs, end;
  uint8_t rx;

  waited = PROBE_NEVER;
  loops  = 0U;
  gap    = PROBE_NEVER;
  regs   = 0U;

  qingke_irq_disable(CH32_USBHS_NUMBER);
  start = chVTGetSystemTime();
  do {
    ms = probe_elapsed(start);
    if ((u->UEP[BULK_EP].TX_CTRL & USBHS_EP_DONE) != 0U) {
      waited = ms;
      break;
    }
  } while (ms < MASK_BULK_IN_WAIT_MS);

  if (waited != PROBE_NEVER) {
    start = chVTGetSystemTime();
    do {
      rx = u->UEP[0].RX_CTRL;
      if ((gap == PROBE_NEVER) &&
          ((rx & (USBHS_EP_DONE | USBHS_EP_R_SETUP_IS)) ==
           (USBHS_EP_DONE | USBHS_EP_R_SETUP_IS))) {
        gap  = loops;
        regs = (uint32_t)rx | ((uint32_t)u->UEP[0].TX_CTRL << 8) |
               ((uint32_t)u->UEP[BULK_EP].TX_CTRL << 16) |
               ((uint32_t)u->INT_FG << 24);
      }
      loops++;
    } while (probe_elapsed(start) < (uint32_t)time);
  }
  end = (uint32_t)u->UEP[0].RX_CTRL | ((uint32_t)u->UEP[0].TX_CTRL << 8) |
        ((uint32_t)u->UEP[BULK_EP].TX_CTRL << 16) |
        ((uint32_t)u->INT_FG << 24);

  /* The results are complete before a request can be served again.*/
  probe2.mbi_runs++;
  probe2.mbi_wait_ms = waited;
  probe2.mbi_loops   = loops;
  probe2.mbi_gap     = gap;
  probe2.mbi_regs    = regs;
  probe2.mbi_end     = end;
  if (waited == PROBE_NEVER) {
    probe2.mbi_no_in++;
  }
  if ((gap != PROBE_NEVER) && ((regs & (USBHS_EP_DONE << 16)) != 0U)) {
    probe2.mbi_hits++;
    if (gap < probe2.mbi_gap_min) {
      probe2.mbi_gap_min = gap;
    }
  }
  qingke_irq_enable(CH32_USBHS_NUMBER);
}

/*
 * A bus reset followed by a suspend, both found pending by the driver. The
 * device detaches, masks the interrupt of its controller and attaches: the
 * host resets the bus, its requests get no answer and it gives the device
 * up, which leaves the bus suspended. The interrupt is enabled then, with
 * the reset flag, the suspend flag and usually a SETUP packet pending. The
 * question is the state the driver ends in. The device then detaches and
 * attaches once more for the host to enumerate it.
 * On request the suspend flag is cleared before the interrupt is enabled:
 * the driver cannot know of the suspend then, for a host test that must
 * tell.
 */
static void probe_reset_suspend(unsigned time, bool clear) {
  wch_usbhs_t *u = USBD1.usbhs;
  systime_t start;
  uint32_t ms, limit, reset, active, suspend, before, after;
  uint32_t resets, suspends, wakeups, setups;
  uint8_t fg, st;

  reset   = PROBE_NEVER;
  active  = PROBE_NEVER;
  suspend = PROBE_NEVER;
  limit   = (uint32_t)time * 1000U;

  usbDisconnectBus(&USBD1);
  chThdSleepMilliseconds(RESET_SUSPEND_DETACH_MS);
  qingke_irq_disable(CH32_USBHS_NUMBER);
  counters.reconnects++;
  usbConnectBus(&USBD1);
  start = chVTGetSystemTime();
  while (true) {
    fg = u->INT_FG;
    st = u->MIS_ST;
    ms = probe_elapsed(start);
    if (reset == PROBE_NEVER) {
      if ((fg & USBHS_INT_BUS_RST) != 0U) {
        reset = ms;
      }
    }
    else if (active == PROBE_NEVER) {
      if ((st & USBHS_MIS_ST_SUSPEND) == 0U) {
        active = ms;
      }
    }
    else if (((st & USBHS_MIS_ST_SUSPEND) != 0U) &&
             ((fg & USBHS_INT_SUSPEND) != 0U)) {
      /* The bus also reads suspended for a while during the enumeration:
         the suspend that counts is one that lasts.*/
      if (suspend == PROBE_NEVER) {
        suspend = ms;
      }
      else if ((ms - suspend) >= RESET_SUSPEND_HOLD_MS) {
        break;
      }
    }
    else {
      suspend = PROBE_NEVER;
    }
    if (ms >= limit) {
      break;
    }
    chThdSleepMilliseconds(1);
  }

  if ((suspend != PROBE_NEVER) &&
      ((probe_elapsed(start) - suspend) < RESET_SUSPEND_HOLD_MS)) {
    suspend = PROBE_NEVER;
  }
  if (clear) {
    u->INT_FG = USBHS_INT_SUSPEND;
  }
  chSysLock();
  before   = (uint32_t)u->INT_FG | ((uint32_t)u->MIS_ST << 8) |
             ((uint32_t)u->UEP[0].RX_CTRL << 16);
  resets   = counters.resets;
  suspends = counters.suspends;
  wakeups  = counters.wakeups;
  setups   = counters.setups;
  chSysUnlock();
  qingke_irq_enable(CH32_USBHS_NUMBER);

  chThdSleepMilliseconds(50);
  chSysLock();
  after = (uint32_t)u->INT_FG | ((uint32_t)u->MIS_ST << 8) |
          (USBD1.suspended ? (1U << 16) : 0U) |
          ((uint32_t)drvGetStateX(&USBD1) << 24);
  probe2.rs_runs++;
  probe2.rs_reset_ms   = reset;
  probe2.rs_active_ms  = active;
  probe2.rs_suspend_ms = suspend;
  probe2.rs_before     = before;
  probe2.rs_after      = after;
  probe2.rs_resets     = counters.resets - resets;
  probe2.rs_suspends   = counters.suspends - suspends;
  probe2.rs_wakeups    = counters.wakeups - wakeups;
  probe2.rs_setups     = counters.setups - setups;
  chSysUnlock();

  usbDisconnectBus(&USBD1);
  chThdSleepMilliseconds(RESET_SUSPEND_DETACH_MS);
  counters.reconnects++;
  usbConnectBus(&USBD1);
}

/*
 * Detaches from the bus with a bus reset received and not served. The
 * device detaches, masks the interrupt of its controller and attaches: the
 * host resets the bus and the device detaches again before the interrupt
 * is enabled. The reset belongs to a connection that has ended, the driver
 * must not serve it: its state does not change until the host resets the
 * bus after the next attach. The host is attached to again after
 * DETACH_LATCHED_MS.
 */
static void probe_detach_reset(unsigned time) {
  wch_usbhs_t *u = USBD1.usbhs;
  systime_t start;
  uint32_t ms, reset, fg, resets, state;

  usbDisconnectBus(&USBD1);
  chThdSleepMilliseconds(RESET_SUSPEND_DETACH_MS);
  qingke_irq_disable(CH32_USBHS_NUMBER);
  counters.reconnects++;
  usbConnectBus(&USBD1);
  start = chVTGetSystemTime();
  reset = PROBE_NEVER;
  while (true) {
    ms = probe_elapsed(start);
    if ((u->INT_FG & USBHS_INT_BUS_RST) != 0U) {
      reset = ms;
      break;
    }
    if (ms >= (uint32_t)time) {
      break;
    }
    chThdSleepMilliseconds(1);
  }

  fg     = (uint32_t)u->INT_FG;
  resets = counters.resets;
  usbDisconnectBus(&USBD1);
  fg |= (uint32_t)u->INT_FG << 8;
  qingke_irq_enable(CH32_USBHS_NUMBER);

  chThdSleepMilliseconds(50);
  chSysLock();
  fg |= (uint32_t)u->INT_FG << 16;
  state = (uint32_t)drvGetStateX(&USBD1);
  probe4.magic    = PROBE4_MAGIC;
  probe4.runs++;
  probe4.reset_ms = reset;
  probe4.int_fg   = fg;
  probe4.resets   = counters.resets - resets;
  probe4.state    = state;
  chSysUnlock();

  chThdSleepMilliseconds(DETACH_LATCHED_MS - 50U);
  counters.reconnects++;
  usbConnectBus(&USBD1);
}

/*
 * The link state and the bus flags around a bus reset that ends a suspend,
 * which every attach is: the bus is idle until the host resets it. The
 * device detaches, masks the interrupt of its controller and attaches, then
 * polls MIS_ST and INT_FG without a pause: the samples that follow the one
 * that sees the reset flag are kept one by one, the changes are logged from
 * the attach until the time asked for has passed since the reset. The time
 * is counted in cycles of the system tick counter, which runs free on HCLK.
 * The interrupt is enabled then: the driver serves a reset that is that
 * old and the host, whose first request was lost with it, starts again.
 */
static void probe_reset_trace(unsigned time) {
  wch_usbhs_t *u = USBD1.usbhs;
  uint32_t start, now, reset, limit, changes, first;
  uint8_t st, fg, last_st, last_fg;
  bool seen;

  changes = 0U;
  first   = 0U;
  reset   = 0U;
  seen    = false;
  limit   = (CH32_HCLK / 1000U) * (uint32_t)time;
  memset(probe3.first, 0, sizeof probe3.first);
  memset(probe3.log, 0, sizeof probe3.log);

  usbDisconnectBus(&USBD1);
  chThdSleepMilliseconds(RESET_SUSPEND_DETACH_MS);
  qingke_irq_disable(CH32_USBHS_NUMBER);
  probe3.detached = (uint32_t)u->MIS_ST | ((uint32_t)u->INT_FG << 8);
  last_st = 0xFFU;
  last_fg = 0xFFU;
  counters.reconnects++;
  usbConnectBus(&USBD1);
  start = QINGKE_STK(QINGKE_STK_CNT);
  while (true) {
    st  = u->MIS_ST;
    fg  = u->INT_FG;
    now = QINGKE_STK(QINGKE_STK_CNT) - start;
    if (!seen && ((fg & USBHS_INT_BUS_RST) != 0U)) {
      seen  = true;
      reset = now;
    }
    if (seen && (first < PROBE3_FIRST)) {
      probe3.first[first].cycles = now - reset;
      probe3.first[first].mis_st = st;
      probe3.first[first].int_fg = fg;
      first++;
    }
    if (((st & TRACE_MIS_MASK) != last_st) ||
        ((fg & TRACE_FG_MASK) != last_fg)) {
      last_st = st & TRACE_MIS_MASK;
      last_fg = fg & TRACE_FG_MASK;
      if (changes < PROBE3_CHANGES) {
        probe3.log[changes].cycles = now;
        probe3.log[changes].mis_st = st;
        probe3.log[changes].int_fg = fg;
      }
      changes++;
    }
    /* No reset within two seconds: no host.*/
    if (seen ? ((now - reset) >= limit) : (now >= (CH32_HCLK * 2U))) {
      break;
    }
  }
  probe3.runs++;
  probe3.hclk         = CH32_HCLK;
  probe3.changes      = changes;
  probe3.reset_cycles = seen ? reset : PROBE_NEVER;
  qingke_irq_enable(CH32_USBHS_NUMBER);
}

/*
 * The options and the compiler of the image, for a host that checks what
 * it is testing.
 */
static uint32_t probe_build(void) {
  uint32_t build;

  build = ((uint32_t)__GNUC__ << BUILD_GNUC_SHIFT) |
          ((uint32_t)__GNUC_MINOR__ << BUILD_GNUC_MINOR_SHIFT);
#if CH_DBG_ENABLE_CHECKS == TRUE
  build |= BUILD_CHECKS;
#endif
#if RISCV_QINGKE_SIMPLIFIED_PRIORITY == FALSE
  build |= BUILD_FAST_IRQ;
#endif
#if CH32_USB_USBHS_HIGH_SPEED == FALSE
  build |= BUILD_FULL_SPEED;
#endif
#if CH32_USB_USBHS_BUFFERS_SIZE < BUFFERS_NEEDED
  build |= BUILD_SMALL_POOL;
#endif
#if CH_DBG_ENABLE_ASSERTS == TRUE
  build |= BUILD_ASSERTS;
#endif
#if CH_DBG_SYSTEM_STATE_CHECK == TRUE
  build |= BUILD_STATE_CHECK;
#endif
#if CH_DBG_ENABLE_STACK_CHECK == TRUE
  build |= BUILD_STACK_CHECK;
#endif
#if CH_DBG_STATISTICS == TRUE
  build |= BUILD_STATISTICS;
#endif
#if defined(__riscv_i) && (__riscv_i == 2000000)
  build |= BUILD_ISA_2_0;
#endif
#if TEST_ISO_ENDPOINT == TRUE
  build |= BUILD_ISO_ENDPOINT;
#endif
#if TEST_ISO_AS_INTR == TRUE
  build |= BUILD_ISO_AS_INTR;
#endif

  return build;
}

#if CH32_USB_USBHS_HIGH_SPEED == TRUE
/*
 * Waits for a test mode and looks at what the controller does in it.
 */
static THD_WORKING_AREA(waTestModeThread, 256);
static THD_FUNCTION(TestModeThread, arg) {
  wch_usbhs_t *u = USBD1.usbhs;
  systime_t start;

  (void)arg;
  chRegSetThreadName("test mode");

  while (!usb_lld_in_test_mode(&USBD1)) {
    chThdSleepMilliseconds(10);
  }

  start = chVTGetSystemTimeX();
  while (chVTTimeElapsedSinceX(start) < TIME_MS2I(200)) {
    uint8_t mis = u->MIS_ST;
    uint16_t bus = u->BUS;

    usb_test_mode_record.samples++;
    if ((mis & USBHS_MIS_ST_SIE_FREE) == 0U) {
      usb_test_mode_record.sie_busy++;
    }
    if ((bus & USBHS_BUS_DP_ST) != 0U) {
      usb_test_mode_record.dp_high++;
    }
    if ((bus & USBHS_BUS_DM_ST) != 0U) {
      usb_test_mode_record.dm_high++;
    }
  }
  usb_test_mode_record.test_mode = u->TEST_MODE;
  usb_test_mode_record.int_en    = u->INT_EN;
  usb_test_mode_record.ep1_len   = u->UEP[1].T_LEN;
  usb_test_mode_record.ep4_len   = u->UEP[4].T_LEN;
  usb_test_mode_record.done      = 1U;
}
#endif

/*
 * Application entry point: the main thread executes the commands.
 */
int main(void) {
  uint32_t wake;
  unsigned i;

  halInit();
  chSysInit();

  counters.magic = COUNTERS_MAGIC;
  probe.magic    = PROBE_MAGIC;
  probe2.magic   = PROBE2_MAGIC;
  probe3.magic   = PROBE3_MAGIC;
  probe2.mbi_gap_min = PROBE_NEVER;
  probe.build    = probe_build();
  usb_failure.magic = FAILURE_MAGIC;
  usb_failure.build = probe.build;
  msos_build_properties();
  chBSemObjectInit(&command_sem, true);
  chBSemObjectInit(&link_sem, true);

  usbBinderObjectInit(&test_binder, &test_binder_vmt);
  chThdCreateStatic(waLinkThread, sizeof waLinkThread, NORMALPRIO - 2,
                    LinkThread, NULL);
  test_start(1500U);

  chThdCreateStatic(waEp0Thread, sizeof waEp0Thread, NORMALPRIO + 1,
                    Ep0Thread, NULL);
#if CH32_USB_USBHS_HIGH_SPEED == TRUE
  chThdCreateStatic(waTestModeThread, sizeof waTestModeThread, NORMALPRIO - 1,
                    TestModeThread, NULL);
#endif

  while (true) {
    chBSemWait(&command_sem);

    /* The host has been given the time to see its request completed.*/
    chThdSleepMilliseconds(20);
    switch (command_code) {
    case VREQ_RECONNECT:
      usbDisconnectBus(&USBD1);
      test_sleep(command_value);
      counters.reconnects++;
      usbConnectBus(&USBD1);
      break;
    case VREQ_RESTART:
      /* The time is spent with the driver stopped.*/
      drvStop(&USBD1);
      probe.stop_state = (uint32_t)drvGetStateX(&USBD1);
      test_sleep(command_value);
      counters.restarts++;
      test_start(0U);
      break;
    case VREQ_WAKEUP_HOST:
      test_sleep(command_value);
      /* Not in a session later than the one that asked for it.*/
      if (counters.resets == command_resets) {
        probe_wakeup();
      }
      break;
    case VREQ_SUSPEND_DETACH:
      /* The host suspends the device once it is idle, that is waited for
         during 10s at most.*/
      for (i = 0U; (i < 1000U) && (drvGetStateX(&USBD1) != USB_SUSPENDED);
           i++) {
        chThdSleepMilliseconds(10);
      }
      probe.detach_state     = (uint32_t)drvGetStateX(&USBD1);
      probe.detach_wake_ctrl = 0U;
      usbDisconnectBus(&USBD1);
      chThdSleepMilliseconds((command_value / 2U) + 1U);
      if ((command_index & 1U) != 0U) {
        /* The upper layer still sees a suspended device and lets the
           request through if the host allowed the wake-up. The low level
           driver knows that the bus is not suspended any more and leaves
           the controller alone. The link is held in reset, no interrupt
           changes any of this meanwhile.*/
        wake = DETACH_WAKE_ASKED;
        chSysLock();
        if (drvGetStateX(&USBD1) == USB_SUSPENDED) {
          wake |= DETACH_WAKE_STATE;
        }
        if ((USBD1.status & 2U) != 0U) {
          wake |= DETACH_WAKE_ENABLED;
        }
        if (USBD1.suspended) {
          wake |= DETACH_WAKE_LLD;
        }
        chSysUnlock();
        if ((wake & (DETACH_WAKE_STATE | DETACH_WAKE_ENABLED)) ==
            (DETACH_WAKE_STATE | DETACH_WAKE_ENABLED)) {
          wake |= DETACH_WAKE_PASSED;
        }
        usbWakeupHost(&USBD1);
        wake |= (uint32_t)USBD1.usbhs->WAKE_CTRL << DETACH_WAKE_FIRST_SHIFT;
        chThdSleepMilliseconds(1);
        probe.detach_wake_ctrl = wake | (uint32_t)USBD1.usbhs->WAKE_CTRL;
      }
      chThdSleepMilliseconds((command_value / 2U) + 1U);
      counters.reconnects++;
      usbConnectBus(&USBD1);
      break;
    case VREQ_MASK_IRQ:
      probe_mask(command_value, (bool)((command_index & 1U) != 0U));
      break;
    case VREQ_PROBE_DMA:
      probe_dma();
      break;
    case VREQ_DETACH_LATCHED:
      probe_detach_latched(command_value);
      break;
    case VREQ_MASK_BULK_IN:
      probe_mask_bulk_in(command_value);
      break;
    case VREQ_RESET_SUSPEND:
      probe_reset_suspend(command_value, (bool)((command_index & 1U) != 0U));
      break;
    case VREQ_RESET_TRACE:
      probe_reset_trace(command_value);
      break;
    case VREQ_DETACH_RESET:
      probe_detach_reset(command_value);
      break;
    default:
      break;
    }
    command_pending = false;
  }
}
