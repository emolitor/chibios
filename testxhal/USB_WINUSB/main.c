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
 *   report with a counter is made available each time the previous one has
 *   been taken;
 * - vendor requests that make the device report its counters, detach from
 *   the bus and attach again, stop and start the driver, halt an endpoint
 *   and wake the host up, see the VREQ definitions;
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
 * Vendor requests to the device. Those without data are executed after
 * their status stage.
 */
#define VREQ_GET_COUNTERS       0x01U   /* IN, the counters structure.      */
#define VREQ_RECONNECT          0x02U   /* Time detached, ms, in wValue.    */
#define VREQ_RESTART            0x03U   /* Time stopped, ms, in wValue.     */
#define VREQ_HALT               0x04U   /* Endpoint address in wValue.      */
#define VREQ_WAKEUP_HOST        0x05U   /* Delay, ms, in wValue.            */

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
 * the frame number.
 */
static void report_start_i(hal_usb_driver_c *usbp) {
  uint16_t frame = (uint16_t)usb_lld_get_frame_number(usbp);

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

/*===========================================================================*/
/* Commands executed after the status stage of their request.                */
/*===========================================================================*/

static binary_semaphore_t command_sem;
static uint8_t command_code;
static uint16_t command_value;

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
  __usbbnd_reset_impl(ip);
}

static void test_configure(void *ip) {
  hal_usb_binder_c *self = (hal_usb_binder_c *)ip;
  bool hs = usb_lld_is_high_speed(self->usbp);

  counters.configured++;
  counters.high_speed    = hs ? 1U : 0U;
  bulk_config.in_maxsize  = hs ? BULK_SIZE_HS : BULK_SIZE_FS;
  bulk_config.out_maxsize = bulk_config.in_maxsize;
  usbInitEndpointI(self->usbp, BULK_EP, &bulk_config);
  usbInitEndpointI(self->usbp, INTR_EP, &intr_config);
  test_start_endpoints_i(self->usbp);
}

static void test_unconfigure(void *ip) {

  counters.unconfigured++;
  __usbbnd_unconfigure_impl(ip);
}

static void test_suspend(void *ip) {

  counters.suspends++;
  __usbbnd_suspend_impl(ip);
}

/*
 * The bus is active again after a suspend, which cancelled the transfers.
 */
static void test_wakeup(void *ip) {
  hal_usb_binder_c *self = (hal_usb_binder_c *)ip;

  counters.wakeups++;
  __usbbnd_wakeup_impl(ip);
  if (drvGetStateX(self->usbp) == USB_ACTIVE) {
    test_start_endpoints_i(self->usbp);
  }
}

/*
 * Vendor requests.
 */
static msg_t test_setup(void *ip, bool *handledp) {
  hal_usb_binder_c *self = (hal_usb_binder_c *)ip;
  hal_usb_driver_c *usbp = self->usbp;
  const uint8_t *req = usbEp0GetRequestX(usbp);
  uint16_t value = (uint16_t)((uint16_t)req[2] | ((uint16_t)req[3] << 8));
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

  if (req[0] == 0x40U) {
    switch (req[1]) {
    case VREQ_HALT:
      chSysLock();
      if ((value & 0x80U) != 0U) {
        (void)usbStallTransmitI(usbp, (usbep_t)(value & 0x0FU));
      }
      else {
        (void)usbStallReceiveI(usbp, (usbep_t)(value & 0x0FU));
      }
      chSysUnlock();

      return usbEp0Acknowledge(usbp);
    case VREQ_RECONNECT:
    case VREQ_RESTART:
    case VREQ_WAKEUP_HOST:
      msg = usbEp0Acknowledge(usbp);
      if (msg == MSG_OK) {
        command_code  = req[1];
        command_value = value;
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
 * driver is stopped it waits for the driver to be started again.
 */
static THD_WORKING_AREA(waEp0Thread, 768);
static THD_FUNCTION(Ep0Thread, arg) {

  (void)arg;
  chRegSetThreadName("usb-ep0");

  while (true) {
    bool handled;
    msg_t msg;

    msg = usbEp0WaitSetup(&USBD1);
    if (msg != MSG_OK) {
      driver_state_t state = drvGetStateX(&USBD1);

      if ((msg == HAL_RET_HW_FAILURE) || (state == HAL_DRV_STATE_STOP) ||
          (state == HAL_DRV_STATE_STOPPING) ||
          (state == HAL_DRV_STATE_STARTING)) {
        chThdSleepMilliseconds(10);
      }
      continue;
    }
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
  chThdSleepMilliseconds(ms);
  usbConnectBus(&USBD1);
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

  halInit();
  chSysInit();

  counters.magic = COUNTERS_MAGIC;
  msos_build_properties();
  chBSemObjectInit(&command_sem, true);

  usbBinderObjectInit(&test_binder, &test_binder_vmt);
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
      chThdSleepMilliseconds(command_value);
      counters.reconnects++;
      usbConnectBus(&USBD1);
      break;
    case VREQ_RESTART:
      drvStop(&USBD1);
      counters.restarts++;
      test_start(command_value);
      break;
    case VREQ_WAKEUP_HOST:
      chThdSleepMilliseconds(command_value);
      usbWakeupHost(&USBD1);
      break;
    default:
      break;
    }
  }
}
