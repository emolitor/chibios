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

/**
 * @file        hal_radio.h
 * @brief       Generated Bluetooth LE Radio Driver header.
 * @note        This is a generated file, do not edit directly.
 *
 * @addtogroup  HAL_RADIO
 * @brief       Bluetooth LE Radio Driver macros and structures.
 * @{
 */

#ifndef HAL_RADIO_H
#define HAL_RADIO_H

#include "hal_cb_driver.h"

#if (HAL_USE_RADIO == TRUE) || defined(__DOXYGEN__)

/*===========================================================================*/
/* Module constants.                                                         */
/*===========================================================================*/

/**
 * @name    Radio constants
 * @{
 */
/**
 * @brief       Size of the header of a frame, the second octet is the payload
 *              length.
 */
#define RADIO_FRAME_HEADER_SIZE             2U

/**
 * @brief       Microseconds from the end of a packet to the next one.
 */
#define RADIO_TURNAROUND_TIME               150U

/**
 * @brief       Number of channels.
 */
#define RADIO_CHANNELS                      40U
/** @} */

/*===========================================================================*/
/* Module pre-compile time settings.                                         */
/*===========================================================================*/

/**
 * @name    Configuration options
 * @{
 */
/**
 * @brief       Enables synchronous APIs.
 * @note        Disabling this option saves both code and data space.
 */
#if !defined(RADIO_USE_SYNCHRONIZATION) || defined(__DOXYGEN__)
#define RADIO_USE_SYNCHRONIZATION           TRUE
#endif

/**
 * @brief       Support for radio user configurations.
 * @note        When enabled the user must provide a variable named @p
 *              radio_configurations of type @p radio_configurations_t.
 */
#if !defined(RADIO_USE_CONFIGURATIONS) || defined(__DOXYGEN__)
#define RADIO_USE_CONFIGURATIONS            FALSE
#endif
/** @} */

/*===========================================================================*/
/* Derived constants and error checks.                                       */
/*===========================================================================*/

/* Checks on RADIO_USE_SYNCHRONIZATION configuration.*/
#if (RADIO_USE_SYNCHRONIZATION != FALSE) && (RADIO_USE_SYNCHRONIZATION != TRUE)
#error "invalid RADIO_USE_SYNCHRONIZATION value"
#endif

/* Checks on RADIO_USE_CONFIGURATIONS configuration.*/
#if (RADIO_USE_CONFIGURATIONS != FALSE) && (RADIO_USE_CONFIGURATIONS != TRUE)
#error "invalid RADIO_USE_CONFIGURATIONS value"
#endif

/*===========================================================================*/
/* Module macros.                                                            */
/*===========================================================================*/

/**
 * @name    Low level driver helper macros
 * @{
 */
#if (RADIO_USE_SYNCHRONIZATION == TRUE) || defined (__DOXYGEN__)
/**
 * @brief       Wakes up the thread waiting for the end of an operation, lock
 *              held.
 *
 * @param[in]     radiop        Pointer to the radio driver instance.
 * @param[in]     msg           Wakeup message.
 *
 * @notapi
 */
#define _radio_wakeup_i(radiop, msg)                                        \
  chThdResumeI(&(radiop)->thread, (msg))

#else
#define _radio_wakeup_i(radiop, msg)
#endif /* RADIO_USE_SYNCHRONIZATION == TRUE */

/**
 * @brief       Common ISR code, a packet has been received, lock held.
 * @details     Invokes the reply callback out of the lock. A stop, or a stop
 *              and a new start, can happen meanwhile. Then @p currentp gets @p
 *              false: the hardware may belong to another operation, the driver
 *              must not touch it and must not end the operation. Otherwise the
 *              driver starts the exchange or, if it is @p NULL, makes the
 *              hardware idle and invokes @p _radio_isr_end_code_i(), all in
 *              the same critical section.
 * @pre         The driver state is @p HAL_DRV_STATE_ACTIVE.
 *
 * @param[in,out] radiop        Pointer to the radio driver instance.
 * @param[in]     rxp           Pointer to the @p radio_packet_t.
 * @param[out]    nextp         Pointer to a variable for the exchange chosen.
 * @param[out]    currentp      Pointer to a @p bool variable, @p true if the
 *                              operation is still the current one.
 *
 * @notapi
 */
#define _radio_isr_reply_code_i(radiop, rxp, nextp, currentp)               \
  do {                                                                      \
    radio_reply_t radio_reply = (radiop)->operation->reply;                 \
    uint32_t radio_sequence   = (radiop)->sequence;                         \
    chSysUnlockFromISR();                                                   \
    *(nextp) = radio_reply((radiop), (rxp));                                \
    chSysLockFromISR();                                                     \
    *(currentp) = ((radiop)->sequence == radio_sequence) &&                 \
                  ((radiop)->state == HAL_DRV_STATE_ACTIVE);                \
    chDbgAssert(!*(currentp) || (*(nextp) == NULL) ||                       \
                (((*(nextp))->tx != NULL) &&                                \
                 ((*(nextp))->tx_size <=                                    \
                  RADIO_FRAME_HEADER_SIZE + RADIO_MAX_PAYLOAD_SIZE) &&      \
                 ((((uintptr_t)(*(nextp))->tx | (uintptr_t)(*(nextp))->rx) %\
                   RADIO_BUFFERS_ALIGNMENT) == 0U)), "invalid exchange");   \
  } while (false)

/**
 * @brief       Common ISR code, end of an operation, lock held.
 * @details     The driver must check that the hardware has ended this
 *              operation, make it idle and invoke this macro in one critical
 *              section. If the lock is released in between, then a stop and a
 *              new start can come first and the new operation is ended
 *              instead.
 * @note        Nothing happens if no operation is active, for example after a
 *              stop.
 * @note        The driver must not touch the hardware after this macro, it can
 *              already belong to the next operation.
 * @note        The waiting thread is notified before the callback. The
 *              callback is invoked out of the lock and can start the next
 *              operation.
 *
 * @param[in,out] radiop        Pointer to the radio driver instance.
 * @param[in]     sts           Result of the operation, a @p radio_status_t
 *                              value.
 *
 * @notapi
 */
#define _radio_isr_end_code_i(radiop, sts)                                  \
  do {                                                                      \
    if ((radiop)->state == HAL_DRV_STATE_ACTIVE) {                          \
      (radiop)->status    = (sts);                                          \
      (radiop)->operation = NULL;                                           \
      (radiop)->sequence++;                                                 \
      if ((radiop)->status == RADIO_STATUS_FAILURE) {                       \
        _radio_wakeup_i(radiop, MSG_RESET);                                 \
        __cbdrv_invoke_cb_with_transition_i(radiop,                         \
                                            HAL_DRV_STATE_ERROR,            \
                                            HAL_DRV_STATE_READY);           \
      }                                                                     \
      else {                                                                \
        _radio_wakeup_i(radiop, MSG_OK);                                    \
        __cbdrv_invoke_cb_with_transition_i(radiop,                         \
                                            HAL_DRV_STATE_COMPLETE,         \
                                            HAL_DRV_STATE_READY);           \
      }                                                                     \
    }                                                                       \
  } while (false)
/** @} */

/*===========================================================================*/
/* Module data structures and types.                                         */
/*===========================================================================*/

/**
 * @brief       Type of a time on the clock of a radio, in microseconds.
 * @details     The clock runs while the driver is started and wraps after 2^32
 *              microseconds, about 71 minutes. Two times must be compared by
 *              their difference: @p a is before @p b if <tt>(int32_t)(a - b) <
 *              0</tt>. The time of a packet is the time of the first bit of
 *              its preamble on air.
 */
typedef uint32_t radiotime_t;

/**
 * @brief       Type of a radio modulation.
 */
typedef enum {
  /**
   * @brief       Bluetooth LE at 1 Mbit/s.
   */
  RADIO_PHY_LE_1M,
  /**
   * @brief       Bluetooth LE at 2 Mbit/s, optional, see @p
   *              RADIO_SUPPORTS_LE_2M.
   */
  RADIO_PHY_LE_2M
} radio_phy_t;

/**
 * @brief       Type of the result of a radio operation.
 */
typedef enum {
  /**
   * @brief       The reply callback ended the operation, or its last frame was
   *              sent.
   */
  RADIO_STATUS_DONE,
  /**
   * @brief       No packet arrived in the last receive window.
   * @note        A frame sent before that window has been sent.
   */
  RADIO_STATUS_TIMEOUT,
  /**
   * @brief       A frame could not be sent on time and was not sent.
   * @note        Earlier exchanges of the operation are not affected.
   */
  RADIO_STATUS_LATE,
  /**
   * @brief       The operation has been stopped.
   */
  RADIO_STATUS_STOPPED,
  /**
   * @brief       Hardware failure.
   */
  RADIO_STATUS_FAILURE
} radio_status_t;

/**
 * @brief       Type of structure representing a radio driver.
 */
typedef struct hal_radio_driver hal_radio_driver_c;

/**
 * @brief       Type of structure representing a radio configuration.
 */
typedef struct hal_radio_config hal_radio_config_t;

/**
 * @brief       Type of user-provided radio configurations.
 */
typedef struct radio_configurations radio_configurations_t;

/**
 * @brief       Type of structure representing a radio exchange.
 */
typedef struct radio_exchange radio_exchange_t;

/**
 * @brief       Type of structure representing a received packet.
 */
typedef struct radio_packet radio_packet_t;

/**
 * @brief       Type of structure representing a radio operation.
 */
typedef struct radio_operation radio_operation_t;

/**
 * @brief   Type of a radio reply callback.
 * @details Called once for each packet received, also with a wrong CRC. It
 *          chooses what follows the packet: another exchange, which begins
 *          @p RADIO_TURNAROUND_TIME after the end of the packet, or nothing.
 *          The CRC result is final, so a link layer can update its state here.
 * @note    It is called from ISR context, out of the system lock, and can use
 *          up to @p RADIO_REPLY_TIME microseconds. If it returns too late the
 *          operation ends with @p RADIO_STATUS_LATE and nothing is sent.
 * @note    It must not start or stop an operation. On devices with slow flash
 *          memory it should be placed in RAM.
 *
 * @param[in] radiop    pointer to the @p hal_radio_driver_c object
 * @param[in] rxp       packet received, valid until the function returns
 * @return              The next exchange, it must send a frame and respect the
 *                      limits of the driver, which are only checked by debug
 *                      assertions.
 * @retval NULL         if the operation ends here.
 */
typedef const radio_exchange_t *(*radio_reply_t)(hal_radio_driver_c *radiop,
                                                 const radio_packet_t *rxp);

#if defined(__DOXYGEN__)
/**
 * @name    Constants defined by the low level driver
 * @{
 */
/**
 * @brief   @p TRUE if @p RADIO_PHY_LE_2M is supported.
 */
#define RADIO_SUPPORTS_LE_2M                TRUE

/**
 * @brief   Longest payload that can be sent and received, 37 to 255 octets.
 */
#define RADIO_MAX_PAYLOAD_SIZE              37U

/**
 * @brief   Alignment of the frames to send and of the receive buffers.
 */
#define RADIO_BUFFERS_ALIGNMENT             4U

/**
 * @brief   Microseconds from the call that starts an operation to the earliest
 *          time at which it can begin.
 */
#define RADIO_START_LEAD_TIME               100U

/**
 * @brief   Microseconds that a reply callback can use, from its first
 *          instruction.
 * @note    The driver has already subtracted the interrupt delay that it
 *          allows for. If interrupts are held off for longer then the reply
 *          can be late although the callback was fast enough.
 */
#define RADIO_REPLY_TIME                    50U

/**
 * @brief   Largest error of the times in microseconds, for packets sent and
 *          received.
 * @note    A driver that takes a time in an interrupt adds the longest delay
 *          that it has not corrected.
 */
#define RADIO_TIME_ERROR                    2U

/**
 * @brief   Accuracy of the clock while the driver is started, in ppm.
 */
#define RADIO_CLOCK_ACCURACY                50U
/** @} */
#endif

/* Inclusion of LLD header.*/
#include "hal_radio_lld.h"

#if !defined(RADIO_SUPPORTS_LE_2M)
#error "RADIO_SUPPORTS_LE_2M not defined in radio LLD driver"
#endif

#if !defined(RADIO_MAX_PAYLOAD_SIZE)
#error "RADIO_MAX_PAYLOAD_SIZE not defined in radio LLD driver"
#endif

#if !defined(RADIO_BUFFERS_ALIGNMENT)
#error "RADIO_BUFFERS_ALIGNMENT not defined in radio LLD driver"
#endif

#if !defined(RADIO_START_LEAD_TIME)
#error "RADIO_START_LEAD_TIME not defined in radio LLD driver"
#endif

#if !defined(RADIO_REPLY_TIME)
#error "RADIO_REPLY_TIME not defined in radio LLD driver"
#endif

#if !defined(RADIO_TIME_ERROR)
#error "RADIO_TIME_ERROR not defined in radio LLD driver"
#endif

#if !defined(RADIO_CLOCK_ACCURACY)
#error "RADIO_CLOCK_ACCURACY not defined in radio LLD driver"
#endif

/* Legacy advertising packets have up to 37 octets.*/
#if (RADIO_MAX_PAYLOAD_SIZE < 37U) || (RADIO_MAX_PAYLOAD_SIZE > 255U)
#error "invalid RADIO_MAX_PAYLOAD_SIZE value"
#endif

/**
 * @brief       A frame to send, a buffer to receive the answer, or both.
 * @details     A frame is a header of @p RADIO_FRAME_HEADER_SIZE octets and
 *              the payload. The driver adds and checks the preamble, the
 *              access address, the CRC and the whitening. Buffers must be
 *              aligned to @p RADIO_BUFFERS_ALIGNMENT and be in memory that the
 *              radio can access. The driver writes only inside the receive
 *              buffer. If its hardware needs more room then it receives into
 *              memory of its own and copies the frame.
 */
struct radio_exchange {
  /**
   * @brief       Frame to send or @p NULL.
   */
  const uint8_t *           tx;
  /**
   * @brief       Size of the frame to send, header included.
   * @note        It must agree with the second octet of the header.
   */
  size_t                    tx_size;
  /**
   * @brief       Buffer for the packet to receive or @p NULL.
   */
  uint8_t *                 rx;
  /**
   * @brief       Size of the receive buffer.
   */
  size_t                    rx_size;
};

/**
 * @brief       A received packet.
 * @details     The driver does not write to the frame again until its buffer
 *              is given to it in another exchange. A packet that does not fit
 *              in its buffer is reported with @p crc_ok equal to @p false, so
 *              that its time is known and it can be answered.
 */
struct radio_packet {
  /**
   * @brief       Time of the packet.
   */
  radiotime_t               start;
  /**
   * @brief       Frame, in the receive buffer of the exchange.
   */
  const uint8_t *           frame;
  /**
   * @brief       Size of the frame, header included, never above @p rx_size.
   */
  size_t                    size;
  /**
   * @brief       CRC result, when @p false the frame must not be used.
   */
  bool                      crc_ok;
  /**
   * @brief       Signal strength in dBm, 127 if it is not known.
   */
  int8_t                    rssi;
};

/**
 * @brief       A radio operation, one or more exchanges on a channel.
 * @details     If the first exchange sends, its packet starts at @p start and
 *              @p window is ignored. If it only receives, the window begins at
 *              @p start and a packet must start within @p window microseconds.
 *              If nothing is left of the window the operation ends with @p
 *              RADIO_STATUS_TIMEOUT. The receive window after a packet that
 *              was sent is set by the driver.
 */
struct radio_operation {
  /**
   * @brief       First exchange.
   */
  radio_exchange_t          first;
  /**
   * @brief       Reply callback, @p NULL if nothing is received.
   */
  radio_reply_t             reply;
  /**
   * @brief       Time of the first packet or of the receive window.
   */
  radiotime_t               start;
  /**
   * @brief       Receive window in microseconds.
   */
  uint32_t                  window;
  /**
   * @brief       Access address, its least significant octet is sent first.
   */
  uint32_t                  access_address;
  /**
   * @brief       Initial value of the 24 bits CRC.
   * @note        It is the number whose least significant octet comes first in
   *              the CRCInit field of a CONNECT_IND packet.
   */
  uint32_t                  crc_init;
  /**
   * @brief       Bluetooth LE channel index, it also selects the whitening.
   */
  uint8_t                   channel;
  /**
   * @brief       Modulation.
   */
  radio_phy_t               phy;
};

/**
 * @brief       Driver configuration structure.
 * @details     The driver uses the highest supported level that is not above
 *              @p tx_power, or the lowest level.
 */
struct hal_radio_config {
  /**
   * @brief       Highest transmit power in dBm.
   */
  int8_t                    tx_power;
  /* End of the mandatory fields.*/
  radio_lld_config_fields;
#if (defined(RADIO_CONFIG_EXT_FIELDS)) || defined (__DOXYGEN__)
  RADIO_CONFIG_EXT_FIELDS
#endif /* defined(RADIO_CONFIG_EXT_FIELDS) */
};

/**
 * @brief       Structure representing user-provided radio configurations.
 */
struct radio_configurations {
  /**
   * @brief       Number of configurations in the open array.
   */
  unsigned                  cfgsnum;
  /**
   * @brief       User radio configurations.
   */
  hal_radio_config_t        cfgs[];
};

/**
 * @class       hal_radio_driver_c
 * @extends     hal_cb_driver_c
 *
 * @brief       Class of a Bluetooth LE packet radio driver.
 * @details     The driver callback is invoked at the end of each operation, in
 *              the @p HAL_DRV_STATE_COMPLETE state or, after a hardware
 *              failure, in the @p HAL_DRV_STATE_ERROR state. It can start the
 *              next operation. <h2>Low level driver</h2> The low level driver
 *              implements: - @p radio_lld_start_operation(), lock held, any
 *              context. It programs the hardware and does not wait for the
 *              start time. It should return in a few microseconds, what the
 *              hardware needs to settle belongs to @p RADIO_START_LEAD_TIME.
 *              If it fails the hardware must be idle. - @p
 *              radio_lld_stop_operation(), lock held, any context. When it
 *              returns the hardware is idle, its pending events are cleared
 *              and it does not use the buffers any more. It is also called if
 *              the hardware has just ended the operation by itself. - @p
 *              radio_lld_get_time(), any context, with or without the lock. -
 *              The usual @p init, @p start, @p stop, @p setcfg, @p selcfg and
 *              @p set_callback functions. . Its interrupt handler takes the
 *              lock, checks that the driver state is @p HAL_DRV_STATE_ACTIVE
 *              and that the event belongs to the current operation, then
 *              invokes @p _radio_isr_reply_code_i() for each packet received,
 *              and @p _radio_isr_end_code_i() once at the end.
 *
 * @name        Class @p hal_radio_driver_c structures
 * @{
 */

/**
 * @brief       Type of a Bluetooth LE radio driver class.
 */
typedef struct hal_radio_driver hal_radio_driver_c;

/**
 * @brief       Class @p hal_radio_driver_c virtual methods table.
 */
struct hal_radio_driver_vmt {
  /* From base_object_c.*/
  void (*dispose)(void *ip);
  /* From hal_base_driver_c.*/
  msg_t (*start)(void *ip, const void *config);
  void (*stop)(void *ip, driver_state_t prevstate);
  const void * (*setcfg)(void *ip, const void *config);
  const void * (*selcfg)(void *ip, unsigned cfgnum);
  /* From hal_cb_driver_c.*/
  void (*oncbset)(void *ip, drv_cb_t cb);
  /* From hal_radio_driver_c.*/
};

/**
 * @brief       Structure representing a Bluetooth LE radio driver class.
 */
struct hal_radio_driver {
  /**
   * @brief       Virtual Methods Table.
   */
  const struct hal_radio_driver_vmt *vmt;
  /**
   * @brief       Driver state.
   */
  driver_state_t            state;
  /**
   * @brief       Associated configuration structure.
   */
  const void                *config;
  /**
   * @brief       Driver argument.
   */
  void                      *arg;
#if (CH_CFG_SMP_MODE == TRUE) || defined (__DOXYGEN__)
  /**
   * @brief       Core that started the driver.
   */
  core_id_t                 core;
#endif /* CH_CFG_SMP_MODE == TRUE */
#if (HAL_USE_MUTUAL_EXCLUSION == TRUE) || defined (__DOXYGEN__)
  /**
   * @brief       Driver mutual exclusion object.
   */
  driver_mutex_t            mutex;
#endif /* HAL_USE_MUTUAL_EXCLUSION == TRUE */
#if (HAL_USE_REGISTRY == TRUE) || defined (__DOXYGEN__)
  /**
   * @brief       Driver name, @p NULL if not registered.
   */
  const char                *name;
  /**
   * @brief       Registry link structure.
   */
  hal_regent_t              regent;
#endif /* HAL_USE_REGISTRY == TRUE */
  /**
   * @brief       Driver callback.
   * @note        Can be @p NULL.
   */
  drv_cb_t                  cb;
  /**
   * @brief       Current operation or @p NULL.
   */
  const radio_operation_t * operation;
  /**
   * @brief       Result of the last operation.
   */
  volatile radio_status_t   status;
  /**
   * @brief       Changes at each start, end and stop of an operation.
   */
  volatile uint32_t         sequence;
#if (RADIO_USE_SYNCHRONIZATION == TRUE) || defined (__DOXYGEN__)
  /**
   * @brief       Waiting thread reference.
   */
  thread_reference_t        thread;
#endif /* RADIO_USE_SYNCHRONIZATION == TRUE */
#if (defined(RADIO_DRIVER_EXT_FIELDS)) || defined (__DOXYGEN__)
  RADIO_DRIVER_EXT_FIELDS
#endif /* defined(RADIO_DRIVER_EXT_FIELDS) */
  /* End of the mandatory fields.*/
  radio_lld_driver_fields;
};
/** @} */

/*===========================================================================*/
/* External declarations.                                                    */
/*===========================================================================*/

#ifdef __cplusplus
extern "C" {
#endif
  /* Methods of hal_radio_driver_c.*/
  void *__radio_objinit_impl(void *ip, const void *vmt);
  void __radio_dispose_impl(void *ip);
  msg_t __radio_start_impl(void *ip, const void *config);
  void __radio_stop_impl(void *ip, driver_state_t prevstate);
  const void *__radio_setcfg_impl(void *ip, const void *config);
  const void *__radio_selcfg_impl(void *ip, unsigned cfgnum);
  void __radio_oncbset_impl(void *ip, drv_cb_t cb);
  msg_t radioStartOperationI(void *ip, const radio_operation_t *op);
  msg_t radioStartOperation(void *ip, const radio_operation_t *op);
  void radioStopOperationI(void *ip);
  void radioStopOperation(void *ip);
#if (RADIO_USE_SYNCHRONIZATION == TRUE) || defined (__DOXYGEN__)
  msg_t radioSynchronizeS(void *ip, sysinterval_t timeout);
  msg_t radioSynchronize(void *ip, sysinterval_t timeout);
#endif /* RADIO_USE_SYNCHRONIZATION == TRUE */
  /* Regular functions.*/
  void radioInit(void);
#ifdef __cplusplus
}
#endif

/*===========================================================================*/
/* Module inline functions.                                                  */
/*===========================================================================*/

/**
 * @name        Default constructor of hal_radio_driver_c
 * @{
 */
/**
 * @brief       Default initialization function of @p hal_radio_driver_c.
 *
 * @param[out]    self          Pointer to a @p hal_radio_driver_c instance to
 *                              be initialized.
 * @return                      Pointer to the initialized object.
 *
 * @objinit
 */
CC_FORCE_INLINE
static inline hal_radio_driver_c *radioObjectInit(hal_radio_driver_c *self) {
  extern const struct hal_radio_driver_vmt __hal_radio_driver_vmt;

  return (hal_radio_driver_c *)__radio_objinit_impl(self,
                                                    &__hal_radio_driver_vmt);
}
/** @} */

/**
 * @name        Inline methods of hal_radio_driver_c
 * @{
 */
/**
 * @brief       Returns the current time on the clock of the radio.
 * @note        The driver must be started.
 *
 * @param[in,out] ip            Pointer to a @p hal_radio_driver_c instance.
 * @return                      The current time.
 *
 * @xclass
 */
CC_FORCE_INLINE
static inline radiotime_t radioGetTimeX(void *ip) {
  hal_radio_driver_c *self = (hal_radio_driver_c *)ip;

  return radio_lld_get_time(self);
}

/**
 * @brief       Returns the result of the last operation.
 *
 * @param[in,out] ip            Pointer to a @p hal_radio_driver_c instance.
 * @return                      The result of the last operation that ended or
 *                              was stopped.
 *
 * @xclass
 */
CC_FORCE_INLINE
static inline radio_status_t radioGetStatusX(void *ip) {
  hal_radio_driver_c *self = (hal_radio_driver_c *)ip;

  return self->status;
}
/** @} */

#endif /* HAL_USE_RADIO == TRUE */

#endif /* HAL_RADIO_H */

/** @} */
