/*
    Copyright (C) 2026 Eric Molitor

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
 * @file    ble/ble_hci.h
 * @brief   Boundary between the BLE host and a BLE controller.
 *
 * @addtogroup BLE_HCI
 * @details The operations and events have the meaning they have in the Host
 *          Controller Interface of the Bluetooth Core Specification, but
 *          they are function calls and not packets. A link layer in the same
 *          image implements them directly. For an external controller an
 *          adapter packs and parses the HCI packets.
 * <h2>Calling context</h2>
 * One thread owns the host. It makes all the calls, @p start() to @p stop()
 * included, and all the events are delivered to it from inside
 * @p process(). No operation waits. Only @p wakeup() is called from other
 * contexts, it tells the owner that @p process() has work. What has a
 * deadline on air, like the instant of a new channel map, cannot depend on
 * @p process(), it is up to the controller to meet it.
 * <h2>Commands</h2>
 * Every operation except @p stop(), @p process() and @p send() is a command.
 * An accepted command ends with one @p completed() event, unless @p stop()
 * is called or the controller fails first. A controller handles one command
 * at a time, another one is refused with @p BLE_HCI_DISALLOWED until that
 * event. A command for a connection that closes meanwhile still ends with its
 * event, before or after @p disconnected() and with any status. Commands
 * other than @p start(), and @p send(), can be called from inside an event,
 * the other operations cannot.
 *
 * There is no clock here. A host that wants to survive a controller that does
 * not answer measures the time itself and calls @p stop().
 * <h2>Order of the events</h2>
 * The events are delivered in the order in which the controller produced
 * them. This matters for security: data received before an
 * @p encryption() event was not protected by the new key. An adapter whose
 * transport carries data and events on separate channels, like USB, must
 * restore this order or not offer @p BLE_HCI_FEATURE_ENCRYPTION.
 * <h2>Changes</h2>
 * New operations and events are added after the existing ones. A new operation
 * comes with a feature flag and can be @p NULL without it. A new event can be
 * @p NULL in a host, it is then not delivered.
 * <h2>Byte order</h2>
 * Addresses, random numbers and keys are least significant octet first, as
 * in HCI packets.
 * @{
 */

#ifndef BLE_HCI_H
#define BLE_HCI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*===========================================================================*/
/* Module constants.                                                         */
/*===========================================================================*/

/**
 * @name    Status and reason codes
 * @note    These are HCI error codes, any other HCI error code is possible.
 * @{
 */
/** @brief Accepted, or completed. */
#define BLE_HCI_SUCCESS                     0x00U
/** @brief No such connection. */
#define BLE_HCI_UNKNOWN_CONNECTION          0x02U
/** @brief The controller failed. */
#define BLE_HCI_HARDWARE_FAILURE            0x03U
/** @brief Authentication failed. */
#define BLE_HCI_AUTHENTICATION_FAILURE      0x05U
/** @brief No key for this peer. */
#define BLE_HCI_KEY_MISSING                 0x06U
/** @brief Supervision timeout. */
#define BLE_HCI_CONNECTION_TIMEOUT          0x08U
/** @brief Not possible now. */
#define BLE_HCI_DISALLOWED                  0x0CU
/** @brief Not supported. */
#define BLE_HCI_UNSUPPORTED                 0x11U
/** @brief Invalid parameters. */
#define BLE_HCI_INVALID_PARAMETERS          0x12U
/** @brief Ended by the peer. */
#define BLE_HCI_REMOTE_TERMINATED           0x13U
/** @brief Ended by @p disconnect(). */
#define BLE_HCI_LOCAL_TERMINATED            0x16U
/** @brief Integrity check failed. */
#define BLE_HCI_MIC_FAILURE                 0x3DU
/** @} */

/**
 * @name    Address types
 * @{
 */
/** @brief Public address. */
#define BLE_HCI_ADDRESS_PUBLIC              0U
/** @brief Random address. */
#define BLE_HCI_ADDRESS_RANDOM              1U
/** @} */

/**
 * @name    Controller features
 * @{
 */
/** @brief Link encryption. */
#define BLE_HCI_FEATURE_ENCRYPTION          (1UL << 0)
/** @brief The controller has a public address. */
#define BLE_HCI_FEATURE_PUBLIC_ADDRESS      (1UL << 1)
/** @} */

/*===========================================================================*/
/* Module data structures and types.                                         */
/*===========================================================================*/

/**
 * @brief   Type of a controller.
 */
typedef struct ble_hci_controller ble_hci_controller_t;

/**
 * @brief   Type of a connection handle, unique among the open connections.
 * @note    A new connection can have the handle of one that has closed.
 */
typedef uint16_t ble_hci_handle_t;

/**
 * @brief   Commands, as reported by the @p completed() event.
 */
typedef enum {
  BLE_HCI_START,
  BLE_HCI_ADVERTISE,
  BLE_HCI_ADVERTISE_STOP,
  BLE_HCI_KEY_REPLY,
  BLE_HCI_KEY_REFUSE,
  BLE_HCI_DISCONNECT
} ble_hci_command_t;

/**
 * @brief   Device address.
 */
typedef struct {
  /**
   * @brief   @p BLE_HCI_ADDRESS_PUBLIC or @p BLE_HCI_ADDRESS_RANDOM.
   */
  uint8_t                   type;
  /**
   * @brief   Address, least significant octet first.
   */
  uint8_t                   octets[6];
} ble_hci_address_t;

/**
 * @brief   Properties of a controller.
 */
typedef struct {
  /**
   * @brief   Mask of @p BLE_HCI_FEATURE_xxx values.
   */
  uint32_t                  features;
  /**
   * @brief   Public address, with @p BLE_HCI_FEATURE_PUBLIC_ADDRESS.
   */
  ble_hci_address_t         address;
  /**
   * @brief   Longest data that @p send() accepts, 27 or more octets.
   * @note    It is not the size of a packet on air. A controller splits
   *          longer data itself.
   */
  uint16_t                  acl_size;
  /**
   * @brief   Number of transmit buffers, shared by all the connections.
   */
  uint8_t                   acl_count;
  /**
   * @brief   Longest data that @p received() delivers.
   * @note    An adapter reports the longest data that it can take, 251 octets
   *          are always enough for LE.
   */
  uint16_t                  receive_size;
  /**
   * @brief   Number of connections that can be open at the same time.
   * @note    HCI has no command for it, an adapter reports the number that it
   *          is configured for.
   */
  uint8_t                   links;
} ble_hci_info_t;

/**
 * @brief   Connectable and scannable legacy advertising.
 * @note    The data is in the format of the advertising packet payloads,
 *          without the device address.
 */
typedef struct {
  /**
   * @brief   Own address. The public type needs
   *          @p BLE_HCI_FEATURE_PUBLIC_ADDRESS, its octets are ignored.
   */
  ble_hci_address_t         own;
  /**
   * @brief   Minimum interval in units of 0.625 ms.
   */
  uint16_t                  interval_min;
  /**
   * @brief   Maximum interval in units of 0.625 ms.
   */
  uint16_t                  interval_max;
  /**
   * @brief   Advertising data, up to 31 octets.
   */
  const uint8_t             *data;
  /**
   * @brief   Size of the advertising data.
   */
  size_t                    data_size;
  /**
   * @brief   Scan response data, up to 31 octets.
   */
  const uint8_t             *response;
  /**
   * @brief   Size of the scan response data.
   */
  size_t                    response_size;
} ble_hci_advertising_t;

/**
 * @brief   New connection.
 * @note    The parameters are the initial ones, the central can change them
 *          later.
 */
typedef struct {
  /**
   * @brief   Handle, valid until the @p disconnected() event.
   */
  ble_hci_handle_t          handle;
  /**
   * @brief   Address used by the peer.
   */
  ble_hci_address_t         peer;
  /**
   * @brief   Connection interval in units of 1.25 ms.
   */
  uint16_t                  interval;
  /**
   * @brief   Number of events that the peripheral can skip.
   */
  uint16_t                  latency;
  /**
   * @brief   Supervision timeout in units of 10 ms.
   */
  uint16_t                  timeout;
} ble_hci_connection_t;

/**
 * @brief   Events, implemented by the host.
 * @note    All the members of this version are mandatory. Pointers passed to
 *          an event are valid until it returns.
 */
typedef struct {
  /**
   * @brief   There is work for @p process().
   * @details Called at least once for anything that becomes ready after the
   *          last call of @p process() began, except for data that the host
   *          refused.
   * @note    Called from any context, interrupts and controller operations
   *          included, and with interrupts enabled or disabled. It must only
   *          signal the owner thread.
   */
  void (*wakeup)(void *arg);
  /**
   * @brief   A command ended.
   * @param[in] arg         argument passed to @p start()
   * @param[in] command     the command
   * @param[in] status      @p BLE_HCI_SUCCESS or an error code
   */
  void (*completed)(void *arg, ble_hci_command_t command, uint8_t status);
  /**
   * @brief   A connection is open, advertising has stopped.
   * @param[in] arg         argument passed to @p start()
   * @param[in] connection  the connection
   */
  void (*connected)(void *arg, const ble_hci_connection_t *connection);
  /**
   * @brief   A connection is closed.
   * @note    The transmit buffers it used are free, without @p sent() events.
   *          It comes after the last data of the connection.
   * @param[in] arg         argument passed to @p start()
   * @param[in] handle      connection, no longer valid
   * @param[in] reason      reason code
   */
  void (*disconnected)(void *arg, ble_hci_handle_t handle, uint8_t reason);
  /**
   * @brief   Data received.
   * @details If the host has no room it returns @p false. The controller then
   *          keeps the data, delivers no other event and offers the data
   *          again in the next call of @p process(), before anything else. The
   *          peer is held back when the buffers of the controller are full. An
   *          external controller must therefore be able to wait for its
   *          adapter, by the flow control of HCI or of the transport.
   * @note    The host must not wait for another event before it takes the
   *          data, that event would not come.
   * @param[in] arg         argument passed to @p start()
   * @param[in] handle      connection
   * @param[in] first       @p true if an L2CAP packet begins here, @p false
   *                        if the data continues the previous one
   * @param[in] data        received data
   * @param[in] size        size of the data
   * @return                The data state.
   * @retval true           if the host has taken the data.
   * @retval false          if the data must be offered again.
   */
  bool (*received)(void *arg, ble_hci_handle_t handle, bool first,
                   const uint8_t *data, size_t size);
  /**
   * @brief   Transmit buffers are free again.
   * @note    The controller is done with the data. This does not tell that the
   *          peer has received it.
   * @param[in] arg         argument passed to @p start()
   * @param[in] handle      connection
   * @param[in] count       number of buffers
   */
  void (*sent)(void *arg, ble_hci_handle_t handle, unsigned count);
  /**
   * @brief   The peer wants encryption, the controller needs the key.
   * @details The host answers with @p key_reply() or @p key_refuse(), now or
   *          later. The controller sends no data on this connection until
   *          then.
   * @param[in] arg         argument passed to @p start()
   * @param[in] handle      connection
   * @param[in] random      random number sent by the peer, 8 octets
   * @param[in] diversifier diversifier sent by the peer
   */
  void (*key_wanted)(void *arg, ble_hci_handle_t handle,
                     const uint8_t random[8], uint16_t diversifier);
  /**
   * @brief   The encryption of a connection changed.
   * @note    Also for a new key on a connection that is already encrypted.
   * @param[in] arg         argument passed to @p start()
   * @param[in] handle      connection
   * @param[in] status      @p BLE_HCI_SUCCESS or an error code
   * @param[in] enabled     @p true if the connection is now encrypted
   */
  void (*encryption)(void *arg, ble_hci_handle_t handle, uint8_t status,
                     bool enabled);
  /**
   * @brief   The controller has failed or has reset itself.
   * @details Connections, advertising and a pending command are gone without
   *          other events. Only @p stop() can be called now, then @p start()
   *          tries again.
   * @param[in] arg         argument passed to @p start()
   * @param[in] reason      reason code
   */
  void (*failed)(void *arg, uint8_t reason);
} ble_hci_events_t;

/**
 * @brief   Operations, implemented by a controller.
 * @note    All the members of this version are mandatory. A return value
 *          other than
 *          @p BLE_HCI_SUCCESS means that the operation was not accepted and
 *          has no effect. Buffers can be reused as soon as an operation
 *          returns.
 */
typedef struct {
  /**
   * @brief   Resets the controller and prepares it.
   * @details The properties of the controller are valid when the command has
   *          completed with success. After an error only @p stop() can be
   *          called.
   * @note    An adapter must discard everything that belongs to the time before
   *          this call, like the answer to a command that @p stop() cut off.
   * @param[in,out] ctrlp   controller, not started
   * @param[in] events      host events, must exist until @p stop() returns
   * @param[in] arg         argument for the events
   * @return                @p BLE_HCI_SUCCESS or an error code.
   */
  uint8_t (*start)(ble_hci_controller_t *ctrlp, const ble_hci_events_t *events,
                   void *arg);
  /**
   * @brief   Stops the controller, @p start() can be called again.
   * @details Connections, advertising and a pending command end without events.
   *          No event is delivered and @p wakeup() is not called after it
   *          returns.
   * @note    A radio in the same image is off when it returns. An external
   *          controller is only told to stop, its radio can be on a little
   *          longer.
   * @param[in,out] ctrlp   controller, in any state
   */
  void (*stop)(ble_hci_controller_t *ctrlp);
  /**
   * @brief   Delivers the pending events and does the deferred work.
   * @details It does not wait. A controller in the same image can use it for
   *          what is too slow for an interrupt, like encryption. The owner
   *          must therefore call it soon after @p wakeup(). A late call costs
   *          throughput, because the peer repeats what was not acknowledged. A
   *          very late one can end a connection, when a procedure of the link
   *          layer times out.
   * @param[in,out] ctrlp   controller, started
   */
  void (*process)(ble_hci_controller_t *ctrlp);
  /**
   * @brief   Starts advertising, until a connection or
   *          @p advertise_stop().
   * @param[in,out] ctrlp   controller, not advertising
   * @param[in] advertising parameters and data
   * @return                @p BLE_HCI_SUCCESS or an error code.
   */
  uint8_t (*advertise)(ble_hci_controller_t *ctrlp,
                       const ble_hci_advertising_t *advertising);
  /**
   * @brief   Stops advertising.
   * @note    A @p connected() event can still come before the command
   *          completes. It completes with success also when the controller was
   *          not advertising.
   * @param[in,out] ctrlp   controller
   * @return                @p BLE_HCI_SUCCESS or an error code.
   */
  uint8_t (*advertise_stop)(ble_hci_controller_t *ctrlp);
  /**
   * @brief   Sends data on a connection, using one transmit buffer.
   * @details The host counts the free buffers: @p acl_count after the start,
   *          one less for each accepted call, more with the @p sent() and
   *          @p disconnected() events.
   * @note    Data that must be protected can only be sent after the
   *          @p encryption() event. Data accepted before it can go out in
   *          clear, either before @p key_wanted() or, if the encryption does
   *          not start, after @p key_refuse().
   * @param[in,out] ctrlp   controller
   * @param[in] handle      connection
   * @param[in] first       @p true if an L2CAP packet begins here, @p false
   *                        if the data continues the previous one
   * @param[in] data        data to send, it is copied
   * @param[in] size        size of the data, from one to @p acl_size
   * @return                @p BLE_HCI_SUCCESS or an error code.
   * @retval BLE_HCI_DISALLOWED if there is no free buffer.
   */
  uint8_t (*send)(ble_hci_controller_t *ctrlp, ble_hci_handle_t handle,
                  bool first, const uint8_t *data, size_t size);
  /**
   * @brief   Answers @p key_wanted() with the key.
   * @param[in,out] ctrlp   controller
   * @param[in] handle      connection
   * @param[in] key         long term key, least significant octet first
   * @return                @p BLE_HCI_SUCCESS or an error code.
   */
  uint8_t (*key_reply)(ble_hci_controller_t *ctrlp, ble_hci_handle_t handle,
                       const uint8_t key[16]);
  /**
   * @brief   Answers @p key_wanted() without a key.
   * @param[in,out] ctrlp   controller
   * @param[in] handle      connection
   * @return                @p BLE_HCI_SUCCESS or an error code.
   */
  uint8_t (*key_refuse)(ble_hci_controller_t *ctrlp, ble_hci_handle_t handle);
  /**
   * @brief   Closes a connection.
   * @note    The command completes when the controller has taken the request.
   *          The connection exists until the @p disconnected() event, events
   *          for it can come before that.
   * @param[in,out] ctrlp   controller
   * @param[in] handle      connection
   * @param[in] reason      reason code for the peer, one that HCI allows here:
   *                        @p BLE_HCI_REMOTE_TERMINATED for a normal end,
   *                        @p BLE_HCI_AUTHENTICATION_FAILURE and a few more
   * @return                @p BLE_HCI_SUCCESS or an error code.
   */
  uint8_t (*disconnect)(ble_hci_controller_t *ctrlp, ble_hci_handle_t handle,
                        uint8_t reason);
} ble_hci_ops_t;

/**
 * @brief   Controller, the first member of each implementation's structure.
 */
struct ble_hci_controller {
  /**
   * @brief   Operations.
   */
  const ble_hci_ops_t       *ops;
  /**
   * @brief   Properties, read only for the host.
   */
  ble_hci_info_t            info;
};

#endif /* BLE_HCI_H */

/** @} */
