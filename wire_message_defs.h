/*
==================================================================================================
Floating and spinning earth globe
---------------------------------
Copyright 2019, 2026 Herwig Taveirne

Program written and tested for classic (8-bit) Arduino Nano.

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <http://www.gnu.org/licenses/>.

See GitHub for more information and documentation: https://github.com/Herwig9820/spinning_globe

A complete description of this project can be found here:
https://www.instructables.com/Floating-and-Spinning-Earth-Globe/

===============================================================================================
Spinning globe extension: using the Wire interface to exchange messages with an Arduino nano esp32.
---------------------------------------------------------------------------------------------------
An Arduino nano esp32, acting as a bridge, will control the spinning globe (changing settings, checking states)
over WiFi, e.g. using MQTT.

Note that, if the program is compiled with this option enabled, hardware buttons and LCD (connector SV2)...
...will be inoperable (switches are still functioning). USB terminal is not used except for a welcome message.

===============================================================================================
*/


/*
===============================================================================
I2C MASTER–SLAVE APPLICATION MESSAGES
===============================================================================

Scope
-----
This file defines the APPLICATION layer on top of the wire transport
(wire_transport_protocol.h): message types, actions and payload structures
exchanged between the wire master (classic nano) and the wire slave (nano ESP32).

The transport delivers these messages without interpreting them. Everything
about their meaning is defined here.

-------------------------------------------------------------------------------

Message Type Ranges
-------------------
Message type ranges are frozen and MUST NOT overlap.
See the MsgType enum below for individual message types.

0x00 – 0x1F : Reserved for transport control (wire_transport_protocol.h)
0x20 – 0x3F : Master → Slave application messages (b2 clear; M_*)
0x40 – 0x5F : not used
0x60 – 0x7F : Slave → Master application replies (b2 set; S_*)
0x80 – 0xFE : not used
0xFF        : MSG_ERROR (reserved placeholder)

-------------------------------------------------------------------------------

Payloads
--------
• The payload size N is FIXED per message type (0 for messages without payload).
• Payload structures are packed, so their layout is identical on AVR and ESP32.
• Master → slave payloads must fit MASTER_PAYLOAD_MAX, slave → master payloads
  must fit SLAVE_PAYLOAD_MAX (checked by static_asserts below).
• Naming: '_m_' = data flows from wire master to wire slave,
          '_s_' = data flows from wire slave to wire master.

-------------------------------------------------------------------------------

Request / Reply
---------------
• Every master message is answered by exactly ONE slave reply (lockstep, see transport).
• For a given master message type, the expected reply type and length are known in advance.
• Most master messages are answered with S_MSG_ACK. A *_REQ message is answered with
  the corresponding S_*_SET message carrying the requested data.

-------------------------------------------------------------------------------

Slave-Initiated Data
--------------------
The slave never transmits on its own. If it has data or a request for the master:
• If it fits, it is carried in the payload of the next reply (I2C_s_ack:
  'action' and 'requestMasterMsgType').
• Otherwise the reply advertises the REQUIRED master message type
  (requestMasterMsgType, typically a *_REQ type), and the master explicitly
  requests that data in the next transaction.

-------------------------------------------------------------------------------

Compatibility Rules
-------------------
These rules are NOT covered by WIRE_TRANSPORT_PROTOCOL_VERSION: application
changes do not bump the transport version, and are not detected by the resync
handshake.

• Message type ids and payload layouts are append-only:
  never change the id or the payload layout of an existing message type.
  A changed layout gets a NEW message type id.
• The receiving application SHALL drop a message with an unknown message type,
  or with a payload size that does not match the size expected for its type.
• Build wire master and wire slave from the same version of this file.

===============================================================================
*/

#ifndef FG_WIRE_MESSAGE_DEFS_h
#define FG_WIRE_MESSAGE_DEFS_h

/*
===============================================================================
Declarations common to the wire master (classic nano) and wire slave (nano ESP32)
===============================================================================
*/

#include <stdint.h> 
#include "wire_transport_protocol.h"

enum MsgType : uint8_t {

    // 0x00 - 0x1f RESERVED for CONTROL SIGNALS and CONTROL MESSAGES between master and slave libraries


    // ========== 0x20–0x3F: master → slave (bit b2 clear) APPLICATION MESSAGES ==========

    M_MSG_NONE = 0x20,
    M_MSG_PING = 0x22,                  // no payload, but expects ack msg back

    // message types to send globe status data to slave. Slave reply: ACK message type
    M_MSG_GREENWICH = 0x23,             // globe Greenwich meridian passes hall detector
    M_MSG_STATUS = 0x24,                // globe status changes
    M_MSG_TELEMETRY = 0x25,             // heatsink temp., magnet duty cycle, ...
    M_MSG_TELEMETRY_EXTRA = 0x26,       // number of minutes the globe is floating

    // message types to send master comm stats to slave. Slave reply: ACK message type
    M_MSG_SEND_STATS = 0x28,            // wire transport send stats
    M_MSG_RECEIVE_STATS = 0x29,         // wire transport receive stats 

    // message types to send current master settings to slave. Slave reply: ACK message type
    M_MSG_GLOBE_SETTINGS = 0x2C,        // rotation time, ...
    M_MSG_PID_SETTINGS = 0x2D,          // PID controller gain, time constants
    M_MSG_VERT_POS_SETPOINT = 0x2E,     // PID setpoint (vertical position)
    M_MSG_COIL_PHASE_ADJUST = 0x2F,     // globe rotation controller: phase adjust between coils magnetic field and globe Greenwich meridian

    // master requests slave to send data. Slave reply: message types with the requested slave data
    M_MSG_GLOBE_SETTINGS_REQ = 0x30,    // master requests globe settings as maintained / known by slave
    M_MSG_PID_SETTINGS_REQ = 0x31,      // master requests PID settings as maintained / known by slave
    M_MSG_VERT_POS_SETPOINT_REQ = 0x32, // master requests vertical position setpoint as maintained / known by slave
    M_MSG_COIL_PHASE_ADJUST_REQ = 0x33, // master requests coil phase adjustment as maintained / known by slave

    // ========== 0x40–0x5F: not used ==========


    // ========== 0x60–0x7F: slave → master  (bit b2 set) ==========

    S_MSG_NONE = 0x60,

    // most messages types sent by the master simply require a reply msg type acknowledging that the message was received.
    S_MSG_ACK = 0x62,

    // the following slave messages types are only sent in response to specific master message types
    S_MSG_GLOBE_SETTINGS_SET = 0x70,    // sending globe settings to master:             response to msg type M_MSG_GLOBE_SETTINGS_REQ
    S_MSG_PID_SETTINGS_SET = 0x71,      // sending PID settings to master:               response to msg type M_MSG_PID_SETTINGS_REQ 
    S_MSG_VERT_POS_SETPOINT_SET = 0x72, // sending vertical position setpoint to master: response to msg type M_MSG_VERT_POS_SETPOINT_REQ
    S_MSG_COIL_PHASE_ADJUST_SET = 0x73, // sending coil phase adjustment to master:      response to msg type M_MSG_COIL_PHASE_ADJUST_REQ  


    // ========== 0x80–0xFE: not used ==========


    // ========== 0xFF: reserved placeholder ==========

    MSG_ERROR = 0xFF
};


enum Action :uint8_t {
    M_ACTION_NONE,
    M_ACTION_START_RING,
    M_ACTION_STOP_RING,                         // or stop alarm
    M_ACTION_START_ALARM,                       // alarm can also be stopped by action 'M_ACTION_STOP_RING'
    M_ACTION_HEARTBEAT                          // no payload
};


// ========== I2C message payloads: common messages exchanged between master and slave; in two directions ==========

struct __attribute__((packed)) I2C_globeSettings {
    uint8_t rotationPeriodIndex;                // index into array with defined rotation periods 
    uint8_t ledEffect;                          // led effect number
    uint8_t ledCycleSpeed;                      // led effect speed number
    uint8_t slaveHasData{ 0 };                  // slave=>master only: the slave data the master requested is available
};

struct __attribute__((packed)) I2C_PIDsettings {
    uint8_t gainAdjustSteps;                    // 0 (minimum) to settingSteps (maximum)
    uint8_t intTimeCstAdjustSteps;
    uint8_t difTimeCstAdjustSteps;
    uint8_t slaveHasData{ 0 };                  // slave=>master only: the slave data the master requested is available
};

struct __attribute__((packed)) I2C_vertPosSetpoint {
    uint8_t vertPosIndex;                       // index into array with vert. positions (in mV)
    uint8_t slaveHasData{ 0 };                  // slave=>master only: the slave data the master requested is available
};

struct __attribute__((packed)) I2C_coilPhaseAdjust {
    uint8_t coilPhaseAdjust;                    // coil phase in 2-degrees increments (0: 0 degrees, 89: 178 degrees, 90: -180 degrees, 179: -2 degrees   
    uint8_t slaveHasData{ 0 };                  // slave=>master only: the slave data the master requested is available
};

struct __attribute__((packed)) I2C_buttonStates {
    uint8_t buttonStates;
    uint8_t slaveHasData{ 0 };
};


// ========== I2C message payloads: messages from master to slave ==========

struct __attribute__((packed)) I2C_m_status {
    uint8_t status;
    uint8_t stateFlags;
};

struct __attribute__((packed)) I2C_m_greenwich {
    uint32_t actualRotationTime;
    int32_t globeSlip_time;                         // positive: coil slips, negative: globe ahead of coil rotation 
    float globeSlip_degrees;                        // positive: coil slips, negative: globe ahead of coil rotation
    uint8_t status;
};

struct __attribute__((packed)) I2C_m_telemetry {
    int32_t tempSmooth;
    float magnetOnCyclesSmooth;
    float ISRdurationSmooth;
    float idleLoopMicrosSmooth;
    float errSignalMagnitudeSmooth;
    int32_t realTTTintegrationTerm;
};

struct __attribute__((packed)) I2C_m_telemetry_extra {
    float secondsFloating;
    uint8_t eventsMissed{ 0 };                      // keeps track of globe events missed (not used at this stage)    
    uint8_t currentMaxEventsPending{ 0 };           // No of ISR events currently logged for processing in main loop 
    uint16_t largestEventBufferBytesUsed{ 0 };      // No of ISR events logged for processing in main loop: all-time max
    uint16_t unusedRAMsincePowerOn{ 0 };            // maintained in .noinit segment
    uint8_t resetCountSincePowerOn{ 0 };            // maintained in .noinit segment
};

static_assert(sizeof(I2C_m_status) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");
static_assert(sizeof(I2C_m_greenwich) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");
static_assert(sizeof(I2C_m_telemetry) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");
static_assert(sizeof(I2C_m_telemetry_extra) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");


// ensure consistency between master and slave
using I2C_m_globeSettings = I2C_globeSettings;      // '_m_': data flows from wire master to wire slave 
using I2C_m_PIDsettings = I2C_PIDsettings;
using I2C_m_coilPhaseAdjust = I2C_coilPhaseAdjust;
using I2C_m_vertPosSetpoint = I2C_vertPosSetpoint;
using I2C_m_buttonStates = I2C_buttonStates;

static_assert(sizeof(I2C_m_globeSettings) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");
static_assert(sizeof(I2C_m_PIDsettings) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");
static_assert(sizeof(I2C_m_coilPhaseAdjust) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");
static_assert(sizeof(I2C_m_vertPosSetpoint) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");
static_assert(sizeof(I2C_m_buttonStates) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");


// ========== I2C message payloads: diagnostic messages from master to slave ==========

// transport level counters
struct __attribute__((packed))  I2C_m_masterSendStats {
    uint32_t I_stats_tx_sent = 0;                   // info: counts     
    uint32_t W_stats_tx_retrying = 0;               // warning: count 
    uint32_t E_stats_tx_wireXmitError = 0;
    uint32_t E_stats_tx_full = 0;                   // errors: counts

    void inline zeroMembers() { I_stats_tx_sent = W_stats_tx_retrying = E_stats_tx_wireXmitError = E_stats_tx_full = 0; }
};

struct __attribute__((packed))  I2C_m_masterReceiveStats {
    uint32_t I_stats_rx_received = 0;
    uint32_t E_stats_rx_checksum = 0;
    uint32_t E_stats_rx_timeOut = 0;
    uint32_t E_stats_rx_typeMismatch = 0;
    uint32_t E_stats_rx_seqMismatch = 0;
    uint32_t E_stats_rx_full = 0;

    void inline zeroMembers() { I_stats_rx_received = E_stats_rx_checksum = E_stats_rx_timeOut = E_stats_rx_seqMismatch = E_stats_rx_typeMismatch = E_stats_rx_full = 0; }
};

static_assert(sizeof(I2C_m_masterSendStats) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");
static_assert(sizeof(I2C_m_masterReceiveStats) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");


// ========== I2C message payloads: messages from slave to master ==========

struct __attribute__((packed)) I2C_s_ack {
    uint8_t ack{ 0x00 };                            // this byte currently not used 
    // the slave can request the master to SEND a specific message type to the slave. This can be used if the slave HAS INFO to share 
    // with the master, or it REQUESTS the master to send specific info
    Action action{ M_ACTION_NONE };                 // action for master
    MsgType requestMasterMsgType{ M_MSG_NONE };     // slave requests master to send message type
};

// ensure consistency between master and slave
using I2C_s_globeSettings_set = I2C_globeSettings;  // '_s_': data flows from wire slave to wire master 
using I2C_s_PIDsettings_set = I2C_PIDsettings;
using I2C_s_coilPhaseAdjust_set = I2C_coilPhaseAdjust;
using I2C_s_vertPosSetpoint_set = I2C_vertPosSetpoint;
using I2C_s_buttonStates_set = I2C_buttonStates;

static_assert(sizeof(I2C_s_ack) <= SLAVE_PAYLOAD_MAX, "raise SLAVE_PAYLOAD_MAX");
static_assert(sizeof(I2C_s_globeSettings_set) <= SLAVE_PAYLOAD_MAX, "raise SLAVE_PAYLOAD_MAX");
static_assert(sizeof(I2C_s_PIDsettings_set) <= SLAVE_PAYLOAD_MAX, "raise SLAVE_PAYLOAD_MAX");
static_assert(sizeof(I2C_s_coilPhaseAdjust_set) <= SLAVE_PAYLOAD_MAX, "raise SLAVE_PAYLOAD_MAX");
static_assert(sizeof(I2C_s_vertPosSetpoint_set) <= SLAVE_PAYLOAD_MAX, "raise SLAVE_PAYLOAD_MAX");
static_assert(sizeof(I2C_s_buttonStates_set) <= SLAVE_PAYLOAD_MAX, "raise SLAVE_PAYLOAD_MAX");


/* ========== END OF COMMON SECTION BETWEEN WIRE MASTER AND WIRE SLAVE ========== */

#endif