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
I2C MASTER–SLAVE TRANSPORT CONTRACT (Lockstep, Robust, Minimal)
===============================================================================

Scope
-----
This file defines the TRANSPORT layer between an I2C master and a single I2C
slave: frame layout, lockstep exchange, control bytes, resynchronization and
the transport protocol version. It is intentionally simple, deterministic,
and suitable for small MCUs (AVR, ESP32).

The transport carries application messages without interpreting them: it only
looks at the frame header, the payload length and the CRC. Application
message types, actions and payload structures are defined in
wire_message_defs.h, which builds on this file.

Core Principle
--------------
WIRE PROTOCOL: STRICT LOCKSTEP REQUEST–RESPONSE.
Master application interface: buffered, jitter-tolerant

• At most ONE outstanding master request (sent from master tx queue) exists at any time.
• Each master request results in EXACTLY ONE slave reply (received in master rx queue).
• The master MUST receive (or timeout) the reply before sending the next request.
• The slave NEVER sends unsolicited data.

This guarantees:
• No queue buildup
• No message reordering
• No buffer overwrite
• No flow-control ambiguity

-------------------------------------------------------------------------------

Frame Structure
---------------
All messages (except one-byte control signals) have a 4-byte header:
    byte
    ----
    [0]     Message Type (uint8_t)
    [1]     Payload Length N (uint8_t)
    [2]     message sequence number (resync messages: transport protocol version)
    [3]     reserved (MSG_PARAM_NONE)

The header is followed by
    [...]   N payload bytes (N >= 0; N <= MASTER_PAYLOAD_MAX or SLAVE_PAYLOAD_MAX)
    [4+N]   CRC-8 (polynomial 0x07, start value 0x00) over all previous bytes (header + payload)

One-byte control signals (POLL, APP_LAYER_DOWN, WAIT_SYNC, BUSY, READY) have no header and no CRC.

-------------------------------------------------------------------------------

Message Type Space
------------------
0x00 – 0x1F : Reserved for transport control signals and control messages (WireTransport, this file)
0x20 – 0xFF : Available to application message types (MsgType, wire_message_defs.h)

The transport never interprets a message type outside the control range.

-------------------------------------------------------------------------------

Master Responsibilities
-----------------------
1. The master MAY enqueue outgoing messages locally (optional).
2. The master SHALL send a new message ONLY when:
       - No previous message is outstanding
       - OR the previous transaction ended with a terminal error
3. If a reply is expected:
       - Wait at least MIN_CYCLE_TIME
       - Poll the slave using M_CTRL_POLL
       - On S_CTRL_READY, read exactly ONE reply message
4. The master SHALL enforce:
       - Minimum cycle time
       - Maximum receive timeout
       - Retry limits on transmit errors
5. A message is removed from the TX buffer ONLY AFTER:
       - The message was successfully sent
       - OR retries/timeouts are exhausted

-------------------------------------------------------------------------------

Slave Responsibilities
----------------------
1. The slave SHALL process at most ONE request at a time.
2. Upon receiving a master message:
       - Validate frame length and CRC
       - Hand the message to the slave application, which prepares exactly ONE reply
3. While the slave application layer is not yet running:
       - Respond to POLL with S_CTRL_APP_LAYER_DOWN
4. Until the reply is ready:
       - Respond to POLL with S_CTRL_BUSY
5. When the reply is ready:
       - Respond to POLL with S_CTRL_READY
       - Send the reply ONCE upon request
6. After sending the reply:
       - Return to idle state
       - Await next master request

The slave MUST NOT:
• Send unsolicited messages
• Queue multiple outgoing replies
• Overwrite a reply before it is sent

-------------------------------------------------------------------------------

Buffers and Concurrency
-----------------------
• Wire slave: effective queue depth is THREE (4-slot SPSC buffers).
• No simultaneous read/write occurs on the same buffer.
• This design remains SPSC by construction.
• Memory barriers are used only at publish/consume boundaries.

-------------------------------------------------------------------------------

Error Handling (transport level)
--------------------------------
• CRC error → message dropped, no reply published
• Frame length / payload length byte mismatch → message dropped
• Expected reply message type mismatch (master) → message dropped
• Sequence number mismatch (master) → message resync cycle
• Timeout → transaction aborted
• Errors are TERMINAL for the current transaction
• Recovery is always initiated by the master

Checks on the CONTENT of a message (unknown message type, payload size per type)
belong to the application layer: see wire_message_defs.h.

-------------------------------------------------------------------------------

Message Resynchronization
-------------------------
Message transmission over the wire is strictly lockstep.
The wire protocol contains a message resynchronization mechanism to correct a message desync situation: if for whatever reason
a reply message is not received in time by the master, the master will time out. If the delayed reply is received after the master
sent out its next message, this will trigger a message resync cycle.

A message resync cycle is always initiated by the master (see ResyncReason for the triggers).

To detect wire message desync, the master will include an incremental sequence number as part of every message header.
The slave will then copy that sequence number in the message header of its reply.
Desync is then detected by comparing the sent and received sequence number.

-------------------------------------------------------------------------------

Transport Protocol Version
--------------------------
WIRE_TRANSPORT_PROTOCOL_VERSION covers this file ONLY: frame layout, control bytes,
lockstep rules and the resync handshake. Wire master and slave MUST be flashed with
the same transport protocol version (no backward compatibility).

The version is exchanged in every resync handshake (byte [2] of M_CTRL_MSG_RESYNC and
S_CTRL_MSG_RESYNC). On a mismatch the slave keeps answering polls with S_CTRL_WAIT_SYNC
and the link stays down.

Bump the version when anything in this file changes the bytes on the wire.
Adding or changing APPLICATION message types does NOT bump it: see the compatibility
rules in wire_message_defs.h.

-------------------------------------------------------------------------------

Design Intent
-------------
This protocol favors:
• Determinism over throughput
• Explicit control over implicit buffering
• Simplicity over speculative optimization

This contract is NOT intended to support:
• Multiple outstanding transactions
• Broadcast or multi-slave arbitration
• Automatic retransmission of application-level data

===============================================================================
Global transport invariants (master + slave)
===============================================================================
Strict lockstep on the wire
- At most one application-level request is in flight at any time.
- A new request SHALL NOT be sent until the previous request has completed with:
    - a valid reply, or
    - a terminal error (timeout or retry exhaustion).

One request -> at most one reply
- The slave produces at most one reply per valid master request.
- Replies are never unsolicited.
- Message resync logic will correct message desync

Slave speaks only when asked
- The slave transmits data only during a master-initiated read (onRequest()).

===============================================================================
*/

#ifndef FG_WIRE_TRANSPORT_PROTOCOL_h
#define FG_WIRE_TRANSPORT_PROTOCOL_h

/*
===============================================================================
Declarations common to the wire master (classic nano) and wire slave (nano ESP32)
===============================================================================
*/

#include <stdint.h> 

// transport level only (framing, ctrl bytes, handshake); master and slave must match
// version 2: switched from xor sum to crc8 check
constexpr uint8_t WIRE_TRANSPORT_PROTOCOL_VERSION = 2;         

// Packet (message) sizing 
static constexpr uint8_t HEADER_SIZE = 4;               // message type, message size, message sequence number, spare
static constexpr uint8_t MASTER_PAYLOAD_MAX = 24;       // max. master payload size
static constexpr uint8_t SLAVE_PAYLOAD_MAX = 4;         // max. slave payload sizes in bytes 

static_assert(HEADER_SIZE + MASTER_PAYLOAD_MAX + 1 <= 32, "frame exceeds Wire BUFFER_LENGTH");
static_assert(HEADER_SIZE + SLAVE_PAYLOAD_MAX + 1 <= 32, "frame exceeds Wire BUFFER_LENGTH");


// ---- transport layer: frame layout ----
namespace WireFrame {
    constexpr uint8_t OFFSET_MSG_TYPE = 0;
    constexpr uint8_t OFFSET_PAYLOAD_SIZE = 1;
    constexpr uint8_t OFFSET_SEQ_NUM = 2;
    constexpr uint8_t OFFSET_MSG_PARAM = 3;
    // CRC-8 of bytes [0 .. HEADER_SIZE + payloadSize - 1] (see wireCrc8OfBuffer), stored at index: HEADER_SIZE + payloadSize
}

constexpr uint8_t MSG_PARAM_NONE = 0x00;                  // default value to put in reserved but currently unused message frame header byte


// 0x00 - 0x1f RESERVED for CONTROL SIGNALS between master and slave libraries
// control signals are either 1-BYTE MESSAGES or standard 4-byte wire message frame headers with a CRC (no payload)

namespace WireTransport {
    enum : uint8_t {
        NONE = 0x00,
        M_CTRL_POLL,                        // one-byte master message: "is a slave reply ready to be sent" ?

        // slave reply: one-byte message; ONLY allowed in response to the master polling the slave

        // S_CTRL_WAIT_SYNC is sent ONLY if the slave encounters a version mismatch OR the slave was not yet able to check the master wire version
        // (1) slave resets: master wire version is unknown
        // (2) slave received a M_CTRL_MSG_RESYNC message and detects a version mismatch
        // BUT between every reception of a M_CTRL_MSG_RESYNC message and subsequent transmission of an S_CTRL_MSG_RESYNC message, 
        // slave sends S_CTRL_BUSY in answer to M_CTRL_POLL messages
        S_CTRL_APP_LAYER_DOWN,              // slave has not yet reached end of setup()
        S_CTRL_WAIT_SYNC,                   // slave informs master it is waiting for an M_CTRL_MSG_RESYNC message
        S_CTRL_BUSY,                        // slave reply is not yet ready
        S_CTRL_READY,                       // slave reply is ready

        // control MESSAGES (wire frame header, CRC, no payload): compare master and slave wire versions and resync master and slave messages (lockstep send / receive)  
        M_CTRL_MSG_RESYNC = 0x10,           // message sent after reset or lockstep sync error, carries master wire version; no payload
        S_CTRL_MSG_RESYNC,                  // reply to master resync message 
    };
}

namespace ResyncReason {
    enum : uint8_t {
        // The master starts a handshake on any of :
        RR_MASTER_RESET = 0x00,        // master was reset
        RR_SEQ_MISMATCH,               // a sequence number mismatch                          (TransportMaster::sendAndReceiveMessage(): state == MasterState::MS_RECEIVE)
        RR_SUPERVISOR_TIMEOUT,         // no sign of life from the slave within the timeout   (TransportMaster::sendAndReceiveMessage()): beginning)
        RR_SLAVE_REQUESTS_RESYNC       // S_CTRL_WAIT_SYNC byte received in answer to a poll  (TransportMaster::sendAndReceiveMessage(): state == MasterState::MS_POLL_UNTIL_SLAVE_READY)
    };
}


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
    uint32_t E_stats_rx_typeOrLength = 0;
    uint32_t E_stats_rx_seqMismatch = 0;
    uint32_t E_stats_rx_full = 0;

    void inline zeroMembers() { I_stats_rx_received = E_stats_rx_checksum = E_stats_rx_timeOut = E_stats_rx_seqMismatch = E_stats_rx_typeOrLength = E_stats_rx_full = 0; }
};

static_assert(sizeof(I2C_m_masterSendStats) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");
static_assert(sizeof(I2C_m_masterReceiveStats) <= MASTER_PAYLOAD_MAX, "raise MASTER_PAYLOAD_MAX");


// Start value of every CRC calculation
constexpr uint8_t WIRE_CRC8_START_VALUE = 0x00;

// Adds one byte to a running CRC and returns the new CRC. The CRC math lives only here.
inline uint8_t wireCrc8AddByte(uint8_t runningCrc, uint8_t byteToAdd) {
    runningCrc ^= byteToAdd;
    for (uint8_t bit = 0; bit < 8; ++bit) {
        runningCrc = (runningCrc & 0x80) ? (uint8_t)((runningCrc << 1) ^ 0x07) : (uint8_t)(runningCrc << 1);
    }
    return runningCrc;
}

// Calculates the CRC of a whole buffer in one call
inline uint8_t wireCrc8OfBuffer(const volatile uint8_t* buffer, uint8_t length) {
    uint8_t crc = WIRE_CRC8_START_VALUE;
    for (uint8_t i = 0; i < length; ++i) {
        crc = wireCrc8AddByte(crc, buffer[i]);
    }
    return crc;
}

#endif