#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * Binary mode of the USB CDC console (smol_bin.c), for host tools. The console command "binary" starts it.
 * In binary mode, stdio does not use USB or the UART: all printf output goes to a log ring, which is off by default (BIN_MSG_LOG_ENABLE turns it on).
 * The host gets the log in BIN_MSG_LOG messages. The UART console has no input and no output until binary mode stops.
 * Binary mode stops after BIN_MSG_TEXT_MODE, or when the host closes the port (DTR off).
 *
 * Block (the same frame as Klipper): [len][seq][content ...][crc high][crc low][0x7E]
 *   len: number of bytes of the block, 5..64 (one full-speed USB packet).
 *   seq: 0x10 | (sequence number & 0x0f). A host block has the host sequence number.
 *        A device block has the next sequence number that the device expects (the ack). The first expected number is 0.
 *        The device ignores a host block with a different number, and sends an empty block (an ack with the expected number).
 *   crc: Klipper crc16_ccitt (init 0xffff) of len, seq and content.
 * Content: zero or more messages. A message is its id, then its arguments. Each value is a varint:
 *   unsigned: LEB128 (7 bits per byte, low bits first, bit 7 set if more bytes follow), signed: zigzag, then LEB128.
 *   All message ids are unsigned, all arguments are signed (64 bits), except a byte string: an unsigned length, then the bytes.
 * The device sends one reply block for each valid host block (the replies of all its messages, more blocks if they do not fit).
 */

#define SMOL_BIN_VERSION (2)

#define SMOL_BIN_BLOCK_MIN (5u)
#define SMOL_BIN_BLOCK_MAX (64u)
#define SMOL_BIN_SYNC (0x7eu)
#define SMOL_BIN_SEQ_DEST (0x10u)
#define SMOL_BIN_SEQ_MASK (0x0fu)

// host to device. The reply id is the message id | 0x80.
#define BIN_MSG_IDENTIFY (0x01u)           // -> version, pulse support (0/1), log on (0/1)
#define BIN_MSG_LOG_ENABLE (0x02u)         // on (0/1) -> on, bytes dropped since binary mode started
#define BIN_MSG_USB_SYNC (0x03u)           // host frame number -> ok (0/1), bus time now (ns)
#define BIN_MSG_GET_TIME (0x04u)           // -> OUT packet count, SOF frame of the last OUT packet, bus time of its arrival (ns), bus time now (ns), synced (0/1)
#define BIN_MSG_PULSE_AT (0x05u)           // bus time (ns) -> ok (0/1), bus time now (ns)
#define BIN_MSG_PULSE_AT_STATUS (0x06u)    // -> state, bus time (ns), ISR start to edge (ns), edge latency (cycles), pair (cycles), pulses since boot
#define BIN_MSG_TEXT_MODE (0x07u)          // -> (no arguments), then the device stops binary mode
#define BIN_MSG_SOF_LOG_START (0x08u)      // start bus frame, count -> ok (0/1), capacity
#define BIN_MSG_SOF_LOG_INFO (0x09u)       // -> state, count, first bus frame, first TIMER1 x8 low 32 bits, saturated entries
#define BIN_MSG_SOF_LOG_GET (0x0au)        // index -> index, number n (0..8), then 8 pairs: frame step, deviation (0.83 ns units). Pairs after n are 0.
// motion queue (smol_motion.h). Positions nrev from the motion origin, velocity nrev/s, acceleration nrev/s^2, jerk nrev/s^3, times bus ns.
#define BIN_MSG_MOT_ENABLE (0x0bu)         // on (1: enable or clear a fault, new origin; 0: disable) -> result (smol_mot_err_t), state
#define BIN_MSG_MOT_PUSH (0x0cu)           // start (bus ns, -1: at the end of the queue), duration (ns), end p, v, a, j -> result (smol_mot_err_t), queued, free
#define BIN_MSG_MOT_STATUS (0x0du)         // -> state, fault, queued, done, pushed, bus time now, end time of the queue, reference (nrev), following error (1/1000 counts), log count
#define BIN_MSG_MOT_ABORT (0x0eu)          // -> state: brake now, fault ABORT
#define BIN_MSG_MOT_LOG_GET (0x0fu)        // index -> index, n (0..2), then 2 samples: bus time low 32 bits (ns), reference (nrev), error (1/1000 counts), i_q (uA). Samples after n are 0.
#define BIN_MSG_MOT_SET (0x10u)            // setting (smol_mot_set_t), value (nrev/s^k, loops; -1: no change) -> ok (0/1), value
#define BIN_MSG_REPLY (0x80u)
// device to host, not a reply
#define BIN_MSG_HELLO (0xc0u)              // version: binary mode started
#define BIN_MSG_LOG (0xc1u)                // byte string: log output (when the log is on)
#define BIN_MSG_ERROR (0xc2u)              // error code, message id
#define BIN_ERR_UNKNOWN_MSG (1)
#define BIN_ERR_BAD_ARGS (2)

// start binary mode (console command "binary"). Returns false if USB is not connected.
bool smol_bin_enter(void);
bool smol_bin_is_on(void);
// core 0 main loop: read and process the host blocks, send the log
void smol_bin_run(void);
