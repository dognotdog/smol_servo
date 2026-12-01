#include "smol_bin.h"

#include "smol_usb_time.h"
#include "smol_motion.h"
#include "smol_servo_parameters.h"
#include "pico_debug.h"

#include "pico/stdio.h"
#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"
#if LIB_PICO_STDIO_UART
#include "pico/stdio_uart.h"
#endif
#include "hardware/sync.h"

#include <inttypes.h>
#include <string.h>

#define LOG_RING (4096u)
#define LOG_BLOCKS_PER_RUN (4u)
#define RX_READS_PER_RUN (8u)
#define VARINT_MAX (10u)
#define TX_BUF (256u)

static bool _on;
static volatile bool _log_on;
static uint8_t _seq_rx;  // the next host sequence number that the device expects
static uint8_t _rx[SMOL_BIN_BLOCK_MAX];
static uint32_t _rx_len;
static bool _rx_discard;  // after an error: drop bytes until the next sync byte
static bool _exit_pending;
static uint32_t _stat_blocks, _stat_crc, _stat_seq, _stat_framing;
// reply blocks of one run, sent in one write: each write is one short USB packet, and the host gets approx. one short packet per frame
static uint8_t _tx[TX_BUF];
static uint32_t _tx_n;

// ---- log ring: a stdio driver, enabled in binary mode instead of stdio_usb

static char _ring[LOG_RING];
static volatile uint32_t _ring_w, _ring_r;
static volatile uint32_t _ring_drop;

static void _log_out_chars(const char* buf, int len) {
	if (!_log_on)
		return;
	// printf can come from an ISR on core 0: interrupts off for the index update
	uint32_t save = save_and_disable_interrupts();
	uint32_t w = _ring_w;
	for (int i = 0; i < len; ++i) {
		if ((w - _ring_r) >= LOG_RING) {
			_ring_drop += (uint32_t)(len - i);
			break;
		}
		_ring[w % LOG_RING] = buf[i];
		w += 1u;
	}
	_ring_w = w;
	restore_interrupts(save);
}

static stdio_driver_t _log_drv = {
	.out_chars = _log_out_chars,
};

// ---- varints

static uint32_t _put_u(uint8_t* p, uint64_t v) {
	uint32_t n = 0;
	do {
		uint8_t c = (uint8_t)(v & 0x7fu);
		v >>= 7;
		if (v)
			c |= 0x80u;
		p[n++] = c;
	} while (v);
	return n;
}

static uint32_t _put_s(uint8_t* p, int64_t v) {
	return _put_u(p, ((uint64_t)v << 1) ^ (uint64_t)(v >> 63));
}

static bool _get_u(const uint8_t** p, const uint8_t* end, uint64_t* v) {
	uint64_t r = 0;
	for (uint32_t shift = 0; (*p < end) && (shift < 64u); shift += 7u) {
		uint8_t c = *(*p)++;
		r |= (uint64_t)(c & 0x7fu) << shift;
		if (!(c & 0x80u)) {
			*v = r;
			return true;
		}
	}
	return false;
}

static bool _get_s(const uint8_t** p, const uint8_t* end, int64_t* v) {
	uint64_t u;
	if (!_get_u(p, end, &u))
		return false;
	*v = (int64_t)(u >> 1) ^ -(int64_t)(u & 1u);
	return true;
}

// ---- blocks

// Klipper crc16_ccitt
static uint16_t _crc16(const uint8_t* buf, uint32_t len) {
	uint16_t crc = 0xffffu;
	while (len--) {
		uint8_t data = *buf++;
		data ^= (uint8_t)(crc & 0xffu);
		data ^= (uint8_t)(data << 4);
		crc = (uint16_t)((((uint16_t)data << 8) | (crc >> 8)) ^ (uint8_t)(data >> 4) ^ ((uint16_t)data << 3));
	}
	return crc;
}

typedef struct {
	uint8_t b[SMOL_BIN_BLOCK_MAX];
	uint32_t n;  // bytes of len, seq and content
} _blk_t;

static void _blk_start(_blk_t* k) {
	k->n = 2;
}

static void _tx_flush(void) {
	if (_tx_n > 0u)
		stdio_usb.out_chars((const char*)_tx, (int)_tx_n);
	_tx_n = 0;
}

static void _blk_send(_blk_t* k) {
	k->b[0] = (uint8_t)(k->n + 3u);
	k->b[1] = (uint8_t)(SMOL_BIN_SEQ_DEST | (_seq_rx & SMOL_BIN_SEQ_MASK));
	uint16_t crc = _crc16(k->b, k->n);
	k->b[k->n] = (uint8_t)(crc >> 8);
	k->b[k->n + 1u] = (uint8_t)crc;
	k->b[k->n + 2u] = SMOL_BIN_SYNC;
	if (_tx_n + k->n + 3u > TX_BUF)
		_tx_flush();
	memcpy(&_tx[_tx_n], k->b, k->n + 3u);
	_tx_n += k->n + 3u;
	_blk_start(k);
}

// add a message, send the block first if the message does not fit
static void _blk_add(_blk_t* k, const uint8_t* msg, uint32_t len) {
	if (k->n + len + 3u > SMOL_BIN_BLOCK_MAX)
		_blk_send(k);
	memcpy(&k->b[k->n], msg, len);
	k->n += len;
}

// a message with signed arguments
static void _msg(_blk_t* k, uint32_t id, uint32_t argc, const int64_t* args) {
	uint8_t m[SMOL_BIN_BLOCK_MAX - 5u];
	uint32_t n = _put_u(m, id);
	for (uint32_t i = 0; i < argc; ++i) {
		if (n + VARINT_MAX > sizeof(m))
			break;
		n += _put_s(&m[n], args[i]);
	}
	_blk_add(k, m, n);
}

// ---- messages

static void _reply_time(_blk_t* k) {
	uint32_t count = 0, frame = 0;
	uint64_t t_rx = 0;
	bool have = smol_usb_time_rx_last(&count, &frame, &t_rx);
	int64_t a[5] = {count, frame, have ? smol_usb_time_bus_ns64(t_rx) : SMOL_USB_TIME_NO_SOF, smol_usb_time_bus_now64(), smol_usb_time_is_synced()};
	_msg(k, BIN_MSG_GET_TIME | BIN_MSG_REPLY, 5, a);
}

// process the messages of one valid block, reply in k. Returns false on a parse error (the rest of the block is dropped).
static bool _process(const uint8_t* p, const uint8_t* end, _blk_t* k) {
	while (p < end) {
		uint64_t id;
		int64_t v = 0;
		if (!_get_u(&p, end, &id))
			return false;
		bool bad = false;
		switch (id) {
		case BIN_MSG_IDENTIFY: {
#ifdef DEBUG_USB_TIME_PULSE_GPIO
			int64_t a[3] = {SMOL_BIN_VERSION, 1, _log_on};
#else
			int64_t a[3] = {SMOL_BIN_VERSION, 0, _log_on};
#endif
			_msg(k, id | BIN_MSG_REPLY, 3, a);
			break;
		}
		case BIN_MSG_LOG_ENABLE: {
			if (!_get_s(&p, end, &v)) {
				bad = true;
				break;
			}
			_log_on = (v != 0);
			int64_t a[2] = {_log_on, _ring_drop};
			_msg(k, id | BIN_MSG_REPLY, 2, a);
			break;
		}
		case BIN_MSG_USB_SYNC: {
			if (!_get_s(&p, end, &v)) {
				bad = true;
				break;
			}
			int64_t a[2] = {smol_usb_time_sync(v), smol_usb_time_bus_now64()};
			_msg(k, id | BIN_MSG_REPLY, 2, a);
			break;
		}
		case BIN_MSG_GET_TIME:
			_reply_time(k);
			break;
#ifdef DEBUG_USB_TIME_PULSE_GPIO
		case BIN_MSG_PULSE_AT: {
			if (!_get_s(&p, end, &v)) {
				bad = true;
				break;
			}
			int64_t a[2] = {smol_usb_time_pulse_at(v), smol_usb_time_bus_now64()};
			_msg(k, id | BIN_MSG_REPLY, 2, a);
			break;
		}
		case BIN_MSG_PULSE_AT_STATUS: {
			smol_usb_time_pulse_at_info_t s;
			smol_usb_time_pulse_at_info(&s);
			int64_t a[6] = {s.state, s.bus_ns, s.left_ns, s.latency_cycles, s.pair_cycles, s.count};
			_msg(k, id | BIN_MSG_REPLY, 6, a);
			break;
		}
#endif
		case BIN_MSG_SOF_LOG_START: {
			int64_t count = 0;
			if (!_get_s(&p, end, &v) || !_get_s(&p, end, &count) || (count < 0) || (count > (int64_t)UINT32_MAX)) {
				bad = true;
				break;
			}
			smol_usb_time_soflog_info_t s;
			smol_usb_time_soflog_info(&s);
			int64_t a[2] = {smol_usb_time_soflog_start(v, (uint32_t)count), s.capacity};
			_msg(k, id | BIN_MSG_REPLY, 2, a);
			break;
		}
		case BIN_MSG_SOF_LOG_INFO: {
			smol_usb_time_soflog_info_t s;
			smol_usb_time_soflog_info(&s);
			int64_t a[5] = {s.state, s.count, s.first_frame, s.first_t8_lo, s.saturated};
			_msg(k, id | BIN_MSG_REPLY, 5, a);
			break;
		}
		case BIN_MSG_SOF_LOG_GET: {
			if (!_get_s(&p, end, &v) || (v < 0) || (v > (int64_t)UINT32_MAX)) {
				bad = true;
				break;
			}
			uint8_t dn[8];
			int16_t dev[8];
			uint32_t n = smol_usb_time_soflog_get((uint32_t)v, 8, dn, dev);
			int64_t a[18] = {v, n};
			for (uint32_t i = 0; i < 8; ++i) {
				a[2 + 2 * i] = (i < n) ? dn[i] : 0;
				a[3 + 2 * i] = (i < n) ? dev[i] : 0;
			}
			_msg(k, id | BIN_MSG_REPLY, 18, a);
			break;
		}
		case BIN_MSG_MOT_ENABLE: {
			if (!_get_s(&p, end, &v)) {
				bad = true;
				break;
			}
			smol_mot_err_t r = v ? smol_motion_enable() : smol_motion_disable();
			smol_mot_status_t st;
			smol_motion_status(&st);
			int64_t a[2] = {r, st.state};
			_msg(k, id | BIN_MSG_REPLY, 2, a);
			break;
		}
		case BIN_MSG_MOT_PUSH: {
			int64_t m[6];
			for (int i = 0; i < 6; ++i)
				if (!_get_s(&p, end, &m[i]))
					bad = true;
			if (bad || (m[1] <= 0) || (m[1] > (int64_t)UINT32_MAX)) {
				bad = true;
				break;
			}
			const smol_mot_state_t s = {m[2], m[3], m[4], m[5]};
			smol_mot_err_t r = smol_motion_push(m[0], (uint32_t)m[1], &s);
			smol_mot_status_t st;
			smol_motion_status(&st);
			int64_t a[3] = {r, st.queued, SMOL_MOT_QUEUE_N - st.queued};
			_msg(k, id | BIN_MSG_REPLY, 3, a);
			break;
		}
		case BIN_MSG_MOT_STATUS: {
			smol_mot_status_t st;
			smol_motion_status(&st);
			int64_t a[10] = {st.state, st.fault, st.queued, st.done, st.pushed, st.now_ns, st.tail_end_ns, st.ref_nrev, (int64_t)(1000.0f * st.err_counts), st.log_count};
			_msg(k, id | BIN_MSG_REPLY, 10, a);
			break;
		}
		case BIN_MSG_MOT_ABORT: {
			smol_motion_abort();
			smol_mot_status_t st;
			smol_motion_status(&st);
			int64_t a[1] = {st.state};
			_msg(k, id | BIN_MSG_REPLY, 1, a);
			break;
		}
		case BIN_MSG_MOT_LOG_GET: {
			if (!_get_s(&p, end, &v) || (v < 0) || (v > (int64_t)UINT32_MAX)) {
				bad = true;
				break;
			}
			int64_t a[10] = {v, 0};
			for (uint32_t i = 0; i < 2u; ++i) {
				smol_mot_log_t l;
				if (!smol_motion_log_get((uint32_t)v + i, &l))
					break;
				a[1] = i + 1;
				a[2 + 4 * i] = l.t_ns;
				a[3 + 4 * i] = (int64_t)((double)l.ref * (1e9 / 16384.0));
				a[4 + 4 * i] = (int64_t)(1000.0f * l.err);
				a[5 + 4 * i] = (int64_t)(1e6f * l.iq);
			}
			_msg(k, id | BIN_MSG_REPLY, 10, a);
			break;
		}
		case BIN_MSG_MOT_SET: {
			int64_t which = 0;
			if (!_get_s(&p, end, &which) || !_get_s(&p, end, &v) || (which < 0) || (which >= SMOL_MOT_NUM_SETS)) {
				bad = true;
				break;
			}
			bool ok = (v < 0) || (smol_motion_set((uint32_t)which, (double)v) == 0);
			int64_t a[2] = {ok, (int64_t)smol_motion_get((uint32_t)which)};
			_msg(k, id | BIN_MSG_REPLY, 2, a);
			break;
		}
		case BIN_MSG_TEXT_MODE:
			_msg(k, id | BIN_MSG_REPLY, 0, NULL);
			_exit_pending = true;
			break;
		default: {
			int64_t a[2] = {BIN_ERR_UNKNOWN_MSG, (int64_t)id};
			_msg(k, BIN_MSG_ERROR, 2, a);
			return false;
		}
		}
		if (bad) {
			int64_t a[2] = {BIN_ERR_BAD_ARGS, (int64_t)id};
			_msg(k, BIN_MSG_ERROR, 2, a);
			return false;
		}
	}
	return true;
}

static void _rx_block(void) {
	uint32_t len = _rx[0];
	uint16_t crc = _crc16(_rx, len - 3u);
	if ((_rx[len - 1u] != SMOL_BIN_SYNC) || ((_rx[1] & ~SMOL_BIN_SEQ_MASK) != SMOL_BIN_SEQ_DEST)) {
		_stat_framing += 1;
		_rx_discard = (_rx[len - 1u] != SMOL_BIN_SYNC);
		return;
	}
	if ((_rx[len - 3u] != (uint8_t)(crc >> 8)) || (_rx[len - 2u] != (uint8_t)crc)) {
		_stat_crc += 1;
		return;
	}
	_blk_t k;
	_blk_start(&k);
	uint8_t seq = _rx[1] & SMOL_BIN_SEQ_MASK;
	if (seq != _seq_rx) {
		// not the expected block: an ack with the expected number
		_stat_seq += 1;
		_blk_send(&k);
		return;
	}
	_stat_blocks += 1;
	_seq_rx = (uint8_t)((_seq_rx + 1u) & SMOL_BIN_SEQ_MASK);
	_process(&_rx[2], &_rx[len - 3u], &k);
	_blk_send(&k);
}

static void _rx_byte(uint8_t c) {
	if (_rx_discard) {
		if (c == SMOL_BIN_SYNC)
			_rx_discard = false;
		return;
	}
	if (_rx_len == 0u) {
		if (c == SMOL_BIN_SYNC)
			return;
		if ((c < SMOL_BIN_BLOCK_MIN) || (c > SMOL_BIN_BLOCK_MAX)) {
			_stat_framing += 1;
			_rx_discard = true;
			return;
		}
	}
	_rx[_rx_len++] = c;
	if (_rx_len == _rx[0]) {
		_rx_block();
		_rx_len = 0;
	}
}

static void _send_log(void) {
	_blk_t k;
	_blk_start(&k);
	for (uint32_t b = 0; (b < LOG_BLOCKS_PER_RUN) && (_ring_w != _ring_r); ++b) {
		// message: id, length, bytes. 64 - 5 block bytes - 2 bytes id - 1 byte length
		uint8_t m[SMOL_BIN_BLOCK_MAX - 5u];
		uint32_t n = _put_u(m, BIN_MSG_LOG);
		uint32_t avail = _ring_w - _ring_r;
		uint32_t len = sizeof(m) - n - 1u;
		if (len > avail)
			len = avail;
		n += _put_u(&m[n], len);
		for (uint32_t i = 0; i < len; ++i)
			m[n + i] = (uint8_t)_ring[(_ring_r + i) % LOG_RING];
		_ring_r += len;
		_blk_add(&k, m, n + len);
		_blk_send(&k);
	}
}

static void _set_drivers(bool binary) {
	// the driver list has no lock: change it with interrupts off (only core 0 uses stdio)
	// In binary mode, all log output goes to the log ring (binary LOG messages, off by default). The UART is off too: its output blocks core 0 (approx. 87 us per character).
	uint32_t save = save_and_disable_interrupts();
	stdio_set_driver_enabled(&stdio_usb, !binary);
#if LIB_PICO_STDIO_UART
	stdio_set_driver_enabled(&stdio_uart, !binary);
#endif
	stdio_set_driver_enabled(&_log_drv, binary);
	restore_interrupts(save);
}

static void _exit_binary(const char* why) {
	_tx_flush();
	_set_drivers(false);
	_on = false;
	_log_on = false;
	info_println("binary mode off (%s): %" PRIu32 " blocks, %" PRIu32 " crc errors, %" PRIu32 " sequence errors, %" PRIu32 " framing errors, %" PRIu32 " log bytes dropped", why, _stat_blocks,
	             _stat_crc, _stat_seq, _stat_framing, _ring_drop);
}

bool smol_bin_enter(void) {
	if (_on)
		return true;
	if (!stdio_usb_connected())
		return false;
	info_println("binary mode on: the USB console is binary until the host closes the port or sends text mode, log off");
	stdio_flush();
	_log_on = false;
	_ring_w = _ring_r = 0;
	_ring_drop = 0;
	_set_drivers(true);
	_on = true;
	_seq_rx = 0;
	_rx_len = 0;
	_rx_discard = false;
	_exit_pending = false;
	_stat_blocks = _stat_crc = _stat_seq = _stat_framing = 0;
	_tx_n = 0;
	_blk_t k;
	_blk_start(&k);
	int64_t a[1] = {SMOL_BIN_VERSION};
	_msg(&k, BIN_MSG_HELLO, 1, a);
	_blk_send(&k);
	_tx_flush();
	return true;
}

bool smol_bin_is_on(void) {
	return _on;
}

void smol_bin_run(void) {
	if (!_on)
		return;
	if (!stdio_usb_connected()) {
		_exit_binary("host closed the port");
		return;
	}
	char buf[SMOL_BIN_BLOCK_MAX];
	for (uint32_t r = 0; r < RX_READS_PER_RUN; ++r) {
		int n = stdio_usb.in_chars(buf, sizeof(buf));
		if (n <= 0)
			break;
		for (int i = 0; i < n; ++i) {
			_rx_byte((uint8_t)buf[i]);
			if (_exit_pending) {
				_exit_binary("text mode");
				return;
			}
		}
	}
	if (_log_on)
		_send_log();
	_tx_flush();
}
