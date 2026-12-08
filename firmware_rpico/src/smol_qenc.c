/**
 * Quadrature encoder input, see smol_qenc.h.
 */

#include "smol_qenc.h"
#include "smol_servo.h"
#include "pico_debug.h"

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"

#include "quadrature_encoder.pio.h"

#include <inttypes.h>

static PIO _pio = NULL;
static uint _sm = 0;
static int _dma_channel = -1;

// the count at the last bridge PWM wrap (DMA, PWMA DREQ)
static uint32_t _count_latched __aligned(4) = 0;
// core 1 state of the conversion, and the last reading (diagnostics)
static smol_qenc_state_t _st = {0};
static volatile uint32_t _last_word = 0;

static void _dma_init(void) {
	_dma_channel = dma_claim_unused_channel(true);
	dma_channel_config_t config = dma_channel_get_default_config(_dma_channel);
	channel_config_set_transfer_data_size(&config, DMA_SIZE_32);
	channel_config_set_read_increment(&config, false);
	channel_config_set_write_increment(&config, false);
	// the same DREQ as the loop time stamp (smol_servo_loop.c, _timer1_sample_dma_init): the count is latched at t = 0
	channel_config_set_dreq(&config, pwm_get_dreq(PWMA_SLICE));
	channel_config_set_chain_to(&config, _dma_channel);
	channel_config_set_enable(&config, true);
	dma_channel_configure(
		_dma_channel,
		&config,
		&_count_latched,
		&_pio->rxf_putget[_sm][0],
		dma_encode_endless_transfer_count(),
		true
	);
}

int smol_qenc_init(unsigned pin_a) {
	uint offset = 0;
	if (!pio_claim_free_sm_and_add_program_for_gpio_range(&quadrature_encoder_program, &_pio, &_sm, &offset, pin_a, 2, true)) {
		err_println("qenc: no free PIO for the quadrature encoder program");
		_pio = NULL;
		return -1;
	}
	// .origin 0: the table jump (mov pc, isr) needs the program at address 0
	if (offset != 0u) {
		err_println("qenc: program at offset %u, not 0", offset);
		pio_remove_program_and_unclaim_sm(&quadrature_encoder_program, _pio, _sm, offset);
		_pio = NULL;
		return -1;
	}

	pio_sm_set_consecutive_pindirs(_pio, _sm, pin_a, 2, false);
	pio_gpio_init(_pio, pin_a);
	pio_gpio_init(_pio, pin_a + 1u);

	pio_sm_config c = quadrature_encoder_program_get_default_config(offset);
	sm_config_set_in_pin_base(&c, pin_a);
	sm_config_set_in_pin_count(&c, 2);
	// shift left for IN, right for OUT, no autopush or autopull
	sm_config_set_in_shift(&c, false, false, 32);
	sm_config_set_out_shift(&c, true, false, 32);
	// RX FIFO as registers: the state machine writes them (mov rxfifo[]), the system reads them (RXFx_PUTGETy)
	sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TXPUT);
	// full speed (clk_sys): see the rate limit and the delay model in smol_qenc.h
	sm_config_set_clkdiv_int_frac8(&c, 1, 0);
	// start at error_cont: it writes X (0) to rxfifo[1], then update writes Y (0) to rxfifo[0]
	pio_sm_init(_pio, _sm, offset + quadrature_encoder_offset_error_cont, &c);

	// count 0, error counter 0, last pin state in OSR
	pio_sm_exec(_pio, _sm, pio_encode_set(pio_y, 0));
	pio_sm_exec(_pio, _sm, pio_encode_set(pio_x, 0));
	pio_sm_exec(_pio, _sm, pio_encode_mov(pio_isr, pio_null));
	pio_sm_exec(_pio, _sm, pio_encode_in(pio_pins, 2));
	pio_sm_exec(_pio, _sm, pio_encode_mov(pio_osr, pio_isr));
	pio_sm_set_enabled(_pio, _sm, true);

	_dma_init();

	const uint32_t f_sys = clock_get_hz(clk_sys);
	info_println("qenc: quadrature encoder on GPIO %u (A) and %u (B), PIO %u SM %u, %u counts per turn, sm clock %" PRIu32 " Hz, mean delay %d ns",
		pin_a, pin_a + 1u, (unsigned)pio_get_index(_pio), _sm, (unsigned)SMOL_QENC_CPR, f_sys, (int)SMOL_QENC_AGE_NS);
	if (f_sys != SMOL_QENC_CLK_HZ)
		warn_println("qenc: clk_sys %" PRIu32 " Hz, the delay model uses %u Hz", f_sys, (unsigned)SMOL_QENC_CLK_HZ);
	return 0;
}

uint32_t __no_inline_not_in_flash_func(smol_qenc_reading)(void) {
	const uint32_t w = smol_qenc_word(&_st, *(volatile uint32_t*)&_count_latched, _pio->rxf_putget[_sm][1]);
	_last_word = w;
	return w;
}

int32_t smol_qenc_count_now(void) {
	return _pio ? (int32_t)_pio->rxf_putget[_sm][0] : 0;
}

int32_t smol_qenc_count_latched(void) {
	return (int32_t)*(volatile uint32_t*)&_count_latched;
}

uint32_t smol_qenc_errors(void) {
	// X counts down from 0
	return _pio ? (0u - _pio->rxf_putget[_sm][1]) : 0u;
}

uint32_t smol_qenc_last_angle(void) {
	return _last_word & 0x3fffu;
}
