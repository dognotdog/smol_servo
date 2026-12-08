#include "smol_servo.h"

#include "as5047d.h"
#include "smol_qenc.h"
#include "smol_config.h"
#include "pico_debug.h"

#include <inttypes.h>
#include <string.h>

#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/dma.h"
#include "hardware/spi.h"
#include "hardware/structs/spi.h"

#define MAG_DMA_BUF_LENGTH (4)
#define MAG_DMA_RING_BITS (3)
_Static_assert((1 << MAG_DMA_RING_BITS) == (2 * MAG_DMA_BUF_LENGTH));

// servo loop driven DMA buffering
// 
static uint16_t __not_in_flash("MAG") _tx_loop_buf[MAG_DMA_BUF_LENGTH];
static uint16_t _tx_loop_buf[MAG_DMA_BUF_LENGTH] __aligned(sizeof(_tx_loop_buf));

/**
 * starting the buffers at index 0, with +1/6th offset of the servo loop PWM, we observed on MOSI:
 *   ... [M] ANGLEUNC MAG ANGLEUNC DIAAGC [M] ...
 * where [M] is the marker for the servo loop callback.
 * 
 * In order to preserve the sequence below, we add a -1 offset to the DMA buffer index setup. The rx_loop_buf index is additionally offset because reads are delayed by 1 transaction, but we'd like to keep the same buffer positions. This means that we're operating with"
         ... [M]                                    [M] ...
 * MOSI:      |  DIAAGC  ANGLEUNC   MAG    ANGLEUNC  |
 * MISO:      | ANGLEUNC  DIAAGC  ANGLEUNC   MAG     |
 * BUF:       |   [3]      [0]      [1]      [2]     |
 * 
 * Knowing ANGLEUNC time is important if we want to properly model time progression in our servo control model.
 * 
 * We have observed via scoping the NSS and PWM signals that NSS goes low within a few NS of of WRAP, as would be expected, and NSS stays high for ~490ns, with SPI initalized at a `1428571` baud rate.
 * 
 * At 20kHz, we have 50us between samples. The AS5047D latches values for the next read when NSS is deasserted, so timings for the ANGLE reads are:
 * [1] @ -25us - ~490ns = -25.49us
 * [3] @ -50us - ~490ns = -50.49us
 * 
 * 
 */

static uint16_t _tx_loop_buf[MAG_DMA_BUF_LENGTH] = {
	_PAR(MAG_READ_FLAG | MAG_REG_DIAAGC),
	_PAR(MAG_READ_FLAG | MAG_REG_ANGLEUNC),
	_PAR(MAG_READ_FLAG | MAG_REG_MAG),
	_PAR(MAG_READ_FLAG | MAG_REG_ANGLEUNC),
};

static uint16_t _rx_loop_buf[MAG_DMA_BUF_LENGTH];
static uint16_t _rx_loop_buf[MAG_DMA_BUF_LENGTH] __aligned(sizeof(_rx_loop_buf));

static int _mag_tx_dma_channel = -1;
static int _mag_rx_dma_channel = -1;

static size_t _angle_indices[2] = {3,1};

// AS5047D has an intrinsic ~100us (90-110us per datasheet) processing delay. ANGLEUNC also has a sample period of approx. 90 us
// (not synchronized to the loop): the mean age of the sample at the latch is 45 us (smol_servo.h, notes/timing-review.md 12, 13).
#define MAG_SENSOR_DELAY_NS (SMOL_MAG_CORE_DELAY_NS + SMOL_MAG_SAMPLE_AGE_NS)

static uint32_t _angle_delays_ns[2] = {MAG_SENSOR_DELAY_NS + 50490, MAG_SENSOR_DELAY_NS + 25490};

static bool _mag_is_present = false;

// encoder source: core 0 sets it before the core 1 init (smol_enc_select), then it does not change
static smol_enc_t _enc = SMOL_ENC_AS5047D;
static bool _qenc_ok = false;

void smol_enc_select(void) {
	_enc = (smol_config()->encoder == 1) ? SMOL_ENC_QUAD : SMOL_ENC_AS5047D;
}

smol_enc_t smol_enc_type(void) {
	return _enc;
}

const char* smol_enc_name(void) {
	return (_enc == SMOL_ENC_QUAD) ? "quadrature" : "AS5047D";
}

float smol_enc_step_counts(void) {
	return (_enc == SMOL_ENC_QUAD) ? SMOL_QENC_STEP_COUNTS : 1.0f;
}

bool smol_enc_uses_inl(void) {
	return _enc != SMOL_ENC_QUAD;
}

void __not_in_flash_func(smol_mag_get_reading_values)(uint32_t values[2]) {
	if (_enc == SMOL_ENC_QUAD) {
		// one reading per loop, latched at t = 0. Without the PIO (init failed): error flag, the loop keeps the last angle.
		const uint32_t w = _qenc_ok ? smol_qenc_reading() : 0xc000u;
		values[0] = w;
		values[1] = w;
		return;
	}
	for (size_t i = 0; i < 2; ++i) {
		values[i] = _rx_loop_buf[_angle_indices[i]];
	}
}

void __not_in_flash_func(smol_mag_get_reading_ages_ns)(int32_t ages[2]) {
	if (_enc == SMOL_ENC_QUAD) {
		ages[0] = SMOL_QENC_AGE_NS;
		ages[1] = SMOL_QENC_AGE_NS;
		return;
	}
	for (size_t i = 0; i < 2; ++i) {
		ages[i] = _angle_delays_ns[i];
	}
}


static void _rx_dma_init(void) {
	_mag_rx_dma_channel = dma_claim_unused_channel(true);

	dma_channel_config_t rx_config = dma_channel_get_default_config(_mag_rx_dma_channel);
	channel_config_set_transfer_data_size(&rx_config, DMA_SIZE_16);
	channel_config_set_ring(&rx_config, true, MAG_DMA_RING_BITS);
	channel_config_set_read_increment(&rx_config, false);
	channel_config_set_write_increment(&rx_config, true);

	channel_config_set_dreq(&rx_config, spi_get_dreq(MAG_SPI, false));
	// do not chain to other channel
	channel_config_set_chain_to(&rx_config, _mag_rx_dma_channel);
	channel_config_set_enable(&rx_config, true);
	// channel_config_set_high_priority(&rx_config, true);

    dma_channel_configure(
    	_mag_rx_dma_channel, 
    	&rx_config, 
    	_rx_loop_buf + MAG_DMA_BUF_LENGTH - 2, // reads are offset
    	&((spi_hw_t*)MAG_SPI)->dr,
    	// dma_encode_transfer_count_with_self_trigger(1),
       	dma_encode_endless_transfer_count(),
    	true
    );

    // enable RX DMA
    *hw_set_alias(&((spi_hw_t*)MAG_SPI)->dmacr) = SPI_SSPDMACR_RXDMAE_BITS;

}

static void _tx_dma_init(void) {
	_mag_tx_dma_channel = dma_claim_unused_channel(true);

	dma_channel_config_t tx_config = dma_channel_get_default_config(_mag_tx_dma_channel);
	channel_config_set_transfer_data_size(&tx_config, DMA_SIZE_16);
	channel_config_set_ring(&tx_config, false, MAG_DMA_RING_BITS);
	channel_config_set_read_increment(&tx_config, true);
	channel_config_set_write_increment(&tx_config, false);

	channel_config_set_dreq(&tx_config, pwm_get_dreq(PWM_MAG_SLICE));

	// do not chain to other channel
	channel_config_set_chain_to(&tx_config, _mag_tx_dma_channel);
	channel_config_set_enable(&tx_config, true);
	// channel_config_set_high_priority(&tx_config, true);

    dma_channel_configure(
    	_mag_tx_dma_channel, 
    	&tx_config, 
    	&((spi_hw_t*)MAG_SPI)->dr,
    	_tx_loop_buf + MAG_DMA_BUF_LENGTH - 1,
    	// dma_encode_transfer_count_with_self_trigger(1),
    	dma_encode_endless_transfer_count(),
    	true
    );

}

static void _mag_dma_init(void) {
	assert(get_core_num() == 1);

	_rx_dma_init();
	_tx_dma_init();
}

void smol_mag_init(void) {
	if (_enc == SMOL_ENC_QUAD) {
		// the AS5047D SPI and its DMA stay off: the MAG pins keep their reset state
		_qenc_ok = (0 == smol_qenc_init(ENC_A_PIN));
		info_println("encoder: quadrature (config encoder 1), AS5047D not used, init %s", _qenc_ok ? "ok" : "FAILED");
		return;
	}
    as5047d_spi_init(MAG_SPI, MAG_MOSI_PIN, MAG_NSS_PIN, MAG_SLCK_PIN, MAG_MISO_PIN);

	_mag_is_present = 0 == as5047d_detect();

	if (_mag_is_present) {
		_mag_dma_init();
	}
}

void smol_mag_start(void) {
}

bool smol_enc_command(const char* cmd, const char* args) {
	(void)args;
	if (strcmp(cmd, "enc"))
		return false;
	const int32_t cfg = smol_config()->encoder;
	info_println("enc: source %s (config encoder %" PRId32 "%s)", smol_enc_name(), cfg,
		(((cfg == 1) ? SMOL_ENC_QUAD : SMOL_ENC_AS5047D) != _enc) ? ", applies after a reboot" : "");
	if (_enc == SMOL_ENC_QUAD) {
		if (!_qenc_ok) {
			warn_println("enc: quadrature encoder init failed");
			return true;
		}
		const int32_t n = smol_qenc_count_now();
		info_println("enc: count %" PRId32 " now, %" PRId32 " at the last PWM wrap, %" PRIu32 " illegal transitions, angle of the last loop reading %" PRIu32 " of 16384 (%u counts per turn, step %.3f, age %d ns)",
			n, smol_qenc_count_latched(), smol_qenc_errors(), smol_qenc_last_angle(), (unsigned)SMOL_QENC_CPR, (double)SMOL_QENC_STEP_COUNTS, (int)SMOL_QENC_AGE_NS);
	}
	else {
		uint32_t v[2];
		smol_mag_get_reading_values(v);
		info_println("enc: AS5047D %s, last ANGLEUNC frames 0x%04" PRIx32 " 0x%04" PRIx32, _mag_is_present ? "detected" : "NOT detected", v[0], v[1]);
	}
	return true;
}
