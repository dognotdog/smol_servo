#pragma once

/**
 * Fake Pico SDK for the host simulator (notes/simulator-design.md).
 * It has only the declarations that the firmware files of the simulator use. The fake registers are plain memory. The simulator (sim/src/sim_sdk.c) reads and writes them at the hardware events.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef unsigned int uint;

#define __not_in_flash(group)
#define __not_in_flash_func(func_name) func_name
#define __no_inline_not_in_flash_func(func_name) func_name
#define __time_critical_func(func_name) func_name
#define __force_inline inline
#define __aligned(x) __attribute__((aligned(x)))
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#ifndef _ATTRIBUTE
#define _ATTRIBUTE(attrs) __attribute__(attrs)
#endif
// the fast GPIO macro of smol_fast.h uses an inline asm: no effect on the host
#define pico_default_asm_volatile(...) ((void)0)
#define pico_board_cmake_set(a, b)
#define pico_board_cmake_set_default(a, b)

#define PICO_NUM_VTABLE_IRQS (52)
#define MIN_EXCEPTION_NUM (2)
#define MAX_EXCEPTION_NUM (15)
#define FIRST_USER_IRQ (46)

#define PWM_IRQ_WRAP_0 (8)
#define ADC_IRQ_FIFO (35)

#define PWM_CH0_CC_A_LSB (0)
#define PWM_CH0_CC_B_LSB (16)

#define NUM_PWM_SLICES (12)

#include "boards/smol_servo_rpico.h"

/**
 * Simulator hooks (sim_sdk.c)
 */
// the core that executes now: 0 or 1
extern int sim_core_num;
void sim_breakpoint(const char* file, int line);
// core 0: wait in simulated time (the events and IRQs run). Core 1: only counts the clocks.
void sim_busy_wait_us(uint32_t us);
void sim_busy_wait_cycles(uint32_t cycles);

/**
 * Fake registers
 */
typedef struct {
	volatile uint32_t csr;
	volatile uint32_t div;
	volatile uint32_t ctr;
	volatile uint32_t cc;
	volatile uint32_t top;
} pwm_slice_hw_t;

typedef struct {
	pwm_slice_hw_t slice[NUM_PWM_SLICES];
	volatile uint32_t en;
	volatile uint32_t intr;
} pwm_hw_t;

typedef struct {
	volatile uint32_t ispr[2];
	volatile uint32_t icpr[2];
} nvic_hw_t;

typedef struct {
	volatile uint32_t timehw;
	volatile uint32_t timelw;
	volatile uint32_t timehr;
	volatile uint32_t timelr;
	volatile uint32_t timerawh;
	volatile uint32_t timerawl;
} timer_hw_t;

extern pwm_hw_t sim_pwm_hw;
extern nvic_hw_t sim_nvic_hw;
#define pwm_hw (&sim_pwm_hw)
#define nvic_hw (&sim_nvic_hw)
// a read of a timer gives the simulated time: the macro updates the fields first
timer_hw_t* sim_timer0(void);
timer_hw_t* sim_timer1(void);
#define timer0_hw (sim_timer0())
#define timer1_hw (sim_timer1())

/**
 * pico/platform, hardware/sync
 */
#define __breakpoint() sim_breakpoint(__FILE__, __LINE__)
static inline void __dmb(void) { __atomic_thread_fence(__ATOMIC_SEQ_CST); }
static inline void __dsb(void) { __atomic_thread_fence(__ATOMIC_SEQ_CST); }
static inline uint get_core_num(void) { return (uint)sim_core_num; }
static inline void tight_loop_contents(void) {}
static inline uint32_t save_and_disable_interrupts(void) { return 0; }
static inline void restore_interrupts(uint32_t status) { (void)status; }
static inline void busy_wait_us_32(uint32_t us) { sim_busy_wait_us(us); }
static inline void busy_wait_at_least_cycles(uint32_t cycles) { sim_busy_wait_cycles(cycles); }

/**
 * hardware/irq, hardware/exception
 */
typedef void (*irq_handler_t)(void);
void irq_set_exclusive_handler(uint num, irq_handler_t handler);
void irq_set_priority(uint num, uint8_t priority);
uint irq_get_priority(uint num);
void irq_set_enabled(uint num, bool enabled);
void irq_clear(uint num);
int user_irq_claim_unused(bool required);
typedef void (*exception_handler_t)(void);
static inline exception_handler_t exception_set_exclusive_handler(uint num, exception_handler_t handler) { (void)num; (void)handler; return 0; }
static inline uint exception_get_priority(uint num) { (void)num; return 0x80; }

/**
 * hardware/pwm
 */
typedef struct {
	uint32_t csr;
	uint32_t div;
	uint32_t top;
} pwm_config;

enum pwm_clkdiv_mode {
	PWM_DIV_FREE_RUNNING = 0,
	PWM_DIV_B_HIGH = 1,
	PWM_DIV_B_RISING = 2,
	PWM_DIV_B_FALLING = 3,
};

static inline pwm_config pwm_get_default_config(void) { pwm_config c = {0, 1u << 4, 0xffff}; return c; }
static inline void pwm_config_set_wrap(pwm_config* c, uint16_t wrap) { c->top = wrap; }
static inline void pwm_config_set_phase_correct(pwm_config* c, bool pc) { c->csr = (c->csr & ~2u) | (pc ? 2u : 0u); }
static inline void pwm_config_set_clkdiv_int(pwm_config* c, uint32_t div) { c->div = div << 4; }
static inline void pwm_config_set_clkdiv_mode(pwm_config* c, enum pwm_clkdiv_mode mode) { (void)c; (void)mode; }
static inline void pwm_init(uint slice, pwm_config* c, bool start) {
	sim_pwm_hw.slice[slice].csr = c->csr | (start ? 1u : 0u);
	sim_pwm_hw.slice[slice].div = c->div;
	sim_pwm_hw.slice[slice].top = c->top;
	sim_pwm_hw.slice[slice].ctr = 0;
	sim_pwm_hw.slice[slice].cc = 0;
}
static inline void pwm_set_both_levels(uint slice, uint16_t a, uint16_t b) { sim_pwm_hw.slice[slice].cc = ((uint32_t)b << 16) | a; }
static inline void pwm_set_counter(uint slice, uint16_t c) { sim_pwm_hw.slice[slice].ctr = c; }
uint16_t pwm_get_counter(uint slice);
static inline void pwm_clear_irq(uint slice) { sim_pwm_hw.intr = 1u << slice; }
static inline void pwm_set_irq0_enabled(uint slice, bool en) { (void)slice; (void)en; }
void pwm_set_mask_enabled(uint32_t mask);
static inline uint pwm_get_dreq(uint slice) { return 32u + slice; }

/**
 * hardware/gpio
 */
enum gpio_function {
	GPIO_FUNC_SPI = 1,
	GPIO_FUNC_UART = 2,
	GPIO_FUNC_PWM = 4,
	GPIO_FUNC_SIO = 5,
	GPIO_FUNC_NULL = 0x1f,
};
static inline void gpio_init(uint gpio) { (void)gpio; }
static inline void gpio_set_dir(uint gpio, bool out) { (void)gpio; (void)out; }
static inline void gpio_set_function(uint gpio, enum gpio_function fn) { (void)gpio; (void)fn; }
static inline void gpio_put(uint gpio, bool value) { (void)gpio; (void)value; }

/**
 * hardware/dma: only the wrap timestamp DMA of smol_servo_loop.c. The simulator writes timer 1 to the write address at each bridge PWM wrap.
 */
enum dma_channel_transfer_size {
	DMA_SIZE_8 = 0,
	DMA_SIZE_16 = 1,
	DMA_SIZE_32 = 2,
};
typedef struct {
	uint32_t ctrl;
	uint dreq;
} dma_channel_config_t;
int dma_claim_unused_channel(bool required);
static inline dma_channel_config_t dma_channel_get_default_config(uint channel) { (void)channel; dma_channel_config_t c = {0, 0}; return c; }
static inline void channel_config_set_transfer_data_size(dma_channel_config_t* c, enum dma_channel_transfer_size size) { (void)c; (void)size; }
static inline void channel_config_set_read_increment(dma_channel_config_t* c, bool incr) { (void)c; (void)incr; }
static inline void channel_config_set_write_increment(dma_channel_config_t* c, bool incr) { (void)c; (void)incr; }
static inline void channel_config_set_dreq(dma_channel_config_t* c, uint dreq) { c->dreq = dreq; }
static inline void channel_config_set_chain_to(dma_channel_config_t* c, uint chan) { (void)c; (void)chan; }
static inline void channel_config_set_enable(dma_channel_config_t* c, bool en) { (void)c; (void)en; }
static inline void channel_config_set_high_priority(dma_channel_config_t* c, bool hp) { (void)c; (void)hp; }
static inline uint32_t dma_encode_endless_transfer_count(void) { return 0xf0000000u; }
void dma_channel_configure(uint channel, const dma_channel_config_t* config, volatile void* write_addr, const volatile void* read_addr, uint32_t transfer_count, bool trigger);
