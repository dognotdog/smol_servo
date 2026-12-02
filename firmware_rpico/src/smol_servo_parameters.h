#pragma once

/**
 * 3 phase servo loop sketch
 * 
 * LOOP ...  t=0                                             t=1...
 * 20k       |                                               |
 * PWM  ...  0               1               2               0  ...
 * 60k       |               |               |               |
 * MAG  ...  0           1           2           3           0  ...
 * 80k       |           |           |           |           |
 * ADC  ... 0.0 0.1 0.2 0.3 1.0 1.1 1.2 1.3 2.0 2.1 2.2 2.3 0.0 ... 
 * 240k     |   |   |   | : |   |   |   | : |   |   |   | : |
 * ADC-IRQ                x               x               x 
 * 
 * The LOOP IRQ is driven by signaling from the PWM callback, but ADC and MAG run independent PWM channels.
 * 
 * The startup phase is interesting to get the callbacks aligned:
 * PWM            >               0               1      ...
 * 60k            >               |               |
 * MAG            >   3   .   .   0           1          ...
 * 80k            >~~~|           |           |        
 * ADC (-1us)     >  2.1 2.2 2.3 0.0 0.1 0.2 0.3 1.0 1.1 ... 
 * 240k           >~~|   |   | : |   |   |   | : |   |
 * ADC-IRQ                     x               x            
 * 
 * [squiggly "~" line means shortened COUNT to align phases]
 * 
 * - ADC triggering has a -1us offset because sampling takes 2us, and we want to be centered on the PWM wrap as the primary tick. For starting out, to have the 1:4 ADC-IRQ align correctly with the PWM, the first "block" is only 3 ADC reads, then is switched to 4.
 *   - `-1us` offset for ADC read
 *   - 3 vs 4 reads in first block
 *   - start at N-1 phase for the IRQ
 * - MAG is a slightly shorter period than PWM, so we need to 
 *   - offset to align zero phases of PWM and MAG
 *   - start at N-1 phase of buffers
 * 
 * 
 */

#define SMOL_SERVO_PHASES                   (3)
#define SMOL_SERVO_PWM_PER_LOOP             (3)

#define SMOL_SERVO_LOOP_FREQ_HZ             (20000)
#define SMOL_SERVO_LOOP_PERIOD_CLOCKS       (7500)
/**
 * Maximum of the test delay at the loop end (smol_servo_loop_set_end_delay, console loop_end_delay): the loop must end before the next loop IRQ (50 us).
 * Loop timing limits (measured 2026-11-10, notes/servo-loop-design.md, section 3.3):
 * - The end of the loop must not be near the ADC FIFO IRQ (approx. 14.1 and 30.8 us after counter 0 of the loop period): then the next counter 0 sample (B0, C0) is wrong. It must also not be near an ADC trigger (0.4 us before each hold at 0, 8.3, 16.7, 25, 33.3, 41.7 us).
 * - The ADC read (smol_adc_get_isense_values) must be before the ADC IRQ of the next phase A block (approx. 14.1 us after counter 0). A later read gets a new A block in some loops.
 */
#define SMOL_SERVO_LOOP_END_DELAY_MAX_CLOCKS (3600)
// maximum of the test delay at the end of the ADC FIFO IRQ (smol_adc_set_irq_tail_delay): 2 us. The ADC IRQ has a higher priority than the PWM IRQ.
#define SMOL_ADC_IRQ_TAIL_DELAY_MAX_CLOCKS (300)

#define SMOL_SERVO_BRIDGE_PWM_FREQ_HZ       (60000)
#define SMOL_SERVO_BRIDGE_PWM_PERIOD_CLOCKS (2500)

#define SMOL_SERVO_ADC_FREQ_HZ              (240000)
#define SMOL_SERVO_ADC_PERIOD_CLOCKS        (625)

/*
 * ADC trigger timing, in clk_sys counts relative to counter 0 and TOP of the bridge PWM.
 * - SMOL_SERVO_ADC_CENTER_COUNT: half of the 2 us (300 counts) conversion.
 * - SMOL_SERVO_ADC_HOLD_ADJUST_COUNT: the ADC is a point sampler. Its hold is about 0.35-0.45 us after the trigger, not at the center of the conversion (measured with id_rec and the scope, see notes/amplifier-recovery.md).
 * - SMOL_SERVO_ADC_TRIGGER_TO_HOLD_COUNT: the time from the trigger to the hold (60 counts). With only this advance, the hold is at counter 0 and TOP (measured: 0.05 us before).
 * - SMOL_SERVO_ADC_HOLD_DELAY_COUNT: the hold is this many counts after counter 0 and TOP (390 counts = 2.6 us, the hold is then at approx. +2.55 us).
 *   Counter 0 and TOP are the centers of the high and low times. After a switching edge, the amplifier output needs approx. 5 us to settle (blackout windows: 5.4 us after a rise command, 4.9 us after a fall command, notes/simulator-design.md 4.3.12).
 *   A hold late in each state is valid for more duties: with 2.45-2.70 us, both samples are valid for approx. cc 430-870, and one sample is valid for all cc 25-1225. With 0, no sample is valid for cc 508-817.
 * - SMOL_SERVO_ADC_ADVANCE_COUNT: the trigger comes this many counts before counter 0 and TOP. A negative value: the trigger is after counter 0 and TOP.
 */
#define SMOL_SERVO_ADC_CENTER_COUNT         (150)
#define SMOL_SERVO_ADC_HOLD_ADJUST_COUNT    (90)
#define SMOL_SERVO_ADC_TRIGGER_TO_HOLD_COUNT (SMOL_SERVO_ADC_CENTER_COUNT - SMOL_SERVO_ADC_HOLD_ADJUST_COUNT)
#define SMOL_SERVO_ADC_HOLD_DELAY_COUNT     (390)
#define SMOL_SERVO_ADC_ADVANCE_COUNT        (SMOL_SERVO_ADC_TRIGGER_TO_HOLD_COUNT - SMOL_SERVO_ADC_HOLD_DELAY_COUNT)

#define SMOL_SERVO_MAG_PWM_PER_LOOP         (4)
#define SMOL_SERVO_MAG_FREQ_HZ              (80000)
#define SMOL_SERVO_MAG_PERIOD_CLOCKS        (1875)

#define SMOL_SERVO_PWM_SLICE_MASK ((1u << PWMA_SLICE) | (1u << PWMB_SLICE) | (1u << PWMC_SLICE) | (1u << PWMR_SLICE) | (1u << PWM_ADC_SLICE) | (1u << PWM_SERVO_LOOP_SLICE) | (1u << PWM_DOUBLETIME_SLICE) | (1u << PWM_MAG_SLICE))
// #define SMOL_SERVO_PWM_SLICE_MASK (0xFFFFFFFF)

#define BRIDGE_PWM_WRAP_IRQ PWM_IRQ_WRAP_0
#define ADC_IRQ ADC_IRQ_FIFO

// current sense resistors
#define ISENSE_R (5.0e-3f)
// the servo loop goes to the state SMOL_LOOP_FAULT at a phase current above this value (smaller magnitude of the 2 samples of a phase). The range at gain 20 is approx. +-12.7 A (zero offset included).
#define SMOL_ISENSE_FAULT_A (8.0f)
// TMC6200 amplifier settings
#define ISENSE_AMPLIFICATIONS {5.0f, 10.0f, 10.0f, 20.0f}
// GCONF.amplification code written at boot, index into ISENSE_AMPLIFICATIONS. 3 = 20x: +-1.65V output swing is +-16.5A with 5mOhm.
#define ISENSE_AMPLIFICATION_CODE (3)

// TMC6200 DRV_CONF settings written at boot (datasheet 5.1). The config keys bbmclks and drvstrength can change BBMCLKS and DRVSTRENGTH (smol_config.h).
// break-before-make time, 0..15 clocks of the TMC6200 clock (TMC_FCLK_HZ, approx. 42 ns each). 4 is the reset default.
#define TMC_BBMCLKS (4)
// TMC6200 internal clock (datasheet 9.1 and the clock oscillator table): factory trimmed to 24.0 MHz, 23..25 MHz at tJ 50 °C, "roughly +-4 %".
// Temperature: typ. 23.4 MHz at tJ -50 °C, 24.2 MHz at 150 °C. The MCU cannot measure this clock at runtime, thus the models use the nominal value,
// and the error is a uniform error of +-TMC_FCLK_TOL (sd TMC_FCLK_TOL / sqrt(3)). Board 2 (FCLKTRIM 14): 24.26 MHz (notes/current-sample-selection.md 5.2).
#define TMC_FCLK_HZ (24.0e6)
#define TMC_FCLK_TOL (0.04)
// Terminal edge delay model, single-line mode, no phase current (notes/current-sample-selection.md 5.2, scope on board 2, BBMCLKS 4..12, FCLKTRIM 2..14):
// PWM compare instant -> 10 V point of the terminal edge (50 %, the volt-second centre) = (TMC_EDGE_LOGIC_CLOCKS + BBMCLKS) / TMC_FCLK_HZ + TMC_EDGE_ANALOG_NS.
// - TMC_EDGE_LOGIC_CLOCKS: the input synchronization (a uniform wait of 0..1 clock, mean 0.5) and 2 logic clocks before the turn-off command.
//   The synchronization wait is a jitter of each edge: sd 1 / (sqrt(12) TMC_FCLK_HZ), 12 ns.
// - TMC_EDGE_ANALOG_NS: the turn-on command to the 10 V point (driver, gate charge to the start of the slope, half the slope). Board 2: fall 97.7 ns, rise 105.6 ns (DRVSTRENGTH 2).
//   It is not the datasheet t_DLY (input pin to the start of the gate driver output, singleline=0 only).
// - TMC_EDGE_ANALOG_SD_NS: half the fall/rise difference (4.0 ns) and the difference between board 1 and board 2 (0.3 clocks of 150 MHz, 2.0 ns), as independent errors.
//   Not included: other DRVSTRENGTH values (weak: the rise approx. 20 ns later) and the effect of the phase current (not measured).
#define TMC_EDGE_LOGIC_CLOCKS (2.5)
#define TMC_EDGE_ANALOG_NS (100.0)
#define TMC_EDGE_ANALOG_SD_NS (4.5)
// gate driver current: 0 weak, 1 weak+TC, 2 medium, 3 strong. 2 is the reset default.
#define TMC_DRVSTRENGTH (2)
// bridge overtemperature shutdown: 0 150C, 1 143C, 2 136C, 3 120C. 0 is the reset default.
#define TMC_OTSELECT (0)
// THE TMC6200 is using its own 5V regulator, so measured ZERO is expected to vary because the ADC VDD is an independent rail.
#define VSENSE_NOMINAL_ZERO_V (5.0f/3.0f)
#define VSENSE_ZERO_V_INIT_VARIANCE (0.1f*0.1f)
// 10mV/sec
#define VSENSE_ZERO_V_UPDATE_VARIANCE (0.01f*0.01f)

#define ADC_REF_VOLTAGE (3.3f)
#define ADC_REF_RESISTANCE (100.0e6f)
#define ADC_DIV_LEG_R (5.1e3f)
// consider ADC resistance to R1 of voltage divider
/**
 * VX_-----------o---------
 *               |
 *             [R_2]
 *               |
 * VSENSE-o------o------.
 *        |      |      |
 *     [R_ADC] [R_1] [Z 3.3V]
 *        |      |      |
 * GND_---o------o------o--
 * 
 * VSENSE = VX * (R_1 || R_ADC) / ((R_1 || R_ADC) + R_2)
 * 
 */
#define ADC_DIV_COMBO ((ADC_DIV_LEG_R * ADC_REF_RESISTANCE) / (ADC_DIV_LEG_R + ADC_REF_RESISTANCE))
#define ADC_VDD_DIV (ADC_DIV_COMBO / (22.0e3f + ADC_DIV_COMBO))
#define ADC_VBUS_DIV (ADC_DIV_COMBO / (120.0e3f + ADC_DIV_COMBO))

// NOTE: on ARM, the IRQ group.subgroup is configured via the AICR's PRIGROUP field. The default is a single bit for subgroup, rest group.
// Since the RP2350 only implements the top 4 bits, this should mean we have 16 priority levels with no subpriority selection.
#define SMOL_ADC_IRQ_PRIORITY  (0x10)
#define SMOL_PWM_IRQ_PRIORITY  (0x20)
#define SMOL_LOOP_IRQ_PRIORITY (0x80)

// DEBUG_PWMA_COPY_GPIO: GPIO 8 is channel A of the PWMA slice (4). Set, it outputs a copy of the PWMA command (exact PWM timing reference for the scope). The loop IRQ then goes to GPIO 9, and DEBUG_ADC_TIMING_WITH_GPIO is off.
// #define DEBUG_PWMA_COPY_GPIO 8
// DEBUG_PWM_ADC_GPIO: GPIO 12 or 13 (a channel of PWM_ADC_SLICE, 6). Set, it outputs the ADC trigger slice, high for 30 clocks after each wrap. The rising edge is the DMA request of an ADC trigger. It replaces DEBUG_PWM_IRQ_WITH_GPIO.
// #define DEBUG_PWM_ADC_GPIO 13
// DEBUG_BUS_PROBE: core 1 times single bus reads in its idle loop (smol_bus_probe.c), and the flash code marks its steps (smol_fs.c). Console: bus_probe.
// #define DEBUG_BUS_PROBE
// DEBUG_USB_TIME_TEST: core 1 (idle loop, loop ISR) and a core 0 timer ISR call smol_usb_time_bus_ns32_safe() during a test (smol_usb_time.c). Console: usb_time_test.
// #define DEBUG_USB_TIME_TEST
// DEBUG_USB_TIME_PULSE_GPIO: a TIMER1 alarm ISR (core 0) outputs a pulse on this GPIO at each bus time k * 1 ms + 0.5 ms (smol_usb_time.c). Scope test of the bus time of two boards. Console: usb_pulse. GPIO 13 replaces DEBUG_PWM_IRQ_WITH_GPIO.
// #define DEBUG_USB_TIME_PULSE_GPIO 13
// DEBUG_PD_BOOT_SILENT_MS: wait this time at boot before the PD sink starts (main.c). The Source gets no GoodCRC, as with the bootrom in BOOTSEL. Test of the PD recovery when the Source stops sending Source_Capabilities.
// #define DEBUG_PD_BOOT_SILENT_MS 15000
#ifndef DEBUG_PWMA_COPY_GPIO
#define DEBUG_LOOP_IRQ_WITH_GPIO 8
// DEBUG_ADC_TIMING_WITH_GPIO: a PWM wrap IRQ (slice 7, priority 0, 60 kHz) on core 1 outputs the ADC timing on this GPIO. Approx. 0.7 us per loop: off by default (notes/timing-review.md 18.7).
// #define DEBUG_ADC_TIMING_WITH_GPIO 9
#else
#define DEBUG_LOOP_IRQ_WITH_GPIO 9
#endif
#if !defined(DEBUG_PWM_ADC_GPIO) && !(defined(DEBUG_USB_TIME_PULSE_GPIO) && (DEBUG_USB_TIME_PULSE_GPIO == 13))
#define DEBUG_PWM_IRQ_WITH_GPIO 13
#endif
// #define DEBUG_PWM_ADC_IRQ
// #define DEBUG_DMA_ADC
// #define DEBUG_ADC_FIFO_THRES
#define DEBUG_ADC_FIFO_THRES_WITH_GPIO 12
// SMOL_ADC_IRQ_STATS 1: the ADC FIFO IRQ records its start and end time after the wrap (min, mean, max: console loop_end_delay, "ADC IRQ ... after the wrap").
// Approx. 1 us per loop: 0 by default (notes/timing-review.md 18.7). The flash diagnostics of the IRQ stay.
#ifndef SMOL_ADC_IRQ_STATS
#define SMOL_ADC_IRQ_STATS 0
#endif
// SMOL_LOOP_MARKS: the loop toggles the loop GPIO (DEBUG_LOOP_IRQ_WITH_GPIO) at 10 points of a FOC run loop (SMOL_LOOP_GPIO_MARK, smol_servo_loop.h). Scope trace of the
// section times (notes/timing-review.md 18.5). One store per mark. Off by default: build with -DSMOL_LOOP_MARKS.
