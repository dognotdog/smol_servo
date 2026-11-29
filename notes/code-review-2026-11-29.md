# Code review of the uncommitted firmware, 2026-11-29

Scope: all uncommitted code in `firmware_rpico` (firmware and sim) before the commits 8cdbd2d, fc268e4 and fd3b549. Three review agents read the diff in parallel (stage 2; loop, driver and current sense; FOC, stage 1 and sim). I checked each finding in the code.

## 1. Fixed before the commits

| File | Defect | Fix |
|---|---|---|
| `smol_motor_dyn.c` `_detent_from_speed` | The speed levels with L (`id_speed_l`, level pairs at +i_d and −i_d) wrote the detent parameters. The log said "no parameters set". | The function also returns for `_c.l_id > 0`. Sim: the run prints only "speed levels with L: no parameters set". |
| `smol_motor_dyn.c` command checks | `id_jpulse`, `id_ramps`, `id_speed_lq` and `id_tmap` checked the speed against `_w_emf()` with `_k.ulim`. `_k.ulim` is 0 before the first test after boot (all bands rejected), or it is from an older VBUS. | New `_ulim_at(vb)` and `_w_emf_now()`: the checks use the present VBUS. `_prepare_common` uses `_ulim_at` too. |
| `smol_motor_dyn.c` `_eval_jpulse` | `o += snprintf(...)` could move `o` past `pos[96]`. Then `sizeof(pos) - o` wraps, and the next write goes past the buffer. | The loop stops when `o >= sizeof(pos)`. |
| `smol_motor_dyn.c` `_eval_tmap` | The mean speed divided the sum of `_tq_w` by the count of `_tq_n`, not of `_tq_nr`. Log only. | Divide by the sum of `_tq_nr`. Sim: mean +2.000 rev/s at 2 rev/s. |
| `smol_isense_sel.c` `smol_isense_check_a` | With no valid sample (a cc step of more than 448), the function returned 0. Thus the overcurrent check and the abort checks skipped that terminal in that loop. | No valid sample: the smaller of the 2 magnitudes (the check before the selection). |
| `smol_servo_drv.c` `smol_drv_fclktrim` | The first FACTORY_CONF read sets the upper limit of FCLKTRIM, and the read was not checked. A bad read (MISO high) gives 31, and then a higher clock (a shorter BBM, cross-conduction) is allowed. | A read with bits above FCLKTRIM set gives an error and sets no limit. |
| `smol_console.c`, `smol_foc.c` | Comments: `loop_timing` named the removed ADC time stamps. `_kf_update` said "linear between" for an extrapolation (i_lag approx. 1.2 loops). | Comments corrected. |

## 2. Tests

- Firmware (Debug and Release) and sim: no warnings. `tools/check_core1_ram.py`: no flash references. Each of the 3 commits builds alone (firmware, sim, RAM check).
- Board 2 (before the review fixes): speed levels with the trace off, no overrun, max loop end 43.77 µs (`timing-review.md` 16.7).
- Sim FOC run (17HS16, free rotor, encoder noise 1.5 counts, ideal amplifier): spin test, speed levels, hold, move 0.1 rev, ±2 rev/s, back to 0. No fault. Hold error rms 0.75–0.88 counts (before the changes 0.47–0.51: the sim encoder now has the AS5047D age).
- Sim BLDC run (42BLF01): spin test, speed levels, speed levels with L, torque map at ±2 rev/s. Correct after the fixes.
- Sim `tools/jp_matrix.sh` (14 cases): all cases run. The ramps give J within 1 % of the plant in the cases without position torque or sense error.

## 2.1 Board 2 after the commits: a missing theta0 check (fixed in a later commit)

- Run 1 (`board2-tmap-no-theta0-2026-11-29.log`): my command list sent `id_tmap 2` after the boot, before `id_spin`. I wanted to check the speed limit of the command (section 1). But J was set (`dyn_set j_gcm2`), so the torque map started with theta0 0, the default value. The speed loop ran in a wrong frame: target +2 rev/s, mean −56.4 rev/s, mean i_q 365 mA, 13 s. No abort, no fault. Then `id_spin` was refused (a sequence ran), and the speed levels ran without theta0: all loops at the voltage limit, "only 0 levels".
- Cause: only the J pulses checked `_res.theta0_valid`. The torque map, the speed levels, the ramps, the L_q ramps and the coasts use the speed loop and did not check it. The speed levels had this gap before this work too. The `id_dyn` sequence is not affected: it starts with the spin test.
- Fix: `_need_theta0()` in these 5 prepares. Sim: all 5 commands give the error before `id_spin`, and the torque map after `id_spin` is correct.
- Run 2 (`board2-theta0-check-2026-11-29.log`, 20 V, kf 0): `id_speed` before `id_spin` gives the error. Then the spin test (theta0 207.67° el.) and the speed levels: psi_m 7.0611 mWb, t_d − timing −13.2 µs, no overrun in 913979 loops, loop end mean 42.81 µs, max 43.82 µs.

## 2.2 FCLKTRIM: the OTP value at the init, drv_fclk 0..31 (user decisions 2026-11-29)

- The limit of `drv_fclk` was the first read of FACTORY_CONF. FACTORY_CONF is the volatile configuration register: an earlier `drv_fclk` write changes it, and an MCU reset (for example a flash with picotool) does not reset the TMC6200. Thus the first read after a reboot can be a value that a test wrote.
- Now the limit is the factory trim in the OTP: OTP_READ (0x07) bits 4..0 (datasheet 5.1.1, "pre-programmed by factory clock trimming"). Each call reads it. A read with bits above the OTP byte set gives an error.
- Board 2 (`board2-fclk-otp-limit-2026-11-29.log`): OTP_READ 0x0e (14). `drv_fclk 15` is refused, `drv_fclk 12` and `drv_fclk 14` work, a change with the driver enabled is refused. End state: FCLKTRIM 14.
- Later (user decision): `smol_drv_init` sets FACTORY_CONF to the OTP value (OTP_READ bits 4..0) and checks the readback. Thus a value from `drv_fclk` does not stay after an MCU reset (a flash with picotool does not reset the TMC6200). The boot status line gives FCLKTRIM and the value before the init. Board 2, `drv_fclk 12`, then an MCU reset (flash of the same image): the firmware before this change still has FCLKTRIM 12, the new firmware has 14. A `picotool reboot` with the old firmware left board 2 without USB (20 V, 17 mA); a power cycle of hub port 1 (off 4 s, on) recovered it.
- Later (user decision): a change at runtime is permitted. `drv_fclk` now also writes with the driver enabled. The OTP limit stays. Board 2 (`board2-fclk-runtime-2026-11-29.log`, driver enabled, 20 V): 12 and 14 work, 15 is refused, no driver error. End state: FCLKTRIM 14.
- Later (user decision): `drv_fclk` has no OTP limit now. It accepts 0..31. The init sets the OTP value at each boot. Board 2 (driver disabled): `drv_fclk 15` works (FACTORY_CONF 0x0f), then 14 again.
- Later (user decision): `drv_fclk` does not read OTP_READ. Only the init reads it.
- Later (user decision): `drv_fclk` does not check the FACTORY_CONF read. It masks the read with `TMC_FCLKTRIM_MASK` (bits 4..0). Board 2: 14, 12, 12, 14.
- Later (user decision): the init sets all OTP-backed registers to their OTP power-up defaults (datasheet 5.1, 5.1.1). OTP byte 0 has the defaults of FCLKTRIM (bits 4..0), of the short detection levels S2VS_LEVEL and S2G_LEVEL (bit 5: 6 or 12) and of BBMCLKS (bits 7..6).
  - SHORT_CONF: before this change, the init did not write it. Now it gets the power-up defaults: S2 levels from the OTP, SHORTFILTER 1, shortdelay 0, RETRY 3, protect_parallel 1, both short detectors on.
  - FACTORY_CONF: FCLKTRIM from the OTP.
  - DRV_CONF: BBMCLKS stays the firmware value (`TMC_BBMCLKS`, the config key `bbmclks`), not the OTP default.
  - `tmc6200_read_state` also reads OTP_READ and FACTORY_CONF. `_config_matches` also checks SHORT_CONF and FACTORY_CONF, and `_write_config` writes them. Thus `smol_drv_enable` also writes them again after a TMC6200 reset. `drv_fclk` writes the trim to `_config`, so the enable keeps a test trim. `drv_io` prints all registers.
  - Board 2 (OTP_READ 0x0e): old firmware `drv_fclk 12`, then a flash of the new firmware. `drv_io`: SHORT_CONF 0x13010606 (S2 levels 6), DRV_CONF 0x00080004, FACTORY_CONF 0x0e. Then `drv_fclk 12`, `drv_en` (no "configuration lost", FACTORY_CONF 0x0c), `drv_dis`, `drv_fclk 14`. No motor test.

## 3. Open points (not changed)

1. **J pulses are low in the sim:** after the k_t scaling, 17–54 % below the plant J (bldc 11.1, bldc_b2 20.0, step 41.0 g·cm²). This agrees with `current-sample-selection.md` 4.5 and open point 6: the J pulse band grew with the voltage limit, and the window store is full. The ramps set J later.
2. **Spin test friction bias:** the spin bins use the raw encoder angle with no age correction. The friction (forward minus back) then has a bias of approx. i·w_e·t_age. Sim 17HS16: 16.3 mA, the plant value is approx. 9.5 mA. The sim now models the encoder age, so it shows the bias. On the boards, the same bias was also there before. The spin friction gives only the start currents of the J pulses.
3. **FOC i_q at speed in the sim:** +2 mA against the plant (16.4 against 14.5 mA at 2 rev/s). This agrees with `current-sample-selection.md` open point 2.
4. **id_xt measures a triangle current as crosstalk:** the terminal X changes between the step cc and its mirror in each loop. A real triangle current flows, and its sign is different in the step and mirror loops. The step and mirror go to different bins, so it does not cancel. Sim (no crosstalk model): −20..−66 mA in the step bins and +11..+38 mA in the mirror bins. On a low-L motor it is larger.
5. **id_xt has no motor id abort check** (`_cal_step`). Only the loop overcurrent check protects it.
6. **J pulse retry with a turning rotor:** after a stop at the speed limit or a timeout, the next try starts at once. Its settle phase holds all terminals at zero duty, so the windings are shorted while the rotor turns. Not calculated for board 2.
7. **One extra phase calculation per loop with kf 1..4** (`_e_phase(_k.t_cur)`, not used when the filter is on). Approx. 0.2–0.4 µs of core 1 time.
8. **FOC with `foc_set i_delay 0` and skew on:** the Park angle is at the state time, but the skew correction moves the currents to the mean sample time (60 µs earlier). Test setting only.
9. **Sample selection at a terminal that goes from off to on, or from on to off:** both samples are marked valid. One disturbed value in each such loop.
10. **Small points:** `mag_period` needs exactly (n − 1)·7500 clocks between the first and last sample (a 1–2 clock DMA delay gives a false "missed loops"), and it does not check that the bridge is off. The current ages use HOLD_DELAY, the ripple model a hold 7 clocks earlier (47 ns). The sim encoder noise seed is set once per process. The sim Stribeck term is not continuous for w_stribeck ≤ 0. `_isense_amps` now reads the calibration in all states (no effect now).
