# Incremental 2-phase / 3-phase classification (id_auto)

Stage 1, step 2 of `servo-motor-model.md`. The test finds the topology of the motor (2-phase or 3-phase), the shared terminal of a 2-phase motor, and L of each pair. Code: `smol_motor_id.c` (`_auto`, `_auto_stats`, `_auto_block_done`). Console and sim command: `id_auto`. Date: 2026-11-19.

## 1. Command

```
id_auto [cycles per run] [max blocks]
```

- Default: 64 cycles, 32 blocks.
- Cycles: 1..4096. Blocks: 3..256.
- One block is 6 runs of the pulse test: the 3 pairs, each at 1 µs and at 8 µs. One run is 64 × 12 + 200 loops (approx. 49 ms). One block takes approx. 0.29 s.
- The old sequence (5 widths of 1–3 µs, 2048 cycles, one line fit) took approx. 19 s. The new sequence replaces it.

## 2. Method

1. Each run gives one value of d (the current step from the plateau differences, as in `id_pulse`).
2. Core 0 keeps the mean and the variance of d for each pair and width over the blocks (Welford).
3. After each block, core 0 calculates for each pair:
   - the slope g = (d(8 µs) − d(1 µs)) / (W2 − W1), with the effective widths. The difference cancels the intercept.
   - the standard deviation of g from the variance of the 2 means of d.
   - L = U_bus / g, with the mean VBUS of all runs.
4. Then s = L_max / (L_mid + L_min) and its standard deviation (delta method):
   - ds/dL_max = 1 / (L_mid + L_min)
   - ds/dL_mid = ds/dL_min = −L_max / (L_mid + L_min)²
5. The sequence stops from block 3 on, when both conditions are true with a margin of 3 standard deviations:
   - Each pair is open or closed: |g − U_bus / L_open| > 3 sd(g), with L_open = 50 mH.
   - If no pair is open: s − 3 sd > 0.8 (2-phase) or s + 3 sd < 0.7 (3-phase).
6. At the block limit without a stop, the result is "unclear". The line gives s ± sd, or the reason (a pair is not clearly open or closed) and the point estimate.

Each block prints one line: L ± sd of each pair, and s ± sd. The single runs print no lines. The sim command `wait_idle` now also waits while the sequence runs (`smol_motor_id_sequence_active`), because the runs in a block print nothing.

**Widths.** The slope noise is √2 · sd(d) / (W2 − W1). Thus a large width difference is the most important parameter. 8 µs is the limit of the pulse test (`MOTOR_ID_W_NS_MAX`). Sim, stepper, 32 cycles, 6 seeds:

| Widths | Blocks to the stop | Time |
|---|---|---|
| 4 and 8 µs | 17–50, one seed unclear after 64 | 3.0–9.0 s |
| 2 and 8 µs | 7–31 | 1.3–5.6 s |
| 1 and 8 µs | 5–20 | 0.9–3.6 s |

d is linear from 1 to 8 µs in the sim: A-B 7.75 and 62.06 mA give an intercept of approx. 0 mA.

**Cycles per run.** Each run has 200 settle loops. With 16 cycles, this is 51 % of the run time, and the stepper needed 4–61 blocks (0.5–7.4 s). With 64 cycles, the settle loops are 21 % of the run time. 64 cycles was the fastest of 16, 32 and 64.

## 3. Sim results (board.cfg, 20 V, defaults)

| Motor | Seeds | Result | Blocks | Time | s at the stop |
|---|---|---|---|---|---|
| Stepper 17HS16 | 10 | 2-phase in all | 3–13, median 6.5 | 0.87–3.78 s | 0.918–1.087, sd 0.039–0.074 |
| Stepper 17HS16, 15.2 V (`board_15v.cfg`) | 3 | 2-phase in all | 3–15 | 0.87–4.36 s | 0.924–1.123 |
| BLDC 42BLF01 | 6 | 3-phase in all | 3 | 0.87 s | 0.508–0.520, sd 0.006–0.010 |
| No motor (`no_motor.cfg`) | 1 | Unclear after 32 blocks | 32 | 9.29 s | — |

- **The stepper is slow, because C-A has a small d.** C-A has the 2 coils in series: approx. 31 mA at 8 µs (A-B and B-C approx. 62 mA). The noise of one sample is approx. 55 mA on A-B and C-A. Example (seed 11, 14 blocks): L A-B 2.724 ± 0.072, B-C 2.521 ± 0.027, C-A 5.022 ± 0.250 mH, s 0.957 ± 0.050.
- **The time depends on the distance of s from 0.8.** The true s of the sim stepper is approx. 0.99 (old `id_auto 2048`: 2.654, 2.511, 5.112 mH). The stop then needs sd(s) < 0.063. On the board, s was 1.065–1.086. Thus the board stops probably earlier than the sim median.
- **The BLDC stops at the first possible block.** s is 19 standard deviations below 0.7.
- **No motor gives "unclear".** The open A-B pair has a slope of 0.30 ± 0.09 mA/µs (a current sense error). At 20 V, the open limit of 50 mH is a slope of 0.40 mA/µs. Thus the 3σ rule does not decide this pair, and the sequence goes to the block limit. After 32 blocks, A-B is 66 ± 19 mH, and the point estimate is "no motor". After 3 blocks (`id_auto 64 3`), the point estimate was "single coil".

## 4. Board results (20 V, 2026-11-19)

Firmware 7901bfa, stored current sense table, `drv_en`, then 6 × `id_auto` with the defaults.

| Run | Blocks | Time | L A-B (mH) | L B-C (mH) | L C-A (mH) | s |
|---|---|---|---|---|---|---|
| 1 | 4 | 1.16 s | 2.789 ± 0.063 | 2.929 ± 0.045 | 5.659 ± 0.278 | 0.990 ± 0.050 |
| 2 | 3 | 0.87 s | 2.813 ± 0.186 | 2.928 ± 0.031 | 5.703 ± 0.178 | 0.993 ± 0.045 |
| 3 | 3 | 0.87 s | 2.868 ± 0.059 | 3.052 ± 0.089 | 6.207 ± 0.390 | 1.048 ± 0.068 |
| 4 | 5 | 1.45 s | 2.891 ± 0.088 | 2.916 ± 0.055 | 5.541 ± 0.274 | 0.954 ± 0.050 |
| 5 | 3 | 0.87 s | 2.883 ± 0.099 | 2.943 ± 0.095 | 5.559 ± 0.218 | 0.954 ± 0.044 |
| 6 | 3 | 0.87 s | 2.999 ± 0.078 | 3.007 ± 0.063 | 5.616 ± 0.226 | 0.935 ± 0.041 |

- **All 6 runs give 2-phase, shared terminal B.** The board stops after 3–5 blocks. This is faster than the sim median (6.5 blocks).
- **The time on the clock is approx. 10 % longer than the test time.** Example: run 1 took 1.34 s from the start line to the result line, for a test time of 1.16 s. Each block takes approx. 0.325 s, not 0.29 s. The difference is the time between 2 runs (core 0 starts the next run).
- **The intercepts are small.** d(1 µs) − g · 1 µs is −2.0 to +1.8 mA for all pairs and runs.
- **A-B and B-C are above the old sequence** (`id_auto 2048`, 1–3 µs: A-B 2.62, B-C 2.84, C-A 5.82 mH, s 1.065–1.086). A-B is 6–14 % above, B-C 3–7 %. C-A is −5 to +7 %, thus s is lower (0.935–1.048). The new pulses go to approx. 55 mA, the old pulses to approx. 20 mA. A dependence of L on the current is a possible cause. This is not examined.
- **The A-B slope decreases from run to run:** 7.16, 7.10, 6.97, 6.91, 6.93, 6.65 mA/µs. B-C and C-A show no trend of the same size. VBUS stays at 19.95–19.98 V. The cause is not known.

## 5. Limits and not done

- At the first check (block 3), the variance of each pair has 4 degrees of freedom (2 widths × 2). Thus the 3σ margin is weaker than for a normal distribution. For a t-distribution with 4 degrees of freedom, P(|t| > 3) ≈ 4 %. This does not cause a wrong type in the sim: a wrong type needs a change of s of more than approx. 0.3.
- The stop rule checks the limits after each block. These repeated checks increase the probability of a wrong stop. The margin from the true s to the wrong limit is large (stepper: approx. 0.3 above 0.7. BLDC: approx. 0.3 below 0.8). Thus the effect is small.
- No-motor and open-pair detection takes the full block limit. A separate check with a larger margin (for example open below 0.2 · U_bus / L_open) can give a fast "no motor" result. Not done.
- A motor with a low L can go above the abort current (1 A) at 8 µs. With d = U_bus · W / L, this occurs at L < 0.16 mH (20 V). The sequence then cancels. Not tested.
