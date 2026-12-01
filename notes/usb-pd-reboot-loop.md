# USB PD reboot loop after SWD reset (2026-11-09)

## Symptom

After `make swd_flash` with an active 20 V contract, the board did not get a new contract. VBUS went off, and the board started again approximately every 0.8 s. A port power cycle on the Acroname hub sometimes recovered the board. On 2026-11-09 a port power cycle did not recover it.

## Reset cause

The firmware now logs `POWMAN CHIP_RESET` and `WATCHDOG REASON` at each boot.

- Each boot in the loop had `CHIP_RESET = 0x00010000` (`HAD_POR`). `WATCHDOG REASON` was 0.
- Thus the RP2350 did a power-on reset. It was not the watchdog, and it was not a fault.
- The board gets its power only from VBUS. The probe does not supply power.
- The hub measured VBUS on for approximately 75 ms in each cycle, at approximately 40 mA. Then VBUS was off for approximately 0.7 s. The 0.16 V to 0.2 V between the pulses is the slow discharge of the board VBUS capacitors.
- The current was low, so the hub overcurrent protection did not cause the loop.

Note: the 30 ms period in the older report came from the firmware timestamps. Each boot lived for only 30 ms to 40 ms. The host timestamps show the 0.8 s period.

## Cause

There are two parts.

1. After an SWD reset, only the RP2350 resets. The Source keeps its Explicit Contract, so it does not send Source_Capabilities. The sink waited for tTypeCSinkWaitCap (620 ms) and then sent Hard Reset. The Hard Reset removed VBUS, so the board lost power.
2. After the power-on, the RP2350 starts approximately 40 ms after VBUS is on. The Source sends its first Source_Capabilities before the FUSB302 is ready. After a Hard Reset, this Source then sends Hard Reset again (approximately 25 ms to 35 ms after the board starts). It does not send Source_Capabilities again. This makes the loop.

Blocking log output made part 2 worse:

- The old firmware wrote approximately 7 log lines before it set AUTO_CRC. Each line is a blocking UART write of approximately 3.5 ms to 9 ms at 115200 baud. AUTO_CRC was on only at 26.5 ms.
- After an Accept, the RX log line delayed the Source_Capabilities handling. A trace showed the Request at 46 ms. That is after tSenderResponse, so the Source sent Hard Reset at 74 ms.

The Source behavior after a Hard Reset is an inference from the timing and from a FUSB302 interrupt trace. The trace showed `I_HARDRST` with no RX message and no `I_GCRCSENT` before it.

## Fix

- `main()` starts the PD sink before all other init and log output. Only `stdio_init_all()`, the LED GPIO and the TMC6200 SPI init come before it.
- `smol_usb_pd_init()` sends Soft_Reset just after the attach. The Source sends Accept and then Source_Capabilities. This works when the Source has a contract (SWD reset) and also after a power-on. VBUS stays on.
- If the startup Soft_Reset gets no Accept, the sink waits for Source_Capabilities. It does not send Hard Reset at once.
- At the SinkWaitCapTimer timeout, the sink sends Hard Reset (spec behavior). An older version of the fix sent Soft_Reset first. The startup Soft_Reset made that redundant, so commit aec36ca removes it. The other paths to the wait for Source_Capabilities (attach by CC polling, received Hard Reset) start with a new Source, and that Source sends Source_Capabilities.
- `smol_usb_pd_run_startup()` runs only the PD sink until the contract is complete and there is no PD traffic for 250 ms (2 s max). Core 1 starts after this.
- The PD log output goes into a queue. `smol_usb_pd_run()` prints at most one line for each call, after the RX handling. The time in each line is the time of the event.
- `fusb302_chip_init()` writes no log output. `smol_usb_pd_init()` prints the device ID and VBUSOK after the attach.

## Test results (bench, Acroname USBHub3c port 1)

- `make swd_flash` with an active 20 V contract: 6 of 6 pass. "PD soft reset accepted" at 27 ms. PS_RDY at 118 ms. VBUS stayed between 19.994 V and 20.006 V.
- Hard Reset from the hub (`hub.pd[1].request(0)`): 3 of 3 pass. VBUS goes off one time. After the power-on, PS_RDY comes at approximately 140 ms.
- Port power cycle: pass. PS_RDY at 132 ms.
- Tests after the removal of the Soft_Reset at the SinkWaitCapTimer timeout: `make swd_flash` 3 of 3 pass. PS_RDY came at 118 ms to 121 ms, and VBUS stayed between 19.995 V and 20.006 V. Hard Reset from the hub 3 of 3 pass (PS_RDY at approximately 138 ms).

The first fix had only the Soft_Reset at the SinkWaitCapTimer timeout. It passed 4 of 4 `swd_flash` tests (PS_RDY at 745 ms). But the hub Hard Reset test still looped. The startup Soft_Reset and the log queue fixed that.

## Bench procedure

- Use a venv with `brainstem` and `pyserial`. Port 1 VBUS: `hub.hub.port[1].getVbusVoltage()`.
- To send a Hard Reset to the board: `hub.pd[1].request(0)`.
- To flash a board that is in the loop: run OpenOCD `init; halt; program <elf> verify` in a retry loop. One try can halt the CPU in a 75 ms power window. The halt can keep VBUS on, because the Source gets no GoodCRC. Up to 167 tries were necessary.
- After a long halt, the hub Source can end PD communication (`I_RETRYFAIL` on Soft_Reset, VBUS at 5 V). A port power cycle clears this.

## Open items

- SWD reset with an EPR contract. Branch `pd-soft-reset-epr` adds this: in Wait_for_Capabilities after the startup Soft_Reset, with no contract, an EPR_Source_Capabilities message sets `_epr_mode = true`, and the sink evaluates it with an EPR_Request (PD 3.2 8.3.3.3.3: in EPR Mode the sink must evaluate EPR_Source_Capabilities). Before this change, the sink ignored the message and sent Hard Reset at the SinkWaitCapTimer timeout (one VBUS power cycle). Not tested: the bench hub is not EPR capable (bit 23 of its 5 V PDO is 0).
- SinkTxOk for the startup Soft_Reset: closed, no change. PD 3.2 6.3.13: "A Soft_Reset Message Shall be sent regardless of the Rp value". The Protocol Layer state PRL_Tx_Snk_Pending (6.12.2.2.3.2) also sends a Soft_Reset without a wait for SinkTxOk.
- After startup, `picobug_process_core1_queue()` prints all core 1 lines with blocking writes in the main loop. This can still delay a PD response (for example EPR_KeepAlive or a PPS Request).
- The I2C bus to the FUSB302 runs at 100 kHz. A faster bus can make the attach faster than 12 ms. First, check the pull-up resistors on the board.

# PD reboot loop with two boards on the hub (2026-11-30)

## Symptom

Board 1 on hub port 2 went into a reboot loop when its port came on while board 2 on port 1 had a contract. VBUS went on for approximately 60 ms, then off for approximately 0.7 s, again and again.

## Causes and fixes

1. **Late Reject.** The hub shares its power budget. With one board it advertises 20 V 4.5 A. With two boards each one gets 20 V 2.25 A, but the second board still sees 4.5 A in the Source_Capabilities. The hub sent Reject for the 4.5 A Request only after approximately 356 ms. The sink sent Hard Reset at tSenderResponse (30 ms), and the Hard Reset removed VBUS.
   - Fix: for the first Request without a contract, the sink waits up to tPSTransition for the reply, then sends Soft_Reset. Hard Reset only if the Soft_Reset gets no reply.
   - Fix: on a Reject without a contract, the sink halves its current limit (min. 500 mA), sends Soft_Reset, and requests again. A Get_Source_Cap after the Reject and a new Request from the old capabilities got no reply from the hub.
2. **Hub Hard Reset after a Hard Reset.** After a Hard Reset, the hub sends Hard Reset again 7–15 ms after the RP2350 start, with no message before it. This also occurs when the sink sends nothing. Only a startup Soft_Reset that the hub accepts stops it.
   - Fix: I2C to the FUSB302 at 400 kHz (pull-ups R54/R55 4K7). The startup Soft_Reset went from 12.8 ms to 4.9 ms.
   - Fix: `main()` now runs the PD init first (before `stdio_init_all()`, SPI and TMC6200 init). The Soft_Reset goes out at approximately 3.4 ms (before: 4.6 ms on board 2).
   - Fix: the sink sends the startup Soft_Reset again after I_RETRYFAIL, at most 8 times.
   - A wait for Source_Capabilities after a power-on (instead of the immediate Soft_Reset) did not help: the hub sent Hard Reset in each boot. It is removed.
3. **TX FIFO write NACK at 400 kHz.** With 400 kHz the reply to Get_Sink_Cap started approximately 1 ms after the RX read. The first FIFO write then failed in 11 of 12 replies, because the FUSB302 was still sending the GoodCRC.
   - Fix: the message goes to the TX FIFO in one I2C burst, at the earliest 900 µs after the RX read start. On a write error, the sink flushes the TX FIFO and writes again (3 tries). After this, 12 of 12 replies went out at the first try.
4. **I2C bus recovery.** A warm reboot resets the RP2350 but not the FUSB302. `i2c_fusb_init()` now clocks SCL until SDA is high (max. 9 clocks), then sends a STOP. One of 5 traced warm boots needed 1 clock.
5. The PPS coast fit (J pulses) now calls `smol_usb_pd_run()` in its loop (the PPS 10 s rule).

## Diagnostics

- PD boot trace in flash: build option `SMOL_PD_TRACE` (default 0). It writes the PD log lines of each boot to flash at 0x170000 (256 lines), at a Hard Reset, at I_RETRYFAIL, and at the end of the startup. Console: `pd_trace` and `pd_trace clear`. Send a first command (for example `help`) after a connect: the first command after a connect gets lost.
- A diagnostic build read the FUSB302 STATUS0 ACTIVITY bit for 20 ms after the attach. There was only one CC burst of 200–400 µs before I_HARDRST. That is the Hard Reset itself. A Source_Capabilities message with 7 PDOs takes approximately 1.4 ms.
- Board start times (µs after reset, before the reorder): main 131, stdio/LED/SPI/TMC6200 1226, `fusb302_init` 2050, CC check 3300, attach 4180. After the reorder: attach at approximately 2960.
- Test scripts: `pd-test-matrix.py` (in this folder), `pd-warm-reboot.py`. Each test ends when VBUS > 15 V and the USB device is present, then holds 1 s. The full matrix takes approximately 1 min.

## Test results (final build, both boards)

| Test | Board 1 (port 2) | Board 2 (port 1) |
|---|---|---|
| A: power-on, other port on | 3 of 3 | — |
| B: power-on, other port off | 2 of 2 | — |
| C: power-on, other port on | — | 2 of 2 |
| E: hub Hard Reset, other port on | 3 of 3 | 2 of 3 |
| E: hub Hard Reset, other port off | 3 of 3 | 2 of 3 (trace build: 4 of 8) |

Contract approximately 300 ms after VBUS on, USB device after approximately 0.8 s.

## Open items

- Board 2 after a hub Hard Reset (`hub.pd[1].request(0)`) still loops in some tests. The loop ends by itself after some seconds, or at the next Hard Reset. Trace of the failed boots: I_HARDRST at 5.0 ms, I_HARDRST at 15.6 ms, or I_RETRYFAIL at 15.1 ms with each resend also failing after approximately 11 ms. In good boots the Accept comes at 16.2 ms. The hub's PD side after its own Hard Reset is slow and not the same each time. A sink Hard Reset is not in this sequence.
- Warm reboot with `picotool reboot -f`: sometimes USB does not come back, and `picotool` can hang. The PD trace of such a boot shows a normal contract (337 ms), so the firmware runs and only USB fails. The build before the init reorder also had this fault (1 of 3). The board recovers after a port power cycle.
- The hub PD logger (BrainStem) returns error 12 (permission). With it, the hub side of the Hard Reset sequence would be visible.
