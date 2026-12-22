# CH32V208 NimBLE radio driver: notes

Never run on hardware. It builds, and AES-CCM matches the Bluetooth Core sample data (`test/test_ccm.c`).

## Fix in the port
- **Keep `XCVR_TX_SCHED_DELAY_USECS` at 255 or less.** NimBLE stores it in a `uint8_t`; the stub's 300 would become 44. It is 240 here.
- **`port/syscfg` does not define `BLE_LL_PHY` (NimBLE's yml sets it to 1 with 2M on).** Without it the controller announces 2M but never
  uses it. Leave the 2M feature off until 2M receive works, then define both. The driver also builds that way.

## Turnarounds
- **Receive to transmit.** Interrupt 63 is timestamped, and corrected by when the header reaches RAM if it was served late. Packet end =
  that + length. The radio enters transmit mode as soon as the packet ends, then decrypt, controller and encrypt run. TMR1 wakes us 8 us
  before (end + 150 - 29.1) us, and we spin to the exact cycle. If that time is already gone, `ble_phy_tx` returns `TX_LATE`, radio idle.
- **Transmit to receive.** Packet end = time the command was written + 29.1 us + air time. TMR1 opens the receiver early. TMR0 ends the
  wait only if bit 6 is not set; once a packet has started it is only a watchdog.

## Tunables (`volatile int32_t`, cycles, 96 = 1 us)
| `v208_..._cyc` | default | change when |
|---|---|---|
| `rx_end_delay_1m` / `_2m` | 8 us / 4 us | replies on air late: raise; early: lower. Moves connection anchors too |
| `tx_cmd_to_air` | 29.1 us | all transmissions late, scheduled ones too: raise; early: lower |
| `sync_to_end_1m` / `_2m` | -17.7 / -8.85 us | set to `rx_sync_to_end[]` less about 1.15 us of interrupt entry |
| `sync_slack_1m` / `_2m` | 0 / 4 us | 2M: set to 0 once the line above is measured |
| `sync_to_header_1m` / `_2m` | 13 us / 0 (off) | 2M: set from `rx_sync_to_header[1]` |
| `tx_settle_min` | 50 us | replies garbled or missing on air: raise; `tx_late` counts though time was left: lower |
| `tx_time_left_min` | 2 us | `tx_fired_late` right after long packets: raise |
| `tx_timer_lead` | 8 us | `tx_fired_late` counts: raise to `tx_worst_late` + 8 us. Costs CPU |
| `rx_cmd_to_listen`, `rx_open_early` | 8, 12 us | peer's replies missed (`rx_timeouts`): raise the second; foreign packets caught: lower |
| `rx_timeout_margin` | 20 us | `rx_timeouts` though the sniffer shows a reply: raise |
| `header_wait_max` | 30 us | `rx_no_header` counts: raise |
| `watchdog` | 200 us | `tx_timeouts` or `rx_stuck` with good packets on air: raise |

Not delays: `v208_tx_power_code` (0x12, 0-63), `v208_crcinit_swap` (0). Counters: `v208_radio_stats` in `v208_radio.h`. One
`clock_resyncs` at boot is normal, and `rx_mic_errors` includes retransmissions. `reply_time_left` is the worst margin seen on replies.

## Unsure
- **CRC seed byte order on data channels.** 0x555555 cannot show it. If every connection packet fails CRC, set `v208_crcinit_swap` to 1.
- **Transmit power.** No dBm table in the sources. One level, reported as 0 dBm; the code is the "normal" one in an iSLER.h comment for the
  CH570.
- **2M receive**, all `_2m` values. Until measured, replies can be some us late when interrupts are held up.
- **Reply time with encryption.** 251 bytes both ways: AES-CCM is about 65-85 us of the 108 available, from an instruction count.
- Whether TMR1 counts in transmit mode, whether stopping can raise a late status bit, whether AES status clears by writing 1 or 0 (both
  are tried), AES while the radio is on, and repeating calibration (done at every `ble_phy_init`, so on HCI reset).
- A pending request latched in the interrupt controller cannot be cleared from here; the handlers ignore it (`spurious_irqs`).
- `ble_hw_get_public_addr` returns the chip id as it is. That is not an address assigned by the IEEE.
- Resolving list size is 0, so the controller refuses entries and the host must resolve private addresses.
- Interrupt 63 is held for about 15 us per packet, up to 35 us with encryption.

## Where the register code came from
- **iSLER.h (MIT, notice kept):** in `ble_phy.c`, `dev_init`, `tune_*`, `set_dev_mode`, `radio_stop`, `set_modem`, `set_power`,
  `ble_phy_setchan`, `start_now`, RSSI, footer CRC bit; the baseband, link and RF registers in `v208_radio.h`.
- **SPEC.md:** baseband status bits 5 and 6, timer behaviour, all timing, the AES block.
- **New:** scheduling, state machine, `v208_ccm.h`, `ble_hw.c`. From NimBLE only headers are included; no code was copied.
