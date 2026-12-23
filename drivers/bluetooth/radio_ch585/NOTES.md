# CH585 NimBLE radio driver: notes

Never run on hardware. It builds; `test/test_ccm.c` checks AES-CCM, `test/test_time.c` runs `ble_phy.c` on made-up registers.

## Turnarounds
**Receive to transmit.** Packet end = interrupt 20 (corrected by when the header reached RAM) + length, never later than "received" allows.
The transmit command is written at end + 150 - 97 us, to the cycle, with `TXBUF` on a dummy. Only then does the controller run, as nobody
knows how long it takes. Decryption runs before the command and checks the time between blocks. Deadlines, counted from the command:

| | Due | If missed |
|---|---|---|
| command | its time + 1 us | not given; `ble_phy_tx` returns `TX_LATE`, `tx_late` |
| header and first 16 bytes final, `TXBUF` switched | 95 us (preamble: 97, header read: about 105) | stop, `TX_LATE`, `tx_header_late` |
| each later block, and the MIC | 40 us before its first byte is on air | stop in mid-packet, so no valid CRC, `tx_data_late` |

No reply wanted: the ramp-up is stopped, silently if the controller is done within 97 us. If it takes longer, the preamble and part of the
dummy do go out (`tx_cut_on_air`). The dummy claims 255 bytes, 2 ms, so it is always cut before a CRC. Plaintext is never in a buffer the radio sees.

**Transmit to receive.** The receive command is due 67 us after our packet and is given up to 40 us early: early only costs current, late loses
the reply. TMR0 ends the wait only if bit 6 is not set.

**Scheduled transmissions do not overlap.** The controller calls 250 us ahead, so the packet is finished before the command, and lateness is
reported before anything is on air. If the timer interrupt then comes too late, the controller sees a packet lost on air (`tx_timer_late`).

**Spinning:** up to 40 us before a reply's command (an interrupt could be tens of us late), 13 us for the header, the timer lead below.

## Tunables (`volatile int32_t ch585_..._cyc`, 62.4 cycles = 1 us)
| | default, us | change when |
|---|---|---|
| `rx_end_delay_1m` / `_2m` | 7 / 4 | replies on air late: raise; early: lower. Moves connection anchors too |
| `tx_cmd_to_air` | 97 | all transmissions late, scheduled ones too: raise; early: lower |
| `tx_header_by` | 95 | `tx_header_late` counts: raise, 100 at most; stopped replies seen on air: lower |
| `tx_data_ahead` | 40 | MIC errors at the peer on long replies: raise; `tx_data_late` counts: lower, with a sniffer |
| `tx_cmd_poll` | 8 | `tx_worst_late` grows after long encrypted packets: raise |
| `tx_late_max` | 1 | `tx_late` or `tx_timer_late` count and some lateness is acceptable: raise |
| `tx_time_left_min` | 5 | `tx_worst_late` grows on scheduled starts: raise |
| `tx_timer_lead` | 50 | `tx_timer_late` counts: raise; it is spinning, so lower it if it never does |
| `rx_open_early` | 20 | connection events missed, `rx_worst_late` above it: raise; costs receive current |
| `reply_open_early` | 40 | the peer's replies missed: raise |
| `rx_cmd_to_listen` | 81 | both of the above at once: raise |
| `rx_timeout_margin` | 20 | `rx_timeouts` though the sniffer shows a packet: raise |
| `sync_to_end_1m` / `_2m` | -17.4 / -8.7 | set to `rx_sync_to_end[]` less about 1 us of interrupt entry |
| `sync_slack_2m` | 4 | set to 0 once 2M is measured |
| `sync_to_header_1m` / `_2m` | 13.4 / 0 (off) | set from `rx_sync_to_header[]` |
| `header_wait_max`, `watchdog` | 30, 200 | `rx_no_header`; `tx_timeouts` or `rx_stuck` with good packets on air: raise |

Not delays: `ch585_tx_power_code` (0x12, 0-63), `ch585_crcinit_swap` (0, as on the V208). `reply_cmd_left`, `reply_header_left` and
`reply_data_left` in `ch585_radio_stats` are the least cycles ever left before the three deadlines. `clock_resyncs` rises once per deep sleep.

## Unsure
- **Whether the controller fits in the 95 us after the command, on this CPU.** Look at `reply_header_left` first. NimBLE and `memcpy` must be in RAM.
- `rx_end_delay_1m`: SPEC.md suggests 8 us; set to 7 because the V208's estimate came out 2 us too high.
- SPEC.md's bit 6 "20 us into the PDU" and its time to bit 0 differ by about 5 us. This only shifts the receive window, inside its margin.
- Everything 2M on receive; AES while the radio is on; switching from a dummy of another length; power code to dBm (reported as 0 dBm).
- Calibration is repeated only in `ble_phy_init`, so on HCI reset. `iSLERInit` also toggles interrupt 12 at the controller; left out, it is the port's.
- Central with encrypted packets near 251 bytes: 250 us ahead is just enough, and NimBLE allows no more than 255.

## Where the register code came from
- **iSLER.h, CH584_CH585 branches (MIT, notice kept):** in `ble_phy.c` `set_dev_mode`, `radio_stop`, `radio_prepare`, `set_power`, `dev_init`,
  `tune_*`, `ble_phy_setchan`, both commands, RSSI, footer CRC bit; BB, LL and RF registers in `ch585_radio.h`.
- **SPEC.md:** status bits, timers, all timing, no `RF26` wait, what to save over sleep. **`ref/v208/` (ours, MIT):** AES block, `ch585_ccm.h`,
  `ble_hw.c`, scheduling and the state machine. **New:** the overlap, `ch585_time.h`, sleep and wake. NimBLE: headers included, no code copied.
