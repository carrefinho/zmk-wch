# CH585 NimBLE radio driver: notes

The first version ran encrypted connections on the board (BENCH1.md). The changes made since for replies to empty packets have not.
`test/test_ccm.c` checks AES-CCM, `test/test_time.c` runs `ble_phy.c` on made-up registers with the interrupt delays measured there.

## Turnarounds
**Receive to transmit.** Packet end = bit 6 + length. The handler starts about 7 us after bit 6, so the time comes from when the first word
reached RAM: 13.4 us after bit 6, or 22.2 us if the PDU is empty. For 1 to 4 bytes that is not known, so there the driver also watches for
"received", spinning up to 48 us; such packets are rare.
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

**Spinning:** up to 40 us before a reply's command (an interrupt could be tens of us late), 7 us for the header (15 if empty), the timer lead below.

## Tunables (`volatile int32_t ch585_..._cyc`, 62.4 cycles = 1 us)
| | default, us | change when |
|---|---|---|
| `rx_end_delay_1m` / `_2m` | 5.6 / 4 | replies on air late: raise; early: lower. Moves connection anchors too |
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
| `sync_to_end_1m` / `_2m` | -17.4 / -8.7 | set to `rx_sync_to_end[]` of packets with data; both handlers are about equally late |
| `sync_slack_2m` | 4 | set to 0 once 2M is measured |
| `sync_to_header_1m` / `_2m` | 13.4 / 0 (off) | set to `rx_sync_to_header[]` + interrupt entry (6.8) |
| `sync_to_empty_1m` / `_2m` | 22.2 / 0 (off) | same, from empty packets; replies to only these late: raise; early: lower |
| `header_wait_max`, `watchdog` | 55, 200 | `rx_no_header`; `tx_timeouts` or `rx_stuck` with good packets on air: raise |

Not delays: `ch585_tx_power_code` (0x12, 0-63), `ch585_crcinit_swap` (0, as on the V208). `reply_cmd_left`, `reply_header_left` and
`reply_data_left` in `ch585_radio_stats` are the least cycles ever left before the three deadlines. `clock_resyncs` rises once per deep sleep.

## Unsure
- **Time before the command after an empty packet.** The command is now due 5.4 us earlier there. If the least `reply_cmd_left` seen, 783 cycles,
  was such a packet, about 445 (7 us) remain. If `tx_late` counts, this is where to look.
- The first word of 1 to 4 byte packets: `rx_sync_to_header[]` shows it when one comes. If it is 6.7 us as for longer ones, the watching can go.
- If interrupt 20 is held up beyond 13.4 us after bit 6 (22 if empty), the reply can still be late, by 6.5 us at most with data.
- **`spurious_irqs`.** It counts interrupt 20 whenever neither bit 5 nor bit 6 is set, even if another bit is; the V208 driver counts those as
  `unexpected_bb`, so compare that too if the other build does the same. Nothing is lost or acted on; each costs a short interrupt. Two sources
  are possible, and the code cannot tell which it is: a bit we do not use (iSLER.h writes 0x50 to BB13, which it calls interrupt enable on the
  CH571; if so here, bit 4 interrupts as well as bit 6), or a request latched while a handler runs whose status the driver then clears before
  the next command. To find out: write 0x40 to `0x4000c134` after init and see if the count stops. Not made the default, as it is untested.
- Everything 2M on receive; switching from a dummy of another length; power code to dBm (reported as 0 dBm).
- Calibration is repeated only in `ble_phy_init`, so on HCI reset. `iSLERInit` also toggles interrupt 12 at the controller; left out, it is the port's.
- Central with encrypted packets near 251 bytes: 250 us ahead is just enough, and NimBLE allows no more than 255.

## Where the register code came from
- **iSLER.h, CH584_CH585 branches (MIT, notice kept):** in `ble_phy.c` `set_dev_mode`, `radio_stop`, `radio_prepare`, `set_power`, `dev_init`,
  `tune_*`, `ble_phy_setchan`, both commands, RSSI, footer CRC bit; BB, LL and RF registers in `ch585_radio.h`.
- **SPEC.md:** status bits, timers, all timing, no `RF26` wait, what to save over sleep. **`ref/v208/` (ours, MIT):** AES block, `ch585_ccm.h`,
  `ble_hw.c`, scheduling and the state machine. **New:** the overlap, `ch585_time.h`, sleep and wake. NimBLE: headers included, no code copied.
