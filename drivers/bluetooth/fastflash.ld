/*
 * Only the first 128 KB of flash runs without wait states, and an image with
 * Bluetooth is larger. Place what has to be quick first: the link layer, the
 * kernel, the random source, the elliptic curve code of pairing, and memcpy
 * and friends. With those in slow flash, encrypted replies to 60-byte packets
 * were 9 us late and the connection dropped.
 */
*libzmk_wch_bluetooth.a:*(.text .text.*)
*libzmk_wch_entropy.a:*(.text .text.*)
*libkernel.a:*(.text .text.*)
*libarch__riscv__core.a:*(.text .text.*)
*p256-m.c.obj(.text .text.*)
*libc.a:*mem*(.text .text.*)
