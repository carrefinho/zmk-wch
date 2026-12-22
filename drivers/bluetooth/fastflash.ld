/*
 * Only the first 128 KB of flash runs without wait states, and an image with
 * Bluetooth is larger. Place what has to be quick first: the link layer, the
 * kernel, the random source and the elliptic curve code of pairing.
 */
*libzmk_wch_bluetooth.a:*(.text .text.*)
*libzmk_wch_entropy.a:*(.text .text.*)
*libkernel.a:*(.text .text.*)
*libarch__riscv__core.a:*(.text .text.*)
*p256-m.c.obj(.text .text.*)
