/* c5-fpv-usb fork of C5VRX: the two pin moves, in one place.
 *
 * BUS_CLK_GPIO   PARLIO TX bit clock out on the MTMS back pad, so the P4 bridge
 *                can sample the 6 bit DAC bus. Upstream leaves it unrouted.
 * WITNESS_GPIO   The sync tracker's internal loop-back of the DAC bus, moved
 *                from GPIO2 (now the clock) to GPIO27, the XIAO user LED net.
 *                It only has to be readable inside the chip; the LED glows
 *                faintly while it runs. Register names for this pin are spelled
 *                out (IO_MUX_GPIO27_REG, GPIO_FUNC27_*, GPIO_PIN27_*) in
 *                sync_output_probe.c and must change with it. */
#pragma once

#define BUS_CLK_GPIO    2
#define WITNESS_GPIO    27

/* BOOT pad (GPIO28) is the command line from the P4 (UART RX, 115200, idle
 * high). It is a strapping pin: high at reset = normal boot, which the P4's idle
 * line gives. The BOOT button is therefore not read as a menu key. */
#define CMD_RX_GPIO     28
#define CMD_BAUD        115200
#define FORK_BOOT_BUTTON_ENABLED 0
