![](simavr-running-riscv-emulator-act-test.png)

# RISC-V-emulator-SimAVR

`simavr-host` runs AVR firmware on a simulated ATmega1284P, using simavr. The firmware contains my RISC-V emulator, so you can run the RISC-V Architectural Certification Tests (ACT) or boot Linux on a simulated AVR.

## How it works

- **[`src/main.c`](src/main.c)** is the host program. It loads the firmware, runs the simulation and sends every byte from UART0 to stdout.
- **[`src/vpi.c`](src/vpi.c) / [`src/vpi.h`](src/vpi.h)** is the VPI peripheral, which connects the firmware to the host. It keeps the 64 MiB of RISC-V RAM (address `0x80000000`) in host memory, passes on the exit status and handles calls from the firmware to the host. See [`docs/vpi-host-calls.md`](docs/vpi-host-calls.md) for the registers and calls.

When the AVR sleeps in idle mode, the host program also sleeps until there is input on stdin or the AVR idle tick wakes it.

The simulation stops on one of these events:

- The firmware writes an exit status to the VPI peripheral.
- The AVR enters power-down sleep.
- The AVR stays in a BREAK halt loop (opcode 0x9598).
- The time limit set with `-T` expires.

## Usage

```
pio run -e simavr-host && .pio/build/simavr-host/simavr-host [-v] [-l <address>,<file>] [-b <file>] [-D <disk>] [-N <ifname>] [-S <prefix>] [-R <prefix>] [-T <seconds>] [-C] <firmware.hex> [<test.bin>]
```

| Argument | Meaning |
| :-- | :-- |
| `<firmware.hex>` | AVR firmware (Intel HEX) that contains the RISC-V emulator |
| `<test.bin>` | Optional RISC-V test binary, loaded at `0x80000000`. Its exit code is the test result. |
| `-l <address>,<file>` | Loads an image at a physical address. You can repeat this option. |
| `-b <file>` | Loads the DTB at `0x82200000` |
| `-D <disk>` | Attaches a disk image |
| `-N <ifname>` | Attaches a TAP interface |
| `-S <prefix>` | Writes a snapshot when the process receives `SIGUSR1` |
| `-R <prefix>` | Continues from a snapshot written by Native or SimAVR |
| `-T <seconds>` | Sets a time limit in real time. The default is no limit. |
| `-C` | Sends Ctrl-C to the guest as byte `0x03`, for example to raise `KeyboardInterrupt` in MicroPython. Use `kill` to stop a guest that ignores it. |
| `-v` | Prints more details on stderr |

To boot Linux, load OpenSBI and U-Boot with `-l` and the DTB with `-b`.

## Snapshots

To write a snapshot, start with `-S <prefix>` and send `SIGUSR1` to the host process. The host writes `<prefix>.json` and `<prefix>.bin`, and the simulation continues. To continue from a snapshot, start with `-R <prefix>`.

The firmware and the host exchange the CPU and device state through the last 4 KiB of guest RAM. The DTB reserves that area, so the guest does not use it. Native uses the same JSON format, defined in [`RiscvEmulatorSnapshot.h`](../RISC-V-emulator/include/RiscvEmulatorSnapshot.h).

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
