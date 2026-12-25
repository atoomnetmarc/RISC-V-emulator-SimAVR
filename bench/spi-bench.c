/*
 *
 * Copyright Marc Ketel
 * SPDX-License-Identifier: Apache-2.0
 *
 */

// Runs AVR firmware with a model of the SPI flash and the PSRAM of the board,
// and measures the cycles per RISC-V instruction of the benchmark program.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <avr_ioport.h>
#include <avr_spi.h>
#include <avr_uart.h>
#include <sim_avr.h>
#include <sim_elf.h>
#include <sim_hex.h>

#define MEMORY_SIZE   0x800000u // 8 MiB, the size of the flash and the PSRAM
#define COMMAND_READ  0x03
#define COMMAND_WRITE 0x02
#define CYCLE_LIMIT   20000000000ull

/**
 * An SPI memory that executes the read and write commands.
 */
typedef struct {
    uint8_t data[MEMORY_SIZE];
    uint32_t position; // Bytes received since the chip select.
    uint32_t address;
    uint8_t command;
    uint64_t bytes; // Total bytes transferred.
} memory_t;

static memory_t flash;
static memory_t psram;
static avr_t *avr;
static uint8_t flash_selected;
static uint8_t psram_selected;
static uint8_t psram_mosi;
static uint8_t psram_in;
static uint8_t psram_out;
static uint8_t psram_bits;
static uint64_t instructions;
static uint64_t start_cycle;
static uint64_t stop_cycle;
static uint64_t start_instructions;
static uint64_t stop_instructions;
static uint64_t start_flash_bytes;
static uint64_t start_psram_bytes;
static int done;

/**
 * Returns the byte that the memory sends during the transfer at its position.
 */
static uint8_t memory_output(const memory_t *memory) {
    if (memory->command == COMMAND_READ && memory->position >= 4) {
        return memory->data[memory->address % MEMORY_SIZE];
    }
    return 0xFF;
}

/**
 * Processes a byte that the memory receives.
 */
static void memory_input(memory_t *memory, uint8_t byte) {
    if (memory->position == 0) {
        memory->command = byte;
        memory->address = 0;
    } else if (memory->position < 4) {
        memory->address = (memory->address << 8) | byte;
    } else {
        if (memory->command == COMMAND_WRITE) {
            memory->data[memory->address % MEMORY_SIZE] = byte;
        }
        memory->address++;
    }
    memory->position++;
    memory->bytes++;
}

/**
 * Handles the chip select of the flash.
 */
static void flash_cs_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
    (void)irq;
    (void)param;
    flash_selected = !value;
    flash.position = 0;
}

/**
 * Exchanges a byte with the flash on the hardware SPI port.
 */
static void flash_spi_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
    (void)irq;
    (void)param;
    uint8_t output = 0xFF;
    if (flash_selected) {
        output = memory_output(&flash);
        memory_input(&flash, (uint8_t)value);
    }
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_SPI_GETIRQ(0), SPI_IRQ_INPUT), output);
}

/**
 * Puts the next bit of the PSRAM on its data output.
 */
static void psram_drive(void) {
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('D'), 2), (psram_out >> (7 - psram_bits)) & 1);
}

/**
 * Handles the chip select of the PSRAM.
 */
static void psram_cs_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
    (void)irq;
    (void)param;
    psram_selected = !value;
    psram.position = 0;
    psram_bits = 0;
    psram_out = 0xFF;
}

/**
 * Stores the level of the data input of the PSRAM.
 */
static void psram_mosi_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
    (void)irq;
    (void)param;
    psram_mosi = value != 0;
}

/**
 * Samples a bit on the rising edge and drives a bit on the falling edge.
 */
static void psram_sck_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
    (void)param;
    if (!psram_selected || value == irq->value) {
        return;
    }
    if (value) {
        psram_in = (uint8_t)((psram_in << 1) | psram_mosi);
        psram_bits++;
        return;
    }
    if (psram_bits == 8) {
        memory_input(&psram, psram_in);
        psram_out = memory_output(&psram);
        psram_bits = 0;
    }
    psram_drive();
}

/**
 * Counts RISC-V instructions. The firmware toggles PA0 for each instruction.
 */
static void instruction_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
    (void)irq;
    (void)param;
    static uint32_t previous;
    instructions += (value ^ previous) & 1;
    previous = value;
}

/**
 * Prints the output of the program and measures from '>' to the next character.
 */
static void uart_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
    (void)irq;
    (void)param;
    if (value == '>') {
        start_cycle = avr->cycle;
        start_instructions = instructions;
        start_flash_bytes = flash.bytes;
        start_psram_bytes = psram.bytes;
        return;
    }
    if (start_cycle != 0 && stop_cycle == 0) {
        stop_cycle = avr->cycle;
        stop_instructions = instructions;
        flash.bytes -= start_flash_bytes;
        psram.bytes -= start_psram_bytes;
        double count = (double)(stop_instructions - start_instructions);
        printf("%.1f cycles/instruction, %.0f instructions, %.0f instructions/s at 20 MHz, %.2f flash and %.2f psram bytes/instruction, checksum ",
               (double)(stop_cycle - start_cycle) / count, count,
               20e6 * count / (double)(stop_cycle - start_cycle),
               (double)flash.bytes / count, (double)psram.bytes / count);
    }
    if (value == '\n') {
        done = 1;
    }
    putchar((int)value);
}

/**
 * Connects a function to a pin of a port.
 */
static void watch_pin(char port, int pin, avr_irq_notify_t hook) {
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(port), pin), hook, NULL);
}

int main(int argc, char *argv[]) {
    if (argc != 3) {
        fprintf(stderr, "Usage: %s <firmware.hex> <program.bin>\n", argv[0]);
        return EXIT_FAILURE;
    }

    FILE *file = fopen(argv[2], "rb");
    if (file == NULL || fread(flash.data, 1, MEMORY_SIZE, file) == 0) {
        fprintf(stderr, "Cannot read %s\n", argv[2]);
        return EXIT_FAILURE;
    }
    fclose(file);

    avr = avr_make_mcu_by_name("atmega1284p");
    avr_init(avr);
    elf_firmware_t firmware;
    memset(&firmware, 0, sizeof(firmware));
    sim_setup_firmware(argv[1], 0, &firmware, argv[0]);
    firmware.frequency = 20000000;
    avr_load_firmware(avr, &firmware);

    uint32_t uart_flags = 0;
    avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &uart_flags);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), uart_hook, NULL);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_SPI_GETIRQ(0), SPI_IRQ_OUTPUT), flash_spi_hook, NULL);
    watch_pin('A', IOPORT_IRQ_REG_PORT, instruction_hook);
    watch_pin('A', 6, flash_cs_hook);
    watch_pin('B', 1, psram_cs_hook);
    watch_pin('D', 3, psram_mosi_hook);
    watch_pin('D', 4, psram_sck_hook);

    while (!done && avr->cycle < CYCLE_LIMIT) {
        int state = avr_run(avr);
        if (state == cpu_Crashed || state == cpu_Done) {
            break;
        }
    }
    if (!done) {
        printf("stopped at pc 0x%04x after %llu cycles and %llu instructions\n", avr->pc,
               (unsigned long long)avr->cycle, (unsigned long long)instructions);
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
