/**
 * @file main.c
 * @brief A benchmark: small programs with loads, stores, calls, branches,
 * shifts, multiplications and divisions.
 *
 * It writes ">", runs the programs, and writes a checksum of their results.
 *
 * @copyright Marc Ketel
 * SPDX-License-Identifier: Apache-2.0
 */

#define UART_TX (*(volatile unsigned char *)0x10000000)

#define SIEVE_SIZE 128
#define SORT_SIZE  24
#define TEXT_SIZE  32

static unsigned char sieve[SIEVE_SIZE];
static int numbers[SORT_SIZE];
static unsigned char text[TEXT_SIZE];

/* volatile, so that a compiler does not calculate the results itself. */
static volatile unsigned seed;

/* The number of primes below SIEVE_SIZE. */
static unsigned count_primes(void)
{
    unsigned count = 0;

    for (int i = 0; i < SIEVE_SIZE; i++) {
        sieve[i] = 1;
    }
    for (int i = 2; i < SIEVE_SIZE; i++) {
        if (sieve[i]) {
            count++;
            for (int j = i + i; j < SIEVE_SIZE; j += i) {
                sieve[j] = 0;
            }
        }
    }
    return count;
}

/* A linear congruential generator, with 1 multiplication. */
static unsigned next_random(unsigned value) { return value * 1103515245 + 12345; }

/* Sorts random numbers and returns a sum that depends on their order. */
static unsigned sort_numbers(unsigned value)
{
    unsigned sum = 0;

    for (int i = 0; i < SORT_SIZE; i++) {
        value = next_random(value);
        numbers[i] = (int)value >> 8;
    }
    for (int i = 1; i < SORT_SIZE; i++) {
        int number = numbers[i];
        int j = i;
        while (j > 0 && numbers[j - 1] > number) {
            numbers[j] = numbers[j - 1];
            j--;
        }
        numbers[j] = number;
    }
    for (int i = 0; i < SORT_SIZE; i++) {
        sum = (sum << 1) + (unsigned)numbers[i];
    }
    return sum;
}

/* The CRC-32 of a text, 1 bit at a time. */
static unsigned crc_text(unsigned crc)
{
    for (int i = 0; i < TEXT_SIZE; i++) {
        text[i] = (unsigned char)('A' + i);
    }
    for (int i = 0; i < TEXT_SIZE; i++) {
        crc ^= text[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = crc & 1 ? (crc >> 1) ^ 0xEDB88320 : crc >> 1;
        }
    }
    return crc;
}

/* The sum of the decimal digits of random numbers. */
static unsigned sum_digits(unsigned value)
{
    unsigned sum = 0;

    for (int i = 0; i < 4; i++) {
        value = next_random(value);
        for (unsigned rest = value; rest; rest /= 10) {
            sum += rest % 10;
        }
    }
    return sum;
}

int main(void)
{
    unsigned sum;

    UART_TX = '>';
    sum = count_primes() + seed;
    sum = next_random(sum) ^ sort_numbers(sum);
    sum = next_random(sum) ^ crc_text(sum);
    sum = next_random(sum) ^ sum_digits(sum);
    for (int i = 0; i < 8; i++) {
        unsigned digit = sum >> 28;
        UART_TX = (unsigned char)(digit < 10 ? '0' + digit : 'A' - 10 + digit);
        sum <<= 4;
    }
    UART_TX = '\n';
    return 0;
}
