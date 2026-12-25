/*
 * Copyright Marc Ketel
 * SPDX-License-Identifier: Apache-2.0
 */

.section .init
.globl _start
_start:
    call main
    /* Power off a board with a SYSCON device. Other boards ignore the store. */
    li t0, 0x00100000
    li t1, 0x5555
    sw t1, 0(t0)
1:  j 1b
