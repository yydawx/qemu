/*
 * SpacemiT K3 I2C controller
 *
 * Copyright (c) 2026 Process Mission
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_I2C_SPACEMIT_K3_I2C_H
#define HW_I2C_SPACEMIT_K3_I2C_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "qom/object.h"

#define TYPE_SPACEMIT_K3_I2C "spacemit.k3.i2c"
OBJECT_DECLARE_SIMPLE_TYPE(SpacemitK3I2CState, SPACEMIT_K3_I2C)

#define SPACEMIT_K3_I2C_MMIO_SIZE 0x38

/* Depth of the two FIFOs that PIO FIFO mode adds to the IDBR path. */
#define SPACEMIT_K3_I2C_WFIFO_DEPTH 8
#define SPACEMIT_K3_I2C_RFIFO_DEPTH 16

struct SpacemitK3I2CState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    I2CBus *bus;
    char *bus_name;
    qemu_irq irq;

    uint32_t icr;
    uint32_t isr;
    uint32_t isar;
    uint32_t idbr;
    uint32_t ilcr;
    uint32_t iwcr;
    uint32_t ircr;

    /* Active 7-bit target address while ISR[UB] is set. */
    uint8_t current_addr;

    /* WFIFO entries are 12 bits: an ICR[3:0] control word above the byte. */
    uint16_t wfifo[SPACEMIT_K3_I2C_WFIFO_DEPTH];
    uint8_t wfifo_wptr;
    uint8_t wfifo_rptr;
    uint8_t wfifo_count;
    uint8_t rfifo[SPACEMIT_K3_I2C_RFIFO_DEPTH];
    uint8_t rfifo_wptr;
    uint8_t rfifo_rptr;
    uint8_t rfifo_count;
    /* Set once a transaction ended with STOP; the next one needs TXBEGIN. */
    bool fifo_wait_txbegin;
};

#endif /* HW_I2C_SPACEMIT_K3_I2C_H */
