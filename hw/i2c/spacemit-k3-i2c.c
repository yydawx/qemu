/*
 * SpacemiT K3 I2C controller
 *
 * Copyright (c) 2026 Process Mission
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Only master mode is modelled, through the IDBR or through the FIFOs in PIO
 * mode, and each byte completes within the MMIO access that triggers it.
 * Slave mode, high-speed mode and DMA are not implemented yet.
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/spacemit-k3-i2c.h"
#include "migration/vmstate.h"

#define K3_I2C_ICR              0x00
#define K3_I2C_ISR              0x04
#define K3_I2C_ISAR             0x08
#define K3_I2C_IDBR             0x0c
#define K3_I2C_ILCR             0x10
#define K3_I2C_IWCR             0x14
#define K3_I2C_IRCR             0x18
#define K3_I2C_IBMR             0x1c
#define K3_I2C_WFIFO            0x20
#define K3_I2C_WFIFO_WPTR       0x24
#define K3_I2C_WFIFO_RPTR       0x28
#define K3_I2C_RFIFO            0x2c
#define K3_I2C_RFIFO_WPTR       0x30
#define K3_I2C_RFIFO_RPTR       0x34

#define K3_I2C_ICR_START        BIT(0)
#define K3_I2C_ICR_STOP         BIT(1)
#define K3_I2C_ICR_ACKNAK       BIT(2)
#define K3_I2C_ICR_TB           BIT(3)
#define K3_I2C_ICR_TXBEGIN      BIT(4)
#define K3_I2C_ICR_FIFOEN       BIT(5)
#define K3_I2C_ICR_DMA_EN       BIT(7)
#define K3_I2C_ICR_UR           BIT(10)
#define K3_I2C_ICR_RSTREQ       BIT(11)
#define K3_I2C_ICR_MA           BIT(12)
/*
 * SCLE is retained in ICR; physical SCL clock generation is not modelled, so
 * master-mode transfers are gated only on IUE.
 */
#define K3_I2C_ICR_SCLE         BIT(13)
#define K3_I2C_ICR_IUE          BIT(14)
#define K3_I2C_ICR_RSVD         BIT(15)
#define K3_I2C_ICR_ALDIE        BIT(18)
#define K3_I2C_ICR_ITEIE        BIT(19)
#define K3_I2C_ICR_DRFIE        BIT(20)
#define K3_I2C_ICR_BEIE         BIT(22)
#define K3_I2C_ICR_SADIE        BIT(23)
#define K3_I2C_ICR_SSDIE        BIT(24)
#define K3_I2C_ICR_MSDIE        BIT(25)
#define K3_I2C_ICR_MSDE         BIT(26)
#define K3_I2C_ICR_TXDONEIE     BIT(27)
#define K3_I2C_ICR_TXEIE        BIT(28)
#define K3_I2C_ICR_RXHFIE       BIT(29)
#define K3_I2C_ICR_RXFIE        BIT(30)
#define K3_I2C_ICR_RXOVIE       BIT(31)

/* The control word that every WFIFO entry carries for its byte. */
#define K3_I2C_ICR_WORD_MASK    (K3_I2C_ICR_START | K3_I2C_ICR_STOP | \
                                 K3_I2C_ICR_ACKNAK | K3_I2C_ICR_TB)

/* Command bits are dropped while the unit is disabled. */
#define K3_I2C_ICR_CMD_MASK     (K3_I2C_ICR_WORD_MASK | K3_I2C_ICR_MA)

#define K3_I2C_ISR_RWM          BIT(13)
#define K3_I2C_ISR_ACKNAK       BIT(14)
#define K3_I2C_ISR_UB           BIT(15)
/* IBB and EBB report activity of other masters, which are not modelled. */
#define K3_I2C_ISR_ITE          BIT(19)
#define K3_I2C_ISR_IRF          BIT(20)
#define K3_I2C_ISR_GCAD         BIT(21)
#define K3_I2C_ISR_BED          BIT(22)
#define K3_I2C_ISR_MSD          BIT(26)
#define K3_I2C_ISR_TXDONE       BIT(27)
#define K3_I2C_ISR_TXE          BIT(28)
#define K3_I2C_ISR_RXHF         BIT(29)
#define K3_I2C_ISR_RXF          BIT(30)
#define K3_I2C_ISR_RXOV         BIT(31)

/* Interrupt enables that pair with the status bit at the same position. */
#define K3_I2C_IRQ_LEVEL_MASK   (K3_I2C_ICR_ALDIE | K3_I2C_ICR_ITEIE | \
                                 K3_I2C_ICR_DRFIE | K3_I2C_ICR_BEIE | \
                                 K3_I2C_ICR_SADIE | K3_I2C_ICR_SSDIE | \
                                 K3_I2C_ICR_TXDONEIE | K3_I2C_ICR_TXEIE | \
                                 K3_I2C_ICR_RXHFIE | K3_I2C_ICR_RXFIE | \
                                 K3_I2C_ICR_RXOVIE)

/*
 * ISR bits 31:18 clear on a write of 1, except for reserved bit 25.  GCAD and
 * MSD have no interrupt enable at the same position, so they are not part of
 * K3_I2C_IRQ_LEVEL_MASK.
 */
#define K3_I2C_ISR_W1C_MASK     (K3_I2C_IRQ_LEVEL_MASK | \
                                 K3_I2C_ISR_GCAD | K3_I2C_ISR_MSD)
#define K3_I2C_ISAR_MASK        0x7f
#define K3_I2C_IDBR_MASK        0xff
#define K3_I2C_WFIFO_ENTRY_MASK 0xfff
#define K3_I2C_IWCR_MASK        0x7fff
#define K3_I2C_IRCR_MASK        0xff
#define K3_I2C_FIFO_PTR_MASK    0xf

#define K3_I2C_IBMR_SDA         BIT(0)
#define K3_I2C_IBMR_SCL         BIT(1)

/* Reset values from the K3 user manual, section 14.7.4. */
#define K3_I2C_ICR_RESET        0x200
#define K3_I2C_ILCR_RESET       UINT32_C(0x082cbb56)
#define K3_I2C_IWCR_RESET       0x143a
#define K3_I2C_IRCR_RESET       0x9

static void spacemit_k3_i2c_update_irq(SpacemitK3I2CState *s)
{
    uint32_t level = s->icr & s->isr & K3_I2C_IRQ_LEVEL_MASK;

    /* ICR[MSDIE] has no status bit at the same position as ISR[MSD]. */
    if ((s->icr & K3_I2C_ICR_MSDIE) && (s->isr & K3_I2C_ISR_MSD)) {
        level |= K3_I2C_ISR_MSD;
    }

    qemu_set_irq(s->irq, !!level);
}

static void spacemit_k3_i2c_reset_registers(SpacemitK3I2CState *s)
{
    s->icr = K3_I2C_ICR_RESET;
    s->isr = 0;
    s->isar = 0;
    s->idbr = 0;
    s->ilcr = K3_I2C_ILCR_RESET;
    s->iwcr = K3_I2C_IWCR_RESET;
    s->ircr = K3_I2C_IRCR_RESET;
    s->current_addr = 0;

    memset(s->wfifo, 0, sizeof(s->wfifo));
    memset(s->rfifo, 0, sizeof(s->rfifo));
    s->wfifo_wptr = 0;
    s->wfifo_rptr = 0;
    s->wfifo_count = 0;
    s->rfifo_wptr = 0;
    s->rfifo_rptr = 0;
    s->rfifo_count = 0;
    s->fifo_wait_txbegin = false;
}

static void spacemit_k3_i2c_end_transfer(SpacemitK3I2CState *s)
{
    i2c_end_transfer(s->bus);
    s->isr &= ~(K3_I2C_ISR_UB | K3_I2C_ISR_RWM);
    s->current_addr = 0;
}

/* STOP and master abort release the bus and report the Stop condition. */
static void spacemit_k3_i2c_stop(SpacemitK3I2CState *s)
{
    if (s->isr & K3_I2C_ISR_UB) {
        spacemit_k3_i2c_end_transfer(s);
        if (s->icr & K3_I2C_ICR_MSDE) {
            s->isr |= K3_I2C_ISR_MSD;
        }
    }
}

/* A received byte goes to the RX FIFO in FIFO mode; a full FIFO drops it. */
static void spacemit_k3_i2c_push_rfifo(SpacemitK3I2CState *s, uint8_t byte)
{
    if (s->rfifo_count == SPACEMIT_K3_I2C_RFIFO_DEPTH) {
        s->isr |= K3_I2C_ISR_RXOV;
        return;
    }
    s->rfifo[s->rfifo_wptr] = byte;
    s->rfifo_wptr = (s->rfifo_wptr + 1) % SPACEMIT_K3_I2C_RFIFO_DEPTH;
    s->rfifo_count++;
    /* Half full and full are the levels that software waits for. */
    if (s->rfifo_count >= SPACEMIT_K3_I2C_RFIFO_DEPTH / 2) {
        s->isr |= K3_I2C_ISR_RXHF;
    }
    if (s->rfifo_count == SPACEMIT_K3_I2C_RFIFO_DEPTH) {
        s->isr |= K3_I2C_ISR_RXF;
    }
}

/*
 * START with TB sends the 7-bit address with the direction in bit 0.  FIFO
 * mode reports its progress in the FIFO status bits, so only the IDBR path
 * raises ITE here.  Returns false when the address was NAKed.
 */
static bool spacemit_k3_i2c_start(SpacemitK3I2CState *s, uint8_t address)
{
    uint8_t target = address >> 1;
    bool recv = address & 1;

    /* The I2C core requires FINISH before it can select a different target. */
    if ((s->isr & K3_I2C_ISR_UB) && target != s->current_addr) {
        i2c_end_transfer(s->bus);
    }

    if (i2c_start_transfer(s->bus, target, recv)) {
        /*
         * A NAKed address aborts the transaction with a Stop condition.
         * Initial address NAKs (UB == 0) leave MSD clear; repeated-START
         * NAKs abort an active transaction and report MSD when MSDE is set.
         */
        if (s->isr & K3_I2C_ISR_UB) {
            spacemit_k3_i2c_stop(s);
        } else {
            spacemit_k3_i2c_end_transfer(s);
        }
        s->isr |= K3_I2C_ISR_BED | K3_I2C_ISR_ACKNAK;
        return false;
    }

    s->current_addr = target;
    s->isr |= K3_I2C_ISR_UB;
    if (!(s->icr & K3_I2C_ICR_FIFOEN)) {
        s->isr |= K3_I2C_ISR_ITE;
    }
    if (recv) {
        s->isr |= K3_I2C_ISR_RWM;
    } else {
        s->isr &= ~K3_I2C_ISR_RWM;
    }
    s->isr &= ~K3_I2C_ISR_ACKNAK;
    return true;
}

/*
 * TB without START sends one byte, or receives one into the IDBR or, in FIFO
 * mode, into the RX FIFO.  Returns false when a sent byte was NAKed.
 */
static bool spacemit_k3_i2c_transfer_byte(SpacemitK3I2CState *s, uint8_t data)
{
    bool fifo = s->icr & K3_I2C_ICR_FIFOEN;

    if (s->isr & K3_I2C_ISR_RWM) {
        uint8_t byte = i2c_recv(s->bus);

        if (s->icr & K3_I2C_ICR_ACKNAK) {
            i2c_nack(s->bus);
        }
        if (fifo) {
            spacemit_k3_i2c_push_rfifo(s, byte);
        } else {
            s->idbr = byte;
            s->isr |= K3_I2C_ISR_IRF;
        }
        /* A master-receive NAK is not a bus error. */
        s->isr &= ~K3_I2C_ISR_ACKNAK;
        if (s->icr & K3_I2C_ICR_ACKNAK) {
            s->isr |= K3_I2C_ISR_ACKNAK;
        }
        return true;
    }

    /*
     * A NAKed byte aborts the transaction with an automatic Stop condition.
     * Only BED (and MSD if enabled) is reported for it, so ITE stays clear.
     */
    if (i2c_send(s->bus, data)) {
        spacemit_k3_i2c_stop(s);
        s->isr |= K3_I2C_ISR_BED | K3_I2C_ISR_ACKNAK;
        return false;
    }
    if (!fifo) {
        s->isr |= K3_I2C_ISR_ITE;
    }
    s->isr &= ~K3_I2C_ISR_ACKNAK;
    return true;
}

/*
 * Runs the queued WFIFO entries on the bus.  Each entry carries the ICR[3:0]
 * control word for its byte, which is copied into the ICR as on hardware.
 * The run stops when the FIFO is empty, a NAK aborts the transaction, or a
 * STOP ends it.
 */
static void spacemit_k3_i2c_run_fifo(SpacemitK3I2CState *s)
{
    bool ended = false;

    if (s->icr & K3_I2C_ICR_DMA_EN) {
        /* DMA moves the entries without software, which is not modelled. */
        qemu_log_mask(LOG_UNIMP, "%s: FIFO mode with DMA enabled\n",
                      __func__);
        return;
    }

    /*
     * Nothing runs while the unit is off or a new transaction awaits
     * TXBEGIN.
     */
    if (!(s->icr & K3_I2C_ICR_IUE) || s->fifo_wait_txbegin ||
        !s->wfifo_count) {
        return;
    }

    while (!ended && s->wfifo_count) {
        uint16_t entry = s->wfifo[s->wfifo_rptr];
        uint32_t word = entry >> 8;
        uint8_t byte = entry;

        s->wfifo_rptr = (s->wfifo_rptr + 1) % SPACEMIT_K3_I2C_WFIFO_DEPTH;
        s->wfifo_count--;
        /* TB clears once the byte is done, as it does in the IDBR path. */
        s->icr = (s->icr & ~K3_I2C_ICR_WORD_MASK) |
                 (word & ~K3_I2C_ICR_TB);

        /* An entry without TB only updates the command word above. */
        if (word & K3_I2C_ICR_START) {
            /* START needs TB, as it does in the IDBR path. */
            if (word & K3_I2C_ICR_TB) {
                ended = !spacemit_k3_i2c_start(s, byte);
            }
        } else if ((word & K3_I2C_ICR_TB) && (s->isr & K3_I2C_ISR_UB)) {
            ended = !spacemit_k3_i2c_transfer_byte(s, byte);
        }
        if (!ended && (word & K3_I2C_ICR_TB) && (word & K3_I2C_ICR_STOP)) {
            spacemit_k3_i2c_stop(s);
            /* A STOP ends the transaction; the next one waits for TXBEGIN. */
            s->isr |= K3_I2C_ISR_TXDONE;
            s->icr &= ~K3_I2C_ICR_TXBEGIN;
            s->fifo_wait_txbegin = true;
            ended = true;
        } else if (ended) {
            /*
             * A NAKed address or byte ended the transaction with its own
             * Stop.  It gates the FIFO like a normal Stop, but TXDONE marks
             * the transaction software queued as completed, so it stays
             * clear for an abnormal end.
             */
            s->icr &= ~K3_I2C_ICR_TXBEGIN;
            s->fifo_wait_txbegin = true;
        }
    }

    /* Software refills the FIFO once it has drained. */
    if (!s->wfifo_count) {
        s->isr |= K3_I2C_ISR_TXE;
    }
}

static void spacemit_k3_i2c_write_icr(SpacemitK3I2CState *s, uint64_t value)
{
    uint32_t val = value & ~K3_I2C_ICR_RSVD;
    bool fifo_was_on = s->icr & K3_I2C_ICR_FIFOEN;

    if (val & K3_I2C_ICR_UR) {
        /*
         * A software unit reset keeps the slave address in ISAR.  For
         * simplicity the reset completes immediately and returns ICR to its
         * reset value rather than latching UR until software writes 0.
         */
        uint32_t isar = s->isar;

        i2c_end_transfer(s->bus);
        spacemit_k3_i2c_reset_registers(s);
        s->isar = isar;
        spacemit_k3_i2c_update_irq(s);
        return;
    }

    /* ICR[I2C_BUS_RESET_REQ] clears itself once the bus reset is done. */
    s->icr = val & ~K3_I2C_ICR_RSTREQ;
    if (val & K3_I2C_ICR_RSTREQ) {
        spacemit_k3_i2c_end_transfer(s);
    }

    if (!(val & K3_I2C_ICR_IUE)) {
        /* A disabled unit does not master any transaction. */
        s->icr &= ~K3_I2C_ICR_CMD_MASK;
        if (s->isr & K3_I2C_ISR_UB) {
            spacemit_k3_i2c_end_transfer(s);
        }
    } else if (val & K3_I2C_ICR_MA) {
        /*
         * Master abort sends a Stop without transmitting a byte.  In FIFO
         * mode it ends the transaction the way a queued STOP does.
         */
        bool was_busy = s->isr & K3_I2C_ISR_UB;

        spacemit_k3_i2c_stop(s);
        if (was_busy && (s->icr & K3_I2C_ICR_FIFOEN)) {
            s->isr |= K3_I2C_ISR_TXDONE;
            s->icr &= ~K3_I2C_ICR_TXBEGIN;
            s->fifo_wait_txbegin = true;
        }
        /* MA clears once executed, so a later TB does not abort again. */
        s->icr &= ~K3_I2C_ICR_MA;
    } else if (val & K3_I2C_ICR_FIFOEN) {
        if (!fifo_was_on) {
            s->fifo_wait_txbegin = false;
            if (!s->wfifo_count) {
                s->isr |= K3_I2C_ISR_TXE;
            }
        }
        if ((val & K3_I2C_ICR_TXBEGIN) && s->fifo_wait_txbegin) {
            s->fifo_wait_txbegin = false;
            /* A queued new transaction supersedes the previous TXE. */
            if (s->wfifo_count && !(val & K3_I2C_ICR_DMA_EN) &&
                (s->isr & K3_I2C_ISR_TXE)) {
                s->isr &= ~K3_I2C_ISR_TXE;
                spacemit_k3_i2c_update_irq(s);
            }
        }
        if (!(s->isr & K3_I2C_ISR_TXE)) {
            spacemit_k3_i2c_run_fifo(s);
        }
    } else if (val & K3_I2C_ICR_START) {
        if (val & K3_I2C_ICR_TB) {
            if (spacemit_k3_i2c_start(s, s->idbr) &&
                (val & K3_I2C_ICR_STOP)) {
                spacemit_k3_i2c_stop(s);
            }
        }
    } else if (val & K3_I2C_ICR_TB) {
        if (s->isr & K3_I2C_ISR_UB) {
            if (spacemit_k3_i2c_transfer_byte(s, s->idbr) &&
                (val & K3_I2C_ICR_STOP)) {
                spacemit_k3_i2c_stop(s);
            }
        }
    }

    /*
     * TB clears once the byte is sent or received.  A TB that found no
     * transaction to advance is dropped the same way, so it never reads back
     * as 1.  STOP without TB only takes effect with a subsequent TB; sending
     * a Stop without a byte uses ICR[MA].
     */
    s->icr &= ~K3_I2C_ICR_TB;
    spacemit_k3_i2c_update_irq(s);
}

/* Only PIO software fills the WFIFO, one control word and byte at a time. */
static void spacemit_k3_i2c_write_wfifo(SpacemitK3I2CState *s, uint64_t value)
{
    if (!(s->icr & K3_I2C_ICR_FIFOEN)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: WFIFO write outside FIFO mode\n",
                      __func__);
        return;
    }
    if (s->icr & K3_I2C_ICR_DMA_EN) {
        qemu_log_mask(LOG_UNIMP, "%s: WFIFO fill by DMA\n", __func__);
        return;
    }
    if (s->wfifo_count == SPACEMIT_K3_I2C_WFIFO_DEPTH) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: write to a full WFIFO\n", __func__);
        return;
    }

    s->wfifo[s->wfifo_wptr] = value & K3_I2C_WFIFO_ENTRY_MASK;
    s->wfifo_wptr = (s->wfifo_wptr + 1) % SPACEMIT_K3_I2C_WFIFO_DEPTH;
    s->wfifo_count++;

    /* TXE is a latched refill request; software clears it to start draining. */
    if (!(s->isr & K3_I2C_ISR_TXE)) {
        spacemit_k3_i2c_run_fifo(s);
    }
    spacemit_k3_i2c_update_irq(s);
}

/* Software flushes a FIFO by writing 0 to one of its pointer registers. */
static void spacemit_k3_i2c_write_fifo_ptr(uint8_t *wptr, uint8_t *rptr,
                                           uint8_t *count, uint64_t value)
{
    /* The manual defines only a write of 0, which flushes the FIFO. */
    if (value & K3_I2C_FIFO_PTR_MASK) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: FIFO pointer write 0x%" PRIx64 "\n",
                      __func__, value);
        return;
    }
    *wptr = 0;
    *rptr = 0;
    *count = 0;
}

/* Reading the RFIFO takes the oldest byte that the unit received. */
static uint8_t spacemit_k3_i2c_pop_rfifo(SpacemitK3I2CState *s)
{
    uint8_t byte;

    if (!s->rfifo_count) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: read from an empty RFIFO\n",
                      __func__);
        return 0;
    }
    byte = s->rfifo[s->rfifo_rptr];
    s->rfifo_rptr = (s->rfifo_rptr + 1) % SPACEMIT_K3_I2C_RFIFO_DEPTH;
    s->rfifo_count--;
    return byte;
}

static uint64_t spacemit_k3_i2c_read(void *opaque, hwaddr addr,
                                     unsigned int size)
{
    SpacemitK3I2CState *s = SPACEMIT_K3_I2C(opaque);

    switch (addr) {
    case K3_I2C_ICR:
        return s->icr;
    case K3_I2C_ISR:
        return s->isr;
    case K3_I2C_ISAR:
        return s->isar;
    case K3_I2C_IDBR:
        return s->idbr;
    case K3_I2C_ILCR:
        return s->ilcr;
    case K3_I2C_IWCR:
        return s->iwcr;
    case K3_I2C_IRCR:
        return s->ircr;
    case K3_I2C_IBMR:
        /*
         * A byte finishes with the write that triggers it, so software never
         * observes the lines driven low and both of them read back high.
         */
        return K3_I2C_IBMR_SCL | K3_I2C_IBMR_SDA;
    case K3_I2C_WFIFO:
        /* The manual does not define what a read of the TX FIFO returns. */
        qemu_log_mask(LOG_UNIMP, "%s: WFIFO read\n", __func__);
        return 0;
    case K3_I2C_WFIFO_WPTR:
        return s->wfifo_wptr;
    case K3_I2C_WFIFO_RPTR:
        return s->wfifo_rptr;
    case K3_I2C_RFIFO:
        return spacemit_k3_i2c_pop_rfifo(s);
    case K3_I2C_RFIFO_WPTR:
        return s->rfifo_wptr;
    case K3_I2C_RFIFO_RPTR:
        return s->rfifo_rptr;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: read at undefined offset 0x%" HWADDR_PRIx "\n",
                      __func__, addr);
        return 0;
    }
}

static void spacemit_k3_i2c_write(void *opaque, hwaddr addr, uint64_t value,
                                  unsigned int size)
{
    SpacemitK3I2CState *s = SPACEMIT_K3_I2C(opaque);

    switch (addr) {
    case K3_I2C_ICR:
        spacemit_k3_i2c_write_icr(s, value);
        break;
    case K3_I2C_ISR: {
        uint32_t clear = value & K3_I2C_ISR_W1C_MASK;
        bool txe_pending = s->isr & K3_I2C_ISR_TXE;

        /* Interrupt status bits clear on a write of 1. */
        s->isr &= ~clear;
        spacemit_k3_i2c_update_irq(s);
        if (txe_pending && (clear & K3_I2C_ISR_TXE) &&
            (s->icr & K3_I2C_ICR_FIFOEN)) {
            spacemit_k3_i2c_run_fifo(s);
            spacemit_k3_i2c_update_irq(s);
        }
        break;
    }
    case K3_I2C_ISAR:
        s->isar = value & K3_I2C_ISAR_MASK;
        break;
    case K3_I2C_IDBR:
        s->idbr = value & K3_I2C_IDBR_MASK;
        break;
    case K3_I2C_ILCR:
        s->ilcr = value;
        break;
    case K3_I2C_IWCR:
        s->iwcr = value & K3_I2C_IWCR_MASK;
        break;
    case K3_I2C_IRCR:
        s->ircr = value & K3_I2C_IRCR_MASK;
        break;
    case K3_I2C_IBMR:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write to read-only IBMR\n", __func__);
        break;
    case K3_I2C_WFIFO:
        spacemit_k3_i2c_write_wfifo(s, value);
        break;
    case K3_I2C_WFIFO_WPTR:
    case K3_I2C_WFIFO_RPTR:
        spacemit_k3_i2c_write_fifo_ptr(&s->wfifo_wptr, &s->wfifo_rptr,
                                       &s->wfifo_count, value);
        break;
    case K3_I2C_RFIFO:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write to read-only RFIFO\n", __func__);
        break;
    case K3_I2C_RFIFO_WPTR:
    case K3_I2C_RFIFO_RPTR:
        spacemit_k3_i2c_write_fifo_ptr(&s->rfifo_wptr, &s->rfifo_rptr,
                                       &s->rfifo_count, value);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write at undefined offset 0x%" HWADDR_PRIx "\n",
                      __func__, addr);
        break;
    }
}

static const MemoryRegionOps spacemit_k3_i2c_ops = {
    .read = spacemit_k3_i2c_read,
    .write = spacemit_k3_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void spacemit_k3_i2c_reset_hold(Object *obj, ResetType type)
{
    SpacemitK3I2CState *s = SPACEMIT_K3_I2C(obj);

    i2c_end_transfer(s->bus);
    spacemit_k3_i2c_reset_registers(s);
    spacemit_k3_i2c_update_irq(s);
}

/* The interrupt line is not migrated, so drive it again from the registers. */
static int spacemit_k3_i2c_post_load(void *opaque, int version_id)
{
    SpacemitK3I2CState *s = SPACEMIT_K3_I2C(opaque);

    /*
     * The FIFO indexes come from the stream.  Validate both bounds and ring
     * consistency so a corrupted stream cannot index past the arrays.
     */
    if (s->wfifo_wptr >= SPACEMIT_K3_I2C_WFIFO_DEPTH ||
        s->wfifo_rptr >= SPACEMIT_K3_I2C_WFIFO_DEPTH ||
        s->wfifo_count > SPACEMIT_K3_I2C_WFIFO_DEPTH ||
        (s->wfifo_rptr + s->wfifo_count) % SPACEMIT_K3_I2C_WFIFO_DEPTH !=
            s->wfifo_wptr ||
        s->rfifo_wptr >= SPACEMIT_K3_I2C_RFIFO_DEPTH ||
        s->rfifo_rptr >= SPACEMIT_K3_I2C_RFIFO_DEPTH ||
        s->rfifo_count > SPACEMIT_K3_I2C_RFIFO_DEPTH ||
        (s->rfifo_rptr + s->rfifo_count) % SPACEMIT_K3_I2C_RFIFO_DEPTH !=
            s->rfifo_wptr) {
        return -EINVAL;
    }

    spacemit_k3_i2c_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_spacemit_k3_i2c = {
    .name = TYPE_SPACEMIT_K3_I2C,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = spacemit_k3_i2c_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(icr, SpacemitK3I2CState),
        VMSTATE_UINT32(isr, SpacemitK3I2CState),
        VMSTATE_UINT32(isar, SpacemitK3I2CState),
        VMSTATE_UINT32(idbr, SpacemitK3I2CState),
        VMSTATE_UINT32(ilcr, SpacemitK3I2CState),
        VMSTATE_UINT32(iwcr, SpacemitK3I2CState),
        VMSTATE_UINT32(ircr, SpacemitK3I2CState),
        VMSTATE_UINT8(current_addr, SpacemitK3I2CState),
        VMSTATE_UINT16_ARRAY(wfifo, SpacemitK3I2CState,
                             SPACEMIT_K3_I2C_WFIFO_DEPTH),
        VMSTATE_UINT8(wfifo_wptr, SpacemitK3I2CState),
        VMSTATE_UINT8(wfifo_rptr, SpacemitK3I2CState),
        VMSTATE_UINT8(wfifo_count, SpacemitK3I2CState),
        VMSTATE_UINT8_ARRAY(rfifo, SpacemitK3I2CState,
                            SPACEMIT_K3_I2C_RFIFO_DEPTH),
        VMSTATE_UINT8(rfifo_wptr, SpacemitK3I2CState),
        VMSTATE_UINT8(rfifo_rptr, SpacemitK3I2CState),
        VMSTATE_UINT8(rfifo_count, SpacemitK3I2CState),
        VMSTATE_BOOL(fifo_wait_txbegin, SpacemitK3I2CState),
        VMSTATE_END_OF_LIST(),
    },
};

static const Property spacemit_k3_i2c_properties[] = {
    DEFINE_PROP_STRING("bus-name", SpacemitK3I2CState, bus_name),
};

static void spacemit_k3_i2c_realize(DeviceState *dev, Error **errp)
{
    SpacemitK3I2CState *s = SPACEMIT_K3_I2C(dev);

    s->bus = i2c_init_bus(dev, s->bus_name ?: "i2c-bus");

    memory_region_init_io(&s->iomem, OBJECT(dev), &spacemit_k3_i2c_ops, s,
                          TYPE_SPACEMIT_K3_I2C,
                          SPACEMIT_K3_I2C_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
}

static void spacemit_k3_i2c_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    rc->phases.hold = spacemit_k3_i2c_reset_hold;
    dc->realize = spacemit_k3_i2c_realize;
    dc->vmsd = &vmstate_spacemit_k3_i2c;
    dc->desc = "SpacemiT K3 I2C controller";
    device_class_set_props(dc, spacemit_k3_i2c_properties);
}

static const TypeInfo spacemit_k3_i2c_type_info = {
    .name = TYPE_SPACEMIT_K3_I2C,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SpacemitK3I2CState),
    .class_init = spacemit_k3_i2c_class_init,
};

static void spacemit_k3_i2c_register_types(void)
{
    type_register_static(&spacemit_k3_i2c_type_info);
}

type_init(spacemit_k3_i2c_register_types)
