/********************************************************************************************************************
 * \file smif_mdma_pipeline.h
 *
 * M-DMA Second-Stage Scatter Pipeline — Traveo T2G (CYT4BB / CYT4BF)
 *
 * CONTEXT: WHERE M-DMA FITS IN THE SMIF OFFLOAD ARCHITECTURE
 * -----------------------------------------------------------
 * The walkthrough document (Section 2.2 table) describes TWO DMA controllers:
 *
 *   P-DMA (DW)  — PRIMARY role: SMIF RX FIFO → SRAM primary buffer
 *                 Hardware trigger from SMIF via TrigMUX.
 *                 See smif_pdma_offload.c in the SMIF-QSPI repo.
 *
 *   M-DMA (DMAC) — SECONDARY role: SRAM primary buffer → multiple destinations
 *                  Software-triggered from P-DMA completion.
 *                  This file implements that secondary stage.
 *
 * TWO-STAGE PIPELINE
 * ------------------
 *
 *   External Flash
 *        │ QSPI
 *        ▼
 *   SMIF0 RX FIFO
 *        │ HW trigger (TrigMUX)
 *        ▼
 *   P-DMA (DW0)                         ← Stage 1: peripheral → SRAM
 *        │ fills primaryBuf[]
 *        │ completion ISR fires
 *        ▼
 *   M-DMA (DMAC)  software-triggered    ← Stage 2: SRAM → scattered SRAM
 *        │ copies primaryBuf[] to...
 *        ├── moduleA_buf[]  (e.g. NvM private block)
 *        ├── moduleB_buf[]  (e.g. calibration shadow)
 *        └── moduleC_buf[]  (e.g. diagnostic mirror)
 *
 * WHY M-DMA FOR STAGE 2?
 * ----------------------
 * M-DMA (DMAC) excels at memory-to-memory transfers:
 *   • Dedicated transfer engine per channel — high bandwidth
 *   • No hardware trigger needed — software trigger is fine for
 *     a copy triggered by software after P-DMA completion
 *   • Does NOT block CM7 — the scatter runs in background
 *
 * P-DMA would also work for Stage 2 but wastes a peripheral-capable
 * channel that may be needed for real peripheral triggers (CAN, SPI).
 *
 * AUTOSAR MAPPING
 * ---------------
 * Stage 1 (P-DMA): Fls driver internal — below MemAcc boundary.
 * Stage 2 (M-DMA): Can be placed inside Fls_JobEndNotification() or
 *                  a custom MemAcc shim, copying the received block
 *                  to multiple NvM block mirrors.
 *
 * REFERENCE: Walkthrough Section 2.2 table — P-DMA vs M-DMA feature
 *            comparison; AN220191 M-DMA chapter.
 ********************************************************************************************************************/
#ifndef SMIF_MDMA_PIPELINE_H
#define SMIF_MDMA_PIPELINE_H

#include "cy_pdl.h"
#include <stdbool.h>
#include <stdint.h>

/*--------------------------------------------------------------------------------------------------------------------
 * Scatter destination configuration
 *
 * MAX_SCATTER_DESTS: maximum number of SRAM regions M-DMA will copy to.
 * Each destination gets a full copy of the primary (P-DMA received) buffer.
 *-------------------------------------------------------------------------------------------------------------------*/
#define MDMA_SCATTER_MAX_DESTS    (3U)

/* M-DMA hardware and channel (DMAC, distinct from P-DMA DW0/DW1) */
#define SMIF_MDMA_HW              DMAC
#define SMIF_MDMA_CHANNEL         (0U)

/* Software trigger line for M-DMA (from cycfg_routing.h / TrigMUX group 3) */
#define SMIF_MDMA_SW_TRIG         TRIG_OUT_MUX_3_MDMA_TR_IN0

/* NVIC for DMAC channel 0 completion */
#define SMIF_MDMA_IRQn            MDMA_IRQ
#define SMIF_MDMA_IRQ_PRIORITY    (6U)   /* lower priority than P-DMA ISR */

/*--------------------------------------------------------------------------------------------------------------------
 * Scatter destination table
 *
 * Before calling smif_mdma_scatter_init(), populate this struct with the
 * destination buffers and the number of bytes to copy to each one.
 * All destinations receive identical data (full copy of the source block).
 *-------------------------------------------------------------------------------------------------------------------*/
typedef struct
{
    uint8_t  *dest_buf;     /* SRAM destination address              */
    uint32_t  byte_count;   /* bytes to copy (≤ source buffer size)  */
} smif_mdma_dest_t;

/*--------------------------------------------------------------------------------------------------------------------
 * Public API
 *-------------------------------------------------------------------------------------------------------------------*/

/*
 * One-time init.
 * Configures DMAC channel, interrupt, and stores the scatter destination table.
 *
 * p_dests   : array of up to MDMA_SCATTER_MAX_DESTS destinations
 * num_dests : number of entries in p_dests [1 … MDMA_SCATTER_MAX_DESTS]
 */
void smif_mdma_scatter_init(const smif_mdma_dest_t *p_dests, uint32_t num_dests);

/*
 * Trigger a scatter copy from source_buf to all registered destinations.
 *
 * Call this from the P-DMA completion ISR (smif_pdma_rx_isr) or from
 * Fls_JobEndNotification() after a DMA flash read completes.
 *
 * source_buf  : the primary SRAM buffer that P-DMA just filled
 * byte_count  : number of bytes in source_buf
 */
void smif_mdma_scatter_trigger(const uint8_t *source_buf, uint32_t byte_count);

/* Returns true when all destinations have received their copy */
bool smif_mdma_scatter_done(void);

/* ISR — must be wired to NVIC DMAC interrupt */
void smif_mdma_scatter_isr(void);

#endif /* SMIF_MDMA_PIPELINE_H */
