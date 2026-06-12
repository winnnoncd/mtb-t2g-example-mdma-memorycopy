/********************************************************************************************************************
 * \file smif_mdma_pipeline.c
 *
 * M-DMA Second-Stage Scatter — Implementation
 *
 * This file implements Stage 2 of the two-stage DMA pipeline:
 *   Stage 1 (P-DMA, smif_pdma_offload.c): SMIF FIFO → primary SRAM buffer
 *   Stage 2 (M-DMA, this file):           primary buffer → N scatter destinations
 *
 * M-DMA does NOT support hardware triggers from peripheral events — it is
 * software-triggered only (AN220191, Table 1).  That is fine here: Stage 2
 * starts only after Stage 1 completes, which is signalled by the P-DMA ISR.
 *
 * The scatter loop dispatches one M-DMA copy per destination sequentially:
 * destination[0] is copied first; its completion ISR triggers destination[1],
 * and so on.  This avoids needing multiple DMAC channels.
 *
 * In a design with multiple available DMAC channels, the copies can run in
 * parallel by configuring one descriptor per destination channel and
 * triggering all channels simultaneously.
 ********************************************************************************************************************/

#include "smif_mdma_pipeline.h"
#include "cy_dmac.h"
#include "cy_trigmux.h"

/*--------------------------------------------------------------------------------------------------------------------
 * Module-private state
 *-------------------------------------------------------------------------------------------------------------------*/

/* 4-byte aligned; DMAC hardware reads this struct directly */
CY_ALIGN(4) static cy_stc_dmac_descriptor_t s_scatter_desc;

/* Registered scatter destinations (set by smif_mdma_scatter_init) */
static smif_mdma_dest_t  s_dests[MDMA_SCATTER_MAX_DESTS];
static uint32_t          s_num_dests    = 0U;

/* Index of the destination currently being copied */
static volatile uint32_t s_dest_index   = 0U;

/* True when all destinations have been copied */
static volatile bool     s_scatter_done = false;

/* Source buffer pointer saved at trigger time */
static const uint8_t    *s_source_buf   = NULL;
static uint32_t          s_source_bytes = 0U;

/*--------------------------------------------------------------------------------------------------------------------
 * Internal: configure DMAC descriptor for one memory-to-memory copy
 *
 * M-DMA descriptor for a linear SRAM→SRAM copy:
 *   srcXincrement = 1   source advances: read sequential bytes from source
 *   dstXincrement = 1   dest advances  : write sequential bytes to dest
 *
 * This is different from P-DMA FIFO drain where srcXincrement = 0.
 * Both source and destination are plain SRAM here — no FIFO involved.
 *-------------------------------------------------------------------------------------------------------------------*/
static void configure_scatter_descriptor(const uint8_t *src, uint8_t *dst,
                                          uint32_t byte_count)
{
    cy_stc_dmac_descriptor_config_t cfg = {
        .retrigger       = CY_DMAC_RETRIG_IM,
        .interruptType   = CY_DMAC_DESCR,       /* IRQ when copy completes  */
        .triggerOutType  = CY_DMAC_DESCR_CHAIN,
        .channelState    = CY_DMAC_CHANNEL_ENABLED,
        .triggerInType   = CY_DMAC_1ELEMENT,
        .dataSize        = CY_DMAC_BYTE,
        .srcTransferSize = CY_DMAC_TRANSFER_SIZE_WORD,
        .dstTransferSize = CY_DMAC_TRANSFER_SIZE_WORD,
        .descriptorType  = CY_DMAC_1D_TRANSFER,
        .srcAddress      = (void *)src,
        .dstAddress      = (void *)dst,
        .srcXincrement   = 1,  /* SRAM source: advance each byte  */
        .dstXincrement   = 1,  /* SRAM dest  : advance each byte  */
        .xCount          = byte_count,
        .srcYincrement   = 0,
        .dstYincrement   = 0,
        .yCount          = 1,
        .nextDescriptor  = NULL
    };

    Cy_DMAC_Descriptor_Init(&s_scatter_desc, &cfg);
}

/*--------------------------------------------------------------------------------------------------------------------
 * smif_mdma_scatter_isr
 *
 * Fires when one M-DMA copy completes.  If more destinations remain,
 * immediately re-arms M-DMA for the next destination and software-triggers.
 * Otherwise sets s_scatter_done = true and the pipeline is finished.
 *
 * CACHE NOTE: M-DMA wrote to SRAM.  If CM7 previously cached any of the
 * destination addresses, invalidate them here before setting s_scatter_done.
 *-------------------------------------------------------------------------------------------------------------------*/
void smif_mdma_scatter_isr(void)
{
    uint32_t masked = Cy_DMAC_Channel_GetInterruptStatusMasked(
                          SMIF_MDMA_HW, SMIF_MDMA_CHANNEL);

    if ((masked & CY_DMAC_INTR_COMPLETION) != 0U)
    {
        Cy_DMAC_Channel_ClearInterrupt(SMIF_MDMA_HW, SMIF_MDMA_CHANNEL,
                                       CY_DMAC_INTR_COMPLETION);

        /* Invalidate D-cache for the destination just written */
        uint32_t prev = s_dest_index;
        if (prev < s_num_dests && s_dests[prev].dest_buf != NULL)
        {
            SCB_InvalidateDCache_by_Addr(
                (uint32_t *)s_dests[prev].dest_buf,
                (int32_t)s_dests[prev].byte_count);
        }

        s_dest_index++;

        if (s_dest_index < s_num_dests)
        {
            /* More destinations to scatter — configure next and re-trigger */
            uint32_t idx   = s_dest_index;
            uint32_t count = (s_dests[idx].byte_count < s_source_bytes)
                                 ? s_dests[idx].byte_count
                                 : s_source_bytes;

            configure_scatter_descriptor(s_source_buf, s_dests[idx].dest_buf, count);

            Cy_DMAC_Channel_SetDescriptor(SMIF_MDMA_HW, SMIF_MDMA_CHANNEL,
                                          &s_scatter_desc);
            Cy_DMAC_Channel_Enable(SMIF_MDMA_HW, SMIF_MDMA_CHANNEL);

            /* Software trigger: no hardware event source exists for M-DMA */
            Cy_TrigMux_SwTrigger(SMIF_MDMA_SW_TRIG, CY_TRIGGER_TWO_CYCLES);
        }
        else
        {
            /* All destinations done — pipeline complete */
            s_scatter_done = true;
        }
    }
}

/*--------------------------------------------------------------------------------------------------------------------
 * Public API
 *-------------------------------------------------------------------------------------------------------------------*/

void smif_mdma_scatter_init(const smif_mdma_dest_t *p_dests, uint32_t num_dests)
{
    uint32_t count = (num_dests > MDMA_SCATTER_MAX_DESTS)
                         ? MDMA_SCATTER_MAX_DESTS
                         : num_dests;

    for (uint32_t i = 0; i < count; i++)
    {
        s_dests[i] = p_dests[i];
    }
    s_num_dests = count;

    /* Configure DMAC channel (descriptor set at trigger time) */
    cy_stc_dmac_channel_config_t ch_cfg = {
        .descriptor  = &s_scatter_desc,
        .priority    = 0U,
        .enable      = false,
        .bufferable  = false
    };
    Cy_DMAC_Channel_Init(SMIF_MDMA_HW, SMIF_MDMA_CHANNEL, &ch_cfg);
    Cy_DMAC_Channel_SetPriority(SMIF_MDMA_HW, SMIF_MDMA_CHANNEL, 0U);
    Cy_DMAC_Channel_SetInterruptMask(SMIF_MDMA_HW, SMIF_MDMA_CHANNEL,
                                     CY_DMAC_INTR_COMPLETION);
    Cy_DMAC_Enable(SMIF_MDMA_HW);

    /* Wire ISR to NVIC */
    NVIC_SetPriority(SMIF_MDMA_IRQn, SMIF_MDMA_IRQ_PRIORITY);
    NVIC_EnableIRQ(SMIF_MDMA_IRQn);
}

void smif_mdma_scatter_trigger(const uint8_t *source_buf, uint32_t byte_count)
{
    if (s_num_dests == 0U || source_buf == NULL)
    {
        return;
    }

    s_source_buf   = source_buf;
    s_source_bytes = byte_count;
    s_dest_index   = 0U;
    s_scatter_done = false;

    /* Kick off copy to first destination */
    uint32_t count = (s_dests[0].byte_count < byte_count)
                         ? s_dests[0].byte_count
                         : byte_count;

    configure_scatter_descriptor(source_buf, s_dests[0].dest_buf, count);

    Cy_DMAC_Channel_SetDescriptor(SMIF_MDMA_HW, SMIF_MDMA_CHANNEL, &s_scatter_desc);
    Cy_DMAC_Channel_Enable(SMIF_MDMA_HW, SMIF_MDMA_CHANNEL);

    /*
     * Software trigger (AN220191).
     * M-DMA has no hardware trigger input — Cy_TrigMux_SwTrigger() is the
     * only way to start it.  Unlike P-DMA there is no TrigMUX event source
     * that can kick M-DMA automatically.
     */
    Cy_TrigMux_SwTrigger(SMIF_MDMA_SW_TRIG, CY_TRIGGER_TWO_CYCLES);
}

bool smif_mdma_scatter_done(void)
{
    return s_scatter_done;
}
