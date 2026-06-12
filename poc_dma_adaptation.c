/******************************************************************************
 * poc_dma_adaptation.c
 *
 * M-DMA → P-DMA Adaptation Reference
 * Repository: mtb-t2g-example-mdma-memorycopy  [REPO-2]
 *
 * PURPOSE
 * -------
 * The main POC is in mtb-t2g-example-smif-qspi-flash-read-write/poc_smif_dma.c
 * (REPO-1). It adapts the DMA programming pattern from THIS repo (REPO-2)
 * to work with the SMIF peripheral.
 *
 * This file is a side-by-side reference showing EXACTLY what changed and WHY.
 * It is not meant to be compiled independently — read it alongside the two
 * main.c files and poc_smif_dma.c.
 *
 * ============================================================
 * SIDE-BY-SIDE: THIS REPO (M-DMA) vs POC (P-DMA for SMIF)
 * ============================================================
 *
 * 1. DMA CONTROLLER TYPE
 * ───────────────────────
 *   REPO-2  │  DMAC (M-DMA) — Cy_DMAC_*
 *   POC     │  DW   (P-DMA) — Cy_DMA_*
 *
 *   WHY DIFFERENT?
 *   M-DMA (DMAC) is optimised for high-bandwidth memory→memory transfers.
 *   It does NOT have a hardware trigger input — only software trigger.
 *   P-DMA (DW) accepts hardware trigger signals from peripherals via TrigMux.
 *   SMIF generates a hardware trigger when its RX FIFO has data.
 *   P-DMA is therefore the correct choice for SMIF FIFO drain (AN220191 §2).
 *
 * 2. DESCRIPTOR TYPE
 * ───────────────────
 *   REPO-2  │  cy_stc_dmac_descriptor_t  MDMA_Descriptor_0;
 *   POC     │  cy_stc_dma_descriptor_t   g_smif_rx_desc;
 *
 *   Same concept, different C types. The config struct fields are identical.
 *
 * 3. SOURCE ADDRESS INCREMENT
 * ────────────────────────────
 *   REPO-2  │  .srcXincrement = 1   (SRC_BUFFER is an SRAM array; advance +1)
 *   POC     │  .srcXincrement = 0   (SMIF FIFO register; address is CONSTANT)
 *
 *   THIS IS THE MOST IMPORTANT DIFFERENCE.
 *   A hardware FIFO is a single register.  Reading it pops one element.
 *   The register address does not change between reads.
 *   Setting srcXincrement=0 tells DMA: read from the same address every burst.
 *
 *   If srcXincrement=1 were used for a FIFO, DMA would advance to the next
 *   hardware register address (non-existent) on the second burst — wrong data.
 *
 * 4. DESTINATION ADDRESS INCREMENT
 * ──────────────────────────────────
 *   REPO-2  │  .dstXincrement = 1   (au8DestBuffer is SRAM; advance +1)
 *   POC     │  .dstXincrement = 1   (rxDma[] is SRAM; advance +1)  ← SAME
 *
 *   Both repos write to a plain SRAM array, so this is identical.
 *
 * 5. TRIGGER MECHANISM
 * ─────────────────────
 *   REPO-2 (software trigger):
 *     Cy_TrigMux_SwTrigger(DMAC_SW_TRIG, CY_TRIGGER_TWO_CYCLES);
 *     Called once per transfer from the button ISR (HandleGPIOIntr).
 *     M-DMA starts immediately on this call.
 *
 *   POC (hardware trigger):
 *     Cy_TrigMux_Connect(SMIF_PDMA_TRIG_IN, SMIF_PDMA_TRIG_OUT, ...);
 *     Called ONCE at init. No per-transfer call needed.
 *     SMIF hardware fires SMIF_PDMA_TRIG_IN automatically each time
 *     the RX FIFO crosses its threshold. TrigMux routes this to DW0 ch5.
 *     P-DMA fires one burst per trigger event — completely autonomous.
 *
 *   In REPO-2 the trigger is manual (button press == one complete copy).
 *   In the POC the trigger is automatic (SMIF FIFO event == one byte moved).
 *
 * 6. ISR STRUCTURE
 * ─────────────────
 *   REPO-2:
 *     void HandleDMACIntr(void) {
 *         uint32_t masked = Cy_DMAC_Channel_GetInterruptStatusMasked(MDMA_HW, MDMA_CHANNEL);
 *         if ((masked & CY_DMAC_INTR_COMPLETION) != 0UL) {
 *             Cy_DMAC_Channel_ClearInterrupt(MDMA_HW, MDMA_CHANNEL, CY_DMAC_INTR_COMPLETION);
 *             g_isComplete = true;
 *         }
 *     }
 *
 *   POC (structurally identical, different API prefix + cache fix):
 *     void smif_dma_rx_isr(void) {
 *         uint32_t intr = Cy_DMA_Channel_GetInterruptStatus(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL);
 *         if ((intr & CY_DMA_INTR_MASK) != 0U) {
 *             Cy_DMA_Channel_ClearInterrupt(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL);
 *             SCB_InvalidateDCache_by_Addr(g_rx_buf_ptr, g_rx_buf_bytes); // added
 *             g_smif_dma_done = true;   // same pattern as g_isComplete
 *         }
 *     }
 *
 *   The cache invalidation line is the only functional addition.
 *   REPO-2 avoids the issue by calling SCB_DisableDCache() at startup.
 *   The POC keeps the cache enabled and invalidates only the affected range.
 *
 * 7. CHANNEL INIT SEQUENCE
 * ─────────────────────────
 *   REPO-2:
 *     Cy_DMAC_Disable(MDMA_HW);
 *     Cy_DMAC_Channel_DeInit(MDMA_HW, MDMA_CHANNEL);
 *     MDMA_Descriptor_0_config.srcAddress = (void *)SRC_BUFFER;
 *     MDMA_Descriptor_0_config.dstAddress = (void *)au8DestBuffer;
 *     Cy_DMAC_Descriptor_Init(&MDMA_Descriptor_0, &MDMA_Descriptor_0_config);
 *     Cy_DMAC_Channel_Init(MDMA_HW, MDMA_CHANNEL, &MDMA_channelConfig);
 *     Cy_DMAC_Channel_SetPriority(MDMA_HW, MDMA_CHANNEL, 0UL);
 *     Cy_DMAC_Channel_SetInterruptMask(MDMA_HW, MDMA_CHANNEL, CY_DMAC_INTR_COMPLETION);
 *     Cy_DMAC_Enable(MDMA_HW);
 *
 *   POC (one-to-one mapping):
 *     smif_dma_descriptor_init(p_dst, count);              // same as Descriptor_Init
 *     Cy_DMA_Channel_Init(SMIF_PDMA_HW, SMIF_PDMA_CHANNEL, &ch_cfg);
 *     Cy_TrigMux_Connect(...);                             // replaces SwTrigger setup
 *     Cy_DMA_Channel_SetInterruptMask(...);
 *     NVIC_SetPriority / NVIC_EnableIRQ;                   // same as REPO-2
 *     Cy_DMA_Enable(SMIF_PDMA_HW);
 *
 * ============================================================
 * COMPLETE API TRANSLATION TABLE
 * ============================================================
 *
 *   REPO-2 (M-DMA / DMAC)                  POC (P-DMA / DW)
 *   ─────────────────────────────────────  ─────────────────────────────────
 *   cy_stc_dmac_descriptor_t               cy_stc_dma_descriptor_t
 *   cy_stc_dmac_descriptor_config_t        cy_stc_dma_descriptor_config_t
 *   cy_stc_dmac_channel_config_t           cy_stc_dma_channel_config_t
 *   Cy_DMAC_Descriptor_Init()              Cy_DMA_Descriptor_Init()
 *   Cy_DMAC_Channel_Init()                 Cy_DMA_Channel_Init()
 *   Cy_DMAC_Channel_SetPriority()          cy_stc_dma_channel_config_t.priority
 *   Cy_DMAC_Channel_SetInterruptMask()     Cy_DMA_Channel_SetInterruptMask()
 *   Cy_DMAC_Channel_Enable()               Cy_DMA_Channel_Enable()
 *   Cy_DMAC_Channel_SetDescriptor()        Cy_DMA_Channel_SetDescriptor()
 *   Cy_DMAC_Enable()                       Cy_DMA_Enable()
 *   Cy_DMAC_Disable()                      Cy_DMA_Disable()
 *   Cy_DMAC_Channel_GetInterruptStatusMasked() Cy_DMA_Channel_GetInterruptStatus()
 *   Cy_DMAC_Channel_ClearInterrupt()       Cy_DMA_Channel_ClearInterrupt()
 *   CY_DMAC_INTR_COMPLETION                CY_DMA_INTR_MASK
 *   Cy_TrigMux_SwTrigger()  [per-trigger]  Cy_TrigMux_Connect() [once at init]
 *
 ******************************************************************************/

/*
 * This file is intentionally left without a compilable function body.
 * Its value is as a documentation and cross-reference artifact.
 *
 * To see the full runnable POC, open:
 *   mtb-t2g-example-smif-qspi-flash-read-write/poc_smif_dma.c
 */

/* [] END OF FILE */
