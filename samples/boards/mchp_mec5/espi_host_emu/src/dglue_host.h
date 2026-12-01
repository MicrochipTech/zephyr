/*
 * Copyright (c) 2026 Microchip Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ESPI_HOST_EMU_DGLUE_HOST_H_
#define ESPI_HOST_EMU_DGLUE_HOST_H_

#include "espi_hc_emu.h"

#ifdef CONFIG_SAMPLE_DGLUE_HOST
/* Configure the bench pins (outputs at G3 idle levels, inputs with edge
 * timestamps) and start the hdglue console. The eSPI link is left in
 * reset (ESPI_nRESET low), like a PCH before RSMRST# rises.
 */
int dglue_host_start(struct espi_hc_context *ctx);
#else
static inline int dglue_host_start(struct espi_hc_context *ctx)
{
	(void)ctx;
	return 0;
}
#endif

#endif /* ESPI_HOST_EMU_DGLUE_HOST_H_ */
