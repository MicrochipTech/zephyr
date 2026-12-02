/*
 * Copyright (c) 2024 Microchip Technology, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __SAMPLES_BOARDS_MEC_ASSY6941_ESPI_HC_EMU_H_
#define __SAMPLES_BOARDS_MEC_ASSY6941_ESPI_HC_EMU_H_

#include <stdint.h>
#include <stddef.h>
#include <zephyr/kernel.h>

int espi_hc_emu_init(uint32_t freqhz);
int espi_hc_emu_espi_reset_n(uint8_t level);
int espi_hc_emu_vcc_pwrgd(uint8_t level);
int espi_hc_emu_is_target_ready(void);

int espi_hc_emu_xfr(const uint8_t *msg, size_t msglen, uint8_t *response, size_t resplen);

uint32_t espi_emu_event_wait(uint32_t events, bool clr_before_wait, k_timeout_t timeout);
uint32_t espi_emu_event_clear(uint32_t events);

#define ESPI_HC_EMU_MSG_BUFF_LEN		256u
#define ESPI_HC_EMU_RESP_BUFF_LEN		256u

enum kevents_espi {
	KEV_ESPI_RESET_ASSERT_POS = 0,
	KEV_ESPI_RESET_DEASSERT_POS,
	KEV_ESPI_ALERT_POS,
};

/* 16-bit GET_CONFIGURATION addresses */
#define ESPI_GET_CONFIG_DEV_ID			0x04u
#define ESPI_GET_CONFIG_GLB_CAP			0x08u
#define ESPI_GET_CONFIG_PC_CAP			0x10u
#define ESPI_GET_CONFIG_VW_CAP			0x20u
#define ESPI_GET_CONFIG_OOB_CAP			0x30u
#define ESPI_GET_CONFIG_FC_CAP			0x40u
#define ESPI_GET_CONFIG_FC2_CAP			0x44u

/* 16-bit eSPI Status bit definitions */
#define ESPI_STATUS_PC_FREE_POS			0
#define ESPI_STATUS_PC_NP_FREE_POS		1
#define ESPI_STATUS_VW_FREE_POS			2
#define ESPI_STATUS_OOB_FREE_POS		3
#define ESPI_STATUS_PC_AVAIL_POS		4
#define ESPI_STATUS_PC_NP_AVAIL_POS		5
#define ESPI_STATUS_VW_AVAIL_POS		6
#define ESPI_STATUS_OOB_AVAIL_POS		7
#define ESPI_STATUS_FC_FREE_POS			8
#define ESPI_STATUS_FC_NP_FREE_POS		9
#define ESPI_STATUS_FC_AVAIL_POS		12
#define ESPI_STATUS_FC_NP_AVAIL_POS		13

#define ESPI_STATUS_ALL_AVAIL			\
	(BIT(ESPI_STATUS_PC_AVAIL_POS) | BIT(ESPI_STATUS_PC_NP_AVAIL_POS) | \
	 BIT(ESPI_STATUS_VW_AVAIL_POS) | BIT(ESPI_STATUS_OOB_AVAIL_POS) | \
	 BIT(ESPI_STATUS_FC_AVAIL_POS) | BIT(ESPI_STATUS_FC_NP_AVAIL_POS))

#define ESPI_VW_FLAG_DIR_CT 0x1

/* Host context VWire structure */
struct espi_hc_vw {
	uint8_t host_index;
	uint8_t mask;
	uint8_t reset_val;
	uint8_t levels;
	uint8_t valid;
	uint8_t rsvd[3];
};

/* MEC5 eSPI Target has 11 Controller-to-Target and 11
 * Target-to-Controller group registers.
 * We add two for eSPI Host indices 0 and 1 which are
 * used for Serial IRQ for Target-to-Controller.
 * Format of C2T and T2C VWires (except Serial IRQ)
 *   b[7:4]=valid
 *   b[3:0]=wire value 0=low, 1=high
 *
 * Format of Serial IRQ:
 *   b[7]=interrupt level: 0=low, 1=high(interrupt assertion)
 *   b[6:0]=interrupt line
 *          Host Index 0: IRQ 0-127
 *          Host Index 1: IRQ 128-255
 */

#define ESPI_MAX_CT_VW_GROUPS		(11)
#define ESPI_MAX_TC_VW_GROUPS		(11 + 2)

struct espi_msg_pkt {
	uint8_t buf[ESPI_HC_EMU_MSG_BUFF_LEN];
	uint16_t msglen;
	uint8_t msgofs;
	uint8_t crc8;
};

struct espi_resp_pkt {
	uint8_t buf[ESPI_HC_EMU_RESP_BUFF_LEN];
	uint32_t recvlen;
};

struct espi_hc_context {
	uint32_t version_id;
	uint32_t global_cap_cfg;
	uint32_t pc_cap_cfg;
	uint32_t vw_cap_cfg;
	uint32_t oob_cap_cfg;
	uint32_t fc_cap_cfg;
	uint32_t fc2_cap_cfg;
	uint32_t other_cfg;
	uint16_t pkt_status;
	uint8_t taf_max_read; /* TAFS max read bytes from 44h, 0 = not set up */
	uint8_t taf_tag; /* last TAFS request tag */
	/* Quiet window (ms) to wait before the next TAFS request because a sent request was not
	 * completed; 0 = clean
	 */
	uint16_t taf_dirty_ms;
	uint8_t taf_cmpl_cycle; /* cycle of the last TAFS completion fetched */
	uint8_t vwg_cnt_max;
	uint8_t vwg_cnt;
	struct espi_hc_vw c2t_vw[ESPI_MAX_CT_VW_GROUPS];
	struct espi_hc_vw t2c_vw[ESPI_MAX_TC_VW_GROUPS];
	struct espi_msg_pkt emsg;
	struct espi_resp_pkt ersp;
};

int espi_hc_ctx_emu_init(struct espi_hc_context *hc);

int espi_hc_ctx_emu_ctrl(struct espi_hc_context *hc, uint8_t enable);
int espi_hc_ctx_get_status(struct espi_hc_context *hc);
int espi_hc_ctx_emu_get_config(struct espi_hc_context *hc, uint16_t cfg_offset);
int espi_hc_ctx_emu_set_config(struct espi_hc_context *hc, uint16_t cfg_offset,
			       uint32_t new_config);

/* Set state of a single VWire at specified host index in the context.
 * Does not transmit VWire. If level changed, set the valid bit.
 * Use another API to transmit.
 */
int espi_hc_set_ct_vwire(struct espi_hc_context *hc, uint8_t host_index, uint8_t src,
			 uint8_t level);

/* Send/Get VWires.
 * vws array of struct espi_vwire
 */
int espi_hc_ctx_emu_put_host_index(struct espi_hc_context *hc, uint8_t host_index);

#define ESPI_HC_EMU_PUT_VW_RST_VAL 0x01
int espi_hc_ctx_emu_put_mult_host_index(struct espi_hc_context *hc, uint8_t *hidxs, uint8_t nhidx,
					uint32_t flags);

int espi_hc_ctx_emu_put_vws(struct espi_hc_context *hc, struct espi_hc_vw *vws, uint8_t nvws);
int espi_hc_ctx_emu_get_vws(struct espi_hc_context *hc, struct espi_hc_vw *vws, uint8_t nvws,
			    uint8_t *nrecv);
int espi_hc_ctx_emu_get_vws2(struct espi_hc_context *hc, struct espi_hc_vw *vws, uint8_t nvws,
			     uint8_t *nrecv);

/* TAFS read request: PUT_FLASH_NP (0x0A), cycle 0x00 (Flash Read), tag, len (1..64),
 * 32-bit address. The immediate response must be DEFER (Microchip eSPI Block v1.5 sec 8.13).
 * *status is the 16-bit status from the DEFER response. Read the data with
 * espi_hc_ctx_emu_get_flash_c() once status bit 12 (FLASH_C_AVAIL) is set.
 * len must not cross a 4 KB boundary.
 */
int espi_hc_ctx_emu_put_flash_np_read(struct espi_hc_context *hc, uint32_t addr, uint16_t len,
				      uint8_t tag, uint16_t *status);

/* GET_FLASH_C (0x0B): fetch a TAFS completion: read data (0x0F), success without data
 * (0x06, erase; returns 0 with *datalen 0) or unsuccessful (0x0E/0x0C). The cycle is stored
 * in hc->taf_cmpl_cycle. An Unsuccessful Completion returns -ENODATA with *tag set and
 * *datalen 0. On success, rspbuf holds tag/len header (2 bytes), data (len bytes),
 * status (2 bytes) and CRC8, so rspbuf_sz must be at least 5 + len. *tag is the completion
 * tag, *datalen the data length, and hc->pkt_status the status from the completion. With
 * CRC checking enabled a CRC mismatch returns -EIO.
 */
int espi_hc_ctx_emu_get_flash_c(struct espi_hc_context *hc, uint8_t *tag, uint8_t *rspbuf,
				size_t rspbuf_sz, size_t *datalen);

/* Read 44h (Flash Channel Capabilities and Configurations 2) and set hc->taf_max_read.
 * Call after Flash Channel Ready in TAFS. Returns -ENOTSUP if 40h does not have TAFS
 * selected or 44h reports the reserved max read size 000b, -EAGAIN if the flash channel is
 * not enabled and ready.
 */
int espi_hc_ctx_emu_taf_init(struct espi_hc_context *hc);

/* Read len bytes at addr from target-attached flash (TAFS) into buf. Needs
 * espi_hc_ctx_emu_taf_init() first. One request outstanding; single context, single thread.
 * After a request that failed once it was sent, the next call first waits until no
 * completion arrives for that request's completion timeout (stale completions are
 * dropped).
 * Returns 0, or
 *  -EINVAL     bad args, len 0 or > taf_max_read, buf_sz < len, 4 KB crossing, init not done
 *  -ETIMEDOUT  FLASH_NP_FREE or FLASH_C_AVAIL not seen
 *  -ENODATA    the target sent an Unsuccessful Completion for this request
 *  -EIO        protocol error (response code, NO_RESPONSE, WAIT limit, cycle, length, CRC,
 *              stale completions not cleared)
 *  other       transport and GET_STATUS errors, passed up unchanged
 */
int espi_hc_ctx_emu_flash_read(struct espi_hc_context *hc, uint32_t addr, uint16_t len,
			       uint8_t *buf, size_t buf_sz);

/* Erase one block of target-attached flash (TAFS). size is 4096, 32768 or 65536 bytes and
 * must be declared in 44h; addr must be aligned to size. Needs espi_hc_ctx_emu_taf_init().
 * One request outstanding; single context, single thread. Any aligned address is accepted:
 * the caller must keep erases away from areas it needs (e.g. the target's image).
 * Returns 0, or
 *  -EINVAL     hc NULL, init not done, size not 4K/32K/64K, addr not aligned (nothing sent)
 *  -ENOTSUP    size not declared in 44h (nothing sent)
 *  -ETIMEDOUT  FLASH_NP_FREE not seen: nothing sent, block unchanged. Completion not seen
 *              in time: the outcome is unknown and the block may be erased. Erase can be
 *              repeated; the next request first waits for the erase timeout with no
 *              completion arriving.
 *  -ENODATA    the target rejected the request (Unsuccessful Completion 0x0E/0x0C), e.g.
 *              protection or range; the status is logged
 *  -EIO        protocol error (response code, completion cycle not 0x06, CRC, stale
 *              completions not cleared)
 *  other       transport and GET_STATUS errors, passed up unchanged
 * For -EIO and other errors after the request was sent the outcome is unknown, as for a
 * completion timeout.
 */
int espi_hc_ctx_emu_flash_erase(struct espi_hc_context *hc, uint32_t addr, uint32_t size);

/* Write len bytes from data to target-attached flash (TAFS) at addr. len is 1..64 and the
 * request must stay inside one 256-byte flash page (the flash wraps inside the page and the
 * target does not split). The bytes should be erased first: the flash only clears bits.
 * The caller erases first and reads back to verify. data must not point into hc->emsg or
 * hc->ersp. Needs espi_hc_ctx_emu_taf_init(). One request outstanding; single context,
 * single thread.
 * Returns 0, or
 *  -EINVAL     hc or data NULL, init not done, len 0 or > 64, page crossing (nothing sent)
 *  -ETIMEDOUT  FLASH_NP_FREE not seen: nothing sent. Completion not seen in time: the bytes
 *              may be written; the next request first waits for the write timeout.
 *  -ENODATA    the target reported failure (Unsuccessful Completion 0x0E/0x0C):
 *              protection, range, or the program did not finish; the bytes may be partly
 *              written
 *  -EIO        protocol error (response code, NO_RESPONSE, WAIT limit, completion cycle not
 *              0x06, CRC, stale completions not cleared)
 *  other       transport and GET_STATUS errors, passed up unchanged
 * After -EIO or another error once the request was sent the outcome is unknown. After any
 * error other than -EINVAL, erase the block and write again.
 */
int espi_hc_ctx_emu_flash_write(struct espi_hc_context *hc, uint32_t addr, const uint8_t *data,
				uint16_t len);

int espi_hc_ctx_emu_update_t2c_vw(struct espi_hc_context *hc, struct espi_hc_vw *vws,
				  uint8_t nvws);

int espi_hc_get_vw_group_data(struct espi_hc_context *hc, uint8_t host_index,
			      struct espi_hc_vw *vwgroup);

int espi_hc_emu_get_status(struct espi_hc_context *hc, uint16_t *espi_status);
int espi_hc_emu_get_config(struct espi_hc_context *hc, uint16_t config_offset,
			   uint32_t *config, uint16_t *cmd_status);
int espi_hc_emu_set_config(struct espi_hc_context *hc, uint16_t config_offset,
			   uint32_t config, uint16_t *cmd_status);

/* Peripheral Channel */
int espi_hc_emu_put_iowr(struct espi_hc_context *hc, uint32_t io_addr_len,
			 uint32_t data, uint16_t *cmd_status);
int espi_hc_emu_put_iord(struct espi_hc_context *hc, uint32_t io_addr_len,
			 uint32_t *data, uint16_t *cmd_status);

/* PC memory read and write 32 */
int espi_hc_emu_put_pc_mem_wr32(struct espi_hc_context *hc, uint32_t mem_addr,
				uint8_t tag, uint8_t *data, uint8_t datasz, uint16_t *cmd_status);

int espi_hc_emu_put_pc_mem_rd32(struct espi_hc_context *hc, uint32_t mem_addr, uint8_t tag,
				uint8_t *data, uint8_t datasz, uint16_t *cmd_status);

int espi_hc_emu_pc_memwr32_short(struct espi_hc_context *hc, uint32_t mem_addr,
				 uint32_t data, uint8_t datasz, uint16_t *cmd_status);

int espi_hc_emu_pc_memrd32_short(struct espi_hc_context *hc, uint32_t mem_addr,
				 uint8_t *data, uint8_t datasz, uint16_t *cmd_status);

#endif /* __SAMPLES_BOARDS_MEC_ASSY6941_ESPI_HC_EMU_H_ */
