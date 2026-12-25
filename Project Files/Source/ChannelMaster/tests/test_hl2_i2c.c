/*
 * test_hl2_i2c.c
 *
 * Unit and concurrency tests for Hermes-Lite 2 I2C read ownership, queueing,
 * late-reply rejection, error handling, and timeout recovery (issue #154).
 *
 * Build & run (macOS/Linux):
 *   clang -std=c11 -Wall -Wextra -Wpedantic -Wconversion -Werror \
 *         -fsanitize=undefined -fno-sanitize-recover=all -pthread \
 *         -I"Project Files/Source/ChannelMaster" \
 *         "Project Files/Source/ChannelMaster/hl2_i2c.c" \
 *         "Project Files/Source/ChannelMaster/tests/test_hl2_i2c.c" \
 *         -o /tmp/test_hl2_i2c && /tmp/test_hl2_i2c
 */

#include "hl2_i2c.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef _WIN32
#include <pthread.h>
#include <sched.h>
#include <time.h>
#endif

static void make_ack_frame(
	unsigned char out[5],
	unsigned char raddr,
	unsigned char b0,
	unsigned char b1,
	unsigned char b2,
	unsigned char b3)
{
	out[0] = (unsigned char)(0x80u | (((unsigned int)raddr << 1u) & 0x7eu));
	out[1] = b0;
	out[2] = b1;
	out[3] = b2;
	out[4] = b3;
}

static int drive_until_tx(
	hl2_i2c_t* i2c,
	int max_frames,
	unsigned char xmit_bit,
	unsigned char out_c[5])
{
	int f;
	for (f = 0; f < max_frames; f++)
	{
		if (hl2_i2c_build_tx_frame(i2c, xmit_bit, &out_c[0], &out_c[1], &out_c[2], &out_c[3], &out_c[4]))
		{
			return f + 1;
		}
	}
	return 0;
}

/* -------------------------------------------------------------------------
 * 1. Issue #154 reproduction (tokenized API):
 *    - Poller requests reg 6 on 0x1D; sender drains queue and holds reply.
 *    - While pending, Setup requests reg 169 on 0x1D.
 *    - Wire must NOT transmit Setup's request while Poller's is in flight.
 *    - Deliver Poller's reply and poll Setup FIRST: Setup must NOT consume it.
 *    - Both callers receive their own exact 4-byte replies.
 * ------------------------------------------------------------------------- */
static void test_repro_delayed_reply_tokenized(void)
{
	hl2_i2c_t i2c;
	unsigned int poller_tok = 0, setup_tok = 0;
	unsigned char tx[5] = { 0 };
	unsigned char rx[5] = { 0 };
	unsigned char poller_data[4] = { 0 };
	unsigned char setup_data[4] = { 0 };
	int i;

	hl2_i2c_init(&i2c);

	/* Step 1: Poller requests reg 6 from 0x1D on bus 1 (I2C2 = 0x3D). */
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &poller_tok) == 0);
	assert(poller_tok != 0u);

	/* Sender drains outgoing queue and builds frame for reg 6; reply is held. */
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);
	assert(tx[0] == (unsigned char)(0x80u | (0x3Du << 1u)));
	assert(tx[1] == 0x07u);
	assert(tx[2] == (unsigned char)(0x80u | 0x1Du));
	assert(tx[3] == 6u);
	assert(i2c.queue_count == 0u);

	/* Step 2: While poller read is pending, Setup initiates read of reg 169. */
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 169, &setup_tok) == 0);
	assert(setup_tok != 0u && setup_tok != poller_tok);

	/* HL2 protocol: sender MUST NOT transmit Setup's RQST while Poller's is in flight. */
	for (i = 0; i < 10; i++)
	{
		assert(hl2_i2c_build_tx_frame(&i2c, 0, &tx[0], &tx[1], &tx[2], &tx[3], &tx[4]) == 0);
	}

	/* Step 3: Deliver Poller's reply (reg 6 status bytes) and poll Setup FIRST. */
	make_ack_frame(rx, 0x3Du, 0x01u, 0x02u, 0x03u, 0xA5u);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	/* Setup polling first MUST NOT consume Poller's bytes. */
	assert(hl2_i2c_read_poll(&i2c, setup_tok, setup_data) == 1);

	/* Poller receives its own exact reg 6 bytes. */
	assert(hl2_i2c_read_poll(&i2c, poller_tok, poller_data) == 0);
	assert(poller_data[0] == 0x01u && poller_data[1] == 0x02u &&
		poller_data[2] == 0x03u && poller_data[3] == 0xA5u);

	/* Re-polling an already-consumed token fails cleanly. */
	assert(hl2_i2c_read_poll(&i2c, poller_tok, poller_data) == -1);

	/* Sender now transmits Setup's queued reg 169 read. */
	assert(drive_until_tx(&i2c, HL2_I2C_TX_SPACING_FRAMES + 1, 0, tx) > 0);
	assert(tx[0] == (unsigned char)(0x80u | (0x3Du << 1u)));
	assert(tx[1] == 0x07u);
	assert(tx[2] == (unsigned char)(0x80u | 0x1Du));
	assert(tx[3] == 169u);

	/* Deliver Setup's reply (reg 169 output pin bits). */
	make_ack_frame(rx, 0x3Du, 0x10u, 0x20u, 0x30u, 0x5Au);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	/* Setup receives its own exact reg 169 bytes. */
	assert(hl2_i2c_read_poll(&i2c, setup_tok, setup_data) == 0);
	assert(setup_data[0] == 0x10u && setup_data[1] == 0x20u &&
		setup_data[2] == 0x30u && setup_data[3] == 0x5Au);
}

/* -------------------------------------------------------------------------
 * 2. Issue #154 reproduction (legacy untokenized API):
 *    - Poller calls I2CReadInitiate(1, 0x1D, 6); sender drains queue.
 *    - Competing Setup I2CReadInitiate(1, 0x1D, 169) MUST be rejected (-1)
 *      both while in flight and while the reply has not yet been consumed.
 * ------------------------------------------------------------------------- */
static void test_repro_delayed_reply_legacy(void)
{
	hl2_i2c_t i2c;
	unsigned char tx[5] = { 0 };
	unsigned char rx[5] = { 0 };
	unsigned char data[4] = { 0 };

	hl2_i2c_init(&i2c);

	assert(hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1D, 6) == 0);
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);
	assert(tx[3] == 6u);
	assert(i2c.queue_count == 0u);

	/* Queue is now empty, but first read is still pending: second MUST be deferred (-1). */
	assert(hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1D, 169) == -1);
	assert(hl2_i2c_legacy_response(&i2c, data) == 1);

	/* Deliver first reply; ownership still belongs to first caller until consumed. */
	make_ack_frame(rx, 0x3Du, 0xAAu, 0xBBu, 0xCCu, 0xDDu);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	assert(hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1D, 169) == -1);

	/* First caller consumes its reply. */
	assert(hl2_i2c_legacy_response(&i2c, data) == 0);
	assert(data[0] == 0xAAu && data[1] == 0xBBu && data[2] == 0xCCu && data[3] == 0xDDu);

	/* Now second caller is accepted and receives its own reply. */
	assert(hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1D, 169) == 0);
	assert(drive_until_tx(&i2c, HL2_I2C_TX_SPACING_FRAMES + 1, 0, tx) > 0);
	assert(tx[3] == 169u);

	make_ack_frame(rx, 0x3Du, 0x11u, 0x22u, 0x33u, 0x44u);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	assert(hl2_i2c_legacy_response(&i2c, data) == 0);
	assert(data[0] == 0x11u && data[1] == 0x22u && data[2] == 0x33u && data[3] == 0x44u);
}

/* -------------------------------------------------------------------------
 * 3. Timeout + cancel + late reply:
 *    - Poller read times out and cancels while reply is still in transit.
 *    - Setup queues a later read of reg 169.
 *    - Late reply for Poller's timed-out reg 6 arrives -> MUST be discarded
 *      and MUST NOT satisfy Setup's reg 169 read.
 *    - Setup then gets its own reg 169 reply and Poller resumes cleanly.
 * ------------------------------------------------------------------------- */
static void test_timeout_cancel_discards_late_reply_and_polling_resumes(void)
{
	hl2_i2c_t i2c;
	unsigned int tok1 = 0, tok2 = 0, tok3 = 0;
	unsigned char tx[5] = { 0 };
	unsigned char rx[5] = { 0 };
	unsigned char data[4] = { 0 };

	hl2_i2c_init(&i2c);

	/* Poller starts reg 6; transmitted on wire. */
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &tok1) == 0);
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);
	assert(tx[3] == 6u);

	/* Poller times out and cancels tok1 -> wire enters DRAINING_ORPHAN. */
	assert(hl2_i2c_read_cancel(&i2c, tok1) == 0);
	assert(i2c.wire_state == HL2_I2C_WIRE_DRAINING_ORPHAN);

	/* Setup queues reg 169 while orphan is draining. */
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 169, &tok2) == 0);

	/* Must NOT transmit tok2 yet while draining orphan. */
	assert(hl2_i2c_build_tx_frame(&i2c, 0, &tx[0], &tx[1], &tx[2], &tx[3], &tx[4]) == 0);
	assert(hl2_i2c_read_poll(&i2c, tok2, data) == 1);

	/* Late reply for timed-out tok1 arrives! */
	make_ack_frame(rx, 0x3Du, 0xDEu, 0xADu, 0xBEu, 0xEFu);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	/* Late reply MUST be discarded (tok2 still pending, wire now IDLE). */
	assert(i2c.wire_state == HL2_I2C_WIRE_IDLE);
	assert(hl2_i2c_read_poll(&i2c, tok2, data) == 1);

	/* Sender now transmits Setup's reg 169 read. */
	assert(drive_until_tx(&i2c, HL2_I2C_TX_SPACING_FRAMES + 1, 0, tx) > 0);
	assert(tx[3] == 169u);

	/* Deliver real reply for tok2. */
	make_ack_frame(rx, 0x3Du, 0x71u, 0x72u, 0x73u, 0x74u);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	assert(hl2_i2c_read_poll(&i2c, tok2, data) == 0);
	assert(data[0] == 0x71u && data[1] == 0x72u && data[2] == 0x73u && data[3] == 0x74u);

	/* Poller resumes polling reg 6 cleanly. */
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &tok3) == 0);
	assert(drive_until_tx(&i2c, HL2_I2C_TX_SPACING_FRAMES + 1, 0, tx) > 0);
	assert(tx[3] == 6u);

	make_ack_frame(rx, 0x3Du, 0x05u, 0x06u, 0x07u, 0x08u);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	assert(hl2_i2c_read_poll(&i2c, tok3, data) == 0);
	assert(data[0] == 0x05u && data[1] == 0x06u && data[2] == 0x07u && data[3] == 0x08u);
}

/* -------------------------------------------------------------------------
 * 4. Timeout with permanently lost packet:
 *    - Poller cancels on timeout; NO reply ever arrives.
 *    - After orphan drain frames elapse, wire recovers to IDLE and polling resumes.
 * ------------------------------------------------------------------------- */
static void test_timeout_lost_packet_recovers_and_polling_resumes(void)
{
	hl2_i2c_t i2c;
	unsigned int tok1 = 0, tok2 = 0;
	unsigned char tx[5] = { 0 };
	unsigned char rx[5] = { 0 };
	unsigned char data[4] = { 0 };
	int f;

	hl2_i2c_init(&i2c);

	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &tok1) == 0);
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);

	/* Cancel on timeout; packet was lost so no late ACK will arrive. */
	assert(hl2_i2c_read_cancel(&i2c, tok1) == 0);
	assert(i2c.wire_state == HL2_I2C_WIRE_DRAINING_ORPHAN);

	/* Queue next poll read immediately. */
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &tok2) == 0);

	/* During orphan drain window, tok2 must wait. */
	for (f = 0; f < HL2_I2C_ORPHAN_DRAIN_FRAMES; f++)
	{
		assert(hl2_i2c_build_tx_frame(&i2c, 0, &tx[0], &tx[1], &tx[2], &tx[3], &tx[4]) == 0);
	}
	assert(i2c.wire_state == HL2_I2C_WIRE_IDLE);

	/* Next frame transmits tok2 and polling resumes cleanly. */
	assert(drive_until_tx(&i2c, HL2_I2C_TX_SPACING_FRAMES + 1, 0, tx) == 1);
	assert(tx[3] == 6u);

	make_ack_frame(rx, 0x3Du, 0x41u, 0x42u, 0x43u, 0x44u);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	assert(hl2_i2c_read_poll(&i2c, tok2, data) == 0);
	assert(data[0] == 0x41u && data[1] == 0x42u && data[2] == 0x43u && data[3] == 0x44u);
}

/* -------------------------------------------------------------------------
 * 5. Abandoned legacy read (no cancel called):
 *    - Internal wire timeout + orphan drain automatically recovers the bus,
 *      discards any late reply, and allows subsequent reads to resume.
 * ------------------------------------------------------------------------- */
static void test_internal_wire_timeout_recovers_abandoned_legacy_read(void)
{
	hl2_i2c_t i2c;
	unsigned char tx[5] = { 0 };
	unsigned char rx[5] = { 0 };
	unsigned char data[4] = { 0 };
	int f;

	hl2_i2c_init(&i2c);

	assert(hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1D, 6) == 0);
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);

	/* Throughout in-flight window, competing legacy read is deferred. */
	for (f = 0; f < HL2_I2C_IN_FLIGHT_TIMEOUT_FRAMES - 1; f++)
	{
		assert(hl2_i2c_build_tx_frame(&i2c, 0, &tx[0], &tx[1], &tx[2], &tx[3], &tx[4]) == 0);
		assert(hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1D, 169) == -1);
	}

	/* Final frame expires in-flight request -> transitions to DRAINING_ORPHAN. */
	assert(hl2_i2c_build_tx_frame(&i2c, 0, &tx[0], &tx[1], &tx[2], &tx[3], &tx[4]) == 0);
	assert(i2c.wire_state == HL2_I2C_WIRE_DRAINING_ORPHAN);

	/* Late reply arrives during orphan drain -> discarded and clears wire to IDLE. */
	make_ack_frame(rx, 0x3Du, 0xFEu, 0xEDu, 0xFAu, 0xCEu);
	hl2_i2c_handle_rx_frame(&i2c, rx);
	assert(i2c.wire_state == HL2_I2C_WIRE_IDLE);

	/* Even if the first caller never calls I2CResponse, next legacy read reclaims expired slot. */
	assert(hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1D, 169) == 0);
	assert(drive_until_tx(&i2c, HL2_I2C_TX_SPACING_FRAMES + 1, 0, tx) == 1);
	assert(tx[3] == 169u);

	/* Late stray ACK while IDLE before this wasn't buffered; deliver real reply now. */
	make_ack_frame(rx, 0x3Du, 0x91u, 0x92u, 0x93u, 0x94u);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	assert(hl2_i2c_legacy_response(&i2c, data) == 0);
	assert(data[0] == 0x91u && data[1] == 0x92u && data[2] == 0x93u && data[3] == 0x94u);
}

/* -------------------------------------------------------------------------
 * 6. HL2 0x3F error response releases ownership cleanly (tokenized & legacy).
 * ------------------------------------------------------------------------- */
static void test_error_0x3f_releases_ownership_and_resumes(void)
{
	hl2_i2c_t i2c;
	unsigned int tok1 = 0, tok2 = 0;
	unsigned char tx[5] = { 0 };
	unsigned char rx[5] = { 0 };
	unsigned char data[4] = { 0 };

	hl2_i2c_init(&i2c);

	/* Tokenized error path. */
	assert(hl2_i2c_read_start(&i2c, 1, 0x41, 0, &tok1) == 0);
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);

	make_ack_frame(rx, 0x3Fu, 0x07u, 0xC1u, 0x00u, 0x00u);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	assert(hl2_i2c_read_poll(&i2c, tok1, data) == -1);
	assert(i2c.wire_state == HL2_I2C_WIRE_IDLE);

	/* Subsequent tokenized read succeeds. */
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &tok2) == 0);
	assert(drive_until_tx(&i2c, HL2_I2C_TX_SPACING_FRAMES + 1, 0, tx) > 0);
	make_ack_frame(rx, 0x3Du, 0x0Au, 0x0Bu, 0x0Cu, 0x0Du);
	hl2_i2c_handle_rx_frame(&i2c, rx);
	assert(hl2_i2c_read_poll(&i2c, tok2, data) == 0);
	assert(data[3] == 0x0Du);

	/* Legacy error path must clear error so next legacy read succeeds. */
	assert(hl2_i2c_legacy_read_initiate(&i2c, 1, 0x41, 0) == 0);
	assert(drive_until_tx(&i2c, HL2_I2C_TX_SPACING_FRAMES + 1, 0, tx) > 0);
	make_ack_frame(rx, 0x3Fu, 0x07u, 0xC1u, 0x00u, 0x00u);
	hl2_i2c_handle_rx_frame(&i2c, rx);
	assert(hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1D, 6) == -1); /* Still owned until polled */
	assert(hl2_i2c_legacy_response(&i2c, data) == -1);           /* Consumes error and releases */
	assert(hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1D, 6) == 0); /* Now accepted */
}

/* -------------------------------------------------------------------------
 * 7. Cross-bus stray ACK is ignored while waiting for another bus.
 * ------------------------------------------------------------------------- */
static void test_cross_bus_stale_ack_ignored(void)
{
	hl2_i2c_t i2c;
	unsigned int tok = 0;
	unsigned char tx[5] = { 0 };
	unsigned char rx[5] = { 0 };
	unsigned char data[4] = { 0 };

	hl2_i2c_init(&i2c);

	/* Read on bus 1 (0x3D). */
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &tok) == 0);
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);

	/* Stray ACK from bus 0 (0x3C) must be ignored. */
	make_ack_frame(rx, 0x3Cu, 0xFFu, 0xEEu, 0xDDu, 0xCCu);
	hl2_i2c_handle_rx_frame(&i2c, rx);
	assert(hl2_i2c_read_poll(&i2c, tok, data) == 1);
	assert(i2c.wire_state == HL2_I2C_WIRE_IN_FLIGHT);

	/* Non-ACK frame (C0[7]==0) must also be ignored. */
	rx[0] = (unsigned char)(0x3Du << 1u);
	hl2_i2c_handle_rx_frame(&i2c, rx);
	assert(hl2_i2c_read_poll(&i2c, tok, data) == 1);

	/* Real ACK from bus 1 (0x3D) satisfies read. */
	make_ack_frame(rx, 0x3Du, 0x12u, 0x34u, 0x56u, 0x78u);
	hl2_i2c_handle_rx_frame(&i2c, rx);
	assert(hl2_i2c_read_poll(&i2c, tok, data) == 0);
	assert(data[0] == 0x12u && data[1] == 0x34u && data[2] == 0x56u && data[3] == 0x78u);
}

/* -------------------------------------------------------------------------
 * 8. Cancelling a queued (not yet transmitted) read removes it cleanly
 *    without ever sending it on the wire.
 * ------------------------------------------------------------------------- */
static void test_cancel_queued_read_skips_wire_transmission(void)
{
	hl2_i2c_t i2c;
	unsigned int tok1 = 0, tok2 = 0, tok3 = 0;
	unsigned char tx[5] = { 0 };
	unsigned char rx[5] = { 0 };
	unsigned char data[4] = { 0 };

	hl2_i2c_init(&i2c);

	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &tok1) == 0);
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);
	assert(tx[3] == 6u);

	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 169, &tok2) == 0);
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 168, &tok3) == 0);
	assert(i2c.queue_count == 2u);

	/* Cancel tok2 while still queued. */
	assert(hl2_i2c_read_cancel(&i2c, tok2) == 0);
	assert(i2c.queue_count == 1u);
	assert(hl2_i2c_read_poll(&i2c, tok2, data) == -1);

	/* Finish tok1. */
	make_ack_frame(rx, 0x3Du, 0x01u, 0x02u, 0x03u, 0x04u);
	hl2_i2c_handle_rx_frame(&i2c, rx);
	assert(hl2_i2c_read_poll(&i2c, tok1, data) == 0);

	/* Next frame sent on wire MUST be tok3 (reg 168), skipping cancelled tok2 (reg 169). */
	assert(drive_until_tx(&i2c, HL2_I2C_TX_SPACING_FRAMES + 1, 0, tx) > 0);
	assert(tx[3] == 168u);

	make_ack_frame(rx, 0x3Du, 0x09u, 0x0Au, 0x0Bu, 0x0Cu);
	hl2_i2c_handle_rx_frame(&i2c, rx);
	assert(hl2_i2c_read_poll(&i2c, tok3, data) == 0);
	assert(data[0] == 0x09u && data[3] == 0x0Cu);
}

/* -------------------------------------------------------------------------
 * 9. Interleaved writes and reads preserve FIFO order, shift 8-bit addresses
 *    (like VersaClock 0xD4 -> 0x6A), and never underflow/wrap delay when idle.
 * ------------------------------------------------------------------------- */
static void test_interleaved_writes_and_reads_fifo_and_spacing(void)
{
	hl2_i2c_t i2c;
	unsigned int tok1 = 0, tok2 = 0;
	unsigned char tx[5] = { 0 };
	unsigned char rx[5] = { 0 };
	unsigned char data[4] = { 0 };
	int i;

	hl2_i2c_init(&i2c);

	/* Run 1000 idle frames first to prove delay never underflows/wraps. */
	for (i = 0; i < 1000; i++)
	{
		assert(hl2_i2c_build_tx_frame(&i2c, 0, &tx[0], &tx[1], &tx[2], &tx[3], &tx[4]) == 0);
	}
	assert(i2c.delay == 0u);

	/* Start Read 1 -> must send immediately on first frame (not stalled by wrapped delay). */
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &tok1) == 0);
	assert(drive_until_tx(&i2c, 1, 1, tx) == 1);
	assert(tx[0] == (unsigned char)(0x80u | (0x3Du << 1u) | 0x01u)); /* XmitBit preserved */
	assert(tx[1] == 0x07u);
	assert(tx[3] == 6u);

	/* Enqueue a write (0xD4 on bus 0) AND a second read while Read 1 is still in flight. */
	assert(hl2_i2c_write(&i2c, 0, 0xD4, 0x10, 0xC0) == 0);
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 169, &tok2) == 0);

	/* Deliver Read 1 reply. */
	make_ack_frame(rx, 0x3Du, 0xA1u, 0xA2u, 0xA3u, 0xA4u);
	hl2_i2c_handle_rx_frame(&i2c, rx);
	assert(hl2_i2c_read_poll(&i2c, tok1, data) == 0);
	assert(data[3] == 0xA4u);

	/* Next TX frame MUST be the fire-and-forget write (bus 0 = 0x3C, RQST=0, addr 0xD4>>1 = 0x6A). */
	assert(drive_until_tx(&i2c, HL2_I2C_TX_SPACING_FRAMES + 1, 0, tx) > 0);
	assert(tx[0] == (unsigned char)(0x3Cu << 1u)); /* RQST == 0 */
	assert(tx[1] == 0x06u);                       /* Write cookie */
	assert(tx[2] == (unsigned char)(0x80u | 0x6Au));
	assert(tx[3] == 0x10u);
	assert(tx[4] == 0xC0u);
	assert(i2c.wire_state == HL2_I2C_WIRE_IDLE);

	/* Exact spacing frames skipped before Read 2 transmits. */
	for (i = 0; i < HL2_I2C_TX_SPACING_FRAMES; i++)
	{
		assert(hl2_i2c_build_tx_frame(&i2c, 0, &tx[0], &tx[1], &tx[2], &tx[3], &tx[4]) == 0);
	}
	assert(hl2_i2c_build_tx_frame(&i2c, 0, &tx[0], &tx[1], &tx[2], &tx[3], &tx[4]) == 1);
	assert(tx[1] == 0x07u);
	assert(tx[3] == 169u);

	make_ack_frame(rx, 0x3Du, 0xB1u, 0xB2u, 0xB3u, 0xB4u);
	hl2_i2c_handle_rx_frame(&i2c, rx);
	assert(hl2_i2c_read_poll(&i2c, tok2, data) == 0);
	assert(data[3] == 0xB4u);
}

/* -------------------------------------------------------------------------
 * 10. Wrong token or legacy API cannot steal or cancel another caller's read.
 * ------------------------------------------------------------------------- */
static void test_wrong_token_and_legacy_cannot_steal_reply(void)
{
	hl2_i2c_t i2c;
	unsigned int tok = 0;
	unsigned char tx[5] = { 0 };
	unsigned char rx[5] = { 0 };
	unsigned char data[4] = { 0 };

	hl2_i2c_init(&i2c);

	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &tok) == 0);
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);
	make_ack_frame(rx, 0x3Du, 0xCAu, 0xFEu, 0xBAu, 0xBEu);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	/* Wrong tokens and legacy calls must fail without touching tok's buffer. */
	assert(hl2_i2c_read_poll(&i2c, tok + 1u, data) == -1);
	assert(hl2_i2c_read_poll(&i2c, 0u, data) == -1);
	assert(hl2_i2c_read_cancel(&i2c, tok + 1u) == -1);
	assert(hl2_i2c_legacy_response(&i2c, data) == -1);
	assert(hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1D, 169) == -1);

	/* Real owner still gets intact data. */
	assert(hl2_i2c_read_poll(&i2c, tok, data) == 0);
	assert(data[0] == 0xCAu && data[1] == 0xFEu && data[2] == 0xBAu && data[3] == 0xBEu);
}

/* -------------------------------------------------------------------------
 * 11. Reset preserves monotonically increasing tokens and invalidates old ones.
 * ------------------------------------------------------------------------- */
static void test_reset_preserves_monotonic_tokens_and_invalidates_old(void)
{
	hl2_i2c_t i2c;
	unsigned int old_tok = 0, new_tok = 0;
	unsigned char tx[5] = { 0 };
	unsigned char data[4] = { 0 };

	hl2_i2c_init(&i2c);

	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &old_tok) == 0);
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);

	hl2_i2c_reset(&i2c);

	assert(hl2_i2c_read_poll(&i2c, old_tok, data) == -1);
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, &new_tok) == 0);
	assert(new_tok != old_tok);
	assert(hl2_i2c_read_cancel(&i2c, old_tok) == -1); /* Cannot cancel new_tok */
	assert(hl2_i2c_read_cancel(&i2c, new_tok) == 0);
}

/* -------------------------------------------------------------------------
 * 12. Tokenized and legacy acked writes (I2CWriteStart / I2CWriteInitiate).
 * ------------------------------------------------------------------------- */
static void test_write_start_acked_write(void)
{
	hl2_i2c_t i2c;
	unsigned int tok = 0;
	unsigned char tx[5] = { 0 };
	unsigned char rx[5] = { 0 };
	unsigned char data[4] = { 0 };

	hl2_i2c_init(&i2c);

	assert(hl2_i2c_write_start(&i2c, 1, 0x1D, 169, 0x33, &tok) == 0);
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);
	assert(tx[0] == (unsigned char)(0x80u | (0x3Du << 1u)));
	assert(tx[1] == 0x06u);
	assert(tx[2] == (unsigned char)(0x80u | 0x1Du));
	assert(tx[3] == 169u);
	assert(tx[4] == 0x33u);

	make_ack_frame(rx, 0x3Du, 0x06u, 0x9Du, 169u, 0x33u);
	hl2_i2c_handle_rx_frame(&i2c, rx);

	assert(hl2_i2c_read_poll(&i2c, tok, data) == 0);
	assert(data[0] == 0x06u && data[1] == 0x9Du && data[2] == 169u && data[3] == 0x33u);

	assert(hl2_i2c_legacy_write_initiate(&i2c, 0, 0xD4, 0x10, 0xC0) == 0);
	assert(drive_until_tx(&i2c, HL2_I2C_TX_SPACING_FRAMES + 1, 0, tx) > 0);
	assert(tx[0] == (unsigned char)(0x80u | (0x3Cu << 1u)));
	assert(tx[1] == 0x06u);
	assert(tx[2] == (unsigned char)(0x80u | 0x6Au));
	assert(tx[3] == 0x10u);
	assert(tx[4] == 0xC0u);

	make_ack_frame(rx, 0x3Cu, 0x06u, 0xEAu, 0x10u, 0xC0u);
	hl2_i2c_handle_rx_frame(&i2c, rx);
	assert(hl2_i2c_legacy_response(&i2c, data) == 0);
	assert(data[3] == 0xC0u);
}

/* -------------------------------------------------------------------------
 * 13. Queue capacity, transaction slot limits, and input validation.
 * ------------------------------------------------------------------------- */
static void test_queue_full_slot_exhaustion_and_validation(void)
{
	hl2_i2c_t i2c;
	unsigned int tokens[HL2_I2C_MAX_TRANSACTIONS];
	unsigned int extra_tok = 0;
	unsigned char tx[5] = { 0 };
	unsigned char data[4] = { 0 };
	int i;

	hl2_i2c_init(&i2c);

	/* Invalid arguments fail safely without mutating state. */
	assert(hl2_i2c_read_start(NULL, 1, 0x1D, 6, &extra_tok) == -1);
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 6, NULL) == -1);
	assert(hl2_i2c_read_start(&i2c, -1, 0x1D, 6, &extra_tok) == -1);
	assert(hl2_i2c_read_start(&i2c, 2, 0x1D, 6, &extra_tok) == -1);
	assert(hl2_i2c_read_start(&i2c, 1, -1, 6, &extra_tok) == -1);
	assert(hl2_i2c_read_start(&i2c, 1, 256, 6, &extra_tok) == -1);
	assert(hl2_i2c_write(&i2c, 2, 0x1D, 6, 0) == -1);
	assert(hl2_i2c_read_poll(&i2c, 1u, NULL) == -1);
	assert(hl2_i2c_legacy_response(&i2c, NULL) == -1);
	assert(i2c.queue_count == 0u);

	/* Fill all HL2_I2C_MAX_TRANSACTIONS slots; next must fail cleanly. */
	for (i = 0; i < HL2_I2C_MAX_TRANSACTIONS; i++)
	{
		assert(hl2_i2c_read_start(&i2c, 1, 0x1D, i, &tokens[i]) == 0);
	}
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 99, &extra_tok) == -1);

	/* Cancel middle, first, and last queued slots to exercise ring compaction. */
	assert(hl2_i2c_read_cancel(&i2c, tokens[HL2_I2C_MAX_TRANSACTIONS / 2]) == 0);
	assert(hl2_i2c_read_cancel(&i2c, tokens[0]) == 0);
	assert(hl2_i2c_read_cancel(&i2c, tokens[HL2_I2C_MAX_TRANSACTIONS - 1]) == 0);
	assert(i2c.queue_count == (unsigned char)(HL2_I2C_MAX_TRANSACTIONS - 3));

	/* Freed slot can be re-acquired immediately. */
	assert(hl2_i2c_read_start(&i2c, 1, 0x1D, 169, &extra_tok) == 0);
	assert(hl2_i2c_read_cancel(&i2c, extra_tok) == 0);

	/* Cancel remaining slots and verify empty queue. */
	for (i = 1; i < HL2_I2C_MAX_TRANSACTIONS - 1; i++)
	{
		if (i == HL2_I2C_MAX_TRANSACTIONS / 2)
			continue;
		assert(hl2_i2c_read_cancel(&i2c, tokens[i]) == 0);
	}
	assert(i2c.queue_count == 0u);

	/* Fill all HL2_I2C_QUEUE_SIZE entries with writes; 33rd fails; draining recovers. */
	for (i = 0; i < HL2_I2C_QUEUE_SIZE; i++)
	{
		assert(hl2_i2c_write(&i2c, 0, 0xD4, i, i) == 0);
	}
	assert(hl2_i2c_write(&i2c, 0, 0xD4, 0, 0) == -1);
	assert(drive_until_tx(&i2c, 1, 0, tx) == 1);
	assert(i2c.queue_count == HL2_I2C_QUEUE_SIZE - 1);
	assert(hl2_i2c_write(&i2c, 0, 0xD4, 0x55, 0xAA) == 0);
	(void)data;
}

#ifndef _WIN32
/* -------------------------------------------------------------------------
 * 13. Multithreaded stress test:
 *     - Poller thread continuously polls reg 6 on bus 1, addr 0x1D.
 *     - Setup thread concurrently reads reg 169 (bus 1, 0x1D) and reg 0x10
 *       (bus 0, 0x6A), plus writes reg 169.
 *     - HL2 Wire thread simulates Protocol 1 TX/RX with normal replies,
 *       delayed replies (causing caller timeouts + late replies), dropped
 *       replies, and 0x3F errors, while asserting single-RQST wire protocol.
 * ------------------------------------------------------------------------- */
typedef struct _sim_ctx
{
	pthread_mutex_t lock;
	hl2_i2c_t i2c;
	int stop;

	int poller_ok;
	int poller_timeouts;
	int poller_errors;
	int poller_resumed_after_timeout;

	int setup_ok;
	int setup_timeouts;
	int setup_errors;

	int wire_rqsts_seen;
	int wire_late_replies_delivered;
	int wire_dropped_replies;
	int wire_error_replies;
} sim_ctx_t;

static void sleep_us(long us)
{
	struct timespec ts;
	ts.tv_sec = us / 1000000L;
	ts.tv_nsec = (us % 1000000L) * 1000L;
	nanosleep(&ts, NULL);
}

static void expected_reply_for(unsigned char bus_addr, unsigned char addr7, unsigned char reg, unsigned char out[4])
{
	/* Unique deterministic 4-byte signature per (bus, addr7, reg). */
	out[0] = bus_addr;
	out[1] = addr7;
	out[2] = reg;
	out[3] = (unsigned char)(bus_addr ^ addr7 ^ reg ^ 0x5Au);
}

static void* wire_thread_fn(void* arg)
{
	sim_ctx_t* ctx = (sim_ctx_t*)arg;
	int has_pending = 0;
	int pending_countdown = 0;
	int pending_mode = 0; /* 0 = normal, 1 = delayed (late), 2 = dropped, 3 = 0x3F error */
	unsigned char pending_bus = 0;
	unsigned char pending_addr = 0;
	unsigned char pending_reg = 0;
	int rqst_seq = 0;

	for (;;)
	{
		unsigned char tx[5] = { 0 };
		int sent = 0;
		int should_stop = 0;

		pthread_mutex_lock(&ctx->lock);
		should_stop = ctx->stop;
		if (!should_stop)
		{
			sent = hl2_i2c_build_tx_frame(&ctx->i2c, 0, &tx[0], &tx[1], &tx[2], &tx[3], &tx[4]);
		}
		pthread_mutex_unlock(&ctx->lock);

		if (should_stop)
			break;

		if (sent && (tx[0] & 0x80u))
		{
			/* Protocol invariant: NEVER send a second RQST while one is still active on HL2.
			 * (If a prior RQST was dropped or timed out past orphan drain, HL2 is idle again.) */
			if (has_pending && pending_mode == 0)
			{
				fprintf(stderr, "FAIL: second RQST sent while normal RQST still pending!\n");
				abort();
			}

			rqst_seq++;
			ctx->wire_rqsts_seen++;
			pending_bus = (unsigned char)((tx[0] >> 1u) & 0x3Fu);
			pending_addr = (unsigned char)(tx[2] & 0x7Fu);
			pending_reg = tx[3];

			/* Deterministically mix normal, delayed (triggering caller cancel+late reply),
			 * permanently dropped, and 0x3F error replies. */
			if (rqst_seq % 19 == 0)
			{
				pending_mode = 2; /* Dropped: never replies */
				pending_countdown = 0;
				has_pending = 0;
				ctx->wire_dropped_replies++;
			}
			else if (rqst_seq % 13 == 0)
			{
				pending_mode = 1; /* Delayed reply arriving after caller timeout */
				pending_countdown = 14;
				has_pending = 1;
			}
			else if (rqst_seq % 17 == 0)
			{
				pending_mode = 3; /* HL2 0x3F error */
				pending_countdown = 2;
				has_pending = 1;
			}
			else
			{
				pending_mode = 0; /* Normal fast reply */
				pending_countdown = 1 + (rqst_seq % 3);
				has_pending = 1;
			}
		}

		if (has_pending)
		{
			if (--pending_countdown <= 0)
			{
				unsigned char rx[5] = { 0 };
				if (pending_mode == 3)
				{
					make_ack_frame(rx, 0x3Fu, 0x07u, (unsigned char)(0x80u | pending_addr), pending_reg, 0x00u);
					ctx->wire_error_replies++;
				}
				else
				{
					unsigned char sig[4];
					expected_reply_for(pending_bus, pending_addr, pending_reg, sig);
					make_ack_frame(rx, pending_bus, sig[0], sig[1], sig[2], sig[3]);
					if (pending_mode == 1)
						ctx->wire_late_replies_delivered++;
				}

				pthread_mutex_lock(&ctx->lock);
				hl2_i2c_handle_rx_frame(&ctx->i2c, rx);
				pthread_mutex_unlock(&ctx->lock);
				has_pending = 0;
			}
		}

		sleep_us(200);
	}

	return NULL;
}

static int run_one_owned_read(
	sim_ctx_t* ctx,
	int bus,
	int addr,
	int reg,
	int max_poll_iters,
	unsigned char out[4],
	int* timed_out)
{
	unsigned int tok = 0;
	int i;
	int status = 1;

	*timed_out = 0;

	for (i = 0; i < 200; i++)
	{
		int rc;
		pthread_mutex_lock(&ctx->lock);
		rc = hl2_i2c_read_start(&ctx->i2c, bus, addr, reg, &tok);
		pthread_mutex_unlock(&ctx->lock);
		if (rc == 0)
			break;
		sleep_us(200);
	}
	if (tok == 0u)
		return -1;

	for (i = 0; i < max_poll_iters; i++)
	{
		pthread_mutex_lock(&ctx->lock);
		status = hl2_i2c_read_poll(&ctx->i2c, tok, out);
		pthread_mutex_unlock(&ctx->lock);
		if (status != 1)
			return status;
		sleep_us(300);
	}

	*timed_out = 1;
	pthread_mutex_lock(&ctx->lock);
	(void)hl2_i2c_read_cancel(&ctx->i2c, tok);
	pthread_mutex_unlock(&ctx->lock);
	return -1;
}

static void* poller_thread_fn(void* arg)
{
	sim_ctx_t* ctx = (sim_ctx_t*)arg;
	unsigned char expected[4];
	int iter;
	int saw_timeout = 0;

	expected_reply_for(0x3Du, 0x1Du, 6u, expected);

	for (iter = 0; iter < 80; iter++)
	{
		unsigned char got[4] = { 0 };
		int timed_out = 0;
		/* Short poll budget (8 iters ~ 2.4ms) so 14-frame delayed replies genuinely trigger timeouts! */
		int rc = run_one_owned_read(ctx, 1, 0x1D, 6, 8, got, &timed_out);
		if (rc == 0)
		{
			if (memcmp(got, expected, 4) != 0)
			{
				fprintf(stderr, "FAIL: poller received corrupted/wrong-owner bytes: %02X %02X %02X %02X\n",
					got[0], got[1], got[2], got[3]);
				abort();
			}
			ctx->poller_ok++;
			if (saw_timeout)
				ctx->poller_resumed_after_timeout = 1;
		}
		else if (timed_out)
		{
			ctx->poller_timeouts++;
			saw_timeout = 1;
		}
		else
		{
			ctx->poller_errors++;
		}
		sleep_us(200);
	}

	return NULL;
}

static void* setup_thread_fn(void* arg)
{
	sim_ctx_t* ctx = (sim_ctx_t*)arg;
	int iter;

	for (iter = 0; iter < 80; iter++)
	{
		int bus = (iter % 3 == 0) ? 0 : 1;
		int addr = (bus == 0) ? 0xD4 : 0x1D;
		unsigned char bus_raddr = (bus == 0) ? 0x3Cu : 0x3Du;
		unsigned char addr7 = (bus == 0) ? 0x6Au : 0x1Du;
		int reg = (bus == 0) ? 0x10 : 169;
		unsigned char expected[4];
		unsigned char got[4] = { 0 };
		int timed_out = 0;
		int rc;

		expected_reply_for(bus_raddr, addr7, (unsigned char)reg, expected);

		/* Occasionally interleave a fire-and-forget write just like Setup does. */
		if (iter % 5 == 0)
		{
			pthread_mutex_lock(&ctx->lock);
			(void)hl2_i2c_write(&ctx->i2c, 1, 0x1D, 169, iter & 0xFF);
			pthread_mutex_unlock(&ctx->lock);
		}

		rc = run_one_owned_read(ctx, bus, addr, reg, 25, got, &timed_out);
		if (rc == 0)
		{
			if (memcmp(got, expected, 4) != 0)
			{
				fprintf(stderr, "FAIL: setup received corrupted/wrong-owner bytes: %02X %02X %02X %02X (expected %02X %02X %02X %02X)\n",
					got[0], got[1], got[2], got[3],
					expected[0], expected[1], expected[2], expected[3]);
				abort();
			}
			ctx->setup_ok++;
		}
		else if (timed_out)
		{
			ctx->setup_timeouts++;
		}
		else
		{
			ctx->setup_errors++;
		}
		sleep_us(200);
	}

	return NULL;
}

static void test_multithreaded_poller_setup_and_wire_stress(void)
{
	sim_ctx_t ctx;
	pthread_t wire_t, poller_t, setup_t;

	memset(&ctx, 0, sizeof(ctx));
	pthread_mutex_init(&ctx.lock, NULL);
	hl2_i2c_init(&ctx.i2c);

	assert(pthread_create(&wire_t, NULL, wire_thread_fn, &ctx) == 0);
	assert(pthread_create(&poller_t, NULL, poller_thread_fn, &ctx) == 0);
	assert(pthread_create(&setup_t, NULL, setup_thread_fn, &ctx) == 0);

	assert(pthread_join(poller_t, NULL) == 0);
	assert(pthread_join(setup_t, NULL) == 0);
	pthread_mutex_lock(&ctx.lock);
	ctx.stop = 1;
	pthread_mutex_unlock(&ctx.lock);
	assert(pthread_join(wire_t, NULL) == 0);
	pthread_mutex_destroy(&ctx.lock);

	printf("  stress summary: poller_ok=%d timeouts=%d errors=%d | setup_ok=%d timeouts=%d errors=%d | wire_rqsts=%d late=%d dropped=%d err3f=%d\n",
		ctx.poller_ok, ctx.poller_timeouts, ctx.poller_errors,
		ctx.setup_ok, ctx.setup_timeouts, ctx.setup_errors,
		ctx.wire_rqsts_seen, ctx.wire_late_replies_delivered, ctx.wire_dropped_replies, ctx.wire_error_replies);

	assert(ctx.poller_ok >= 30);
	assert(ctx.setup_ok >= 40);
	assert(ctx.poller_timeouts > 0);
	assert(ctx.poller_resumed_after_timeout == 1);
	assert(ctx.wire_late_replies_delivered > 0);
	assert(ctx.wire_dropped_replies > 0);
	assert(ctx.wire_error_replies > 0);
}
#endif

int main(void)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	printf("Running HL2 I2C ownership & protocol tests...\n");

	test_repro_delayed_reply_tokenized();
	printf("  PASS: test_repro_delayed_reply_tokenized\n");

	test_repro_delayed_reply_legacy();
	printf("  PASS: test_repro_delayed_reply_legacy\n");

	test_timeout_cancel_discards_late_reply_and_polling_resumes();
	printf("  PASS: test_timeout_cancel_discards_late_reply_and_polling_resumes\n");

	test_timeout_lost_packet_recovers_and_polling_resumes();
	printf("  PASS: test_timeout_lost_packet_recovers_and_polling_resumes\n");

	test_internal_wire_timeout_recovers_abandoned_legacy_read();
	printf("  PASS: test_internal_wire_timeout_recovers_abandoned_legacy_read\n");

	test_error_0x3f_releases_ownership_and_resumes();
	printf("  PASS: test_error_0x3f_releases_ownership_and_resumes\n");

	test_cross_bus_stale_ack_ignored();
	printf("  PASS: test_cross_bus_stale_ack_ignored\n");

	test_cancel_queued_read_skips_wire_transmission();
	printf("  PASS: test_cancel_queued_read_skips_wire_transmission\n");

	test_interleaved_writes_and_reads_fifo_and_spacing();
	printf("  PASS: test_interleaved_writes_and_reads_fifo_and_spacing\n");

	test_wrong_token_and_legacy_cannot_steal_reply();
	printf("  PASS: test_wrong_token_and_legacy_cannot_steal_reply\n");

	test_reset_preserves_monotonic_tokens_and_invalidates_old();
	printf("  PASS: test_reset_preserves_monotonic_tokens_and_invalidates_old\n");

	test_write_start_acked_write();
	printf("  PASS: test_write_start_acked_write\n");

	test_queue_full_slot_exhaustion_and_validation();
	printf("  PASS: test_queue_full_slot_exhaustion_and_validation\n");

#ifndef _WIN32
	test_multithreaded_poller_setup_and_wire_stress();
	printf("  PASS: test_multithreaded_poller_setup_and_wire_stress\n");
#endif

	printf("All HL2 I2C tests passed!\n");
	return 0;
}
