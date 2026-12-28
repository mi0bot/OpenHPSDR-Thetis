/*
 * hl2_i2c.c
 *
 * Hermes-Lite 2 I2C transaction queue, ownership tracking, and protocol framing.
 */

#include "hl2_i2c.h"
#include <stddef.h>
#include <string.h>

static hl2_i2c_transaction_t* hl2_i2c_find_tx(hl2_i2c_t* i2c, unsigned int token)
{
	int i;
	if (!i2c || token == 0u)
		return NULL;

	for (i = 0; i < HL2_I2C_MAX_TRANSACTIONS; i++)
	{
		if (i2c->transactions[i].state != HL2_I2C_TX_EMPTY &&
			i2c->transactions[i].token == token)
		{
			return &i2c->transactions[i];
		}
	}
	return NULL;
}

static hl2_i2c_transaction_t* hl2_i2c_alloc_slot(hl2_i2c_t* i2c)
{
	int i;
	for (i = 0; i < HL2_I2C_MAX_TRANSACTIONS; i++)
	{
		if (i2c->transactions[i].state == HL2_I2C_TX_EMPTY)
		{
			return &i2c->transactions[i];
		}
	}
	return NULL;
}

static void hl2_i2c_free_slot(hl2_i2c_t* i2c, hl2_i2c_transaction_t* tx)
{
	if (!i2c || !tx)
		return;

	if (i2c->legacy_token != 0u && i2c->legacy_token == tx->token)
	{
		i2c->legacy_token = 0u;
	}

	memset(tx, 0, sizeof(*tx));
	tx->state = HL2_I2C_TX_EMPTY;
}

static unsigned int hl2_i2c_alloc_token(hl2_i2c_t* i2c)
{
	for (;;)
	{
		unsigned int tok = i2c->next_token++;
		if (tok == 0u)
			tok = i2c->next_token++;
		if (hl2_i2c_find_tx(i2c, tok) == NULL)
			return tok;
	}
}

static int hl2_i2c_validate_bus_addr(int bus, int address)
{
	if (bus != 0 && bus != 1)
		return -1;
	if (address < 0 || address > 0xff)
		return -1;
	return 0;
}

static int hl2_i2c_has_active_transaction(const hl2_i2c_t* i2c)
{
	int i;
	if (!i2c)
		return 0;

	if (i2c->wire_state != HL2_I2C_WIRE_IDLE)
		return 1;

	for (i = 0; i < HL2_I2C_MAX_TRANSACTIONS; i++)
	{
		if (i2c->transactions[i].state != HL2_I2C_TX_EMPTY)
			return 1;
	}
	return 0;
}

static void hl2_i2c_remove_queued_token(hl2_i2c_t* i2c, unsigned int token)
{
	unsigned int i;
	if (!i2c || token == 0u || i2c->queue_count == 0u)
		return;

	for (i = 0u; i < i2c->queue_count; i++)
	{
		unsigned int idx = (i2c->queue_head + i) % HL2_I2C_QUEUE_SIZE;
		if (i2c->queue[idx].token == token)
		{
			unsigned int j;
			for (j = i; j + 1u < i2c->queue_count; j++)
			{
				unsigned int dst = (i2c->queue_head + j) % HL2_I2C_QUEUE_SIZE;
				unsigned int src = (i2c->queue_head + j + 1u) % HL2_I2C_QUEUE_SIZE;
				i2c->queue[dst] = i2c->queue[src];
			}
			i2c->queue_count--;
			i2c->queue_tail = (unsigned char)((i2c->queue_head + i2c->queue_count) % HL2_I2C_QUEUE_SIZE);
			return;
		}
	}
}

static int hl2_i2c_enqueue_acked(
	hl2_i2c_t* i2c,
	int bus,
	int address,
	int control,
	int data,
	unsigned char is_read,
	unsigned int* out_token)
{
	hl2_i2c_transaction_t* slot;
	unsigned int token;
	hl2_i2c_op_t op;

	if (!i2c || !out_token)
		return -1;
	if (hl2_i2c_validate_bus_addr(bus, address) != 0)
		return -1;
	if (i2c->queue_count >= HL2_I2C_QUEUE_SIZE)
		return -1;

	slot = hl2_i2c_alloc_slot(i2c);
	if (!slot)
		return -1;

	token = hl2_i2c_alloc_token(i2c);

	memset(slot, 0, sizeof(*slot));
	slot->token = token;
	slot->state = HL2_I2C_TX_QUEUED;
	slot->expected_raddr = (bus == 0) ? 0x3cu : 0x3du;

	op.token = token;
	op.bus = (unsigned char)bus;
	op.address = (unsigned char)address;
	op.control = (unsigned char)(control & 0xff);
	op.write_data = is_read ? 0u : (unsigned char)(data & 0xff);
	op.is_read = is_read;
	op.expect_ack = 1u;

	i2c->queue[i2c->queue_tail] = op;
	i2c->queue_tail = (unsigned char)((i2c->queue_tail + 1u) % HL2_I2C_QUEUE_SIZE);
	i2c->queue_count++;

	*out_token = token;
	return 0;
}

void hl2_i2c_init(hl2_i2c_t* i2c)
{
	if (!i2c)
		return;

	memset(i2c, 0, sizeof(*i2c));
	i2c->next_token = 1u;
	i2c->wire_state = HL2_I2C_WIRE_IDLE;
}

void hl2_i2c_reset(hl2_i2c_t* i2c)
{
	unsigned int preserved_next_token;
	hl2_i2c_stats_t preserved_stats;
	if (!i2c)
		return;

	/* Preserve monotonically increasing token sequence across resets so
	 * stale tokens held by callers from a prior session never collide. */
	preserved_next_token = (i2c->next_token != 0u) ? i2c->next_token : 1u;
	preserved_stats = i2c->stats;
	memset(i2c, 0, sizeof(*i2c));
	i2c->next_token = preserved_next_token;
	i2c->stats = preserved_stats;
	i2c->wire_state = HL2_I2C_WIRE_IDLE;
}

int hl2_i2c_read_start(hl2_i2c_t* i2c, int bus, int address, int control, unsigned int* out_token)
{
	return hl2_i2c_enqueue_acked(i2c, bus, address, control, 0, 1u, out_token);
}

int hl2_i2c_write_start(hl2_i2c_t* i2c, int bus, int address, int control, int data, unsigned int* out_token)
{
	int return_code = hl2_i2c_enqueue_acked(i2c, bus, address, control, data, 0u, out_token);
	if (return_code != 0 && i2c)
		i2c->stats.rejected_writes++;
	return return_code;
}

int hl2_i2c_write(hl2_i2c_t* i2c, int bus, int address, int control, int data)
{
	hl2_i2c_op_t op;

	if (!i2c)
		return -1;
	if (hl2_i2c_validate_bus_addr(bus, address) != 0 ||
		i2c->queue_count >= HL2_I2C_QUEUE_SIZE)
	{
		i2c->stats.rejected_writes++;
		return -1;
	}

	op.token = 0u;
	op.bus = (unsigned char)bus;
	op.address = (unsigned char)address;
	op.control = (unsigned char)(control & 0xff);
	op.write_data = (unsigned char)(data & 0xff);
	op.is_read = 0u;
	op.expect_ack = 0u;

	i2c->queue[i2c->queue_tail] = op;
	i2c->queue_tail = (unsigned char)((i2c->queue_tail + 1u) % HL2_I2C_QUEUE_SIZE);
	i2c->queue_count++;

	return 0;
}

int hl2_i2c_read_poll(hl2_i2c_t* i2c, unsigned int token, unsigned char read_data[4])
{
	hl2_i2c_transaction_t* tx;

	if (!i2c || token == 0u || !read_data)
		return -1;

	tx = hl2_i2c_find_tx(i2c, token);
	if (!tx)
		return -1;

	if (tx->state == HL2_I2C_TX_QUEUED || tx->state == HL2_I2C_TX_IN_FLIGHT)
		return 1;

	if (tx->state == HL2_I2C_TX_READY)
	{
		read_data[0] = tx->read_data[0];
		read_data[1] = tx->read_data[1];
		read_data[2] = tx->read_data[2];
		read_data[3] = tx->read_data[3];
		hl2_i2c_free_slot(i2c, tx);
		return 0;
	}

	/* HL2_I2C_TX_ERROR or HL2_I2C_TX_TIMEOUT: release ownership and report failure. */
	hl2_i2c_free_slot(i2c, tx);
	return -1;
}

int hl2_i2c_read_cancel(hl2_i2c_t* i2c, unsigned int token)
{
	hl2_i2c_transaction_t* tx;

	if (!i2c || token == 0u)
		return -1;

	tx = hl2_i2c_find_tx(i2c, token);
	if (!tx)
		return -1;

	if (tx->state == HL2_I2C_TX_QUEUED)
	{
		i2c->stats.ack_timeouts++;
		hl2_i2c_remove_queued_token(i2c, token);
	}
	else if (tx->state == HL2_I2C_TX_IN_FLIGHT)
	{
		i2c->stats.ack_timeouts++;
		if (i2c->wire_state == HL2_I2C_WIRE_IN_FLIGHT && i2c->wire_token == token)
		{
			i2c->wire_state = HL2_I2C_WIRE_DRAINING_ORPHAN;
			i2c->wire_token = 0u;
			i2c->wire_timer_frames = HL2_I2C_ORPHAN_DRAIN_FRAMES;
		}
	}

	hl2_i2c_free_slot(i2c, tx);
	return 0;
}

static void hl2_i2c_reclaim_expired_legacy(hl2_i2c_t* i2c)
{
	hl2_i2c_transaction_t* tx;
	if (!i2c || i2c->legacy_token == 0u)
		return;

	tx = hl2_i2c_find_tx(i2c, i2c->legacy_token);
	if (!tx)
	{
		i2c->legacy_token = 0u;
		return;
	}

	if (tx->state == HL2_I2C_TX_TIMEOUT)
	{
		hl2_i2c_free_slot(i2c, tx);
	}
}

int hl2_i2c_legacy_read_initiate(hl2_i2c_t* i2c, int bus, int address, int control)
{
	unsigned int token = 0u;
	if (!i2c)
		return -1;

	hl2_i2c_reclaim_expired_legacy(i2c);

	/* Legacy API has no per-caller token, so defer if any request/orphan is active. */
	if (i2c->legacy_token != 0u || hl2_i2c_has_active_transaction(i2c))
		return -1;

	if (hl2_i2c_read_start(i2c, bus, address, control, &token) != 0)
		return -1;

	i2c->legacy_token = token;
	return 0;
}

int hl2_i2c_legacy_write_initiate(hl2_i2c_t* i2c, int bus, int address, int control, int data)
{
	unsigned int token = 0u;
	if (!i2c)
		return -1;

	hl2_i2c_reclaim_expired_legacy(i2c);

	if (i2c->legacy_token != 0u || hl2_i2c_has_active_transaction(i2c))
	{
		i2c->stats.rejected_writes++;
		return -1;
	}

	if (hl2_i2c_write_start(i2c, bus, address, control, data, &token) != 0)
		return -1;

	i2c->legacy_token = token;
	return 0;
}

int hl2_i2c_legacy_response(hl2_i2c_t* i2c, unsigned char read_data[4])
{
	if (!i2c || !read_data)
		return -1;

	if (i2c->legacy_token == 0u)
		return -1;

	return hl2_i2c_read_poll(i2c, i2c->legacy_token, read_data);
}

int hl2_i2c_legacy_cancel(hl2_i2c_t* i2c)
{
	if (!i2c || i2c->legacy_token == 0u)
		return -1;

	return hl2_i2c_read_cancel(i2c, i2c->legacy_token);
}

void hl2_i2c_get_stats(
	const hl2_i2c_t* i2c,
	unsigned int* rejected_writes,
	unsigned int* ack_timeouts,
	unsigned int* busy_errors)
{
	if (rejected_writes) *rejected_writes = i2c ? i2c->stats.rejected_writes : 0u;
	if (ack_timeouts) *ack_timeouts = i2c ? i2c->stats.ack_timeouts : 0u;
	if (busy_errors) *busy_errors = i2c ? i2c->stats.busy_errors : 0u;
}

void hl2_i2c_reset_stats(hl2_i2c_t* i2c)
{
	if (!i2c)
		return;
	memset(&i2c->stats, 0, sizeof(i2c->stats));
}

int hl2_i2c_build_tx_frame(
	hl2_i2c_t* i2c,
	unsigned char xmit_bit,
	unsigned char* c0,
	unsigned char* c1,
	unsigned char* c2,
	unsigned char* c3,
	unsigned char* c4)
{
	int spacing_active;
	hl2_i2c_op_t op;
	unsigned char bus_addr;
	unsigned char addr7;

	if (!i2c || !c0 || !c1 || !c2 || !c3 || !c4)
		return 0;

	/* Tick down inter-command TX spacing delay without underflow. */
	spacing_active = (i2c->delay > 0u);
	if (spacing_active)
	{
		i2c->delay--;
	}

	/* Enforce HL2 single-outstanding-RQST protocol and advance wire timeouts. */
	if (i2c->wire_state == HL2_I2C_WIRE_IN_FLIGHT)
	{
		if (i2c->wire_timer_frames > 0u)
		{
			i2c->wire_timer_frames--;
		}
		if (i2c->wire_timer_frames == 0u)
		{
			hl2_i2c_transaction_t* tx = hl2_i2c_find_tx(i2c, i2c->wire_token);
			if (tx && tx->state == HL2_I2C_TX_IN_FLIGHT)
			{
				tx->state = HL2_I2C_TX_TIMEOUT;
				i2c->stats.ack_timeouts++;
			}
			i2c->wire_token = 0u;
			i2c->wire_state = HL2_I2C_WIRE_DRAINING_ORPHAN;
			i2c->wire_timer_frames = HL2_I2C_ORPHAN_DRAIN_FRAMES;
		}
		return 0;
	}

	if (i2c->wire_state == HL2_I2C_WIRE_DRAINING_ORPHAN)
	{
		if (i2c->wire_timer_frames > 0u)
		{
			i2c->wire_timer_frames--;
		}
		if (i2c->wire_timer_frames == 0u)
		{
			i2c->wire_state = HL2_I2C_WIRE_IDLE;
			i2c->wire_expected_raddr = 0u;
		}
		return 0;
	}

	/* Wire is IDLE: wait until spacing has elapsed and a command is queued. */
	if (spacing_active || i2c->queue_count == 0u)
		return 0;

	op = i2c->queue[i2c->queue_head];
	i2c->queue_head = (unsigned char)((i2c->queue_head + 1u) % HL2_I2C_QUEUE_SIZE);
	i2c->queue_count--;

	bus_addr = (op.bus == 0u) ? 0x3cu : 0x3du;
	addr7 = (op.address > 0x7fu) ? (unsigned char)(op.address >> 1) : op.address;

	*c0 = (unsigned char)(((unsigned int)xmit_bit & 0x01u) | (((unsigned int)bus_addr << 1u) & 0x7eu) | (op.expect_ack ? 0x80u : 0x00u));
	*c1 = op.is_read ? 0x07u : 0x06u;
	*c2 = (unsigned char)(0x80u | (addr7 & 0x7fu));
	*c3 = op.control;
	*c4 = op.write_data;

	i2c->delay = HL2_I2C_TX_SPACING_FRAMES;

	if (op.expect_ack)
	{
		hl2_i2c_transaction_t* tx = hl2_i2c_find_tx(i2c, op.token);
		if (tx && tx->state == HL2_I2C_TX_QUEUED)
		{
			tx->state = HL2_I2C_TX_IN_FLIGHT;
		}
		i2c->wire_state = HL2_I2C_WIRE_IN_FLIGHT;
		i2c->wire_token = op.token;
		i2c->wire_expected_raddr = bus_addr;
		i2c->wire_is_read = op.is_read;
		i2c->wire_sent[0] = *c1;
		i2c->wire_sent[1] = *c2;
		i2c->wire_sent[2] = *c3;
		i2c->wire_sent[3] = *c4;
		i2c->wire_timer_frames = HL2_I2C_IN_FLIGHT_TIMEOUT_FRAMES;
	}

	return 1;
}

/* Does this reply belong to the request currently (or last) on the wire?
 * A read reply carries register data, so only RADDR can be checked. A write ACK echoes C1..C4,
 * and a 0x3F busy/error reply echoes the rejected request (C4 is not significant for reads). */
static int hl2_i2c_reply_matches_wire(const hl2_i2c_t* i2c, unsigned char returned_addr, const unsigned char control_bytes_in[5])
{
	if (returned_addr != 0x3fu)
	{
		if (returned_addr != i2c->wire_expected_raddr)
			return 0;
		if (i2c->wire_is_read)
			return 1;
	}

	return control_bytes_in[1] == i2c->wire_sent[0] &&
		control_bytes_in[2] == i2c->wire_sent[1] &&
		control_bytes_in[3] == i2c->wire_sent[2] &&
		(i2c->wire_is_read || control_bytes_in[4] == i2c->wire_sent[3]);
}

void hl2_i2c_handle_rx_frame(hl2_i2c_t* i2c, const unsigned char control_bytes_in[5])
{
	unsigned char returned_addr;
	hl2_i2c_transaction_t* tx;

	if (!i2c || !control_bytes_in)
		return;

	if ((control_bytes_in[0] & 0x80u) == 0u)
		return;

	returned_addr = (unsigned char)((control_bytes_in[0] >> 1) & 0x3fu);
	i2c->returned_address = returned_addr;

	if (i2c->wire_state == HL2_I2C_WIRE_DRAINING_ORPHAN)
	{
		/* Absorb and discard a late reply for the cancelled/timed-out request. */
		if (hl2_i2c_reply_matches_wire(i2c, returned_addr, control_bytes_in))
		{
			i2c->wire_state = HL2_I2C_WIRE_IDLE;
			i2c->wire_token = 0u;
			i2c->wire_expected_raddr = 0u;
			i2c->wire_timer_frames = 0u;
		}
		return;
	}

	if (i2c->wire_state != HL2_I2C_WIRE_IN_FLIGHT)
	{
		/* No active in-flight request: discard unexpected/late ACK. */
		return;
	}

	/* Reply to some other (stale) request: keep waiting for ours. */
	if (!hl2_i2c_reply_matches_wire(i2c, returned_addr, control_bytes_in))
		return;

	tx = hl2_i2c_find_tx(i2c, i2c->wire_token);
	if (tx && tx->state == HL2_I2C_TX_IN_FLIGHT)
	{
		if (returned_addr == 0x3fu)
		{
			tx->state = HL2_I2C_TX_ERROR;
			i2c->stats.busy_errors++;
		}
		else
		{
			tx->read_data[0] = control_bytes_in[1];
			tx->read_data[1] = control_bytes_in[2];
			tx->read_data[2] = control_bytes_in[3];
			tx->read_data[3] = control_bytes_in[4];
			tx->state = HL2_I2C_TX_READY;
		}
	}
	i2c->wire_state = HL2_I2C_WIRE_IDLE;
	i2c->wire_token = 0u;
	i2c->wire_expected_raddr = 0u;
	i2c->wire_timer_frames = 0u;
}
