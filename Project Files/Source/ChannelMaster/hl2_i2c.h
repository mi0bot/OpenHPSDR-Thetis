/*  hl2_i2c.h

This file is part of a program that implements a Software-Defined Radio.

Copyright (C) 2025-2026 Reid Campbell, MI0BOT

This program is free software; you can redistribute it and/or
modify it under the terms of the GNU General Public License
as published by the Free Software Foundation; either version 2
of the License, or (at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program; if not, write to the Free Software
Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301, USA.

*/

#pragma once

#include <string.h>

// MI0BOT: For I2C use on HL2
#define MAX_I2C_QUEUE			(32)
#define HL2_I2C_INTER_CMD_DELAY	(5)
#define HL2_I2C1_ADDR			(0x3c)
#define HL2_I2C2_ADDR			(0x3d)
#define HL2_I2C_ERROR_ADDR		(0x3f)
#define HL2_I2C_CMD_WRITE		(0x06)
#define HL2_I2C_CMD_READ		(0x07)

#ifdef _MSC_VER
#define HL2_I2C_INLINE static __inline
#else
#define HL2_I2C_INLINE static inline
#endif

typedef struct _hl2_i2c_stats
{
	unsigned int rejected_writes;
	unsigned int ack_timeouts;
	unsigned int busy_errors;
} hl2_i2c_stats_t;

typedef struct _i2c	// MI0BOT: I2C data structure for HL2
{
#pragma pack(push, 1)
	union
	{
		unsigned char i2c_control;
		struct {
			unsigned char ctrl_read : 1, // bit 00
						  ctrl_stop : 1, // bit 01
					   ctrl_request : 1, // bit 02
						 ctrl_error : 1, // bit 03
				ctrl_read_available : 1, // bit 04
					 request_active : 1, // bit 05
				  request_in_flight : 1, // bit 06
									: 1; // bit 07
		};
	};
#pragma pack(pop)

#pragma pack(push, 1)
	struct {
		unsigned char bus;
		unsigned char address;
		unsigned char control;
		unsigned char write_data;
		unsigned char is_read;
		unsigned char expect_ack;
		unsigned char cancelled;
	} i2c_queue[MAX_I2C_QUEUE];
#pragma pack(pop)

	unsigned char in_index;
	unsigned char out_index;
	unsigned char delay;
	unsigned char request_queue_index;

	unsigned char expected_raddr;
	unsigned char expected_c1;
	unsigned char expected_c2;
	unsigned char expected_c3;
	unsigned char expected_c4;

	unsigned char returned_address;
	unsigned char read_data[4];

	hl2_i2c_stats_t stats;

} hl2_i2c_t;

HL2_I2C_INLINE unsigned char hl2_i2c_next_index(unsigned char index)
{
	return (unsigned char)((index + 1 >= MAX_I2C_QUEUE) ? 0 : (index + 1));
}

HL2_I2C_INLINE void hl2_i2c_init(hl2_i2c_t* i2c)
{
	if (!i2c) return;
	memset(i2c, 0, sizeof(*i2c));
}

HL2_I2C_INLINE void hl2_i2c_clear_request_state(hl2_i2c_t* i2c)
{
	i2c->i2c_control = 0;
	i2c->expected_raddr = 0;
	i2c->expected_c1 = 0;
	i2c->expected_c2 = 0;
	i2c->expected_c3 = 0;
	i2c->expected_c4 = 0;
}

HL2_I2C_INLINE void hl2_i2c_drop_cancelled_head(hl2_i2c_t* i2c)
{
	while (i2c->in_index != i2c->out_index)
	{
		unsigned char next = hl2_i2c_next_index(i2c->out_index);
		if (!i2c->i2c_queue[next].cancelled)
			break;
		i2c->out_index = next;
	}
}

HL2_I2C_INLINE int hl2_i2c_read_initiate(hl2_i2c_t* i2c, int bus, int address, int control)
{
	if (!i2c) return -1;

	hl2_i2c_drop_cancelled_head(i2c);

	// Only read when a sequence of writes or another request is not in progress
	if ((i2c->in_index == i2c->out_index) && (0 == i2c->request_active))
	{
		unsigned char next = hl2_i2c_next_index(i2c->in_index);

		i2c->i2c_queue[next].bus = (unsigned char)bus;
		i2c->i2c_queue[next].address = (unsigned char)address;
		i2c->i2c_queue[next].control = (unsigned char)control;
		i2c->i2c_queue[next].write_data = 0;
		i2c->i2c_queue[next].is_read = 1;
		i2c->i2c_queue[next].expect_ack = 1;
		i2c->i2c_queue[next].cancelled = 0;

		hl2_i2c_clear_request_state(i2c);
		i2c->ctrl_read = 1;
		i2c->ctrl_stop = 1;
		i2c->ctrl_request = 1;
		i2c->request_active = 1;
		i2c->request_in_flight = 0;
		i2c->request_queue_index = next;

		i2c->in_index = next;
		return 0;
	}

	return -1;
}

HL2_I2C_INLINE int hl2_i2c_write_initiate(hl2_i2c_t* i2c, int bus, int address, int control, int data)
{
	if (!i2c) return -1;

	hl2_i2c_drop_cancelled_head(i2c);

	// Only start an acknowledged write when the queue is empty and no request is active
	if ((i2c->in_index == i2c->out_index) && (0 == i2c->request_active) && (0 == i2c->ctrl_read))
	{
		unsigned char next = hl2_i2c_next_index(i2c->in_index);

		i2c->i2c_queue[next].bus = (unsigned char)bus;
		i2c->i2c_queue[next].address = (unsigned char)address;
		i2c->i2c_queue[next].control = (unsigned char)control;
		i2c->i2c_queue[next].write_data = (unsigned char)data;
		i2c->i2c_queue[next].is_read = 0;
		i2c->i2c_queue[next].expect_ack = 1;
		i2c->i2c_queue[next].cancelled = 0;

		hl2_i2c_clear_request_state(i2c);
		i2c->ctrl_stop = 1;
		i2c->ctrl_request = 1;
		i2c->request_active = 1;
		i2c->request_in_flight = 0;
		i2c->request_queue_index = next;

		i2c->in_index = next;
		return 0;
	}

	i2c->stats.rejected_writes++;
	return -1;
}

HL2_I2C_INLINE int hl2_i2c_write(hl2_i2c_t* i2c, int bus, int address, int control, int data)
{
	if (!i2c) return -1;

	hl2_i2c_drop_cancelled_head(i2c);

	if ((0 == i2c->ctrl_read) && (0 == i2c->request_active))
	{
		unsigned char next = hl2_i2c_next_index(i2c->in_index);

		if (next != i2c->out_index)
		{
			i2c->i2c_queue[next].bus = (unsigned char)bus;
			i2c->i2c_queue[next].address = (unsigned char)address;
			i2c->i2c_queue[next].control = (unsigned char)control;
			i2c->i2c_queue[next].write_data = (unsigned char)data;
			i2c->i2c_queue[next].is_read = 0;
			i2c->i2c_queue[next].expect_ack = 0;
			i2c->i2c_queue[next].cancelled = 0;

			i2c->in_index = next;
			return 0;
		}
	}

	i2c->stats.rejected_writes++;
	return -1;
}

HL2_I2C_INLINE int hl2_i2c_response(hl2_i2c_t* i2c, unsigned char* read_data)
{
	if (!i2c) return -1;

	if (i2c->ctrl_error)
	{
		if (read_data)
		{
			read_data[0] = i2c->read_data[0];
			read_data[1] = i2c->read_data[1];
			read_data[2] = i2c->read_data[2];
			read_data[3] = i2c->read_data[3];
		}
		hl2_i2c_clear_request_state(i2c);
		return -1;
	}
	else if (i2c->ctrl_read_available)
	{
		if (read_data)
		{
			read_data[0] = i2c->read_data[0];
			read_data[1] = i2c->read_data[1];
			read_data[2] = i2c->read_data[2];
			read_data[3] = i2c->read_data[3];
		}
		hl2_i2c_clear_request_state(i2c);
		return 0;
	}
	else if (0 == i2c->request_active)
	{
		return -1;
	}

	return 1;
}

HL2_I2C_INLINE void hl2_i2c_cancel_request(hl2_i2c_t* i2c)
{
	if (!i2c) return;

	if (i2c->request_active)
	{
		if (0 == i2c->request_in_flight)
		{
			i2c->i2c_queue[i2c->request_queue_index].cancelled = 1;
			hl2_i2c_drop_cancelled_head(i2c);
		}
		i2c->stats.ack_timeouts++;
		hl2_i2c_clear_request_state(i2c);
	}
}

HL2_I2C_INLINE void hl2_i2c_get_stats(
	const hl2_i2c_t* i2c,
	unsigned int* rejected_writes,
	unsigned int* ack_timeouts,
	unsigned int* busy_errors)
{
	if (rejected_writes) *rejected_writes = i2c ? i2c->stats.rejected_writes : 0;
	if (ack_timeouts) *ack_timeouts = i2c ? i2c->stats.ack_timeouts : 0;
	if (busy_errors) *busy_errors = i2c ? i2c->stats.busy_errors : 0;
}

HL2_I2C_INLINE void hl2_i2c_reset_stats(hl2_i2c_t* i2c)
{
	if (!i2c) return;
	memset(&i2c->stats, 0, sizeof(i2c->stats));
}

HL2_I2C_INLINE int hl2_i2c_build_tx_frame(
	hl2_i2c_t* i2c,
	unsigned char xmit_bit,
	unsigned char* c0,
	unsigned char* c1,
	unsigned char* c2,
	unsigned char* c3,
	unsigned char* c4)
{
	if (!i2c || !c0 || !c1 || !c2 || !c3 || !c4) return 0;

	hl2_i2c_drop_cancelled_head(i2c);

	if (i2c->delay > 0)
	{
		i2c->delay--;
	}

	if ((0 == i2c->delay) && (i2c->in_index != i2c->out_index))
	{
		unsigned char next = hl2_i2c_next_index(i2c->out_index);
		unsigned char raddr = (0 == i2c->i2c_queue[next].bus) ? HL2_I2C1_ADDR : HL2_I2C2_ADDR;
		unsigned char address = i2c->i2c_queue[next].address;
		unsigned char out_c0;
		unsigned char out_c1;
		unsigned char out_c2;
		unsigned char out_c3;
		unsigned char out_c4;

		if (0x7f < address)
		{
			address = (unsigned char)(address >> 1);
		}

		out_c0 = (unsigned char)((xmit_bit & 0x01) | (raddr << 1) | (i2c->i2c_queue[next].expect_ack ? 0x80 : 0x00));
		out_c1 = i2c->i2c_queue[next].is_read ? HL2_I2C_CMD_READ : HL2_I2C_CMD_WRITE;
		out_c2 = (unsigned char)(0x80 | (address & 0x7f));
		out_c3 = i2c->i2c_queue[next].control;
		out_c4 = i2c->i2c_queue[next].is_read ? 0 : i2c->i2c_queue[next].write_data;

		i2c->delay = HL2_I2C_INTER_CMD_DELAY;
		i2c->out_index = next;

		if (i2c->i2c_queue[next].expect_ack && i2c->request_active)
		{
			i2c->expected_raddr = raddr;
			i2c->expected_c1 = out_c1;
			i2c->expected_c2 = out_c2;
			i2c->expected_c3 = out_c3;
			i2c->expected_c4 = out_c4;
			i2c->ctrl_read = i2c->i2c_queue[next].is_read ? 1 : 0;
			i2c->request_in_flight = 1;
		}

		*c0 = out_c0;
		*c1 = out_c1;
		*c2 = out_c2;
		*c3 = out_c3;
		*c4 = out_c4;
		return 1;
	}

	return 0;
}

HL2_I2C_INLINE int hl2_i2c_process_rx_ack(hl2_i2c_t* i2c, const unsigned char control_bytes_in[5])
{
	unsigned char raddr;

	if (!i2c || !control_bytes_in) return 0;
	if (0 == (control_bytes_in[0] & 0x80)) return 0;

	raddr = (unsigned char)((control_bytes_in[0] >> 1) & 0x3f);
	i2c->returned_address = raddr;

	if ((0 == i2c->request_active) || (0 == i2c->request_in_flight) ||
		i2c->ctrl_read_available || i2c->ctrl_error)
	{
		return 0;
	}

	if (HL2_I2C_ERROR_ADDR == raddr)
	{
		// HL2 returns RADDR=0x3f with original C1..C4 echoed when busy/error
		if ((control_bytes_in[1] == i2c->expected_c1) &&
			(control_bytes_in[2] == i2c->expected_c2) &&
			(control_bytes_in[3] == i2c->expected_c3) &&
			(i2c->ctrl_read || (control_bytes_in[4] == i2c->expected_c4)))
		{
			i2c->read_data[0] = control_bytes_in[1];
			i2c->read_data[1] = control_bytes_in[2];
			i2c->read_data[2] = control_bytes_in[3];
			i2c->read_data[3] = control_bytes_in[4];
			i2c->ctrl_error = 1;
			i2c->stats.busy_errors++;
			return -1;
		}
		return 0;
	}

	if (raddr == i2c->expected_raddr)
	{
		if (i2c->ctrl_read)
		{
			i2c->read_data[0] = control_bytes_in[1];
			i2c->read_data[1] = control_bytes_in[2];
			i2c->read_data[2] = control_bytes_in[3];
			i2c->read_data[3] = control_bytes_in[4];
			i2c->ctrl_read_available = 1;
			return 1;
		}
		else if ((control_bytes_in[1] == i2c->expected_c1) &&
				 (control_bytes_in[2] == i2c->expected_c2) &&
				 (control_bytes_in[3] == i2c->expected_c3) &&
				 (control_bytes_in[4] == i2c->expected_c4))
		{
			i2c->read_data[0] = control_bytes_in[1];
			i2c->read_data[1] = control_bytes_in[2];
			i2c->read_data[2] = control_bytes_in[3];
			i2c->read_data[3] = control_bytes_in[4];
			i2c->ctrl_read_available = 1;
			return 1;
		}
	}

	return 0;
}
