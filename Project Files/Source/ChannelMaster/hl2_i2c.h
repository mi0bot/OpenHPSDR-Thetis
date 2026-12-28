/*
 * hl2_i2c.h
 *
 * Hermes-Lite 2 I2C transaction queue, ownership tracking, and protocol framing.
 * Pure C module (no OS/Win32 dependencies); callers must hold a lock when
 * accessing a shared hl2_i2c_t instance from multiple threads.
 */

#ifndef CHANNELMASTER_HL2_I2C_H
#define CHANNELMASTER_HL2_I2C_H

#ifdef __cplusplus
extern "C" {
#endif

#define HL2_I2C_QUEUE_SIZE               32
#define HL2_I2C_MAX_TRANSACTIONS         16
#define HL2_I2C_TX_SPACING_FRAMES        2
#define HL2_I2C_IN_FLIGHT_TIMEOUT_FRAMES 120
#define HL2_I2C_ORPHAN_DRAIN_FRAMES      16

typedef enum _hl2_i2c_tx_state
{
	HL2_I2C_TX_EMPTY = 0,
	HL2_I2C_TX_QUEUED = 1,
	HL2_I2C_TX_IN_FLIGHT = 2,
	HL2_I2C_TX_READY = 3,
	HL2_I2C_TX_ERROR = 4,
	HL2_I2C_TX_TIMEOUT = 5
} hl2_i2c_tx_state_t;

typedef enum _hl2_i2c_wire_state
{
	HL2_I2C_WIRE_IDLE = 0,
	HL2_I2C_WIRE_IN_FLIGHT = 1,
	HL2_I2C_WIRE_DRAINING_ORPHAN = 2
} hl2_i2c_wire_state_t;

typedef struct _hl2_i2c_op
{
	unsigned int token;
	unsigned char bus;
	unsigned char address;
	unsigned char control;
	unsigned char write_data;
	unsigned char is_read;
	unsigned char expect_ack;
} hl2_i2c_op_t;

typedef struct _hl2_i2c_transaction
{
	unsigned int token;
	int state;
	unsigned char expected_raddr;
	unsigned char read_data[4];
} hl2_i2c_transaction_t;

/* Diagnostic counters (survive hl2_i2c_reset; cleared by hl2_i2c_reset_stats). */
typedef struct _hl2_i2c_stats
{
	unsigned int rejected_writes;
	unsigned int ack_timeouts;
	unsigned int busy_errors;
} hl2_i2c_stats_t;

typedef struct _hl2_i2c
{
	hl2_i2c_op_t queue[HL2_I2C_QUEUE_SIZE];
	unsigned char queue_head;
	unsigned char queue_tail;
	unsigned char queue_count;
	unsigned char delay;

	hl2_i2c_transaction_t transactions[HL2_I2C_MAX_TRANSACTIONS];
	unsigned int next_token;
	unsigned int legacy_token;

	int wire_state;
	unsigned int wire_token;
	unsigned char wire_expected_raddr;
	unsigned char wire_is_read;
	unsigned char wire_sent[4];	/* C1..C4 of the outstanding RQST, echoed by write ACKs and 0x3F replies */
	unsigned int wire_timer_frames;
	unsigned char returned_address;

	hl2_i2c_stats_t stats;
} hl2_i2c_t;

void hl2_i2c_init(hl2_i2c_t* i2c);
void hl2_i2c_reset(hl2_i2c_t* i2c);

/* Token-owned request/response API.
 * - start returns 0 on success (writing a non-zero token to *out_token), -1 on busy/error.
 * - poll returns 0 when ready (copying 4 bytes to read_data and releasing ownership),
 *   1 while still pending, -1 on error/timeout/unknown token (releasing owned error/timeout slot).
 * - cancel releases ownership of token (removing from queue if not yet sent, or entering
 *   orphan-drain on the wire if already in flight) and returns 0, or -1 if token is unknown.
 */
int hl2_i2c_read_start(hl2_i2c_t* i2c, int bus, int address, int control, unsigned int* out_token);
int hl2_i2c_write_start(hl2_i2c_t* i2c, int bus, int address, int control, int data, unsigned int* out_token);
int hl2_i2c_write(hl2_i2c_t* i2c, int bus, int address, int control, int data);
int hl2_i2c_read_poll(hl2_i2c_t* i2c, unsigned int token, unsigned char read_data[4]);
int hl2_i2c_read_cancel(hl2_i2c_t* i2c, unsigned int token);

/* Legacy untokenized API (preserves single-owner semantics: defers competing requests). */
int hl2_i2c_legacy_read_initiate(hl2_i2c_t* i2c, int bus, int address, int control);
int hl2_i2c_legacy_write_initiate(hl2_i2c_t* i2c, int bus, int address, int control, int data);
int hl2_i2c_legacy_response(hl2_i2c_t* i2c, unsigned char read_data[4]);
int hl2_i2c_legacy_cancel(hl2_i2c_t* i2c);

/* Diagnostics. */
void hl2_i2c_get_stats(
	const hl2_i2c_t* i2c,
	unsigned int* rejected_writes,
	unsigned int* ack_timeouts,
	unsigned int* busy_errors);
void hl2_i2c_reset_stats(hl2_i2c_t* i2c);

/* Protocol 1 HL2 TX/RX hooks.
 * - hl2_i2c_build_tx_frame returns 1 if C0..C4 were populated with an I2C command, 0 otherwise.
 * - hl2_i2c_handle_rx_frame processes an inbound ControlBytesIn[5] frame (ignores ACK==0 frames).
 *   Write ACKs must echo the exact C1..C4 that was sent, and 0x3F replies must echo the
 *   outstanding request, so a stale reply can never complete or fail a later request.
 */
int hl2_i2c_build_tx_frame(
	hl2_i2c_t* i2c,
	unsigned char xmit_bit,
	unsigned char* c0,
	unsigned char* c1,
	unsigned char* c2,
	unsigned char* c3,
	unsigned char* c4);

void hl2_i2c_handle_rx_frame(hl2_i2c_t* i2c, const unsigned char control_bytes_in[5]);

#ifdef __cplusplus
}
#endif

#endif /* CHANNELMASTER_HL2_I2C_H */
