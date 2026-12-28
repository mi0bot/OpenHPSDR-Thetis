/*
 * test_hl2_i2c_tx_freq.c
 *
 * Unit and simulated-HL2 tests for acknowledged HL2 I2C writes (echo matching,
 * counters, cancellation) and the IOBoard TX frequency acknowledged-write/retry
 * state machine (GitHub issue #155). See test_hl2_i2c.c for read ownership (#154).
 *
 * Build & run example (macOS/Linux):
 *   clang -std=c11 -Wall -Wextra -Werror -Wpedantic -fsanitize=undefined \
 *     -pthread -I"Project Files/Source/ChannelMaster" \
 *     "Project Files/Source/ChannelMaster/hl2_i2c.c" \
 *     "Project Files/Source/ChannelMaster/tests/test_hl2_i2c_tx_freq.c" \
 *     -o /tmp/test_hl2_i2c_tx_freq && /tmp/test_hl2_i2c_tx_freq
 */

#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hl2_i2c.h"

#define HL2_I2C1_ADDR       0x3c
#define HL2_I2C2_ADDR       0x3d
#define HL2_I2C_ERROR_ADDR  0x3f
#define HL2_I2C_CMD_WRITE   0x06

#define TEST_PASS(name) printf("  [PASS] %s\n", (name))

/* --------------------------------------------------------------------------
 * Simulated HL2 IO Board (matches jimahlstrom/HL2IOBoard i2c_slave_handler.c)
 * -------------------------------------------------------------------------- */
typedef struct
{
    uint8_t regs[256];
    uint64_t latched_tx_freq;
    int latch_count;
    uint64_t latch_history[64];
} sim_ioboard_pico_t;

static void pico_init(sim_ioboard_pico_t* pico)
{
    memset(pico, 0, sizeof(*pico));
}

static void pico_write_reg(sim_ioboard_pico_t* pico, uint8_t reg, uint8_t val)
{
    pico->regs[reg] = val;
    if (reg == 5 && val == 1) /* REG_CONTROL reset */
    {
        memset(pico->regs, 0, sizeof(pico->regs));
        pico->latched_tx_freq = 0;
    }
    else if (reg == 4) /* REG_TX_FREQ_BYTE0 triggers latch */
    {
        pico->latched_tx_freq =
            ((uint64_t)pico->regs[0] << 32) |
            ((uint64_t)pico->regs[1] << 24) |
            ((uint64_t)pico->regs[2] << 16) |
            ((uint64_t)pico->regs[3] << 8) |
            ((uint64_t)pico->regs[4]);
        if (pico->latch_count < 64)
        {
            pico->latch_history[pico->latch_count] = pico->latched_tx_freq;
        }
        pico->latch_count++;
    }
}

/* --------------------------------------------------------------------------
 * Simulated HL2 FPGA + UDP Link (matches softerhardware/Hermes-Lite2 control.v
 * and i2c_bus2.v)
 * -------------------------------------------------------------------------- */
typedef struct
{
    hl2_i2c_t host_i2c;
    sim_ioboard_pico_t pico;

    /* Fault injection controls */
    int drop_tx_reg;           /* -1 = disabled, 0..255 = target register */
    int drop_tx_remaining;     /* number of outgoing packets to drop (-1 = infinite) */

    int drop_ack_reg;          /* -1 = disabled */
    int drop_ack_remaining;    /* drops return ACK while still applying write to Pico */
    int hold_delayed_ack;      /* if 1, saves dropped ACK to inject later */
    int has_delayed_ack;
    unsigned char delayed_ack[5];

    int busy_0x3f_reg;         /* -1 = disabled */
    int busy_0x3f_remaining;   /* HL2 replies RADDR=0x3f without applying write */

    int reject_enqueue_reg;    /* -1 = disabled */
    int reject_enqueue_remaining; /* simulate exhausted transaction slots for this reg */

    int tx_packets_sent;
} sim_hl2_env_t;

static void env_init(sim_hl2_env_t* env)
{
    memset(env, 0, sizeof(*env));
    hl2_i2c_init(&env->host_i2c);
    pico_init(&env->pico);
    env->drop_tx_reg = -1;
    env->drop_ack_reg = -1;
    env->busy_0x3f_reg = -1;
    env->reject_enqueue_reg = -1;
}

/* Pump frames through WriteMainLoop_HL2 -> UDP -> HL2 FPGA -> UDP -> MetisReadThreadMainLoop_HL2 */
static void env_pump_wire(sim_hl2_env_t* env, int frames)
{
    for (int f = 0; f < frames; f++)
    {
        unsigned char c0 = 0, c1 = 0, c2 = 0, c3 = 0, c4 = 0;
        if (!hl2_i2c_build_tx_frame(&env->host_i2c, 0, &c0, &c1, &c2, &c3, &c4))
        {
            continue;
        }
        env->tx_packets_sent++;

        unsigned char raddr = (unsigned char)((c0 >> 1) & 0x3f);
        int rqst = (c0 & 0x80) != 0;
        unsigned char addr7 = (unsigned char)(c2 & 0x7f);

        /* Fault injection: outgoing UDP packet lost */
        if ((env->drop_tx_reg == -2 || env->drop_tx_reg == (int)c3) &&
            (env->drop_tx_remaining < 0 || env->drop_tx_remaining > 0))
        {
            if (env->drop_tx_remaining > 0) env->drop_tx_remaining--;
            continue;
        }

        /* Fault injection: HL2 FPGA I2C master busy -> RADDR=0x3f echo */
        if (rqst && (env->busy_0x3f_reg == -2 || env->busy_0x3f_reg == (int)c3) &&
            (env->busy_0x3f_remaining < 0 || env->busy_0x3f_remaining > 0))
        {
            if (env->busy_0x3f_remaining > 0) env->busy_0x3f_remaining--;
            unsigned char err_ack[5] = {
                (unsigned char)(0x80 | (HL2_I2C_ERROR_ADDR << 1)),
                c1, c2, c3, c4
            };
            hl2_i2c_handle_rx_frame(&env->host_i2c, err_ack);
            continue;
        }

        /* Deliver to simulated Pico on bus 2 (0x3d), address 0x1d */
        if (raddr == HL2_I2C2_ADDR && addr7 == 0x1d && c1 == HL2_I2C_CMD_WRITE)
        {
            pico_write_reg(&env->pico, c3, c4);
        }

        /* If a delayed ACK from an earlier register is queued, deliver it right before the real ACK */
        if (rqst && env->has_delayed_ack && env->delayed_ack[3] != c3)
        {
            hl2_i2c_handle_rx_frame(&env->host_i2c, env->delayed_ack);
            /* Must be ignored while a different register is in flight */
            assert(env->host_i2c.wire_state == HL2_I2C_WIRE_IN_FLIGHT);
            env->has_delayed_ack = 0;
        }

        if (rqst)
        {
            unsigned char ack[5];
            ack[0] = (unsigned char)(0x80 | (raddr << 1));
            if (c1 == HL2_I2C_CMD_WRITE)
            {
                ack[1] = c1;
                ack[2] = c2;
                ack[3] = c3;
                ack[4] = c4;
            }
            else
            {
                /* Read 4 consecutive registers (Pico puts reg+0 in C4..reg+3 in C1) */
                ack[4] = env->pico.regs[(unsigned char)(c3 + 0)];
                ack[3] = env->pico.regs[(unsigned char)(c3 + 1)];
                ack[2] = env->pico.regs[(unsigned char)(c3 + 2)];
                ack[1] = env->pico.regs[(unsigned char)(c3 + 3)];
            }

            /* Fault injection: return ACK packet lost (or delayed) */
            if ((env->drop_ack_reg == -2 || env->drop_ack_reg == (int)c3) &&
                (env->drop_ack_remaining < 0 || env->drop_ack_remaining > 0))
            {
                if (env->drop_ack_remaining > 0) env->drop_ack_remaining--;
                if (env->hold_delayed_ack)
                {
                    memcpy(env->delayed_ack, ack, sizeof(ack));
                    env->has_delayed_ack = 1;
                }
                continue;
            }

            hl2_i2c_handle_rx_frame(&env->host_i2c, ack);
        }
    }
}

/* --------------------------------------------------------------------------
 * Faithful mirror of C# IOBoard.setFrequency state machine (IoBoardHl2.cs)
 * exercising the real ChannelMaster hl2_i2c.c functions through the token API.
 * -------------------------------------------------------------------------- */
typedef struct
{
    sim_hl2_env_t* env;
    int max_retries;
    int max_retries_per_call;
    int max_ack_polls;

    uint64_t current_freq;
    int has_confirmed_freq;
    uint64_t pending_freq;
    int has_pending_freq;
    unsigned char pending_confirmed_mask;
    int pending_retries_used;
    int freq_update_failed;
    int failure_notification_pending;

    long rejected_writes;
    long ack_timeouts;
    long busy_errors;
    long retries;
    long failures;
    uint8_t cached_regs[5];
} sim_ioboard_client_t;

static void client_init(sim_ioboard_client_t* c, sim_hl2_env_t* env, int max_retries, int max_retries_per_call)
{
    memset(c, 0, sizeof(*c));
    c->env = env;
    c->max_retries = max_retries;
    c->max_retries_per_call = max_retries_per_call;
    c->max_ack_polls = 10;
}

static void client_reset_freq_state(sim_ioboard_client_t* c)
{
    c->current_freq = 0;
    c->has_confirmed_freq = 0;
    c->pending_freq = 0;
    c->has_pending_freq = 0;
    c->pending_confirmed_mask = 0;
    c->pending_retries_used = 0;
    c->freq_update_failed = 0;
    c->failure_notification_pending = 0;
}

static int client_consume_failure_notification(sim_ioboard_client_t* c)
{
    if (!c->failure_notification_pending) return 0;
    c->failure_notification_pending = 0;
    return 1;
}

static int client_write_byte(sim_ioboard_client_t* c, int reg, uint8_t val)
{
    sim_hl2_env_t* env = c->env;
    unsigned int competing[HL2_I2C_MAX_TRANSACTIONS];
    int slots_exhausted = 0;

    /* Optional local contention injection: competing reads own every transaction slot.
     * (A single competing read no longer rejects a write; it is simply sent first.) */
    if ((env->reject_enqueue_reg == -2 || env->reject_enqueue_reg == reg) &&
        (env->reject_enqueue_remaining < 0 || env->reject_enqueue_remaining > 0))
    {
        if (env->reject_enqueue_remaining > 0) env->reject_enqueue_remaining--;
        for (int i = 0; i < HL2_I2C_MAX_TRANSACTIONS; i++)
            assert(0 == hl2_i2c_read_start(&env->host_i2c, 1, 0x1d, 6, &competing[i]));
        slots_exhausted = 1;
    }

    unsigned int token = 0;
    int rc = hl2_i2c_write_start(&env->host_i2c, 1, 0x1d, reg, val, &token);
    if (slots_exhausted)
    {
        /* Finish the injected reads cleanly so they don't leak past this test point */
        env_pump_wire(env, 10 * HL2_I2C_MAX_TRANSACTIONS);
        unsigned char dummy[4];
        for (int i = 0; i < HL2_I2C_MAX_TRANSACTIONS; i++)
            assert(0 == hl2_i2c_read_poll(&env->host_i2c, competing[i], dummy));
    }

    if (0 != rc)
    {
        c->rejected_writes++;
        return 1; /* Rejected */
    }

    unsigned char resp[4];
    for (int p = 0; p < c->max_ack_polls; p++)
    {
        env_pump_wire(env, 6);
        int st = hl2_i2c_read_poll(&env->host_i2c, token, resp);
        if (st == 0)
        {
            return 0; /* Acknowledged */
        }
        if (st < 0)
        {
            c->busy_errors++;
            return 2; /* BusyError */
        }
    }

    assert(0 == hl2_i2c_read_cancel(&env->host_i2c, token));
    c->ack_timeouts++;
    return 3; /* AckTimeout */
}

static int client_set_frequency(sim_ioboard_client_t* c, uint64_t freq)
{
    if (c->has_confirmed_freq && c->current_freq == freq)
        return 1;

    if (c->freq_update_failed && c->pending_freq == freq)
        return 0;

    if (c->has_pending_freq && c->pending_freq == freq)
    {
        if (c->pending_retries_used >= c->max_retries)
        {
            c->has_confirmed_freq = 0;
            c->has_pending_freq = 0;
            c->freq_update_failed = 1;
            c->failure_notification_pending = 1;
            c->failures++;
            return 0;
        }
        c->pending_retries_used++;
        c->retries++;
    }
    else
    {
        c->has_confirmed_freq = 0;
        c->pending_freq = freq;
        c->has_pending_freq = 1;
        c->pending_confirmed_mask = 0;
        c->pending_retries_used = 0;
        c->freq_update_failed = 0;
        c->failure_notification_pending = 0;
    }

    uint8_t target[5] = {
        (uint8_t)(freq >> 32),
        (uint8_t)(freq >> 24),
        (uint8_t)(freq >> 16),
        (uint8_t)(freq >> 8),
        (uint8_t)(freq)
    };

    int retries_this_call = 0;

    for (int i = 0; i < 5; i++)
    {
        if (c->pending_confirmed_mask & (1u << i))
            continue;

        if (i == 4)
            assert((c->pending_confirmed_mask & 0x0f) == 0x0f);

        for (;;)
        {
            int outcome = client_write_byte(c, i, target[i]);
            if (outcome == 0)
            {
                c->pending_confirmed_mask |= (unsigned char)(1u << i);
                c->cached_regs[i] = target[i];
                break;
            }

            if (c->pending_retries_used >= c->max_retries)
            {
                c->has_confirmed_freq = 0;
                c->has_pending_freq = 0;
                c->freq_update_failed = 1;
                c->failure_notification_pending = 1;
                c->failures++;
                return 0;
            }

            if (retries_this_call < c->max_retries_per_call)
            {
                retries_this_call++;
                c->pending_retries_used++;
                c->retries++;
                continue;
            }

            c->has_pending_freq = 1;
            return 0;
        }
    }

    assert(c->pending_confirmed_mask == 0x1f);
    c->current_freq = freq;
    c->has_confirmed_freq = 1;
    c->has_pending_freq = 0;
    c->pending_retries_used = 0;
    c->freq_update_failed = 0;
    c->failure_notification_pending = 0;
    return 1;
}

static void assert_pico_regs_equal_freq(const sim_ioboard_pico_t* pico, uint64_t freq)
{
    assert(pico->regs[0] == (uint8_t)(freq >> 32));
    assert(pico->regs[1] == (uint8_t)(freq >> 24));
    assert(pico->regs[2] == (uint8_t)(freq >> 16));
    assert(pico->regs[3] == (uint8_t)(freq >> 8));
    assert(pico->regs[4] == (uint8_t)(freq));
    assert(pico->latched_tx_freq == freq);
}

/* ==========================================================================
 * PART 1: Direct hl2_i2c.c Unit Tests
 * ========================================================================== */

static void test_tx_frame_encoding_and_delay_no_underflow(void)
{
    hl2_i2c_t i2c;
    unsigned char c0 = 0, c1 = 0, c2 = 0, c3 = 0, c4 = 0;
    hl2_i2c_init(&i2c);

    /* 10,000 idle frames must never underflow delay */
    for (int i = 0; i < 10000; i++)
    {
        assert(0 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));
        assert(i2c.delay == 0);
    }

    /* Enqueue unacked write on bus 0 (8-bit address 0xd4 -> 7-bit 0x6a -> 0xea) */
    assert(0 == hl2_i2c_write(&i2c, 0, 0xd4, 0x10, 0xab));
    assert(0 == hl2_i2c_write(&i2c, 1, 0x1d, 0x02, 0x55));

    /* First command goes out immediately (0 latency after idle) */
    assert(1 == hl2_i2c_build_tx_frame(&i2c, 1, &c0, &c1, &c2, &c3, &c4));
    assert(c0 == (unsigned char)(0x01 | (0x3c << 1))); /* RQST=0, bus0=0x3c, xmit=1 */
    assert(c1 == 0x06);
    assert(c2 == (unsigned char)(0x80 | 0x6a));
    assert(c3 == 0x10);
    assert(c4 == 0xab);
    assert(i2c.delay == HL2_I2C_TX_SPACING_FRAMES);

    /* Spacing frames decrement delay without transmitting */
    for (int i = 0; i < HL2_I2C_TX_SPACING_FRAMES; i++)
    {
        assert(0 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));
    }

    /* The frame after that transmits the second write */
    assert(1 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));
    assert(c0 == (unsigned char)(0x3d << 1)); /* RQST=0, bus1=0x3d, xmit=0 */
    assert(c1 == 0x06);
    assert(c2 == (unsigned char)(0x80 | 0x1d));
    assert(c3 == 0x02);
    assert(c4 == 0x55);

    /* Drain delay, then test acknowledged write followed by unacked write (no RQST leak!) */
    for (int i = 0; i < HL2_I2C_TX_SPACING_FRAMES; i++)
        assert(0 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));

    unsigned int token = 0;
    assert(0 == hl2_i2c_write_start(&i2c, 1, 0x1d, 0x03, 0x77, &token));
    assert(1 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));
    assert(c0 == (unsigned char)(0x80 | (0x3d << 1))); /* RQST=1 */
    assert(c1 == 0x06 && c2 == 0x9d && c3 == 0x03 && c4 == 0x77);

    unsigned char ack[5] = { (unsigned char)(0x80 | (0x3d << 1)), 0x06, 0x9d, 0x03, 0x77 };
    hl2_i2c_handle_rx_frame(&i2c, ack);
    unsigned char resp[4] = {0};
    assert(0 == hl2_i2c_read_poll(&i2c, token, resp));

    for (int i = 0; i < HL2_I2C_TX_SPACING_FRAMES; i++)
        assert(0 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));

    assert(0 == hl2_i2c_write(&i2c, 1, 0x1d, 0x05, 0x01));
    assert(1 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));
    assert((c0 & 0x80) == 0); /* RQST MUST be 0 on unacked write */

    TEST_PASS("test_tx_frame_encoding_and_delay_no_underflow");
}

static void test_contention_and_rejected_stats(void)
{
    hl2_i2c_t i2c;
    unsigned int rej = 0, to = 0, busy = 0;
    unsigned char c0 = 0, c1 = 0, c2 = 0, c3 = 0, c4 = 0;
    hl2_i2c_init(&i2c);

    /* While a legacy read is active, the untokenized I2CWriteInitiate is deferred and counted;
     * a plain I2CWrite queues behind the read instead of being lost. */
    assert(0 == hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1d, 6));
    assert(-1 == hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1d, 6)); /* read reject != write reject */
    assert(-1 == hl2_i2c_legacy_write_initiate(&i2c, 1, 0x1d, 0, 1));
    assert(0 == hl2_i2c_write(&i2c, 1, 0x1d, 0, 1));

    hl2_i2c_get_stats(&i2c, &rej, &to, &busy);
    assert(rej == 1 && to == 0 && busy == 0);

    /* Complete the read */
    assert(1 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));
    assert(c1 == 0x07 && c4 == 0x00); /* C4 zeroed on reads */
    unsigned char rd_ack[5] = { (unsigned char)(0x80 | (0x3d << 1)), 0x11, 0x22, 0x33, 0x44 };
    hl2_i2c_handle_rx_frame(&i2c, rd_ack);
    unsigned char rd_data[4] = {0};
    assert(0 == hl2_i2c_legacy_response(&i2c, rd_data));
    assert(rd_data[0] == 0x11 && rd_data[1] == 0x22 && rd_data[2] == 0x33 && rd_data[3] == 0x44);

    /* Fill the queue completely (1 slot already used); the next write of either kind is rejected */
    for (int i = 1; i < HL2_I2C_QUEUE_SIZE; i++)
        assert(0 == hl2_i2c_write(&i2c, 1, 0x1d, 5, i));
    unsigned int token = 0;
    assert(-1 == hl2_i2c_write(&i2c, 1, 0x1d, 5, 99));
    assert(-1 == hl2_i2c_write_start(&i2c, 1, 0x1d, 5, 99, &token));
    hl2_i2c_get_stats(&i2c, &rej, &to, &busy);
    assert(rej == 3);

    /* Counters survive a radio stop/start, and are only cleared explicitly */
    hl2_i2c_reset(&i2c);
    hl2_i2c_get_stats(&i2c, &rej, &to, &busy);
    assert(rej == 3);
    hl2_i2c_reset_stats(&i2c);
    hl2_i2c_get_stats(&i2c, &rej, &to, &busy);
    assert(rej == 0 && to == 0 && busy == 0);

    TEST_PASS("test_contention_and_rejected_stats");
}

static void test_ack_matching_busy_error_and_stale_ack_rejection(void)
{
    hl2_i2c_t i2c;
    unsigned char c0 = 0, c1 = 0, c2 = 0, c3 = 0, c4 = 0, resp[4];
    unsigned int rej = 0, to = 0, busy = 0, token = 0;
    hl2_i2c_init(&i2c);

    assert(0 == hl2_i2c_write_start(&i2c, 1, 0x1d, 2, 0xd6, &token));
    assert(1 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));
    assert(1 == hl2_i2c_read_poll(&i2c, token, resp));

    /* Wrong RADDR (0x3c instead of 0x3d) -> ignored */
    unsigned char wrong_bus[5] = { (unsigned char)(0x80 | (0x3c << 1)), 0x06, 0x9d, 0x02, 0xd6 };
    hl2_i2c_handle_rx_frame(&i2c, wrong_bus);
    assert(1 == hl2_i2c_read_poll(&i2c, token, resp));

    /* Wrong register (0x01 instead of 0x02) -> ignored */
    unsigned char wrong_reg[5] = { (unsigned char)(0x80 | (0x3d << 1)), 0x06, 0x9d, 0x01, 0xd6 };
    hl2_i2c_handle_rx_frame(&i2c, wrong_reg);
    assert(1 == hl2_i2c_read_poll(&i2c, token, resp));

    /* Wrong data (0xaa instead of 0xd6) -> ignored */
    unsigned char wrong_val[5] = { (unsigned char)(0x80 | (0x3d << 1)), 0x06, 0x9d, 0x02, 0xaa };
    hl2_i2c_handle_rx_frame(&i2c, wrong_val);
    assert(1 == hl2_i2c_read_poll(&i2c, token, resp));

    /* Stale 0x3f busy error for a DIFFERENT register -> ignored */
    unsigned char stale_err[5] = { (unsigned char)(0x80 | (0x3f << 1)), 0x06, 0x9d, 0x01, 0xd6 };
    hl2_i2c_handle_rx_frame(&i2c, stale_err);
    assert(1 == hl2_i2c_read_poll(&i2c, token, resp));

    /* Matching 0x3f busy error -> fails the request, poll returns -1 and releases it */
    unsigned char match_err[5] = { (unsigned char)(0x80 | (0x3f << 1)), 0x06, 0x9d, 0x02, 0xd6 };
    hl2_i2c_handle_rx_frame(&i2c, match_err);
    assert(-1 == hl2_i2c_read_poll(&i2c, token, resp));
    assert(i2c.wire_state == HL2_I2C_WIRE_IDLE);
    hl2_i2c_get_stats(&i2c, &rej, &to, &busy);
    assert(busy == 1);

    /* Next request succeeds immediately (the error was cleared!) */
    for (int i = 0; i < HL2_I2C_TX_SPACING_FRAMES; i++)
        assert(0 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));

    assert(0 == hl2_i2c_write_start(&i2c, 1, 0x1d, 2, 0xd6, &token));
    assert(1 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));
    unsigned char good_ack[5] = { (unsigned char)(0x80 | (0x3d << 1) | 0x01), 0x06, 0x9d, 0x02, 0xd6 };
    hl2_i2c_handle_rx_frame(&i2c, good_ack);
    assert(0 == hl2_i2c_read_poll(&i2c, token, resp));
    assert(resp[0] == 0x06 && resp[1] == 0x9d && resp[2] == 0x02 && resp[3] == 0xd6);

    /* Polling a token that has already been released returns -1 */
    assert(-1 == hl2_i2c_read_poll(&i2c, token, resp));

    TEST_PASS("test_ack_matching_busy_error_and_stale_ack_rejection");
}

static void test_cancel_request_in_flight_and_queued(void)
{
    hl2_i2c_t i2c;
    unsigned char c0 = 0, c1 = 0, c2 = 0, c3 = 0, c4 = 0, resp[4];
    unsigned int rej = 0, to = 0, busy = 0, token = 0;
    hl2_i2c_init(&i2c);

    /* Case A: Cancel while in-flight */
    assert(0 == hl2_i2c_write_start(&i2c, 1, 0x1d, 2, 0xd6, &token));
    assert(1 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));
    assert(0 == hl2_i2c_read_cancel(&i2c, token));
    hl2_i2c_get_stats(&i2c, &rej, &to, &busy);
    assert(to == 1 && i2c.wire_state == HL2_I2C_WIRE_DRAINING_ORPHAN);

    /* A stale ACK for another register does not end the drain; the late ACK itself does */
    unsigned char stale_ack[5] = { (unsigned char)(0x80 | (0x3d << 1)), 0x06, 0x9d, 0x01, 0xd6 };
    hl2_i2c_handle_rx_frame(&i2c, stale_ack);
    assert(i2c.wire_state == HL2_I2C_WIRE_DRAINING_ORPHAN);
    unsigned char late_ack[5] = { (unsigned char)(0x80 | (0x3d << 1)), 0x06, 0x9d, 0x02, 0xd6 };
    hl2_i2c_handle_rx_frame(&i2c, late_ack);
    assert(i2c.wire_state == HL2_I2C_WIRE_IDLE);
    assert(-1 == hl2_i2c_read_poll(&i2c, token, resp));

    /* Case B: Cancel while still queued (before TX frame was built) */
    assert(0 == hl2_i2c_write_start(&i2c, 1, 0x1d, 3, 0xc0, &token));
    assert(0 == hl2_i2c_read_cancel(&i2c, token));
    hl2_i2c_get_stats(&i2c, &rej, &to, &busy);
    assert(to == 2 && i2c.queue_count == 0 && i2c.wire_state == HL2_I2C_WIRE_IDLE);

    /* Building TX frames must NOT transmit the cancelled queued entry */
    for (int i = 0; i < 10; i++)
        assert(0 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));

    /* Case C: Cancelling an already released token does not bump ack_timeouts */
    assert(-1 == hl2_i2c_read_cancel(&i2c, token));
    hl2_i2c_get_stats(&i2c, &rej, &to, &busy);
    assert(to == 2);

    /* Next write succeeds normally */
    assert(0 == hl2_i2c_write_start(&i2c, 1, 0x1d, 3, 0xc0, &token));
    assert(1 == hl2_i2c_build_tx_frame(&i2c, 0, &c0, &c1, &c2, &c3, &c4));
    unsigned char ok_ack[5] = { (unsigned char)(0x80 | (0x3d << 1)), 0x06, 0x9d, 0x03, 0xc0 };
    hl2_i2c_handle_rx_frame(&i2c, ok_ack);
    assert(0 == hl2_i2c_read_poll(&i2c, token, resp));

    /* Case D: the legacy API can cancel its own request too */
    assert(-1 == hl2_i2c_legacy_cancel(&i2c));
    assert(0 == hl2_i2c_legacy_write_initiate(&i2c, 1, 0x1d, 3, 0xc0));
    assert(0 == hl2_i2c_legacy_cancel(&i2c));
    assert(i2c.queue_count == 0);
    assert(0 == hl2_i2c_legacy_read_initiate(&i2c, 1, 0x1d, 6));

    TEST_PASS("test_cancel_request_in_flight_and_queued");
}

/* ==========================================================================
 * PART 2: End-to-End Simulated HL2 + Pico + IOBoard.setFrequency Tests
 * ========================================================================== */

static void test_sim_normal_frequency_update(void)
{
    sim_hl2_env_t env;
    sim_ioboard_client_t client;
    env_init(&env);
    client_init(&client, &env, 5, 1);

    assert(1 == client_set_frequency(&client, 7074000ULL));
    assert_pico_regs_equal_freq(&env.pico, 7074000ULL);
    assert(env.pico.latch_count == 1);

    int packets_before = env.tx_packets_sent;
    assert(1 == client_set_frequency(&client, 7074000ULL)); /* cached no-op */
    assert(env.tx_packets_sent == packets_before);

    assert(1 == client_set_frequency(&client, 14074000ULL));
    assert_pico_regs_equal_freq(&env.pico, 14074000ULL);
    assert(env.pico.latch_count == 2);
    assert(client.rejected_writes == 0 && client.ack_timeouts == 0 && client.retries == 0 && client.failures == 0);

    TEST_PASS("test_sim_normal_frequency_update");
}

static void test_sim_repro_rejected_enqueue_single_and_across_calls(void)
{
    sim_hl2_env_t env;
    sim_ioboard_client_t client;
    unsigned int c_rej = 0, c_to = 0, c_busy = 0;

    /* Subtest A: Single rejected enqueue on changed BYTE2 recovers immediately */
    env_init(&env);
    client_init(&client, &env, 5, 1);
    assert(1 == client_set_frequency(&client, 7074000ULL));
    assert_pico_regs_equal_freq(&env.pico, 7074000ULL);

    env.reject_enqueue_reg = 2; /* REG_TX_FREQ_BYTE2 */
    env.reject_enqueue_remaining = 1;

    assert(1 == client_set_frequency(&client, 28450123ULL));
    assert_pico_regs_equal_freq(&env.pico, 28450123ULL);
    assert(env.pico.latch_count == 2);
    assert(env.pico.latch_history[0] == 7074000ULL);
    assert(env.pico.latch_history[1] == 28450123ULL); /* Never latched a mixed value! */
    assert(client.rejected_writes == 1 && client.ack_timeouts == 0 && client.retries == 1);
    hl2_i2c_get_stats(&env.host_i2c, &c_rej, &c_to, &c_busy);
    assert(c_rej == 1 && c_to == 0 && c_busy == 0);

    /* Subtest B: Contention persists through all of Call 1, clears before Call 2 */
    env_init(&env);
    client_init(&client, &env, 5, 1);
    assert(1 == client_set_frequency(&client, 7074000ULL));

    env.reject_enqueue_reg = 2;
    env.reject_enqueue_remaining = 2; /* Reject both initial attempt and 1 immediate retry */

    assert(0 == client_set_frequency(&client, 28450123ULL));
    assert(client.has_pending_freq == 1 && client.has_confirmed_freq == 0);
    assert(env.pico.latched_tx_freq == 7074000ULL); /* BYTE0 NOT written; board never corrupted! */
    assert(env.pico.latch_count == 1);
    assert(client.rejected_writes == 2 && client.retries == 1);

    /* Call 2 with the SAME target frequency retries incomplete update and succeeds */
    assert(1 == client_set_frequency(&client, 28450123ULL));
    assert_pico_regs_equal_freq(&env.pico, 28450123ULL);
    assert(env.pico.latch_count == 2);
    assert(env.pico.latch_history[1] == 28450123ULL);
    assert(client.rejected_writes == 2 && client.ack_timeouts == 0 && client.retries == 2 && client.failures == 0);
    hl2_i2c_get_stats(&env.host_i2c, &c_rej, &c_to, &c_busy);
    assert(c_rej == 2 && c_to == 0 && c_busy == 0);

    TEST_PASS("test_sim_repro_rejected_enqueue_single_and_across_calls");
}

static void test_sim_repro_dropped_outgoing_packet_single_and_across_calls(void)
{
    sim_hl2_env_t env;
    sim_ioboard_client_t client;
    unsigned int c_rej = 0, c_to = 0, c_busy = 0;

    /* Subtest A: Single dropped outgoing UDP packet for BYTE2 recovers via ACK timeout + retry */
    env_init(&env);
    client_init(&client, &env, 5, 1);
    assert(1 == client_set_frequency(&client, 7074000ULL));

    env.drop_tx_reg = 2; /* Drop outgoing UDP packet for REG_TX_FREQ_BYTE2 once */
    env.drop_tx_remaining = 1;

    assert(1 == client_set_frequency(&client, 28450123ULL));
    assert_pico_regs_equal_freq(&env.pico, 28450123ULL);
    assert(env.pico.latch_count == 2);
    assert(env.pico.latch_history[1] == 28450123ULL); /* Never latched a mixed value! */
    assert(client.rejected_writes == 0 && client.ack_timeouts == 1 && client.retries == 1);
    hl2_i2c_get_stats(&env.host_i2c, &c_rej, &c_to, &c_busy);
    assert(c_rej == 0 && c_to == 1 && c_busy == 0);

    /* Subtest B: Packet loss persists across Call 1, clears before Call 2 */
    env_init(&env);
    client_init(&client, &env, 5, 1);
    assert(1 == client_set_frequency(&client, 7074000ULL));

    env.drop_tx_reg = 2;
    env.drop_tx_remaining = 2;

    assert(0 == client_set_frequency(&client, 28450123ULL));
    assert(client.has_pending_freq == 1 && client.has_confirmed_freq == 0);
    assert(env.pico.latched_tx_freq == 7074000ULL);
    assert(env.pico.latch_count == 1);
    assert(client.ack_timeouts == 2 && client.retries == 1);

    /* Call 2 with the SAME target retries and completes cleanly */
    assert(1 == client_set_frequency(&client, 28450123ULL));
    assert_pico_regs_equal_freq(&env.pico, 28450123ULL);
    assert(env.pico.latch_count == 2);
    assert(client.rejected_writes == 0 && client.ack_timeouts == 2 && client.retries == 2 && client.failures == 0);
    hl2_i2c_get_stats(&env.host_i2c, &c_rej, &c_to, &c_busy);
    assert(c_rej == 0 && c_to == 2 && c_busy == 0);

    TEST_PASS("test_sim_repro_dropped_outgoing_packet_single_and_across_calls");
}

static void test_sim_dropped_return_ack_and_delayed_duplicate_ack(void)
{
    sim_hl2_env_t env;
    sim_ioboard_client_t client;
    env_init(&env);
    client_init(&client, &env, 5, 1);

    assert(1 == client_set_frequency(&client, 7074000ULL));

    /* Drop return ACK for BYTE2 once AND hold it to inject late while BYTE1 is in flight */
    env.drop_ack_reg = 2;
    env.drop_ack_remaining = 1;
    env.hold_delayed_ack = 1;

    assert(1 == client_set_frequency(&client, 21234567ULL));
    assert_pico_regs_equal_freq(&env.pico, 21234567ULL);
    assert(env.has_delayed_ack == 0); /* Confirm delayed ACK was injected and ignored for BYTE1 */
    assert(client.ack_timeouts == 1 && client.retries == 1 && client.rejected_writes == 0);

    TEST_PASS("test_sim_dropped_return_ack_and_delayed_duplicate_ack");
}

static void test_sim_hl2_busy_0x3f_error_recovery(void)
{
    sim_hl2_env_t env;
    sim_ioboard_client_t client;
    unsigned int c_rej = 0, c_to = 0, c_busy = 0;

    env_init(&env);
    client_init(&client, &env, 5, 1);
    assert(1 == client_set_frequency(&client, 7074000ULL));

    env.busy_0x3f_reg = 3; /* REG_TX_FREQ_BYTE1 returns HL2 busy 0x3f once */
    env.busy_0x3f_remaining = 1;

    assert(1 == client_set_frequency(&client, 18100500ULL));
    assert_pico_regs_equal_freq(&env.pico, 18100500ULL);
    assert(client.busy_errors == 1 && client.retries == 1 && client.ack_timeouts == 0 && client.rejected_writes == 0);
    hl2_i2c_get_stats(&env.host_i2c, &c_rej, &c_to, &c_busy);
    assert(c_busy == 1 && c_rej == 0 && c_to == 0);

    TEST_PASS("test_sim_hl2_busy_0x3f_error_recovery");
}

static void test_sim_bounded_retry_limit_and_recovery_on_new_target(void)
{
    sim_hl2_env_t env;
    sim_ioboard_client_t client;

    env_init(&env);
    client_init(&client, &env, 5, 1); /* max 5 retries = 6 total attempts across 3 calls */
    assert(1 == client_set_frequency(&client, 7074000ULL));

    /* Drop ALL outgoing writes permanently */
    env.drop_tx_reg = -2;
    env.drop_tx_remaining = -1;

    /* Call 1: attempt 1 + immediate retry #1 -> pending */
    assert(0 == client_set_frequency(&client, 14074000ULL));
    assert(client.has_pending_freq == 1 && client.freq_update_failed == 0 && client.retries == 1);

    /* Call 2: retry #2 + immediate retry #3 -> pending */
    assert(0 == client_set_frequency(&client, 14074000ULL));
    assert(client.has_pending_freq == 1 && client.freq_update_failed == 0 && client.retries == 3);

    /* Call 3: retry #4 + immediate retry #5 -> bounded limit reached -> failed! */
    assert(0 == client_set_frequency(&client, 14074000ULL));
    assert(client.has_pending_freq == 0 && client.freq_update_failed == 1);
    assert(client.retries == 5 && client.failures == 1 && client.ack_timeouts == 6);
    assert(1 == client_consume_failure_notification(&client));
    assert(0 == client_consume_failure_notification(&client)); /* Notified once only */

    /* Call 4 with SAME target must NOT send more packets or increment retries */
    int packets_after_fail = env.tx_packets_sent;
    assert(0 == client_set_frequency(&client, 14074000ULL));
    assert(env.tx_packets_sent == packets_after_fail);
    assert(client.retries == 5 && client.failures == 1);

    /* Link recovers; changing to a new target resets retry budget and succeeds */
    env.drop_tx_reg = -1;
    env.drop_tx_remaining = 0;
    assert(1 == client_set_frequency(&client, 21074000ULL));
    assert_pico_regs_equal_freq(&env.pico, 21074000ULL);
    assert(client.freq_update_failed == 0 && client.has_confirmed_freq == 1);

    TEST_PASS("test_sim_bounded_retry_limit_and_recovery_on_new_target");
}

static void test_sim_partial_dirty_register_revert_to_previous_frequency(void)
{
    sim_hl2_env_t env;
    sim_ioboard_client_t client;

    env_init(&env);
    client_init(&client, &env, 5, 1);

    /* Confirmed at 7,074,000 Hz (BYTE3 = 0x00) */
    assert(1 == client_set_frequency(&client, 7074000ULL));
    assert_pico_regs_equal_freq(&env.pico, 7074000ULL);

    /* Attempt 140,000,000 Hz (00 08 58 3B 00): BYTE4 and BYTE3 succeed (dirtying BYTE3=0x08), BYTE2 fails */
    env.drop_tx_reg = 2;
    env.drop_tx_remaining = 2;
    assert(0 == client_set_frequency(&client, 140000000ULL));
    assert(env.pico.regs[1] == 0x08);             /* Upper byte on board was dirtied! */
    assert(env.pico.latched_tx_freq == 7074000ULL); /* BYTE0 was not written */
    assert(client.has_confirmed_freq == 0);

    /* User tunes BACK to 7,074,000 Hz: must NOT skip, must overwrite dirty BYTE3 back to 0x00! */
    assert(1 == client_set_frequency(&client, 7074000ULL));
    assert_pico_regs_equal_freq(&env.pico, 7074000ULL);

    TEST_PASS("test_sim_partial_dirty_register_revert_to_previous_frequency");
}

static void test_sim_board_reset_invalidates_cached_frequency(void)
{
    sim_hl2_env_t env;
    sim_ioboard_client_t client;

    env_init(&env);
    client_init(&client, &env, 5, 1);

    assert(1 == client_set_frequency(&client, 14074000ULL));
    assert_pico_regs_equal_freq(&env.pico, 14074000ULL);

    /* Board reset via REG_CONTROL = 1 clears Pico registers to 0 */
    client_reset_freq_state(&client);
    assert(0 == hl2_i2c_write(&env.host_i2c, 1, 0x1d, 5, 1));
    env_pump_wire(&env, 10);
    assert(env.pico.latched_tx_freq == 0);

    /* Calling setFrequency with the SAME frequency must re-write all 5 registers */
    assert(1 == client_set_frequency(&client, 14074000ULL));
    assert_pico_regs_equal_freq(&env.pico, 14074000ULL);

    TEST_PASS("test_sim_board_reset_invalidates_cached_frequency");
}

static void test_sim_competing_read_does_not_disturb_frequency_update(void)
{
    sim_hl2_env_t env;
    sim_ioboard_client_t client;
    unsigned int read_token = 0;
    unsigned char data[4] = {0};

    env_init(&env);
    client_init(&client, &env, 5, 1);
    env.pico.regs[169] = 0x5a;

    /* Setup's read is outstanding when the poller starts writing the TX frequency */
    assert(0 == hl2_i2c_read_start(&env.host_i2c, 1, 0x1d, 169, &read_token));
    assert(1 == client_set_frequency(&client, 28450123ULL));
    assert_pico_regs_equal_freq(&env.pico, 28450123ULL);
    assert(env.pico.latch_count == 1);
    assert(client.rejected_writes == 0 && client.ack_timeouts == 0 && client.retries == 0);

    /* The read still gets its own reply, not a write echo */
    assert(0 == hl2_i2c_read_poll(&env.host_i2c, read_token, data));
    assert(data[3] == 0x5a);

    TEST_PASS("test_sim_competing_read_does_not_disturb_frequency_update");
}

/* ==========================================================================
 * PART 3: Multi-threaded concurrency stress test (TX + RX + Client)
 * ========================================================================== */

typedef struct
{
    pthread_mutex_t lock;
    hl2_i2c_t i2c;
    atomic_int stop;
    unsigned int tx_acks_generated;
} mt_ctx_t;

static void* mt_wire_thread(void* arg)
{
    mt_ctx_t* ctx = (mt_ctx_t*)arg;
    while (!atomic_load(&ctx->stop))
    {
        unsigned char c0, c1, c2, c3, c4;
        int sent = 0;

        pthread_mutex_lock(&ctx->lock);
        sent = hl2_i2c_build_tx_frame(&ctx->i2c, 0, &c0, &c1, &c2, &c3, &c4);
        if (sent && (c0 & 0x80))
        {
            unsigned char ack[5] = {
                (unsigned char)(0x80 | (c0 & 0x7e)),
                c1, c2, c3, c4
            };
            hl2_i2c_handle_rx_frame(&ctx->i2c, ack);
            ctx->tx_acks_generated++;
        }
        pthread_mutex_unlock(&ctx->lock);
        sched_yield();
    }
    return NULL;
}

static void test_multithreaded_stress(void)
{
    mt_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    atomic_init(&ctx.stop, 0);
    pthread_mutex_init(&ctx.lock, NULL);
    hl2_i2c_init(&ctx.i2c);

    pthread_t th;
    assert(0 == pthread_create(&th, NULL, mt_wire_thread, &ctx));

    for (int iter = 0; iter < 500; iter++)
    {
        int enq = -1;
        unsigned int token = 0;
        while (enq != 0)
        {
            pthread_mutex_lock(&ctx.lock);
            enq = hl2_i2c_write_start(&ctx.i2c, 1, 0x1d, iter % 5, iter & 0xff, &token);
            pthread_mutex_unlock(&ctx.lock);
            if (enq != 0) sched_yield();
        }

        int st = 1;
        unsigned char resp[4];
        while (st == 1)
        {
            pthread_mutex_lock(&ctx.lock);
            st = hl2_i2c_read_poll(&ctx.i2c, token, resp);
            pthread_mutex_unlock(&ctx.lock);
            if (st == 1) sched_yield();
        }
        assert(st == 0);
        assert(resp[0] == 0x06 && resp[1] == 0x9d &&
               resp[2] == (unsigned char)(iter % 5) &&
               resp[3] == (unsigned char)(iter & 0xff));
    }

    atomic_store(&ctx.stop, 1);
    pthread_join(th, NULL);
    pthread_mutex_destroy(&ctx.lock);
    assert(ctx.tx_acks_generated == 500);

    TEST_PASS("test_multithreaded_stress");
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("Running HL2 I2C & TX frequency reliability tests...\n");

    test_tx_frame_encoding_and_delay_no_underflow();
    test_contention_and_rejected_stats();
    test_ack_matching_busy_error_and_stale_ack_rejection();
    test_cancel_request_in_flight_and_queued();

    test_sim_normal_frequency_update();
    test_sim_repro_rejected_enqueue_single_and_across_calls();
    test_sim_repro_dropped_outgoing_packet_single_and_across_calls();
    test_sim_dropped_return_ack_and_delayed_duplicate_ack();
    test_sim_hl2_busy_0x3f_error_recovery();
    test_sim_bounded_retry_limit_and_recovery_on_new_target();
    test_sim_partial_dirty_register_revert_to_previous_frequency();
    test_sim_board_reset_invalidates_cached_frequency();
    test_sim_competing_read_does_not_disturb_frequency_update();

    test_multithreaded_stress();

    printf("All HL2 I2C tests passed!\n");
    return 0;
}
