/* radio.h for the host simulator: every DW1000 operation is a call to the
 * simulated medium, which decides when it completes and what it returns. */
#include "radio.h"
#include "node_rpc.h"
#include "timing.h"

#include <string.h>

static uint16_t        m_ant_tx = CFG_ANT_DELAY_DEFAULT;
static uint16_t        m_ant_rx = CFG_ANT_DELAY_DEFAULT;
static uint16_t        m_read_cap = MAX_FRAME_LEN;
static int32_t         m_integ;
static radio_quality_t m_q;
static uint32_t        m_part_id;

void sim_radio_set_part_id(uint32_t id) { m_part_id = id; }

static void apply(const cfg_t *c)
{
    sim_conf_t s;

    m_ant_tx = (c->ant_delay_tx == CFG_ANT_DELAY_UNCAL) ? CFG_ANT_DELAY_DEFAULT : c->ant_delay_tx;
    m_ant_rx = (c->ant_delay_rx == CFG_ANT_DELAY_UNCAL) ? CFG_ANT_DELAY_DEFAULT : c->ant_delay_rx;

    s.pan_id        = c->pan_id;
    s.node_id       = c->node_id;
    s.filter        = (c->role == ROLE_LSTN) ? 0u : 1u;
    s.channel       = c->channel;
    s.prf           = c->prf;
    s.preamble_code = c->preamble_code;
    s.pac           = (c->pac_size != 0u) ? c->pac_size : cfg_pac_for_preamble(c->preamble_len);
    s.preamble_len  = c->preamble_len;
    s.datarate      = c->datarate;
    s.sfd_mode      = c->sfd_mode;
    s.ant_tx        = m_ant_tx;
    s.ant_rx        = m_ant_rx;
    rpc_call(OP_CONF, &s, sizeof(s), NULL, 0);
}

bool radio_init(const cfg_t *c)        { apply(c); return true; }
bool radio_reconfigure(const cfg_t *c) { apply(c); return true; }

void radio_set_read_cap(uint16_t n)
{
    m_read_cap = (n == 0u || n > MAX_FRAME_LEN) ? (uint16_t)MAX_FRAME_LEN : n;
}

uint32_t radio_systime_hi32(void)
{
    uint64_t t = 0;
    rpc_call(OP_TIME, NULL, 0, &t, sizeof(t));
    return (uint32_t)(t >> 8);
}

bool radio_rx_arm(uint32_t timeout_us, bool delayed, uint32_t start_hi32)
{
    uint8_t req[9], ok = 0;
    memcpy(&req[0], &timeout_us, 4);
    req[4] = delayed ? 1u : 0u;
    memcpy(&req[5], &start_hi32, 4);
    rpc_call(OP_RXARM, req, sizeof(req), &ok, 1);
    return ok != 0u;
}

int radio_rx_poll(radio_rx_t *rx)
{
    uint8_t  rep[23 + MAX_FRAME_LEN];
    int8_t   res;
    uint16_t len;

    rpc_call(OP_RXPOLL, &m_read_cap, 2, rep, sizeof(rep));
    res = (int8_t)rep[0];
    if (res != RADIO_RX_FRAME)
    {
        return res;
    }
    memcpy(&rx->rx_ts, &rep[1], 8);
    memcpy(&m_integ,   &rep[9], 4);
    memcpy(&m_q.rx_dbm10,  &rep[13], 2);
    memcpy(&m_q.fp_dbm10,  &rep[15], 2);
    memcpy(&m_q.std_noise, &rep[17], 2);
    memcpy(&m_q.rxpacc,    &rep[19], 2);
    memcpy(&len, &rep[21], 2);
    if (len > MAX_FRAME_LEN) { len = MAX_FRAME_LEN; }
    rx->len = len;
    memcpy(rx->buf, &rep[23], len);
    rx->status = 0;
    return RADIO_RX_FRAME;
}

int radio_rx(radio_rx_t *rx, uint32_t timeout_us, bool delayed, uint32_t start_hi32)
{
    if (!radio_rx_arm(timeout_us, delayed, start_hi32))
    {
        return RADIO_RX_TIMEOUT;
    }
    return radio_rx_poll(rx);
}

int radio_tx_at(const uint8_t *buf, uint16_t len, uint32_t tx_hi32)
{
    uint8_t req[6 + MAX_FRAME_LEN], ok = 0;

    if (len > MAX_FRAME_LEN) { return RADIO_TX_LATE; }
    memcpy(&req[0], &tx_hi32, 4);
    memcpy(&req[4], &len, 2);
    memcpy(&req[6], buf, len);
    rpc_call(OP_TX, req, 6u + len, &ok, 1);
    return ok ? RADIO_TX_OK : RADIO_TX_LATE;
}

void radio_tx_wait(void) { rpc_call(OP_TXWAIT, NULL, 0, NULL, 0); }
void radio_idle(void)    { rpc_call(OP_IDLE,   NULL, 0, NULL, 0); }

int32_t radio_hi32_diff_us(uint32_t a, uint32_t b)
{
    int32_t d = (int32_t)(a - b);
    return (int32_t)(((int64_t)d * 1000LL) / 249600LL);
}

uint64_t radio_tx_ts_from_hi32(uint32_t tx_hi32)
{
    return ((((uint64_t)(tx_hi32 & 0xFFFFFFFEu)) << 8) + (uint64_t)m_ant_tx) & DTU_MASK_40;
}

int32_t  radio_carrier_integrator(void) { return m_integ; }

void radio_quality(radio_quality_t *q)
{
    rpc_call(OP_QUALITY, NULL, 0, NULL, 0);
    *q = m_q;
}

uint32_t radio_txpower_reg(void)      { return 0x0E082848u; }
bool     radio_txpower_from_otp(void) { return false; }
uint16_t radio_ant_tx(void)           { return m_ant_tx; }
uint16_t radio_ant_rx(void)           { return m_ant_rx; }
uint32_t radio_part_id(void)          { return m_part_id; }
