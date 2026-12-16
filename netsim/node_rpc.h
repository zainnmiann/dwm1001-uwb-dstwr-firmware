/**
 * Wire protocol between one simulated node (this process) and the simulator.
 *
 * Request:  u8 op, u32 cpu_ns, u32 len, payload[len]
 * Reply:    u32 len, payload[len]          (no reply for OP_OUT and OP_RESET)
 *
 * Every request is synchronous, so the simulator runs exactly one node at a
 * time and decides the virtual time at which each call completes.
 */
#ifndef NODE_RPC_H_
#define NODE_RPC_H_
#include <stdint.h>

enum
{
    OP_HELLO   = 0,     /* -> u32 part_id, flash image                     */
    OP_TIME    = 1,     /* -> u64 local 40-bit device time                 */
    OP_RXARM   = 2,     /* u32 timeout_us, u8 delayed, u32 start_hi32 -> u8 ok */
    OP_RXPOLL  = 3,     /* u16 read_cap -> i8 res, u64 ts, i32 integ, i16 rxp,
                           i16 fpp, u16 nstd, u16 rxpacc, u16 len, data   */
    OP_TX      = 4,     /* u32 hi32, u16 len, data -> u8 ok                */
    OP_TXWAIT  = 5,
    OP_IDLE    = 6,
    OP_OUT     = 7,     /* UART bytes, no reply                            */
    OP_LINE    = 8,     /* -> a host command line, or empty                */
    OP_FLASH   = 9,     /* the whole flash page                            */
    OP_RESET   = 10,    /* NVIC_SystemReset, no reply                      */
    OP_QUALITY = 11,    /* charge the diagnostics read                     */
    OP_CONF    = 12,    /* radio configuration: struct sim_conf            */
};

/* What the simulated medium needs to know about a node's radio set-up. */
typedef struct __attribute__((packed))
{
    uint16_t pan_id, node_id;
    uint8_t  filter;            /* frame filtering on (not a listener) */
    uint8_t  channel, prf, preamble_code, pac;
    uint16_t preamble_len;
    uint8_t  datarate, sfd_mode;
    uint16_t ant_tx, ant_rx;
} sim_conf_t;

void     rpc_init(int fd);
/* Send a request and wait for the reply; returns the reply length. */
uint32_t rpc_call(uint8_t op, const void *req, uint32_t req_len, void *rep, uint32_t rep_max);
/* Queue UART output; it goes out ahead of the next request. */
void     rpc_out(const void *p, uint32_t n);
/* Send a request that has no reply. */
void     rpc_send(uint8_t op, const void *req, uint32_t req_len);

#endif
