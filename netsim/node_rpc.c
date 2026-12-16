#include "node_rpc.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static int      m_fd = -1;
static uint64_t m_cpu_mark;

/* UART output is batched and sent ahead of the next synchronous call, so a
 * $RNG line written in three pieces costs one message instead of three. */
static uint8_t  m_out[8192];
static uint32_t m_out_len;

static uint64_t cpu_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

void rpc_init(int fd)
{
    m_fd = fd;
    m_cpu_mark = cpu_now_ns();
}

static void wr(const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n > 0)
    {
        ssize_t k = write(m_fd, b, n);
        if (k <= 0) { _exit(0); }          /* simulator gone: power off */
        b += k; n -= (size_t)k;
    }
}

static void rd(void *p, size_t n)
{
    uint8_t *b = p;
    while (n > 0)
    {
        ssize_t k = read(m_fd, b, n);
        if (k <= 0) { _exit(0); }
        b += k; n -= (size_t)k;
    }
}

static void send_req(uint8_t op, const void *req, uint32_t len)
{
    uint8_t  hdr[9];
    uint64_t now = cpu_now_ns();
    uint64_t d   = now - m_cpu_mark;
    uint32_t cpu = (d > 0xFFFFFFFFULL) ? 0xFFFFFFFFu : (uint32_t)d;

    m_cpu_mark = now;
    hdr[0] = op;
    memcpy(&hdr[1], &cpu, 4);
    memcpy(&hdr[5], &len, 4);
    wr(hdr, sizeof(hdr));
    if (len) { wr(req, len); }
}

static void flush_out(void)
{
    if (m_out_len)
    {
        send_req(OP_OUT, m_out, m_out_len);
        m_out_len = 0;
    }
}

void rpc_out(const void *p, uint32_t n)
{
    const uint8_t *b = p;
    while (n)
    {
        uint32_t k = (uint32_t)sizeof(m_out) - m_out_len;
        if (k == 0) { flush_out(); continue; }
        if (k > n) { k = n; }
        memcpy(&m_out[m_out_len], b, k);
        m_out_len += k; b += k; n -= k;
    }
}

void rpc_send(uint8_t op, const void *req, uint32_t req_len)
{
    flush_out();
    send_req(op, req, req_len);
}

uint32_t rpc_call(uint8_t op, const void *req, uint32_t req_len, void *rep, uint32_t rep_max)
{
    uint32_t len;
    uint8_t  junk[256];

    flush_out();
    send_req(op, req, req_len);
    rd(&len, 4);
    if (len <= rep_max)
    {
        if (len) { rd(rep, len); }
    }
    else
    {
        uint32_t left = len;
        rd(rep, rep_max);
        left -= rep_max;
        while (left) { uint32_t k = left > sizeof(junk) ? sizeof(junk) : left; rd(junk, k); left -= k; }
        len = rep_max;
    }
    m_cpu_mark = cpu_now_ns();      /* time spent waiting is not node CPU */
    return len;
}
