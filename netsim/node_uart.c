/* uart_io.h for the host simulator: output goes to the simulator, which
 * models the 4 KB TX ring draining at the configured baud; host commands come
 * from the simulator's per-node script. */
#include "uart_io.h"
#include "node_rpc.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static char m_line[UART_RX_LINE_SZ];

void uart_io_init(uint32_t baud) { (void)baud; }

bool uart_io_baud_supported(uint32_t baud)
{
    static const uint32_t ok[] = { 1200, 2400, 4800, 9600, 14400, 19200, 28800, 31250,
                                   38400, 56000, 57600, 76800, 115200, 230400, 250000,
                                   460800, 921600, 1000000 };
    for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++) { if (ok[i] == baud) { return true; } }
    return false;
}

void uart_io_write(const char *data, uint32_t len) { rpc_out(data, len); }
void uart_io_puts(const char *s)                   { rpc_out(s, (uint32_t)strlen(s)); }

void uart_io_printf(const char *fmt, ...)
{
    char    buf[256];
    va_list ap;
    int     n;

    va_start(ap, fmt);
    n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0)
    {
        if ((uint32_t)n > sizeof(buf) - 1u) { n = (int)sizeof(buf) - 1; }
        rpc_out(buf, (uint32_t)n);
    }
}

void     uart_io_flush(void)      { }
uint32_t uart_io_dropped(void)    { return 0; }   /* modelled by the simulator */
uint32_t uart_io_rx_dropped(void) { return 0; }

char *uart_io_poll_line(void)
{
    uint32_t n = rpc_call(OP_LINE, NULL, 0, m_line, sizeof(m_line) - 1u);
    if (n == 0) { return NULL; }
    m_line[n] = '\0';
    return m_line;
}
