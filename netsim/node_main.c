/* One simulated DWM1001: the same boot sequence as src/main.c, with the
 * hardware set-up removed. argv[1] is the socket to the simulator. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "cfg.h"
#include "app.h"
#include "radio.h"
#include "timing.h"
#include "serial.h"
#include "output.h"
#include "uart_io.h"
#include "node_rpc.h"
#include "nrf.h"
#include "nrf_nvmc.h"

uint8_t sim_flash[4096];
void sim_radio_set_part_id(uint32_t id);

/* --- stubs for the few hardware symbols the portable modules touch ------- */
uint32_t dwt_readdevid(void) { return 0xDECA0130u; }
uint64_t dwt_getpartid(void);
uint64_t dwt_getpartid(void) { return radio_part_id(); }

void NVIC_SystemReset(void)
{
    rpc_send(OP_RESET, NULL, 0);
    _exit(0);
}

void nrf_nvmc_page_erase(uintptr_t address)
{
    (void)address;
    memset(sim_flash, 0xFF, sizeof(sim_flash));
}

void nrf_nvmc_write_words(uintptr_t address, const uint32_t *src, uint32_t num_words)
{
    uintptr_t off = address - (uintptr_t)sim_flash;
    if (off + num_words * 4u <= sizeof(sim_flash))
    {
        memcpy(&sim_flash[off], src, num_words * 4u);
    }
    rpc_call(OP_FLASH, sim_flash, sizeof(sim_flash), NULL, 0);
}

int main(int argc, char **argv)
{
    uint8_t      hello[4 + sizeof(sim_flash)];
    uint32_t     n, part;
    const cfg_t *c;

    if (argc < 2) { fprintf(stderr, "usage: node <fd>\n"); return 2; }
    rpc_init(atoi(argv[1]));

    memset(sim_flash, 0xFF, sizeof(sim_flash));
    n = rpc_call(OP_HELLO, NULL, 0, hello, sizeof(hello));
    memcpy(&part, hello, 4);
    if (n > 4) { memcpy(sim_flash, &hello[4], n - 4u); }
    sim_radio_set_part_id(part);

    cfg_load();
    c = cfg();
    serial_init();
    (void)radio_init(c);
    cfg_apply_identity(cfg(), radio_part_id());
    (void)radio_reconfigure(cfg());

    serial_banner();

    {
        const char *k = "", *r = "";
        int v = cfg_validate(c, &k, &r);
        if (v != 0) { out_linef("ERR,%d,%s,%s", v, k, r); }
        else        { app_ranging_set(c->autostart != 0u); }
    }

    out_linef("I,Tf=%luus,TF=%luus,rate_mHz=%lu,N_I=%u,N_R=%u,D=%u,report=%u",
              (unsigned long)c->frame_dur_us, (unsigned long)timing_superframe_us(c),
              (unsigned long)timing_rate_mhz(c, c->rate_div),
              c->init_count, c->resp_count, c->rate_div, c->report_enable);

    switch (c->role)
    {
        case ROLE_INIT: app_run_initiator(); break;
        case ROLE_RESP: app_run_responder(); break;
        default:        app_run_listener();  break;
    }
    return 0;
}
