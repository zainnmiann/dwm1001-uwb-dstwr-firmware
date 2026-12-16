/* Host-simulator flash: cfg.c's page at CFG_FLASH_ADDR is a RAM array whose
 * contents the simulator keeps across a node's resets and power cycles. */
#ifndef SIM_NRF_NVMC_H_
#define SIM_NRF_NVMC_H_
#include <stdint.h>
extern uint8_t sim_flash[4096];
void nrf_nvmc_page_erase(uintptr_t address);
void nrf_nvmc_write_words(uintptr_t address, const uint32_t *src, uint32_t num_words);
#endif
