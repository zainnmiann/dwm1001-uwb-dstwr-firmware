/* Host-simulator stand-in for the nRF5 SDK's nrf.h: only what the portable
 * firmware modules reference. */
#ifndef SIM_NRF_H_
#define SIM_NRF_H_
void NVIC_SystemReset(void) __attribute__((noreturn));
#endif
