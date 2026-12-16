/* Host-simulator stand-in: the LEDs do nothing. */
#ifndef SIM_BOARDS_H_
#define SIM_BOARDS_H_
#define BSP_LED_0_MASK 1u
#define BSP_LED_1_MASK 2u
#define BSP_LED_2_MASK 4u
#define BSP_LED_3_MASK 8u
#define LEDS_INVERT(m) ((void)(m))
#define LEDS_ON(m)     ((void)(m))
#define LEDS_OFF(m)    ((void)(m))
#endif
