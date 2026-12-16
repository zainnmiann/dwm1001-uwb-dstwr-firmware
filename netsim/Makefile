# Host build of the firmware for the simulator: the portable modules of ../src
# compiled unmodified, with the DW1000, UART and flash replaced by calls to the
# simulated medium (uwbsim.py). One process per simulated DWM1001.
CC      ?= cc
SRC     := ../src
CFLAGS  ?= -std=gnu11 -O1 -g -Wall -Wextra -Wno-unused-parameter
CFLAGS  += -Istub -I. -I$(SRC) -I../vendor/deca_driver -MMD -MP
FW      := cfg.c timing.c slots.c ranging.c sync.c app.c output.c serial.c \
           role_initiator.c role_responder.c
OBJS    := $(addprefix build/fw_,$(FW:.c=.o)) \
           build/node_main.o build/node_radio.o build/node_uart.o build/node_rpc.o

all: build/node

build:
	mkdir -p build

build/fw_%.o: $(SRC)/%.c | build
	$(CC) $(CFLAGS) -c -o $@ $<
build/%.o: %.c | build
	$(CC) $(CFLAGS) -c -o $@ $<

# cfg.c reads its settings straight from the nRF52 flash address. The host has
# nothing mapped there, so the build points that one #define at the simulated
# flash page; the source file itself is not touched.
build/cfg_sim.c: $(SRC)/cfg.c | build
	sed 's|^#define CFG_FLASH_ADDR .*|#define CFG_FLASH_ADDR ((uintptr_t)sim_flash)|' $< > $@
	grep -q "uintptr_t)sim_flash" $@
build/fw_cfg.o: build/cfg_sim.c
	$(CC) $(CFLAGS) -c -o $@ $<

build/node: $(OBJS)
	$(CC) -o $@ $(OBJS) -lm

clean:
	rm -rf build

-include $(OBJS:.o=.d)
.PHONY: all clean
