CC      = arm-none-eabi-gcc
CFLAGS  = -mcpu=cortex-m0plus -mthumb -Os -g3 -std=c11 -Wall -Wextra -Wshadow -Wconversion -Wno-sign-conversion \
          -ffunction-sections -fdata-sections -ffreestanding -DSTM32G071xx -isystem cmsis -Isrc
LDFLAGS = -mcpu=cortex-m0plus -mthumb -nostartfiles --specs=nano.specs --specs=nosys.specs -Tstm32g071c8.ld \
          -Wl,--gc-sections -Wl,-Map=build/bms.map
SRC     = $(wildcard src/*.c)
OBJ     = $(SRC:src/%.c=build/%.o)
HOSTF   = -std=c11 -g -Wall -Wextra -fsanitize=address,undefined -Isrc

all: build/bms.hex build/bms.bin
build/%.o: src/%.c $(wildcard src/*.h) | build
	$(CC) $(CFLAGS) -c $< -o $@
build/bms.elf: $(OBJ) stm32g071c8.ld
	$(CC) $(OBJ) $(LDFLAGS) -o $@
	arm-none-eabi-size $@
build/bms.hex: build/bms.elf
	arm-none-eabi-objcopy -O ihex $< $@
build/bms.bin: build/bms.elf
	arm-none-eabi-objcopy -O binary $< $@
build:
	mkdir -p build

# tests on the PC: decisions, USB PD protocol, and the whole program against a model of the board;, no hardware needed
test: | build
	gcc $(HOSTF) tests/test_logic.c src/bms_logic.c -o build/test_logic -lm && build/test_logic
	gcc $(HOSTF) tests/test_pd.c src/pd.c -o build/test_pd && build/test_pd
	gcc $(HOSTF) -Itests/fake -Dmain=fw_main -c src/main.c -o build/host_main.o
	gcc $(HOSTF) -Itests/fake tests/test_system.c build/host_main.o src/afe.c src/charger.c src/pd.c src/bms_logic.c -o build/test_system -lm
	@for i in 1 2 3 4 5 6 7 8 9 10 11; do build/test_system $$i || exit 1; done

flash: build/bms.elf
	openocd -f interface/stlink.cfg -f target/stm32g0x.cfg -c "program $< verify reset exit"
clean:
	rm -rf build
.PHONY: all test flash clean
