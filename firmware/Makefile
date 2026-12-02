##########################################################################
# firmware/Makefile — STM32C031C6 (Nucleo-C031C6 / Wokwi), ЛР4: + FreeRTOS-Kernel V11.1.0 (Middlewares/FreeRTOS)
#
# Шари (docs/architecture.md):
#   Core/      CubeMX: init периферії, IRQ, main -> app_main()
#   Drivers/   CMSIS + HAL від ST (не редагуються, версії — Drivers/VERSIONS.md)
#   Platform/  board.h (піни/хендли) + реалізація platform.h і шин над HAL
#   Devices/   драйвери MPU-6050, W25Q64 — лише через Devices/bus.h
#   App/       прикладна логіка — лише platform.h + Devices/
#
# Власний код: -Wall -Wextra -Werror. Вендорський: ті ж -Wall -Wextra, але
# з точково вимкненими попередженнями (VENDOR_WNO) і -isystem для заголовків.
##########################################################################
TARGET    = firmware
BUILD_DIR = build
OPT      ?= -Os -flto

# make SUPERLOOP=1 — прошивка ЛР3 (super loop) на тих самих драйверах, для порівняння (docs/comparison.md)
ifdef SUPERLOOP
APP_SRC = $(filter-out App/app.c,$(wildcard App/*.c)) App_superloop/app.c
else
APP_SRC = $(wildcard App/*.c)
endif
OWN_SOURCES = \
  $(wildcard Core/Src/*.c) \
  $(wildcard Platform/*.c) \
  $(wildcard Devices/*.c) \
  $(APP_SRC)

HAL_USED = adc adc_ex cortex dma dma_ex flash flash_ex gpio i2c i2c_ex pwr pwr_ex \
           rcc rcc_ex spi spi_ex tim tim_ex uart uart_ex
RTOS = Middlewares/FreeRTOS
OS_HEAP_IMPL ?= 4
RTOS_PORT = $(RTOS)/portable/GCC/ARM_CM0
RTOS_SOURCES = $(RTOS)/tasks.c $(RTOS)/queue.c $(RTOS)/list.c $(RTOS)/portable/MemMang/heap_$(OS_HEAP_IMPL).c
RTOS_PORT_SOURCES = $(RTOS_PORT)/port.c $(RTOS_PORT)/portasm.c
ifdef SUPERLOOP
RTOS_SOURCES =
RTOS_PORT_SOURCES =
endif
VENDOR_SOURCES = Drivers/STM32C0xx_HAL_Driver/Src/stm32c0xx_hal.c \
  $(foreach m,$(HAL_USED),Drivers/STM32C0xx_HAL_Driver/Src/stm32c0xx_hal_$(m).c) \
  $(RTOS_SOURCES) $(RTOS_PORT_SOURCES)

ASM_SOURCES = startup_stm32c031xx.s

PREFIX = arm-none-eabi-
CC = $(PREFIX)gcc
CP = $(PREFIX)objcopy
SZ = $(PREFIX)size

MCU = -mcpu=cortex-m0plus -mthumb
FW_GIT := $(shell git describe --always --dirty --abbrev=7 2>/dev/null || echo nogit)
C_DEFS = -DUSE_HAL_DRIVER -DSTM32C031xx -DFW_GIT=\"$(FW_GIT)\"
# Форма A (реальна плата): make BOARD_I2C_HAL=1 — апаратний I2C1 через HAL (+1.6 КБ flash)
ifdef DIAG_TICK
C_DEFS += -DDIAG_TICK
endif
# ЛР4, варіанти для сценаріїв §7.2: make TICK_HZ=100 | OS_HEAP=2048 | STACK_CHECK=0 | STK_LOG=40 …
ifdef TICK_HZ
C_DEFS += -DTICK_HZ=$(TICK_HZ)
endif
ifdef OS_HEAP
C_DEFS += -DOS_HEAP=$(OS_HEAP)
endif
ifdef STACK_CHECK
C_DEFS += -DSTACK_CHECK=$(STACK_CHECK)
endif
ifdef SUPERLOOP
C_DEFS += -DSUPERLOOP
LD_STACK = -Wl,--defsym=_Min_Stack_Size=0x1000
endif
ifdef OS_ASSERT
C_DEFS += -DOS_ASSERT
endif
ifdef STK_LOG
C_DEFS += -DSTK_LOG=$(STK_LOG)
endif
ifdef BOARD_I2C_HAL
C_DEFS += -DBOARD_I2C_HAL=$(BOARD_I2C_HAL)
endif

OWN_INC = -ICore/Inc -IPlatform -IDevices -IApp
SYS_INC = -isystem Drivers/STM32C0xx_HAL_Driver/Inc \
          -isystem Drivers/STM32C0xx_HAL_Driver/Inc/Legacy \
          -isystem Drivers/CMSIS/Device/ST/STM32C0xx/Include \
          -isystem Drivers/CMSIS/Include \
          -isystem $(RTOS)/include -isystem $(RTOS_PORT)

COMMON = $(MCU) $(C_DEFS) $(OWN_INC) $(SYS_INC) $(OPT) -g -std=gnu11 \
         -fdata-sections -ffunction-sections -ffile-prefix-map=$(CURDIR)=.
WARN_OWN    = -Wall -Wextra -Werror -Wshadow -Wdouble-promotion
VENDOR_WNO  = -Wno-unused-parameter
CFLAGS_OWN    = $(COMMON) $(WARN_OWN)
CFLAGS_VENDOR = $(COMMON) -Wall -Wextra $(VENDOR_WNO)

LDSCRIPT = STM32C031C6Tx_FLASH.ld
LDFLAGS  = $(MCU) -specs=nano.specs -T$(LDSCRIPT) -lc -lm -lnosys \
           -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections \
           -Wl,--print-memory-usage $(LD_RWX) $(LD_STACK)
# binutils ≥ 2.39 попереджає про RWX-сегмент startup; ключ є лише там
LD_RWX := $(shell $(PREFIX)ld --help 2>/dev/null | grep -q no-warn-rwx && echo -Wl,--no-warn-rwx-segments)

OWN_OBJ    = $(addprefix $(BUILD_DIR)/obj/,$(OWN_SOURCES:.c=.o))
VENDOR_OBJ = $(addprefix $(BUILD_DIR)/obj/,$(VENDOR_SOURCES:.c=.o))
ASM_OBJ    = $(addprefix $(BUILD_DIR)/obj/,$(ASM_SOURCES:.s=.o))
OBJECTS    = $(OWN_OBJ) $(VENDOR_OBJ) $(ASM_OBJ)

# Системні виклики newlib (_sbrk, _write…) викликаються з libc.a, яку LTO не бачить:
# компілюємо їх без LTO, інакше лінкер «губить» _sbrk.
NO_LTO_OBJ = $(BUILD_DIR)/obj/Core/Src/syscalls.o $(BUILD_DIR)/obj/Core/Src/sysmem.o
$(NO_LTO_OBJ): CFLAGS_OWN += -fno-lto
# Порт ядра (naked-обробники SVC/PendSV на асемблері) — без LTO
RTOS_PORT_OBJ = $(addprefix $(BUILD_DIR)/obj/,$(RTOS_PORT_SOURCES:.c=.o))
$(RTOS_PORT_OBJ): CFLAGS_VENDOR += -fno-lto -DSysTick_Handler=xPortSysTickHandler   # тік ядра викликається з нашого SysTick_Handler

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin

$(OWN_OBJ): $(BUILD_DIR)/obj/%.o: %.c Makefile
	@mkdir -p $(dir $@)
	@echo "CC  $<"
	@$(CC) -c $(CFLAGS_OWN) -MMD -MP $< -o $@

$(VENDOR_OBJ): $(BUILD_DIR)/obj/%.o: %.c Makefile
	@mkdir -p $(dir $@)
	@echo "CC  $< (vendor)"
	@$(CC) -c $(CFLAGS_VENDOR) -MMD -MP $< -o $@

$(ASM_OBJ): $(BUILD_DIR)/obj/%.o: %.s Makefile
	@mkdir -p $(dir $@)
	@echo "AS  $<"
	@$(CC) -x assembler-with-cpp -c $(MCU) -g $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(LDSCRIPT)
	@echo "LD  $@"
	@$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	@$(SZ) $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf
	@$(CP) -O ihex $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf
	@$(CP) -O binary -S $< $@

# ЛР3, п.5.4: статична оцінка стека. Окрема збірка без LTO (з LTO .su/.ci належать
# тимчасовим ltrans-файлам), кадри функцій — .su, граф викликів — .ci (GCC ≥ 10).
#   make stackinfo  ->  build-su/**/*.su, *.ci; аналіз: python3 ../tools/stack_static.py build-su
stackinfo:
	$(MAKE) BUILD_DIR=build-su OPT="-Os -fstack-usage -fcallgraph-info=su -Wstack-usage=256 -Wno-error=stack-usage=" all

clean:
	rm -rf $(BUILD_DIR)

.PHONY: all clean stackinfo
-include $(shell find $(BUILD_DIR) -name '*.d' 2>/dev/null)
