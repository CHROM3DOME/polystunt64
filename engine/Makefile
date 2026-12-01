BUILD_DIR = build
include $(N64_INST)/include/n64.mk
include $(N64_INST)/include/t3d.mk

N64_CFLAGS += -ffile-prefix-map=$(N64_INST)=libdragon -O3 -mfix4300 -ftrivial-auto-var-init=uninitialized
N64_CXX += -march=vr4300 -mtune=vr4300 -mabi=o64 -O3 -mfix4300 -ffast-math -fsingle-precision-constant -ftrivial-auto-var-init=uninitialized

GAME_SRCS := $(shell find src -name '*.c')
PORT_SRCS := $(wildcard n64_port/src/*.c)
SRCS := $(GAME_SRCS) $(PORT_SRCS)
OBJS := $(patsubst %.c,$(BUILD_DIR)/%.o,$(SRCS))

CFLAGS += -ffile-prefix-map=$(N64_INST)=libdragon -std=gnu11 -O3 -mfix4300 -ffast-math -fsingle-precision-constant -DN64 -Isrc -In64_port/include -Wno-format -Wno-switch -Wno-unused-parameter -Wno-sign-compare -Wno-maybe-uninitialized -Wno-unused-but-set-variable -Wno-unused-variable -Wno-unused-function $(EXTRA_CFLAGS)
LDFLAGS += -lm

N64_ROM_TITLE = "POLYSTUNT 64"
N64_ROM_HEADER = n64_port/ipl3_sc64_compat.z64
N64_ROM_SAVETYPE = eeprom16k
N64_ROM_REGIONFREE = true
N64_ROM_ELFCOMPRESS = 0

all: polystunt64.z64

$(BUILD_DIR)/polystunt64.dfs: $(wildcard filesystem/*)
	@mkdir -p $(dir $@)
	$(N64_MKDFS) $@ filesystem

$(BUILD_DIR)/polystunt64.elf: $(OBJS)

polystunt64.z64: N64_ROM_ELF = $(BUILD_DIR)/polystunt64.elf
polystunt64.z64: N64_ROM_DFS = $(BUILD_DIR)/polystunt64.dfs
polystunt64.z64: $(BUILD_DIR)/polystunt64.elf $(BUILD_DIR)/polystunt64.dfs

clean:
	rm -rf $(BUILD_DIR) polystunt64.z64 polystunt64.z64

-include $(wildcard $(BUILD_DIR)/*.d) $(wildcard $(BUILD_DIR)/*/*.d) $(wildcard $(BUILD_DIR)/*/*/*.d) $(wildcard $(BUILD_DIR)/*/*/*/*.d)

.PHONY: all clean

# Build a code-only base ROM with a 1 MiB zeroed placeholder slot for ps64conv
base:
	@mkdir -p filesystem
	python3 -c 'import sys; b=bytearray(1048576); m=b"PS64-CART-SLOT-V1"; b[:len(m)]=m; open("filesystem/cart.dat","wb").write(b)'
	$(MAKE) clean
	N64_SYM=/bin/true $(MAKE) polystunt64.z64
