CC      ?= gcc
ifeq ($(shell uname -m),aarch64)
CFLAGS  ?= -O3 -mcpu=cortex-a76 -Wall -Wextra -std=gnu11 -pthread
else
CFLAGS  ?= -O3 -Wall -Wextra -std=gnu11 -pthread
endif
LDFLAGS ?= -lm -pthread

SRC := src/main.c src/rp1_pio.c src/wav.c src/audio.c src/dsp.c src/stream.c src/am_live.c src/fm_live.c
OBJ := $(SRC:.c=.o)

all: rp1tx

rp1tx: $(OBJ)
	$(CC) $(CFLAGS) -o $@ $(OBJ) $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJ) rp1tx

.PHONY: all clean
