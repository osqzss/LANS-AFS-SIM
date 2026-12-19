CC = gcc
TARGET = uhdplayer
SRC = uhdplayer.c

CFLAGS = -O2 -Wall -Wextra -std=gnu11 $(shell pkg-config --cflags uhd)
# The UHD C API does not need Boost at link time.
UHD_LIBS := $(filter-out -lboost_%,$(shell pkg-config --libs uhd))
LIBS = $(UHD_LIBS) -lpthread -lm

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(SRC)
	$(CC) $(CFLAGS) $(SRC) $(LIBS) -o $(TARGET)

clean:
	rm -f $(TARGET)
