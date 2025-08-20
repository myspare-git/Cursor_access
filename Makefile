CC=gcc
CFLAGS=-Wall -Wextra -O2 -pthread

TARGET=radar_trigger
SRCS=radar_trigger.c

all: $(TARGET)

$(TARGET): $(SRCS)
	$(CC) $(CFLAGS) -o $@ $(SRCS)

clean:
	rm -f $(TARGET)

.PHONY: all clean
