CC      := gcc
CFLAGS  := -std=c11 -Wall -Wextra -Werror -pedantic -O2
LDFLAGS := -lm
SRCS    := main.c can_bus.c control.c nav.c diag.c ui_and_bb.c
OBJS    := $(SRCS:.c=.o)
TARGET  := smartev

.PHONY: all run test clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) $(OBJS) -o $@ $(LDFLAGS)

%.o: %.c ev.h
	$(CC) $(CFLAGS) -c $< -o $@

run: $(TARGET)
	./$(TARGET) 80

test: $(TARGET)
	./test_suite.sh

clean:
	rm -f $(OBJS) $(TARGET)
