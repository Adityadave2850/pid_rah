CFLAGS  += -Wall -O2
LDFLAGS += -lrah -lpthread -lm
CC = gcc

all: bin/pid_rah

bin/pid_rah: src/pid_rah.c
	mkdir -p bin
	$(CC) $(CFLAGS) $< -o $@ $(LDFLAGS)

clean:
	rm -rf bin
