CC = gcc
CFLAGS = -Wall -Wextra -pthread -D_POSIX_C_SOURCE=200809L
LDFLAGS = -pthread -lrt

all: car controller call internal safety

car: car.c car_shared_mem.h
	$(CC) $(CFLAGS) -o car car.c $(LDFLAGS)

controller: controller.c
	$(CC) $(CFLAGS) -o controller controller.c $(LDFLAGS)

call: call.c
	$(CC) $(CFLAGS) -o call call.c $(LDFLAGS)

internal: internal.c car_shared_mem.h
	$(CC) $(CFLAGS) -o internal internal.c $(LDFLAGS)

safety: safety.c car_shared_mem.h
	$(CC) $(CFLAGS) -o safety safety.c $(LDFLAGS)

clean:
	rm -f car controller call internal safety *.o

.PHONY: all clean
