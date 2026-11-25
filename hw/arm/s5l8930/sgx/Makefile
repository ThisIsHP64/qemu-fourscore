# offline replay tool, built on its own with gcc (no qemu dependencies)
CFLAGS ?= -std=gnu11 -Wall -Wextra -O2 -g
sgx-replay: sgx-replay.c render.c pds-exec.c usse-exec.c render.h sgx-mem.h pds-exec.h usse-exec.h
	$(CC) $(CFLAGS) -o $@ sgx-replay.c render.c pds-exec.c usse-exec.c -lm
clean:
	rm -f sgx-replay
