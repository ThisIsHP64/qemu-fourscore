# offline replay tool, built on its own with gcc (no qemu dependencies)
CFLAGS ?= -std=gnu11 -Wall -Wextra -O2 -g
SRCS = sgx-replay.c render.c vdm.c vertex.c tsp.c isp.c tex.c pbe.c pds-exec.c usse-decode.c usse-alu.c usse-int.c usse-flow.c
HDRS = render.h render-internal.h tex.h twiddle.h pbe.h sgx-mem.h pds-exec.h usse-exec.h usse-internal.h
sgx-replay: $(SRCS) $(HDRS)
	$(CC) $(CFLAGS) -o $@ $(SRCS) -lm -lpthread
clean:
	rm -f sgx-replay
