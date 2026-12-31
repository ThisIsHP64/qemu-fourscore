# offline replay tool, built on its own with gcc (no qemu dependencies)
# make VULKAN=1 adds the gpu pixel stage (needs vulkan and shaderc through pkg-config, and python3)
CFLAGS ?= -std=gnu11 -Wall -Wextra -O3 -g
SRCS = sgx-replay.c render.c zls.c job.c xfer.c bif.c vdm.c vertex.c tsp.c isp.c tex.c pbe.c pds-exec.c usse-decode.c usse-alu.c usse-int.c usse-flow.c \
       usse2-decode.c usse2-alu.c usse2-data.c overlap.c
HDRS = render.h job.h bif.h render-internal.h tex.h twiddle.h pbe.h sgx-mem.h pds-exec.h usse-exec.h usse-internal.h usse2-internal.h sgx-core.h overlap.h
LIBS = -lm -lpthread
GLSL = vk/glsl/usse-core.glsl vk/glsl/usse-alu.glsl vk/glsl/usse-int.glsl vk/glsl/usse2.glsl vk/glsl/usse-flow.glsl \
       vk/glsl/raster-head.glsl vk/glsl/raster-tsp.glsl vk/glsl/raster-main.glsl \
       vk/glsl/vertex-head.glsl vk/glsl/vertex-main.glsl
# the embedded glsl lands where qemu's build puts it, so the include path is the same
GLSL_H = gen/hw/arm/s5l8930/sgx-glsl.h
ifeq ($(VULKAN),1)
SRCS += vk/vk-context.c vk/vk-pixel.c vk/vk-stage.c vk/vk-vertex.c vk/usse-shader.c vk/tex-arena.c
HDRS += vk/vk-context.h vk/vk-pixel.h vk/vk-stage.h vk/vk-vertex.h vk/usse-shader.h vk/tex-arena.h $(GLSL_H)
CFLAGS += -DCONFIG_SGX_VULKAN -Igen $(shell pkg-config --cflags vulkan shaderc)
LIBS += $(shell pkg-config --libs vulkan shaderc)
endif
sgx-replay: $(SRCS) $(HDRS) Makefile
	$(CC) $(CFLAGS) -o $@ $(SRCS) $(LIBS)
$(GLSL_H): vk/glsl-embed.py $(GLSL)
	mkdir -p $(dir $@)
	python3 vk/glsl-embed.py $@ $(GLSL)
clean:
	rm -rf sgx-replay gen
.PHONY: clean
