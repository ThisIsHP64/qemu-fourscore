/*
 * memory interface of the sgx535 software renderer
 *
 * the renderer library never touches qemu state. it reads and writes the
 * guest through these callbacks, so the same code runs inside the device
 * (sgx mmu translation) and in the offline replay tool (a captured dump).
 */
#ifndef HW_ARM_S5L8930_SGX_SGX_MEM_H
#define HW_ARM_S5L8930_SGX_SGX_MEM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct SGXMem {
    void *opaque;
    /* copies len bytes from device virtual address dva; false when any byte is unmapped */
    bool (*read)(void *opaque, uint32_t dva, void *buf, size_t len);
    /* copies len bytes to device virtual address dva; false when any byte is unmapped */
    bool (*write)(void *opaque, uint32_t dva, const void *buf, size_t len);
} SGXMem;

static inline bool sgx_mem_read(const SGXMem *mem, uint32_t dva, void *buf, size_t len)
{
    return mem->read && mem->read(mem->opaque, dva, buf, len);
}

static inline bool sgx_mem_write(const SGXMem *mem, uint32_t dva, const void *buf, size_t len)
{
    return mem->write && mem->write(mem->opaque, dva, buf, len);
}

static inline bool sgx_mem_read32(const SGXMem *mem, uint32_t dva, uint32_t *out)
{
    return sgx_mem_read(mem, dva, out, sizeof(*out));
}

#endif
