/*
 * offline replay of a captured sgx535 render: sgx-replay JOB OUT.ppm
 * the job file comes from fourscore-tools sgx-export
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "render.h"

#define PAGE 0x1000u
#define MAGIC 0x4a584753u

typedef struct Pages {
    uint32_t count;
    uint32_t *dva;
    uint8_t *data;  /* count * PAGE */
} Pages;

static const uint8_t *find_page(const Pages *p, uint32_t dva)
{
    uint32_t base = dva & ~(PAGE - 1), lo = 0, hi = p->count;

    while (lo < hi) {
        uint32_t mid = (lo + hi) / 2;

        if (p->dva[mid] == base) {
            return p->data + (size_t)mid * PAGE;
        }
        if (p->dva[mid] < base) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    return NULL;
}

static bool replay_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    const Pages *p = opaque;
    uint8_t *out = buf;

    while (len) {
        const uint8_t *page = find_page(p, dva);
        size_t off = dva & (PAGE - 1), n = PAGE - off < len ? PAGE - off : len;

        if (!page) {
            return false;
        }
        memcpy(out, page + off, n);
        out += n;
        dva += n;
        len -= n;
    }
    return true;
}

static bool replay_write(void *opaque, uint32_t dva, const void *buf, size_t len)
{
    (void)opaque;
    (void)dva;
    (void)buf;
    (void)len;
    return false;
}

int main(int argc, char **argv)
{
    FILE *f;
    uint32_t head[3], n;
    SGXRenderJob job;
    Pages pages = { 0 };
    SGXMem mem;
    SGXFrame fb;
    SGXRenderStats stats;
    bool ended;

    if (argc != 3) {
        fprintf(stderr, "usage: %s JOB OUT.ppm\n", argv[0]);
        return 2;
    }
    f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        return 1;
    }
    if (fread(head, 4, 3, f) != 3 || head[0] != MAGIC || head[1] != 1 ||
        fread(job.pbe, 4, 4, f) != 4 || fread(job.code_base, 4, SGX_CODE_BASES, f) != SGX_CODE_BASES ||
        fread(&n, 4, 1, f) != 1) {
        fprintf(stderr, "%s: not a job file\n", argv[1]);
        return 1;
    }
    job.vdm_start = head[2];
    pages.count = n;
    pages.dva = malloc(n * sizeof(uint32_t));
    pages.data = malloc((size_t)n * PAGE);
    if (!pages.dva || !pages.data) {
        return 1;
    }
    for (uint32_t i = 0; i < n; i++) {
        if (fread(&pages.dva[i], 4, 1, f) != 1 || fread(pages.data + (size_t)i * PAGE, PAGE, 1, f) != 1) {
            fprintf(stderr, "%s: truncated\n", argv[1]);
            return 1;
        }
    }
    fclose(f);

    mem.opaque = &pages;
    mem.read = replay_read;
    mem.write = replay_write;
    fb.width = sgx_job_width(&job);
    fb.height = sgx_job_height(&job);
    fb.pixels = malloc((size_t)fb.width * fb.height * 4);
    for (size_t i = 0; i < (size_t)fb.width * fb.height; i++) {
        fb.pixels[i] = 0xffff00ff;  /* magenta marks pixels no draw reached */
    }
    ended = sgx_render_run(&job, &mem, &fb, &stats);
    fprintf(stderr, "%ux%u vdm %s: %u draws, %u prims, %u pixels, %u skipped, %u errors%s%s\n", fb.width,
            fb.height, ended ? "ended" : "NOT ended", stats.draws, stats.prims, stats.pixels,
            stats.skipped_draws, stats.errors, stats.errors ? "; last: " : "", stats.last_error);

    f = fopen(argv[2], "wb");
    if (!f) {
        perror(argv[2]);
        return 1;
    }
    fprintf(f, "P6\n%u %u\n255\n", fb.width, fb.height);
    for (size_t i = 0; i < (size_t)fb.width * fb.height; i++) {
        uint8_t rgb[3] = { fb.pixels[i] >> 16 & 0xff, fb.pixels[i] >> 8 & 0xff, fb.pixels[i] & 0xff };

        fwrite(rgb, 1, 3, f);
    }
    fclose(f);
    return 0;
}
