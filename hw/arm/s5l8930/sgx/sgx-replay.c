/*
 * offline replay of a captured sgx535 render: sgx-replay JOB OUT.ppm
 * the job file comes from fourscore-tools sgx-export; OUT "-" writes the ppm to stdout
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pbe.h"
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
    Pages *p = opaque;
    const uint8_t *in = buf;

    while (len) {
        uint8_t *page = (uint8_t *)find_page(p, dva);
        size_t off = dva & (PAGE - 1), n = PAGE - off < len ? PAGE - off : len;

        if (!page) {
            return false;
        }
        memcpy(page + off, in, n);
        in += n;
        dva += n;
        len -= n;
    }
    return true;
}

int main(int argc, char **argv)
{
    FILE *f;
    uint32_t head[3], n, cmd = 0, kind = SGX_JOB_RENDER, word_a = 0, bif[SGX_BIF_TILES];
    SGXRenderJob job;
    Pages pages = { 0 };
    SGXMem mem;
    SGXRenderStats stats;
    const char *why;
    bool ended, stored;
    uint32_t *back;
    uint32_t width, height;
    SGXBifMem bif_mem;

    if (argc != 3) {
        fprintf(stderr, "usage: %s JOB OUT.ppm\n", argv[0]);
        return 2;
    }
    f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        return 1;
    }
    memset(&job, 0, sizeof(job));
    /* version 1: vdm start; 2 adds the 3d command block; 3 starts with the kind and, for a transfer, gives the
     * packet in place of the vdm start (the replay then decodes the transfer itself), and ends the header with
     * the ten bif tiling registers. older files get the ranges iOS 5 programs */
    job.bif[1] = SGX_BIF_IOS5_TILE1;
    job.bif[2] = SGX_BIF_IOS5_TILE2;
    if (fread(head, 4, 2, f) != 2 || head[0] != MAGIC || head[1] < 1 || head[1] > 3 ||
        (head[1] >= 3 && fread(&kind, 4, 1, f) != 1) || fread(&word_a, 4, 1, f) != 1 ||
        (head[1] >= 2 && fread(&cmd, 4, 1, f) != 1) || fread(job.pbe, 4, 4, f) != 4 ||
        fread(job.code_base, 4, SGX_CODE_BASES, f) != SGX_CODE_BASES ||
        (head[1] >= 3 && fread(bif, 4, SGX_BIF_TILES, f) != SGX_BIF_TILES) || fread(&n, 4, 1, f) != 1) {
        fprintf(stderr, "%s: not a job file\n", argv[1]);
        return 1;
    }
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
    if (head[1] >= 3) {
        memcpy(job.bif, bif, sizeof(bif));
    }

    mem.opaque = &pages;
    mem.read = replay_read;
    mem.write = replay_write;
    if (kind == SGX_JOB_TRANSFER) {
        uint32_t regs[SGX_CODE_BASES];

        for (int i = 0; i < SGX_CODE_BASES; i++) {
            regs[i] = job.code_base[i] >> 7;
        }
        uint32_t keep[SGX_BIF_TILES];

        memcpy(keep, job.bif, sizeof(keep));
        if (!sgx_job_from_transfer(&mem, word_a, regs, &job)) {
            fprintf(stderr, "%s: transfer packet %#x has nothing to draw\n", argv[1], word_a);
            return 1;
        }
        memcpy(job.bif, keep, sizeof(keep));
    } else {
        job.kind = SGX_JOB_RENDER;
        job.vdm_start = word_a;
        job.scale = 1;
        sgx_job_read_cmd(&mem, cmd, &job);
    }
    job.threads = getenv("SGX_REPLAY_THREADS") ? (uint32_t)atoi(getenv("SGX_REPLAY_THREADS")) : 0;
    width = sgx_job_width(&job);
    height = sgx_job_height(&job);
    stored = sgx_job_execute(&job, &mem, &stats, &ended, &why);
    fprintf(stderr, "%ux%u%s %s %s: %u draws, %u prims, %u pixels, %u skipped, %u errors%s%s\n",
            sgx_job_frame_width(&job), sgx_job_frame_height(&job), sgx_job_downscale(&job) > 1 ? " downscaled" : "",
            kind == SGX_JOB_TRANSFER ? "transfer" : "vdm", ended ? "ended" : "NOT ended", stats.draws, stats.prims,
            stats.pixels, stats.skipped_draws, stats.errors, stats.errors ? "; last: " : "", stats.last_error);
    if (!stored) {
        fprintf(stderr, "target %#x: %s\n", job.pbe[3], why);
    }

    /* the ppm shows the target as a later gpu access reads it back, through the bif like the store */
    back = malloc((size_t)width * height * 4);
    if (!back) {
        return 1;
    }
    if (!sgx_pbe_surface_load(sgx_bif_mem_init(&bif_mem, &mem, job.bif), job.pbe, width, height, 0, height, back,
                              &why)) {
        fprintf(stderr, "target %#x: %s, writing magenta\n", job.pbe[3], why);
        for (size_t i = 0; i < (size_t)width * height; i++) {
            back[i] = 0xffff00ff;
        }
    }
    f = strcmp(argv[2], "-") ? fopen(argv[2], "wb") : stdout;
    if (!f) {
        perror(argv[2]);
        return 1;
    }
    fprintf(f, "P6\n%u %u\n255\n", width, height);
    for (size_t i = 0; i < (size_t)width * height; i++) {
        uint8_t rgb[3] = { back[i] >> 16 & 0xff, back[i] >> 8 & 0xff, back[i] & 0xff };

        fwrite(rgb, 1, 3, f);
    }
    if (fclose(f) != 0) {
        perror(argv[2]);
        return 1;
    }
    return 0;
}
