/*
 * offline replay of captured sgx535 renders
 *
 *   sgx-replay [--time] [--gpu[=DEVICE]] JOB OUT.ppm
 *       renders one job, writes the target as a ppm (OUT "-" is stdout) and a summary line to stderr
 *   sgx-replay --compare [--time] [--gpu=DEVICE] [--cache=PATH] [--no-wait] JOB...
 *       renders every job on the cpu and on the gpu from the same pages and counts the pixels of the target
 *       and the bytes of memory (depth and stencil stores included) that differ
 *
 * the gpu waits for each pipeline's compile, so every draw it can take runs on it; --no-wait leaves draws
 * whose pipeline is still compiling to the cpu as a live render does. --cache keeps the pipeline cache in
 * PATH and compiled spir-v in PATH-spv. --warm renders each job on the gpu once before the measured run, so
 * --time shows the steady state of a live session (pipelines created, buffers grown)
 *
 * job files come from fourscore-tools sgx-export. --gpu needs a build with CONFIG_SGX_VULKAN; DEVICE is
 * "auto" (default), "cpu" (lavapipe) or part of a device name
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "job.h"
#include "pbe.h"
#include "render.h"
#include "tex.h"
#ifdef CONFIG_SGX_VULKAN
#include "vk/vk-pixel.h"
#endif

#define PAGE 0x1000u
#define MAGIC 0x4a584753u

typedef struct Pages {
    uint32_t count;
    uint32_t *dva;
    uint8_t *data;      /* count * PAGE, what the render reads and writes */
    uint8_t *pristine;  /* the captured contents, so one job can be rendered twice */
} Pages;

typedef struct Job {
    const char *path;
    Pages pages;
    SGXRenderJob job;
    SGXMem mem;
    uint32_t kind;
} Job;

typedef struct Run {
    SGXRenderStats stats;
    bool ended, stored;
    const char *why;
    uint32_t *back;  /* the target read back through the bif, width * height */
    uint8_t *mem;    /* every page after the render (compare runs only) */
} Run;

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

static void free_job(Job *j)
{
    free(j->pages.dva);
    free(j->pages.data);
    free(j->pages.pristine);
    memset(j, 0, sizeof(*j));
}

/* reads a job file; keep_pristine keeps a second copy of the pages for a second render */
static bool load_job(const char *path, Job *j, bool keep_pristine)
{
    FILE *f = fopen(path, "rb");
    bool sgx543;
    uint32_t head[3], n, cmd = 0, word_a = 0, bif[SGX_BIF_TILES];
    SGXRenderJob *job = &j->job;

    memset(j, 0, sizeof(*j));
    j->path = path;
    j->kind = SGX_JOB_RENDER;
    if (!f) {
        perror(path);
        return false;
    }
    /* version 1: vdm start; 2 adds the 3d command block; 3 starts with the kind and, for a transfer, gives the
     * packet in place of the vdm start (the replay then decodes the transfer itself), and ends the header with
     * the ten bif tiling registers. older files get the ranges iOS 5 programs. 4 is a render of the sgx543: its
     * packet, the 16 code base registers, the bif tiling registers, and the replay reads the packet itself */
    job->bif[1] = SGX_BIF_IOS5_TILE1;
    job->bif[2] = SGX_BIF_IOS5_TILE2;
    if (fread(head, 4, 2, f) != 2 || head[0] != MAGIC || head[1] < 1 || head[1] > 4) {
        fprintf(stderr, "%s: not a job file\n", path);
        fclose(f);
        return false;
    }
    sgx543 = head[1] == 4;
    if (sgx543) {
        if (fread(&word_a, 4, 1, f) != 1 || fread(job->code_base, 4, SGX_CODE_BASES, f) != SGX_CODE_BASES ||
            fread(bif, 4, SGX_BIF_TILES, f) != SGX_BIF_TILES || fread(&n, 4, 1, f) != 1) {
            fprintf(stderr, "%s: truncated\n", path);
            fclose(f);
            return false;
        }
    } else if (
        (head[1] >= 3 && fread(&j->kind, 4, 1, f) != 1) || fread(&word_a, 4, 1, f) != 1 ||
        (head[1] >= 2 && fread(&cmd, 4, 1, f) != 1) || fread(job->pbe, 4, 4, f) != 4 ||
        fread(job->code_base, 4, SGX_CODE_BASES, f) != SGX_CODE_BASES ||
        (head[1] >= 3 && fread(bif, 4, SGX_BIF_TILES, f) != SGX_BIF_TILES) || fread(&n, 4, 1, f) != 1) {
        fprintf(stderr, "%s: not a job file\n", path);
        fclose(f);
        return false;
    }
    j->pages.count = n;
    j->pages.dva = malloc(n * sizeof(uint32_t));
    j->pages.data = malloc((size_t)n * PAGE);
    if (!j->pages.dva || !j->pages.data) {
        fprintf(stderr, "%s: out of memory\n", path);
        fclose(f);
        return false;
    }
    for (uint32_t i = 0; i < n; i++) {
        if (fread(&j->pages.dva[i], 4, 1, f) != 1 || fread(j->pages.data + (size_t)i * PAGE, PAGE, 1, f) != 1) {
            fprintf(stderr, "%s: truncated\n", path);
            fclose(f);
            return false;
        }
    }
    fclose(f);
    if (keep_pristine) {
        j->pages.pristine = malloc((size_t)n * PAGE);
        if (!j->pages.pristine) {
            fprintf(stderr, "%s: out of memory\n", path);
            return false;
        }
        memcpy(j->pages.pristine, j->pages.data, (size_t)n * PAGE);
    }
    if (head[1] >= 3) {
        memcpy(job->bif, bif, sizeof(bif));
    }

    j->mem.opaque = &j->pages;
    j->mem.read = replay_read;
    j->mem.write = replay_write;
    if (sgx543) {
        uint32_t regs[SGX_CODE_BASES];
        const char *why;

        memcpy(regs, job->code_base, sizeof(regs));
        if (!sgx543_job_from_packet(&j->mem, word_a, regs, job, &why)) {
            fprintf(stderr, "%s: packet %#x: %s\n", path, word_a, why);
            return false;
        }
        memcpy(job->bif, bif, sizeof(bif));
    } else if (j->kind == SGX_JOB_TRANSFER) {
        uint32_t regs[SGX_CODE_BASES], keep[SGX_BIF_TILES];

        for (int i = 0; i < SGX_CODE_BASES; i++) {
            regs[i] = job->code_base[i] >> 7;
        }
        memcpy(keep, job->bif, sizeof(keep));
        if (!sgx_job_from_transfer(&j->mem, word_a, regs, job)) {
            fprintf(stderr, "%s: transfer packet %#x has nothing to draw\n", path, word_a);
            return false;
        }
        memcpy(job->bif, keep, sizeof(keep));
    } else {
        job->kind = SGX_JOB_RENDER;
        job->vdm_start = word_a;
        job->scale = 1;
        sgx_job_read_cmd(&j->mem, cmd, job);
    }
    job->threads = getenv("SGX_REPLAY_THREADS") ? (uint32_t)atoi(getenv("SGX_REPLAY_THREADS")) : 0;
    return true;
}

/* renders the job from its captured pages with the given pixel stage and reads the target back */
/* decoded textures kept across every job of the run, as a live session keeps them across renders */
static SGXTexStore *texstore;

static bool run_job(Job *j, SGXVkPixel *gpu, Run *run)
{
    uint32_t width = sgx_job_width(&j->job), height = sgx_job_height(&j->job);
    SGXBifMem bif_mem;
    const char *why;

    memset(run, 0, sizeof(*run));
    if (j->pages.pristine) {
        memcpy(j->pages.data, j->pages.pristine, (size_t)j->pages.count * PAGE);
    }
    j->job.gpu = gpu;
    j->job.texstore = texstore;
    run->stored = sgx_job_execute(&j->job, &j->mem, &run->stats, &run->ended, &run->why);
    run->back = malloc((size_t)width * height * 4);
    if (!run->back) {
        return false;
    }
    if (j->pages.pristine) {
        run->mem = malloc((size_t)j->pages.count * PAGE);
        if (!run->mem) {
            free(run->back);
            return false;
        }
        memcpy(run->mem, j->pages.data, (size_t)j->pages.count * PAGE);
    }
    /* the target as a later gpu access reads it back, through the bif like the store */
    if (!sgx_pbe_surface_load(sgx_bif_mem_init(&bif_mem, &j->mem, j->job.bif), j->job.pbe, width, height, 0,
                              height, run->back, &why)) {
        fprintf(stderr, "target %#x: %s, writing magenta\n", j->job.pbe[3], why);
        for (size_t i = 0; i < (size_t)width * height; i++) {
            run->back[i] = 0xffff00ff;
        }
    }
    return true;
}

static void print_summary(const Job *j, const Run *run)
{
    const SGXRenderStats *st = &run->stats;

    fprintf(stderr, "%ux%u%s %s %s: %u draws, %u prims, %u pixels, %u skipped, %u errors%s%s\n",
            sgx_job_frame_width(&j->job), sgx_job_frame_height(&j->job),
            sgx_job_downscale(&j->job) > 1 ? " downscaled" : "", j->kind == SGX_JOB_TRANSFER ? "transfer" : "vdm",
            run->ended ? "ended" : "NOT ended", st->draws, st->prims, st->pixels, st->skipped_draws, st->errors,
            st->errors ? "; last: " : "", st->last_error);
    if (!run->stored) {
        fprintf(stderr, "target %#x: %s\n", j->job.pbe[3], run->why);
    }
}

static void print_time(const char *label, const SGXRenderStats *st)
{
    fprintf(stderr, "time%s%s: front %llu us, pixel %llu us (gpu %llu), io %llu us\n", *label ? " " : "", label,
            (unsigned long long)st->front_us, (unsigned long long)st->pixel_us, (unsigned long long)st->gpu_us,
            (unsigned long long)st->io_us);
    if (st->gpu_us) {
        fprintf(stderr, "time%s%s gpu stage: plan %llu us, save %llu us, staging copies %llu us, batch wait %llu us\n",
                *label ? " " : "", label, (unsigned long long)st->plan_us, (unsigned long long)st->save_us,
                (unsigned long long)st->copy_us, (unsigned long long)st->wait_us);
    }
}

/* rgba: red is in byte 0 of the frame's words, as on the sgx543 */
static bool write_ppm(const char *path, const uint32_t *px, uint32_t width, uint32_t height, bool rgba)
{
    FILE *f = strcmp(path, "-") ? fopen(path, "wb") : stdout;

    if (!f) {
        perror(path);
        return false;
    }
    fprintf(f, "P6\n%u %u\n255\n", width, height);
    for (size_t i = 0; i < (size_t)width * height; i++) {
        uint8_t rgb[3] = { px[i] >> (rgba ? 0 : 16) & 0xff, px[i] >> 8 & 0xff, px[i] >> (rgba ? 16 : 0) & 0xff };

        fwrite(rgb, 1, 3, f);
    }
    if (fclose(f) != 0) {
        perror(path);
        return false;
    }
    return true;
}

/* the largest difference of any byte of a pixel pair */
static uint32_t pixel_delta(uint32_t a, uint32_t b)
{
    uint32_t d = 0;

    for (int c = 0; c < 32; c += 8) {
        int x = (int)(a >> c & 0xff) - (int)(b >> c & 0xff);

        x = x < 0 ? -x : x;
        d = (uint32_t)x > d ? (uint32_t)x : d;
    }
    return d;
}

static int usage(const char *argv0)
{
    fprintf(stderr, "usage: %s [--time] [--gpu[=DEVICE]] [--cache=PATH] [--no-wait] [--no-tex-store] JOB OUT.ppm\n"
                    "       %s --compare [--time] [--warm] [--gpu=DEVICE] [--cache=PATH] [--no-wait] [--no-tex-store] "
                    "JOB...\n",
            argv0, argv0);
    return 2;
}

int main(int argc, char **argv)
{
    bool timing = false, compare = false, want_gpu = false, wait = true, warm = false, tex_store = true;
    const char *device = NULL, *cache = NULL;
    SGXVkPixel *gpu = NULL;
    int first = 1, status = 0;

    for (; first < argc && strncmp(argv[first], "--", 2) == 0; first++) {
        if (strcmp(argv[first], "--time") == 0) {
            timing = true;
        } else if (strcmp(argv[first], "--compare") == 0) {
            compare = want_gpu = true;
        } else if (strcmp(argv[first], "--gpu") == 0) {
            want_gpu = true;
        } else if (strncmp(argv[first], "--gpu=", 6) == 0) {
            want_gpu = true;
            device = argv[first] + 6;
        } else if (strncmp(argv[first], "--cache=", 8) == 0) {
            cache = argv[first] + 8;
        } else if (strcmp(argv[first], "--no-wait") == 0) {
            wait = false;
        } else if (strcmp(argv[first], "--warm") == 0) {
            warm = true;
        } else if (strcmp(argv[first], "--no-tex-store") == 0) {
            tex_store = false;
        } else {
            return usage(argv[0]);
        }
    }
    if (compare ? first >= argc : argc - first != 2) {
        return usage(argv[0]);
    }
    if (tex_store && !(texstore = sgx_tex_store_new((size_t)256 << 20))) {
        fprintf(stderr, "out of memory\n");
        return 1;
    }
    if (want_gpu) {
#ifdef CONFIG_SGX_VULKAN
        char err[256];

        gpu = sgx_vk_pixel_new(device, cache, err, sizeof(err));
        if (!gpu) {
            fprintf(stderr, "gpu: %s\n", err);
            return 1;
        }
        sgx_vk_pixel_set_wait(gpu, wait);
        fprintf(stderr, "gpu: %s\n", sgx_vk_pixel_device(gpu));
#else
        fprintf(stderr, "%s: built without CONFIG_SGX_VULKAN (make VULKAN=1), no gpu %s\n", argv[0],
                device ? device : "auto");
        return 1;
#endif
    }

    if (!compare) {
        Job j;
        Run run;

        if (!load_job(argv[first], &j, false) || !run_job(&j, gpu, &run)) {
            status = 1;
        } else {
            print_summary(&j, &run);
            if (timing) {
                print_time("", &run.stats);
            }
            if (!write_ppm(argv[first + 1], run.back, sgx_job_width(&j.job), sgx_job_height(&j.job),
                           j.job.core == SGX_CORE_543)) {
                status = 1;
            }
            free(run.back);
        }
        free_job(&j);
    } else {
        uint32_t jobs = 0, differ = 0, failed = 0;
        SGXRenderStats cpu_total = { 0 }, gpu_total = { 0 };

        for (int i = first; i < argc; i++) {
            Job j;
            Run a, b;

            if (!load_job(argv[i], &j, true) || !run_job(&j, NULL, &a)) {
                failed++;
                free_job(&j);
                continue;
            }
            if (warm && run_job(&j, gpu, &b)) {
                free(b.back);
                free(b.mem);
            }
            if (!run_job(&j, gpu, &b)) {
                failed++;
                free(a.back);
                free(a.mem);
                free_job(&j);
                continue;
            }
            size_t n = (size_t)sgx_job_width(&j.job) * sgx_job_height(&j.job), bad = 0, bytes = 0;
            uint32_t worst = 0;

            for (size_t k = 0; k < (size_t)j.pages.count * PAGE; k++) {
                bytes += a.mem[k] != b.mem[k];
            }
            for (size_t k = 0; k < n; k++) {
                if (a.back[k] != b.back[k]) {
                    uint32_t d = pixel_delta(a.back[k], b.back[k]);

                    bad++;
                    worst = d > worst ? d : worst;
                }
            }
            jobs++;
            if (bad || bytes || b.stats.errors != a.stats.errors) {
                differ++;
                fprintf(stderr, "%s: %zu pixels differ (max delta %u), %zu memory bytes, errors cpu %u gpu %u%s%s\n",
                        argv[i], bad, worst, bytes, a.stats.errors, b.stats.errors,
                        b.stats.errors ? "; gpu last: " : "", b.stats.last_error);
            }
            if (timing) {
                fprintf(stderr, "%s: cpu pixel %llu us, gpu pixel %llu us (gpu %llu), front %llu us\n", argv[i],
                        (unsigned long long)a.stats.pixel_us, (unsigned long long)b.stats.pixel_us,
                        (unsigned long long)b.stats.gpu_us, (unsigned long long)a.stats.front_us);
            }
            cpu_total.front_us += a.stats.front_us;
            cpu_total.pixel_us += a.stats.pixel_us;
            cpu_total.io_us += a.stats.io_us;
            gpu_total.front_us += b.stats.front_us;
            gpu_total.pixel_us += b.stats.pixel_us;
            gpu_total.gpu_us += b.stats.gpu_us;
            gpu_total.io_us += b.stats.io_us;
            gpu_total.plan_us += b.stats.plan_us;
            gpu_total.save_us += b.stats.save_us;
            gpu_total.copy_us += b.stats.copy_us;
            gpu_total.wait_us += b.stats.wait_us;
            gpu_total.gpu_draws += b.stats.gpu_draws;
            gpu_total.cpu_fallback_draws += b.stats.cpu_fallback_draws;
            gpu_total.cpu_unsupported_draws += b.stats.cpu_unsupported_draws;
            gpu_total.gpu_reruns += b.stats.gpu_reruns;
            free(a.back);
            free(b.back);
            free(a.mem);
            free(b.mem);
            free_job(&j);
        }
        fprintf(stderr, "compare: %u jobs, %u differ, %u could not be rendered; gpu drew %u draws, %u fell back to "
                "the cpu (%u not drawable there), %u stages drawn again on the cpu\n", jobs, differ, failed,
                gpu_total.gpu_draws, gpu_total.cpu_fallback_draws, gpu_total.cpu_unsupported_draws,
                gpu_total.gpu_reruns);
        if (timing) {
            print_time("cpu", &cpu_total);
            print_time("gpu", &gpu_total);
            if (texstore) {
                uint64_t hits, misses;

                sgx_tex_store_counts(texstore, &hits, &misses);
                fprintf(stderr, "texture store: %llu decodes saved, %llu made\n", (unsigned long long)hits,
                        (unsigned long long)misses);
            }
        }
        status = differ || failed ? 3 : 0;
    }
#ifdef CONFIG_SGX_VULKAN
    sgx_vk_pixel_free(gpu);
#endif
    sgx_tex_store_free(texstore);
    return status;
}
