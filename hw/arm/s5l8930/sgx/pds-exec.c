/*
 * pds interpreter for the sgx535, see pds-exec.h
 */
#include <string.h>
#include "pds-exec.h"

/* the data segment alternates eight ds0 words and eight ds1 words: a 12 word segment is ds0[0..7] then ds1[0..3],
 * a 20 word one (four vertex streams) puts ds0[8..11] after ds1[0..7] */
#define DS_CHUNK_WORDS 8
#define DS_CHUNK_WORDS_543 2
#define MAX_DATA_WORDS 0x80  /* both banks full */
#define MAX_CODE_WORDS (PDS_CODE_BYTES / 4)
#define STEP_LIMIT 4096

/* unified numbering of the arithmetic instructions: ds0 below 0x40, ds1 below 0x80, inputs above */
static uint32_t u_read(const PDSState *st, uint32_t u)
{
    if (u < 0x40) {
        return st->ds0[u];
    }
    if (u < 0x80) {
        return st->ds1[u - 0x40];
    }
    return u - 0x80 < 2 ? st->in[u - 0x80] : 0;
}

static void u_write(PDSState *st, uint32_t u, uint32_t v)
{
    if (u < 0x40) {
        st->ds0[u] = v;
    } else if (u < 0x80) {
        st->ds1[u - 0x40] = v;
    }
}

/* a ds0 side word of a dout; words from 0x40 up are the inputs */
static uint32_t ds0_word(const PDSState *st, uint32_t n)
{
    if (n >= 0x40) {
        return n - 0x40 < 2 ? st->in[n - 0x40] : 0;
    }
    return st->ds0[n];
}

/* a 16 bit unit of the ds0 side: field >> 1 is the word, bit 0 the half */
static uint32_t s1_read(const PDSState *st, uint32_t field, bool half)
{
    uint32_t v = ds0_word(st, field >> 1);

    return half ? (field & 1 ? v >> 16 : v & 0xffff) : v;
}

static uint32_t s2_read(const PDSState *st, uint32_t field, bool half)
{
    uint32_t v = st->ds1[(field >> 1) & 0x3f];

    return half ? (field & 1 ? v >> 16 : v & 0xffff) : v;
}

static bool cc_ok(const PDSState *st, uint32_t cc)
{
    return cc != 0 || st->p0;
}

/* reads a program and splits it into its data segment (in st) and code words; returns the number of
 * code words, 0 when it cannot be read */
static uint32_t pds_load(const SGXMem *mem, SGXCore core, uint32_t addr, uint32_t data_words, PDSState *st,
                         uint32_t code[MAX_CODE_WORDS])
{
    uint32_t code_off = (data_words * 4 + 15) & ~15u;
    uint8_t raw[MAX_DATA_WORDS * 4 + PDS_CODE_BYTES];
    size_t size;

    memset(st, 0, sizeof(*st));
    st->core = core;
    if (data_words > MAX_DATA_WORDS) {
        return 0;
    }
    /* take as much code as is mapped after the data segment */
    for (size = code_off + PDS_CODE_BYTES; size > code_off; size -= 16) {
        if (size <= sizeof(raw) && sgx_mem_read(mem, addr, raw, size)) {
            break;
        }
    }
    if (size <= code_off) {
        return 0;
    }
    for (uint32_t i = 0; i < data_words; i++) {
        uint32_t chunk = core == SGX_CORE_543 ? DS_CHUNK_WORDS_543 : DS_CHUNK_WORDS;
        uint32_t v, n = i / (2 * chunk) * chunk + i % chunk;

        memcpy(&v, raw + 4 * i, 4);
        if (i / chunk % 2) {
            st->ds1[n] = v;
        } else {
            st->ds0[n] = v;
        }
    }
    for (uint32_t i = 0; i < (size - code_off) / 4; i++) {
        memcpy(&code[i], raw + code_off + 4 * i, 4);
    }
    return (size - code_off) / 4;
}

static uint32_t dout_dest(const PDSState *st, uint32_t w)
{
    return w & (st->core == SGX_CORE_543 ? 0xf : 0x1f);
}

/* the values a dout instruction sends, from the data segment as loaded */
static bool dout_event(const PDSState *st, uint32_t w, PDSEvent *e)
{
    bool is543 = st->core == SGX_CORE_543;
    uint32_t r1 = w >> 18 & 0x3f, r2 = is543 ? w >> 12 & 0x3f : w >> 13 & 0x1f;
    uint32_t sw = w >> (is543 ? 4 : 5) & 0xff;
    uint32_t slot[4] = {
        ds0_word(st, r1 * 2), ds0_word(st, r1 * 2 + 1), st->ds1[(r2 * 2) & 0x3f],
        st->ds1[(r2 * 2 + 1) & 0x3f],
    };

    e->dest = dout_dest(st, w);
    e->x2 = w >> 28 == 2;
    e->format = 0;
    if (is543 && e->dest == PDS_DOUTT) {
        /* all four words, as two pairs whose order b11 swaps */
        for (int i = 0; i < 4; i++) {
            e->w[i] = slot[sw >> 7 ? i ^ 2 : i];
        }
        e->format = sw & 3;
        return !(sw & 0x7c);
    }
    if (is543 && e->dest == PDS_DOUTI) {
        /* one word; the bits below its selector are a size and a flag */
        e->w[0] = slot[sw >> 6];
        e->w[1] = e->w[2] = e->w[3] = 0;
        e->format = sw & 3;
        return true;
    }
    for (int i = 0; i < 4; i++) {
        e->w[i] = slot[sw >> (6 - 2 * i) & 3];
    }
    return true;
}

bool pds_scan_douts(const SGXMem *mem, SGXCore core, uint32_t addr, uint32_t data_words, uint32_t dest,
                    PDSResult *out)
{
    uint32_t code[MAX_CODE_WORDS];
    PDSState st;
    uint32_t n = pds_load(mem, core, addr, data_words, &st, code);
    uint32_t furthest = 0;

    out->count = 0;
    if (!n) {
        return false;
    }
    /* straight line scan up to the last halt that no jump skips over, like decode_code in pds.py */
    for (uint32_t i = 0; i < n; i++) {
        uint32_t w = code[i], op = w >> 28;

        if (op == 9) {
            if ((w & 0xffffff) > furthest) {
                furthest = w & 0xffffff;
            }
        }
        if ((op == 0 || op == 2) && dout_dest(&st, w) == dest) {
            if (out->count >= PDS_MAX_EVENTS) {
                return false;
            }
            if (!dout_event(&st, w, &out->ev[out->count++])) {
                return false;
            }
        }
        if (w == 0xaf000000 && i >= furthest) {
            break;
        }
    }
    return true;
}

bool pds_prepare(const SGXMem *mem, SGXCore core, uint32_t addr, uint32_t data_words, PDSProgram *prog)
{
    prog->data_words = data_words;
    prog->ncode = pds_load(mem, core, addr, data_words, &prog->state, prog->code);
    return prog->ncode != 0;
}

bool pds_execute(const PDSProgram *prog, uint32_t in0, uint32_t in1, PDSResult *out)
{
    const uint32_t *code = prog->code;
    uint32_t ncode = prog->ncode, data_words = prog->data_words;
    PDSState st = prog->state;
    SGXCore core = st.core;
    uint32_t pc = 0, steps = 0;

    out->count = 0;
    if (!ncode) {
        return false;
    }
    st.in[0] = in0;
    st.in[1] = in1;

    while (pc < ncode) {
        uint32_t w = code[pc++];
        uint32_t op = w >> 28, cc = w >> 24 & 7;

        if (++steps > STEP_LIMIT) {
            return false;
        }
        if (w == 0xaf000000) {
            return true;
        }
        switch (op) {
        case 0:
        case 2:
            if (!cc_ok(&st, cc)) {
                break;
            }
            if (out->count >= PDS_MAX_EVENTS) {
                return false;
            }
            if (!dout_event(&st, w, &out->ev[out->count++])) {
                return false;
            }
            break;
        case 4:
        case 6:
        case 0xc:
        case 0xd: {
            uint32_t s = w >> 27 & 1, a, b, r;

            if (!cc_ok(&st, cc)) {
                break;
            }
            a = s1_read(&st, w >> 16 & 0xff, op == 6);
            if (op == 6 && core == SGX_CORE_543) {
                /* the sgx543 keeps one stride to a word, and mul16 names the word, not a half. ds1 word n is in
                 * the second pair of its four */
                uint32_t field = w >> 9 & 0x7f;

                if (field >= sizeof(st.ds1) / sizeof(st.ds1[0]) || field / 2 * 4 + 2 + field % 2 >= data_words) {
                    return false;
                }
                b = st.ds1[field] & 0xffff;
            } else {
                b = s2_read(&st, w >> 9 & 0x7f, op == 6);
            }
            if (op == 4 && s == 0) {
                r = a + b;
            } else if (op == 6 && s == 0) {
                r = a * b;
            } else if (op == 0xc) {
                r = s ? (a & b) : (a | b);
            } else if (op == 0xd && s == 0) {
                r = a ^ b;
            } else {
                return false;
            }
            u_write(&st, w & 0x7f, r);
            break;
        }
        case 8: {
            uint32_t v = w >> 8 & 1 ? s2_read(&st, w >> 9 & 0x7f, false) : s1_read(&st, w >> 16 & 0xff, false);

            if (cc_ok(&st, cc)) {
                st.p0 = v == 0;
            }
            break;
        }
        case 9:
            if (cc_ok(&st, cc)) {
                pc = w & 0xffffff;
            }
            break;
        case 0xf: {
            uint32_t v, amount = w >> 8 & 0xff;

            if (!cc_ok(&st, cc)) {
                break;
            }
            v = u_read(&st, w >> 16 & 0xff);
            v = amount >= 32 ? 0 : (w >> 27 & 1 ? v >> amount : v << amount);
            u_write(&st, w & 0xff, v);
            break;
        }
        default:
            return false;
        }
    }
    return false;
}

bool pds_run(const SGXMem *mem, SGXCore core, uint32_t addr, uint32_t data_words, uint32_t in0, uint32_t in1,
             PDSResult *out)
{
    PDSProgram prog;

    out->count = 0;
    return pds_prepare(mem, core, addr, data_words, &prog) && pds_execute(&prog, in0, in1, out);
}
