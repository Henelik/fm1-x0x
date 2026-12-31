/* SPDX-License-Identifier: GPL-3.0-only */
/* Song slots: nine banks of settings + patterns + song + motion in the flash, so a set list of
 * projects can live on the FM-1 at once. The sound is not in a slot: it stays as it is, whichever
 * slot is loaded (one kit; the songs are what changes).
 *
 * Where they live: the JieLi package's USR region, flash 0xEA000..0xFBFFF — 72 KiB that neither
 * Felucca's store (0x97000..0xDFFFF), the update loader's staging (0xE0000..0xE4FFF) nor Felucca's
 * globals (0xFC000..) uses, and that the loader never writes (it writes [0x4000, 0x93000) only).
 * Nine slots of two 4 KiB sectors each.
 *
 * A slot is its own commit record, like storage.c's objects: erase, program the payload, then the
 * header last (magic, length, CRC of the payload, CRC of the header). A cut in between leaves no
 * valid header, so the slot reads as empty rather than as a half-written project; the working
 * project on the flash is never touched by any of it. The last 256 bytes of each sector are kept
 * clear (programmed to 0x00 once) because the update loader looks for its update records at that
 * offset in every sector above 0x93000, and a slot's bytes must never look like one.
 *
 * The payload is project.c's (project_bank_emit / project_bank_take): the settings, then the same
 * lz.c stream the working project is stored as, so a slot and the working project are the same
 * project in two places. Both directions stream — a page at a time out, a page at a time in — so
 * neither needs a buffer the size of the stream. */
#include "x0x.h"

#define BK_MAGIC 0x53583058u                  /* "X0XS" */
#define BK_VER 1u
#define BK_SECTOR 0x1000u
#define BK_HDR_OFF 0x100u                     /* the payload starts here: a page boundary */
#define BK_PART1 0xE00u                       /* sector 0: 0x100..0xEFF, then the guard */
#define BK_PART2 0xE00u                       /* sector 1: 0x1000..0x1EFF, then the guard */
#define BK_GUARD 0xF00u                       /* the 256 bytes the loader's record scan reads */
#define BK_MAX (BK_PART1 + BK_PART2)          /* 7168 bytes of payload per slot */
#define BK_PAGE 256u

typedef struct {
    uint32_t magic, ver, slot, seq, len, crc;
    uint32_t rsv[9];
    uint32_t hcrc;                            /* last: the CRC runs over everything before it */
} bk_hdr_t;                                   /* 64 bytes, at the front of the header page */

/* one page of scratch, shared: a save writes through it, a load reads through it (never both) */
static uint8_t bk_buf[BK_PAGE] X0X_POOL;

/* the writer: a page assembled here, programmed when full */
typedef struct {
    uint32_t k, pos, n, crc;
    int err, started;
} bk_wr_t;
static bk_wr_t wr X0X_POOL;

/* the reader: a page of the payload, handed out a byte at a time (lz.c asks for one) */
typedef struct {
    uint32_t k, pos, n, i, len;
} bk_rd_t;
static bk_rd_t rd X0X_POOL;

static uint32_t bk_base(int k) { return PLAT_BANK_BASE + (uint32_t)k * PLAT_BANK_SLOT; }

/* payload offset -> flash address (the guard pages in between are skipped) */
static uint32_t bk_addr(uint32_t base, uint32_t off)
{
    return off < BK_PART1 ? base + BK_HDR_OFF + off : base + BK_SECTOR + (off - BK_PART1);
}

static uint32_t bk_crc(const uint8_t *p, uint32_t n, uint32_t c)   /* zlib CRC-32, resumable */
{
    static const uint32_t T[16] = {
        0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
        0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu};
    while (n--) {
        c ^= *p++;
        c = (c >> 4) ^ T[c & 15u];
        c = (c >> 4) ^ T[c & 15u];
    }
    return c;
}

static int bk_all_ff(const uint8_t *p, uint32_t n)
{
    while (n--)
        if (*p++ != 0xFFu)
            return 0;
    return 1;
}

/* ---- writing -------------------------------------------------------------------------------- */

/* the first page of a save: the slot's sectors go, and the guards are written back (0x00) */
static int bk_begin(bk_wr_t *w)
{
    uint32_t base = bk_base((int)w->k), i;
    uint8_t zero[BK_PAGE];
    for (i = 0; i < BK_PAGE; i++)
        zero[i] = 0;
    if (plat_bank_erase(base) || plat_bank_erase(base + BK_SECTOR))
        return -1;
    if (plat_bank_write(base + BK_GUARD, zero, BK_PAGE) ||
        plat_bank_write(base + BK_SECTOR + BK_GUARD, zero, BK_PAGE))
        return -1;
    w->started = 1;
    return 0;
}

static int bk_flush(bk_wr_t *w)
{
    if (!w->n)
        return 0;
    if (!w->started && bk_begin(w))
        return -1;
    if (plat_bank_write(bk_addr(bk_base((int)w->k), w->pos - w->n), bk_buf, w->n)) {
        w->err = 1;
        return -1;
    }
    w->n = 0;                                        /* the page is on the flash: the next one starts empty */
    return 0;
}

/* the payload's sink (project_bank_emit): pages of it, programmed as they fill */
static int bk_put(void *ctx, const uint8_t *p, uint32_t n)
{
    bk_wr_t *w = ctx;
    if (w->err)
        return -1;
    w->crc = bk_crc(p, n, w->crc);
    while (n--) {
        bk_buf[w->n++] = *p++;
        w->pos++;
        if (w->n == BK_PAGE && bk_flush(w)) {
            w->err = 1;
            return -1;
        }
    }
    return 0;
}

/* the header, last: the commit record */
static int bk_commit(bk_wr_t *w, uint32_t len)
{
    bk_hdr_t h;
    uint32_t i;
    h.magic = BK_MAGIC;
    h.ver = BK_VER;
    h.slot = w->k;
    h.seq = 1;
    h.len = len;
    h.crc = w->crc ^ 0xFFFFFFFFu;
    h.hcrc = 0;
    for (i = 0; i < 9; i++)
        h.rsv[i] = 0xFFFFFFFFu;
    h.hcrc = bk_crc((const uint8_t *)&h, sizeof h - 4u, 0xFFFFFFFFu) ^ 0xFFFFFFFFu;
    return plat_bank_write(bk_base((int)w->k), &h, sizeof h) ? -1 : 0;
}

/* a header read into *h; 0 = ok, 1 = the slot is empty (erased), -1 = damaged or not a slot's */
static int bk_head(int k, bk_hdr_t *h)
{
    if (plat_bank_read(bk_base(k), h, sizeof *h))
        return -1;
    if (bk_all_ff((const uint8_t *)h, sizeof *h))
        return 1;
    if (h->magic != BK_MAGIC || h->ver != BK_VER || h->slot != (uint32_t)k || !h->len || h->len > BK_MAX ||
        h->hcrc != (bk_crc((const uint8_t *)h, sizeof *h - 4u, 0xFFFFFFFFu) ^ 0xFFFFFFFFu))
        return -1;
    return 0;
}

/* the payload as it is on the flash, through bk_crc, to compare with the header's */
static int bk_payload_crc(int k, uint32_t len, uint32_t *out)
{
    uint32_t base = bk_base(k), off = 0, c = 0xFFFFFFFFu;
    uint8_t buf[BK_PAGE];
    while (off < len) {
        uint32_t n = len - off > BK_PAGE ? BK_PAGE : len - off;
        if (off < BK_PART1 && off + n > BK_PART1)
            n = BK_PART1 - off;
        if (plat_bank_read(bk_addr(base, off), buf, n))
            return -1;
        c = bk_crc(buf, n, c);
        off += n;
    }
    *out = c ^ 0xFFFFFFFFu;
    return 0;
}

/* one header read: 0 empty, 1 a slot holds a project (*len = its payload bytes), -1 damaged */
int bank_info(int k, uint32_t *len)
{
    bk_hdr_t h;
    int rc;
    if (len)
        *len = 0;
    if (k < 0 || k >= PLAT_NBANK || !plat_bank_ok())
        return 0;
    rc = bk_head(k, &h);
    if (rc != 0)
        return rc == 1 ? 0 : -1;
    if (len)
        *len = h.len;
    return 1;
}

int bank_state(int k) { return bank_info(k, 0); }

uint32_t bank_len(int k)                       /* the payload's bytes, 0 = not a slot */
{
    uint32_t n = 0;
    return bank_info(k, &n) == 1 ? n : 0;
}

/* the project into slot k: 0 = saved, read back and verified; -7 = it does not fit a slot (nothing
 * written); -9 = no flash we may write; -3 = the flash refused a page (the slot then reads empty) */
int bank_save(int k)
{
    uint32_t len = 0, crc;
    int rc;
    if (k < 0 || k >= PLAT_NBANK)
        return -1;
    if (!plat_bank_ok())
        return -9;
    wr.k = (uint32_t)k;
    wr.pos = 0;
    wr.n = 0;
    wr.crc = 0xFFFFFFFFu;
    wr.err = 0;
    wr.started = 0;
    rc = project_bank_emit(bk_put, &wr, BK_MAX, &len);     /* measure first: -7 before anything is erased */
    if (rc)
        return rc;
    if (bk_flush(&wr) || wr.pos != len)
        return -3;
    if (bk_commit(&wr, len))
        return -3;
    /* read back: a write-protected or failing part must not report SAVED */
    if (bank_len(k) != len || bk_payload_crc(k, len, &crc) || crc != (wr.crc ^ 0xFFFFFFFFu))
        return -3;
    return 0;
}

static int bk_get(void *ctx)
{
    bk_rd_t *r = ctx;
    if (r->i == r->n) {
        uint32_t off = r->pos, n;
        if (r->pos >= r->len)
            return -1;
        n = r->len - r->pos > BK_PAGE ? BK_PAGE : r->len - r->pos;
        if (off < BK_PART1 && off + n > BK_PART1)
            n = BK_PART1 - off;                            /* the guard is not payload */
        if (plat_bank_read(bk_addr(bk_base((int)r->k), off), bk_buf, n))
            return -1;
        r->pos += n;
        r->n = n;
        r->i = 0;
    }
    return bk_buf[r->i++];
}

/* slot k into the project (settings, patterns, song, motion; the sound is left alone):
 * 0 = loaded, -1 = no valid slot (or the payload does not check out: proj is then half-written, and
 * the caller reloads or boots to be whole again) */
int bank_load(int k)
{
    bk_hdr_t h;
    if (bank_state(k) != 1 || bk_head(k, &h))
        return -1;
    rd.k = (uint32_t)k;
    rd.pos = 0;
    rd.n = rd.i = 0;
    rd.len = h.len;
    return project_bank_take(bk_get, &rd, h.len) ? -1 : 0;
}

/* the slot goes: its header's sector is all it takes (the payload is unreachable without it) */
int bank_clear(int k)
{
    if (k < 0 || k >= PLAT_NBANK || !plat_bank_ok())
        return -1;
    return plat_bank_erase(bk_base(k)) ? -1 : 0;
}
