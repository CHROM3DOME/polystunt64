/*
 * nshvc_n64.c: libdragon (N64) backend for nativeshvc (PolyStunt 64 64).
 *
 * Implements:
 * - Asset loading from DFS (/cart.dat)
 * - N64 Joypad polling -> nshvc_input
 * - 16-bit 2D tile/map/sprite decoding + RDP tex_blit composition
 * - 3D draw lists (nshvc_draw_tris, nshvc_draw_lines) -> RDP hardware triangles
 */
#include <libdragon.h>
#include <malloc.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nshvc/nshvc.h"
#include "nshvc_rsp_n64.h"
#include "n64_config.h"
#include "n64_font5x7.h"

#ifndef N64_PERF_HUD
#define N64_PERF_HUD 0
#endif
#define N64_PROF_LOG 0

void nshvc_audio_init_n64(void);
void nshvc_audio_pump(void (*tick)(void));
extern uint32_t g_aud_dbg_samples, g_aud_dbg_buflen, g_aud_dbg_active, g_aud_dbg_nbuf, g_aud_dbg_mix_us;
extern uint32_t g_aud_dbg_tick_us, g_aud_dbg_synth_us, g_aud_dbg_push_us;
extern uint32_t g_aud_dbg_vox_us, g_aud_dbg_ech_us, g_aud_dbg_blk_call, g_aud_dbg_dec_call;
extern volatile uint32_t g_aud_dbg_total_us;
extern void fx_bake_get_perf(uint16_t *ch_drawn, uint16_t *ch_total,
                             uint16_t *inst_drawn, uint16_t *wheels_drawn,
                             uint16_t *trees_drawn);

static inline size_t n64_heap_free_bytes(void)
{
    heap_stats_t hs;
    sys_get_heap_stats(&hs);
    return (hs.total > hs.used) ? (size_t)(hs.total - hs.used) : 0u;
}

/* ---- screen & palette -------------------------------------------------------- */

#define ORIG_W 256
#define ORIG_H 224
#define MAX_VIRT_W 352
static int g_out_w = 320;
static int g_out_h = 240;
#define OUT_W g_out_w
#define OUT_H g_out_h
#define OUT_OFF_X 0
#define OUT_OFF_Y 0

static int g_quit = 0;
static int g_paused = 0;
static uint64_t g_updates = 0;
static uint64_t g_start_ticks = 0;

static nshvc_screen g_screen = { ORIG_W, ORIG_H, 0, 0, 0, 0, 15, 0, 0.0f, 0, 0, 0, 0 };
_Alignas(8) static uint16_t g_raw_bgr15[256];
static uint32_t g_raw_rgb24[256];
static uint8_t  g_pal_is_rgb24[256];
static uint16_t g_pal5551[256];
static uint32_t g_pal8888[256];
__attribute__((aligned(16))) static uint16_t g_tlut5551[256];
__attribute__((aligned(16))) static uint16_t g_tlut5551_bg2[256];
static uint8_t g_pal_valid[256];
static int g_pal_all_bgr15_valid = 0;
static int g_tlut_dirty = 1;
static uint32_t g_pal_ver = 1;

uint32_t nshvc_n64_pal_ver(void) { return g_pal_ver; }

uint32_t nshvc_n64_pal_raw_rgba(uint8_t idx)
{
    uint8_t r, g, b;
    if (g_pal_is_rgb24[idx]) {
        uint32_t c = g_raw_rgb24[idx];
        r = (uint8_t)((c >> 16) & 0xFF);
        g = (uint8_t)((c >> 8) & 0xFF);
        b = (uint8_t)(c & 0xFF);
    } else {
        uint16_t c = g_raw_bgr15[idx];
        uint8_t r5 = (uint8_t)((c >> 0) & 31);
        uint8_t g5 = (uint8_t)((c >> 5) & 31);
        uint8_t b5 = (uint8_t)((c >> 10) & 31);
        r = (uint8_t)((r5 << 3) | (r5 >> 2));
        g = (uint8_t)((g5 << 3) | (g5 >> 2));
        b = (uint8_t)((b5 << 3) | (b5 >> 2));
    }
    return ((uint32_t)r << 24) | ((uint32_t)g << 16) | ((uint32_t)b << 8) | 0xFFu;
}

uint16_t *nshvc_n64_tlut(void) { return g_tlut5551; }

static void rebuild_palette_entry(int i)
{
    uint8_t r, g, b;
    if (g_pal_is_rgb24[i]) {
        uint32_t c = g_raw_rgb24[i];
        r = (c >> 16) & 0xFF;
        g = (c >> 8) & 0xFF;
        b = c & 0xFF;
    } else {
        uint16_t c = g_raw_bgr15[i];
        uint8_t r5 = (uint8_t)((c >> 0) & 31);
        uint8_t g5 = (uint8_t)((c >> 5) & 31);
        uint8_t b5 = (uint8_t)((c >> 10) & 31);
        r = (uint8_t)((r5 << 3) | (r5 >> 2));
        g = (uint8_t)((g5 << 3) | (g5 >> 2));
        b = (uint8_t)((b5 << 3) | (b5 >> 2));
    }
    int br = g_screen.blank ? 0 : (g_screen.brightness & 15);
    if (br < 15) {
        r = (uint8_t)((r * br) / 15);
        g = (uint8_t)((g * br) / 15);
        b = (uint8_t)((b * br) / 15);
    }
    g_pal8888[i] = 0xFF000000u | ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
    uint16_t c16 = (uint16_t)(((r >> 3) << 11) | ((g >> 3) << 6) | ((b >> 3) << 1) | 1);
    g_pal5551[i] = c16;
    g_tlut5551[i] = (i == 0) ? (uint16_t)(c16 & ~1u) : c16;
    g_tlut5551_bg2[i] = (i <= 1) ? 0x0000 : c16;
    g_tlut_dirty = 1;
}

void nshvc_palette_write(uint32_t first, uint32_t count, const uint16_t *bgr15)
{
#ifdef N64
    if (g_pal_all_bgr15_valid && first == 0 && count == 256 && (((uintptr_t)bgr15 & 7u) == 0)) {
        const uint64_t *src64 = (const uint64_t *)bgr15;
        uint64_t *dst64 = (uint64_t *)g_raw_bgr15;
        for (int i64 = 0; i64 < 64; i64++) {
            if (dst64[i64] == src64[i64])
                continue;
            for (int k = 0; k < 4; k++) {
                int idx = i64 * 4 + k;
                if (g_raw_bgr15[idx] == bgr15[idx])
                    continue;
                g_raw_bgr15[idx] = bgr15[idx];
                rebuild_palette_entry(idx);
                g_pal_ver++;
            }
        }
        return;
    }
    if (first == 0 && count == 256 && (((uintptr_t)bgr15 & 3u) == 0)) {
        const uint32_t *src32 = (const uint32_t *)bgr15;
        uint32_t *dst32 = (uint32_t *)g_raw_bgr15;
        for (int i32 = 0; i32 < 128; i32++) {
            if (g_pal_valid[i32 * 2] && g_pal_valid[i32 * 2 + 1] &&
                !g_pal_is_rgb24[i32 * 2] && !g_pal_is_rgb24[i32 * 2 + 1] &&
                dst32[i32] == src32[i32])
                continue;
            for (int k = 0; k < 2; k++) {
                int idx = i32 * 2 + k;
                if (g_pal_valid[idx] && !g_pal_is_rgb24[idx] && g_raw_bgr15[idx] == bgr15[idx])
                    continue;
                g_pal_valid[idx] = 1;
                g_raw_bgr15[idx] = bgr15[idx];
                g_pal_is_rgb24[idx] = 0;
                rebuild_palette_entry(idx);
                g_pal_ver++;
            }
        }
        g_pal_all_bgr15_valid = 1;
        return;
    }
#endif
    for (uint32_t i = 0; i < count && (first + i) < 256; i++) {
        uint32_t idx = first + i;
        if (g_pal_valid[idx] && !g_pal_is_rgb24[idx] && g_raw_bgr15[idx] == bgr15[i])
            continue;
        g_pal_valid[idx] = 1;
        g_raw_bgr15[idx] = bgr15[i];
        g_pal_is_rgb24[idx] = 0;
        rebuild_palette_entry((int)idx);
        g_pal_ver++;
    }
}

void nshvc_palette_write_rgb(uint32_t first, uint32_t count, const uint32_t *rgb24)
{
    g_pal_all_bgr15_valid = 0;
    for (uint32_t i = 0; i < count && (first + i) < 256; i++) {
        uint32_t idx = first + i;
        if (g_pal_valid[idx] && g_pal_is_rgb24[idx] && g_raw_rgb24[idx] == rgb24[i])
            continue;
        g_pal_valid[idx] = 1;
        g_raw_rgb24[idx] = rgb24[i];
        g_pal_is_rgb24[idx] = 1;
        rebuild_palette_entry((int)idx);
        g_pal_ver++;
    }
}

void nshvc_screen_set(const nshvc_screen *s)
{
    if (!s) return;
    uint8_t old_br = g_screen.brightness;
    uint8_t old_bl = g_screen.blank;
    g_screen = *s;
    if (g_screen.brightness != old_br || g_screen.blank != old_bl) {
        for (int i = 0; i < 256; i++)
            rebuild_palette_entry(i);
    }
}

static nshvc_limits g_limits;

void nshvc_limits_set(const nshvc_limits *l)
{
    if (l) g_limits = *l;
    else memset(&g_limits, 0, sizeof(g_limits));
}

/* ---- tiles, maps, images ----------------------------------------------------- */

#define MAX_TILESETS 16
#define MAX_MAPS     16
#define MAX_IMAGES   1024
#define MAX_DLISTS   16

enum { TILE_EMPTY = 0, TILE_OPAQUE = 1, TILE_MIXED = 2, TILE_SKY_ONLY = 3 };

typedef struct {
    uint8_t bpp;
    uint32_t count;
    uint32_t ver;
    uint32_t last_write_frame;
    uint8_t anim_streak;
    uint8_t *texels;     /* count * 64 bytes (8x8 per tile, 1 byte/px) */
    uint8_t *tile_flags; /* count bytes: TILE_EMPTY / TILE_OPAQUE / TILE_MIXED */
} N64Tileset;

typedef struct {
    uint32_t w, h;
    uint32_t ver;
    uint32_t prio_ver;
    uint8_t  prio_mask;
    uint16_t *entries;
} N64Map;

static inline uint16_t pack_map_entry(nshvc_map_entry e)
{
    return (uint16_t)((e.tile & 0x3FFu) |
                      ((e.palette & 7u) << 10) |
                      ((e.priority & 1u) << 13) |
                      ((e.hflip & 1u) << 14) |
                      ((e.vflip & 1u) << 15));
}

typedef struct {
    uint32_t w, h, stride;
    uint32_t ver;
    nshvc_image_format fmt;
    uint8_t in_use;
    uint8_t *data;
} N64Image;

static N64Tileset g_tilesets[MAX_TILESETS];
static uint32_t g_num_tilesets = 0;

static N64Map g_maps[MAX_MAPS];
static uint32_t g_num_maps = 0;

static N64Image g_images[MAX_IMAGES];
static uint32_t g_num_images = 0;
static uint32_t g_n64_frame_no = 0;

int nshvc_n64_get_image(uint32_t img_id, surface_t *out_surf)
{
    if (img_id == 0 || img_id > g_num_images || !out_surf)
        return 0;
    const N64Image *im = &g_images[img_id - 1];
    if (!im->data || im->fmt != NSHVC_IMAGE_INDEXED)
        return 0;
    *out_surf = surface_make(im->data, FMT_CI8, im->w, im->h, im->stride);
    return 1;
}

nshvc_tiles nshvc_tiles_create(uint8_t bpp, uint32_t count, uint8_t tpp)
{
    (void)tpp;
    nshvc_tiles t = { 0 };
    if (g_num_tilesets >= MAX_TILESETS) return t;
    uint32_t idx = g_num_tilesets++;
    g_tilesets[idx].bpp = bpp;
    g_tilesets[idx].count = count;
    g_tilesets[idx].texels = NULL;
    g_tilesets[idx].tile_flags = NULL;
    t.id = idx + 1;
    return t;
}

void nshvc_tiles_release(nshvc_tiles t)
{
    if (t.id == 0 || t.id > g_num_tilesets) return;
    N64Tileset *ts = &g_tilesets[t.id - 1];
    if (ts->texels || ts->tile_flags) {
        free(ts->texels);
        free(ts->tile_flags);
        ts->texels = NULL;
        ts->tile_flags = NULL;
        ts->ver++;
    }
}

static uint8_t classify_tile(const uint8_t *px)
{
    int any_nz = 0, any_z = 0, any_gt1 = 0;
    for (int i = 0; i < 64; i++) {
        uint8_t v = px[i];
        if (v) {
            any_nz = 1;
            if (v > 1) any_gt1 = 1;
        } else {
            any_z = 1;
        }
    }
    if (!any_nz) return TILE_EMPTY;
    if (!any_gt1) return TILE_SKY_ONLY;
    return any_z ? TILE_MIXED : TILE_OPAQUE;
}

static int g_sprites_dirty = 1;
static uint32_t g_sprite_tiles_mask = 0;
static void patch_baked_tile(uint32_t map_id, uint32_t tx, uint32_t ty, uint16_t word, uint32_t old_ver, uint32_t new_ver);
static void invalidate_baked_slots_for_tiles(uint32_t tiles_id, uint32_t old_ver, uint32_t new_ver, uint32_t first, uint32_t count);

void nshvc_tiles_write(nshvc_tiles t, uint32_t first, const void *data, uint32_t count, nshvc_tile_format f)
{
    if (t.id == 0 || t.id > g_num_tilesets || !data) return;
    N64Tileset *ts = &g_tilesets[t.id - 1];
    if (first >= ts->count) return;
    if (first + count > ts->count) count = ts->count - first;
    if (!ts->texels) {
        ts->texels = memalign(64, (size_t)ts->count * 64);
        if (ts->texels) memset(ts->texels, 0, (size_t)ts->count * 64);
        ts->tile_flags = calloc(ts->count, 1);
        if (!ts->texels || !ts->tile_flags) {
            free(ts->texels); free(ts->tile_flags);
            ts->texels = NULL; ts->tile_flags = NULL;
            return;
        }
    }

    const uint8_t *src = (const uint8_t *)data;
    uint8_t *dst = ts->texels + first * 64;

    if (f == NSHVC_TILES_PACKED || f == NSHVC_TILES_MODE7) {
        if (memcmp(dst, src, count * 64) == 0) return;
        memcpy(dst, src, count * 64);
        for (uint32_t ti = 0; ti < count; ti++)
            ts->tile_flags[first + ti] = classify_tile(dst + ti * 64);
        uint32_t old_ver = ts->ver;
        ts->ver++;
        invalidate_baked_slots_for_tiles(t.id, old_ver, ts->ver, first, count);
        ts->anim_streak = (g_n64_frame_no - ts->last_write_frame <= 4u)
                            ? (uint8_t)(ts->anim_streak < 16 ? ts->anim_streak + 1 : 16) : 1u;
        ts->last_write_frame = g_n64_frame_no;
        if (g_sprite_tiles_mask != 0u && t.id < 32u && (g_sprite_tiles_mask & (1u << t.id)))
            g_sprites_dirty = 1;
        return;
    }

    /* Decode 16-bit planar tiles (2bpp, 4bpp, 8bpp) into 8-bit packed indices */
    uint32_t bpp = ts->bpp;
    uint32_t bpt = bpp * 8; /* bytes per tile: 16, 32, or 64 */
    int changed = 0;
    for (uint32_t ti = 0; ti < count; ti++) {
        const uint8_t *tp = src + ti * bpt;
        uint8_t *out = dst + ti * 64;
        uint8_t tmp[64];
        if (bpp == 2) {
            for (int y = 0; y < 8; y++) {
                uint8_t b0 = tp[y * 2 + 0], b1 = tp[y * 2 + 1];
                uint8_t *tr = &tmp[y * 8];
                for (int x = 0; x < 8; x++) {
                    int bit = 7 - x;
                    tr[x] = (uint8_t)(((b0 >> bit) & 1) | (((b1 >> bit) & 1) << 1));
                }
            }
        } else if (bpp == 4) {
            for (int y = 0; y < 8; y++) {
                uint8_t b0 = tp[y * 2 + 0], b1 = tp[y * 2 + 1];
                uint8_t b2 = tp[16 + y * 2 + 0], b3 = tp[16 + y * 2 + 1];
                uint8_t *tr = &tmp[y * 8];
                for (int x = 0; x < 8; x++) {
                    int bit = 7 - x;
                    tr[x] = (uint8_t)(((b0 >> bit) & 1)        | (((b1 >> bit) & 1) << 1) |
                                      (((b2 >> bit) & 1) << 2) | (((b3 >> bit) & 1) << 3));
                }
            }
        } else if (bpp == 8) {
            for (int y = 0; y < 8; y++) {
                uint8_t b0 = tp[y * 2 + 0], b1 = tp[y * 2 + 1];
                uint8_t b2 = tp[16 + y * 2 + 0], b3 = tp[16 + y * 2 + 1];
                uint8_t b4 = tp[32 + y * 2 + 0], b5 = tp[32 + y * 2 + 1];
                uint8_t b6 = tp[48 + y * 2 + 0], b7 = tp[48 + y * 2 + 1];
                uint8_t *tr = &tmp[y * 8];
                for (int x = 0; x < 8; x++) {
                    int bit = 7 - x;
                    tr[x] = (uint8_t)(((b0 >> bit) & 1)        | (((b1 >> bit) & 1) << 1) |
                                      (((b2 >> bit) & 1) << 2) | (((b3 >> bit) & 1) << 3) |
                                      (((b4 >> bit) & 1) << 4) | (((b5 >> bit) & 1) << 5) |
                                      (((b6 >> bit) & 1) << 6) | (((b7 >> bit) & 1) << 7));
                }
            }
        } else {
            memset(tmp, 0, 64);
        }
        if (memcmp(out, tmp, 64) != 0) {
            memcpy(out, tmp, 64);
            ts->tile_flags[first + ti] = classify_tile(out);
            changed = 1;
        }
    }
    if (changed) {
        uint32_t old_ver = ts->ver;
        ts->ver++;
        invalidate_baked_slots_for_tiles(t.id, old_ver, ts->ver, first, count);
        ts->anim_streak = (g_n64_frame_no - ts->last_write_frame <= 4u)
                            ? (uint8_t)(ts->anim_streak < 16 ? ts->anim_streak + 1 : 16) : 1u;
        ts->last_write_frame = g_n64_frame_no;
        if (g_sprite_tiles_mask != 0u && t.id < 32u && (g_sprite_tiles_mask & (1u << t.id)))
            g_sprites_dirty = 1;
    }
}

nshvc_map nshvc_map_create(uint32_t w, uint32_t h)
{
    nshvc_map m = { 0 };
    if (g_num_maps >= MAX_MAPS) return m;
    uint32_t idx = g_num_maps++;
    g_maps[idx].w = w;
    g_maps[idx].h = h;
    g_maps[idx].entries = NULL;
    m.id = idx + 1;
    return m;
}

void nshvc_map_write(nshvc_map m, uint32_t x, uint32_t y, uint32_t w, uint32_t h, const nshvc_map_entry *e)
{
    if (m.id == 0 || m.id > g_num_maps || !e) return;
    N64Map *mp = &g_maps[m.id - 1];
    if (!mp->entries) {
        mp->entries = calloc((size_t)mp->w * mp->h, sizeof(uint16_t));
        if (!mp->entries) return;
    }
    uint32_t old_ver = mp->ver;
    int changed = 0;
    for (uint32_t row = 0; row < h; row++) {
        uint32_t dy = y + row;
        if (dy >= mp->h) break;
        for (uint32_t col = 0; col < w; col++) {
            uint32_t dx = x + col;
            if (dx >= mp->w) break;
            uint16_t nw = pack_map_entry(e[row * w + col]);
            uint16_t *dst = &mp->entries[dy * mp->w + dx];
            if (*dst == nw) continue;
            *dst = nw;
            if (!changed) { changed = 1; mp->ver++; }
            patch_baked_tile(m.id, dx, dy, nw, old_ver, mp->ver);
        }
    }
}

void nshvc_map_write_base(nshvc_map m, uint32_t x, uint32_t y, uint32_t w, uint32_t h, const uint16_t *words)
{
    if (m.id == 0 || m.id > g_num_maps || !words) return;
    N64Map *mp = &g_maps[m.id - 1];
    if (!mp->entries) {
        mp->entries = calloc((size_t)mp->w * mp->h, sizeof(uint16_t));
        if (!mp->entries) return;
    }
    uint32_t old_ver = mp->ver;
    int changed = 0;
    for (uint32_t row = 0; row < h; row++) {
        uint32_t dy = y + row;
        if (dy >= mp->h) break;
        for (uint32_t col = 0; col < w; col++) {
            uint32_t dx = x + col;
            if (dx >= mp->w) break;
            uint16_t nw = words[row * w + col];
            uint16_t *dst = &mp->entries[dy * mp->w + dx];
            if (*dst == nw) continue;
            *dst = nw;
            if (!changed) { changed = 1; mp->ver++; }
            patch_baked_tile(m.id, dx, dy, nw, old_ver, mp->ver);
        }
    }
}

size_t g_total_img_bytes = 0;

nshvc_image nshvc_image_create(uint32_t w, uint32_t h, nshvc_image_format f)
{
    nshvc_image img = { 0 };
    uint32_t idx = UINT32_MAX;
    for (uint32_t k = 0; k < g_num_images; k++) {
        if (!g_images[k].in_use && g_images[k].data == NULL) {
            idx = k;
            break;
        }
    }
    if (idx == UINT32_MAX) {
        if (g_num_images >= MAX_IMAGES) return img;
        idx = g_num_images++;
    }
    uint32_t stride = (f == NSHVC_IMAGE_INDEXED) ? ((w + 7u) & ~7u) : w;
    g_images[idx].w = w;
    g_images[idx].h = h;
    g_images[idx].stride = stride;
    g_images[idx].fmt = f;
    g_images[idx].in_use = 1;
    g_images[idx].data = NULL;
    g_images[idx].ver++;
    img.id = idx + 1;
    return img;
}

void nshvc_image_write(nshvc_image i, const void *texels)
{
    if (i.id == 0 || i.id > g_num_images || !texels) return;
    N64Image *im = &g_images[i.id - 1];
    if (im->fmt != NSHVC_IMAGE_INDEXED || im->w == 0 || im->h == 0) return;
    size_t sz = (size_t)im->stride * im->h;
    if (!im->data) {
        if (sz > 262144 || g_total_img_bytes + sz > 2200000) return;
        im->data = memalign(64, (sz + 63u) & ~63u);
        if (!im->data) return;
        g_total_img_bytes += sz;
    }
    if (im->stride == im->w) {
        memcpy(im->data, texels, sz);
    } else {
        const uint8_t *src = (const uint8_t *)texels;
        uint32_t pad = im->stride - im->w;
        for (uint32_t y = 0; y < im->h; y++) {
            uint8_t *dst = im->data + (size_t)y * im->stride;
            memcpy(dst, src + (size_t)y * im->w, im->w);
            if (pad) memset(dst + im->w, 0, pad);
        }
    }
    data_cache_hit_writeback(im->data, (sz + 63u) & ~63u);
    im->ver++;
}

void nshvc_image_release_data(nshvc_image i)
{
    if (i.id == 0 || i.id > g_num_images) return;
    N64Image *im = &g_images[i.id - 1];
    if (im->data) {
        size_t sz = (size_t)im->stride * im->h;
        free(im->data);
        im->data = NULL;
        if (g_total_img_bytes >= sz) g_total_img_bytes -= sz;
        else g_total_img_bytes = 0;
        im->ver++;
    }
}

void nshvc_image_destroy(nshvc_image i)
{
    if (i.id == 0 || i.id > g_num_images) return;
    nshvc_image_release_data(i);
    N64Image *im = &g_images[i.id - 1];
    im->in_use = 0;
    im->w = 0;
    im->h = 0;
    im->stride = 0;
}

int nshvc_image_has_data(nshvc_image i)
{
    if (i.id == 0 || i.id > g_num_images) return 0;
    return g_images[i.id - 1].data != NULL;
}

/* ---- layers & sprites -------------------------------------------------------- */

static nshvc_layer g_layers[4];
static uint8_t g_mode = 1;
static uint8_t g_bg3_priority = 0;
static _Alignas(8) nshvc_sprite g_sprites[128];
static uint32_t g_sprite_count = 0;
static uint8_t g_sprites_main = 1;

void nshvc_mode_set(uint8_t mode, uint8_t bg3_priority, uint8_t hires)
{
    (void)hires;
    g_mode = mode;
    g_bg3_priority = bg3_priority;
}

void nshvc_layer_set(uint8_t layer, const nshvc_layer *l)
{
    if (layer < 4 && l)
        g_layers[layer] = *l;
}

void nshvc_mode7_set(const nshvc_mode7 *m) { (void)m; }

void nshvc_sprites_set(const nshvc_sprite *list, uint32_t count, uint32_t fp)
{
    (void)fp;
    if (!list) {
        if (g_sprite_count != 0) { g_sprite_count = 0; g_sprite_tiles_mask = 0; g_sprites_dirty = 1; }
        return;
    }
    if (count > 128) count = 128;
    if (count == g_sprite_count) {
        int same = 1;
        if (count > 0) {
            if ((((uintptr_t)list | (uintptr_t)g_sprites) & 3u) == 0 && (sizeof(nshvc_sprite) & 3u) == 0) {
                const uint32_t *pa = (const uint32_t *)list;
                const uint32_t *pb = (const uint32_t *)g_sprites;
                uint32_t nw = (count * (uint32_t)sizeof(nshvc_sprite)) >> 2;
                for (uint32_t wi = 0; wi < nw; wi++) {
                    if (pa[wi] != pb[wi]) { same = 0; break; }
                }
            } else {
                same = (memcmp(g_sprites, list, count * sizeof(nshvc_sprite)) == 0);
            }
        }
        if (same) return;
    }
    memcpy(g_sprites, list, count * sizeof(nshvc_sprite));
    g_sprite_count = count;
    uint32_t mask = 0;
    for (uint32_t i = 0; i < count; i++) {
        uint32_t tid = g_sprites[i].tiles.id;
        if (tid > 0 && tid < 32u) mask |= (1u << tid);
    }
    g_sprite_tiles_mask = mask;
    g_sprites_dirty = 1;
}

void nshvc_sprites_show(uint8_t m, uint8_t s)
{
    (void)s;
    if (g_sprites_main != m) { g_sprites_main = m; g_sprites_dirty = 1; }
}
static nshvc_blend g_blend;
static nshvc_windows g_windows;

void nshvc_sprites_interlace(uint8_t on) { (void)on; }
void nshvc_windows_set(const nshvc_windows *w)
{
    if (w) g_windows = *w;
    else memset(&g_windows, 0, sizeof(g_windows));
}
void nshvc_blend_set(const nshvc_blend *b)
{
    if (b) g_blend = *b;
    else memset(&g_blend, 0, sizeof(g_blend));
}

/* ---- per-scanline HDMA line state -------------------------------------------- */

typedef struct {
    uint8_t  has_spr_main, spr_main[ORIG_H];
    uint8_t  has_blank,    blank[ORIG_H];
    uint8_t  has_pal1;
    uint16_t pal1[ORIG_H];
    uint8_t  has_main[4],     main_en[4][ORIG_H];
    uint8_t  has_scroll_x[4], has_scroll_y[4];
    int32_t  scroll_x[4][ORIG_H], scroll_y[4][ORIG_H];
    uint8_t  has_win1_l, has_win1_r;
    int32_t  win1_l[ORIG_H], win1_r[ORIG_H];
    uint8_t  has_win_use[5], win_use[5][ORIG_H];
    uint8_t  has_mask_main[5], mask_main[5][ORIG_H];
} N64LineState;

static N64LineState g_lines_cur;
static uint8_t g_prev_spr_vis[ORIG_H];
static int g_spr_vis_init = 0;

uint32_t nshvc_n64_haze_rgba(int horizon_row_base)
{
    int br = g_screen.blank ? 0 : (g_screen.brightness & 15);
    uint16_t c15 = g_raw_bgr15[1];
    if (g_lines_cur.has_pal1) {
        int r = horizon_row_base;
        if (r < 0) r = 0;
        if (r >= ORIG_H) r = ORIG_H - 1;
        c15 = g_lines_cur.pal1[r];
    }
    uint8_t r = (uint8_t)((((c15 >>  0) & 31) * 255 / 31) * br / 15);
    uint8_t g = (uint8_t)((((c15 >>  5) & 31) * 255 / 31) * br / 15);
    uint8_t b = (uint8_t)((((c15 >> 10) & 31) * 255 / 31) * br / 15);
    return ((uint32_t)r << 24) | ((uint32_t)g << 16) | ((uint32_t)b << 8) | 0xFFu;
}

static void lines_reset(void)
{
    g_lines_cur.has_spr_main = 0;
    g_lines_cur.has_blank = 0;
    g_lines_cur.has_pal1 = 0;
    memset(g_lines_cur.has_main, 0, sizeof(g_lines_cur.has_main));
    memset(g_lines_cur.has_scroll_x, 0, sizeof(g_lines_cur.has_scroll_x));
    memset(g_lines_cur.has_scroll_y, 0, sizeof(g_lines_cur.has_scroll_y));
    g_lines_cur.has_win1_l = 0;
    g_lines_cur.has_win1_r = 0;
    memset(g_lines_cur.has_win_use, 0, sizeof(g_lines_cur.has_win_use));
    memset(g_lines_cur.has_mask_main, 0, sizeof(g_lines_cur.has_mask_main));
}

static void lines_copy_active(N64LineState *dst, const N64LineState *src)
{
    dst->has_spr_main = src->has_spr_main;
    if (src->has_spr_main) memcpy(dst->spr_main, src->spr_main, sizeof(dst->spr_main));
    dst->has_blank = src->has_blank;
    if (src->has_blank) memcpy(dst->blank, src->blank, sizeof(dst->blank));
    dst->has_pal1 = src->has_pal1;
    if (src->has_pal1) memcpy(dst->pal1, src->pal1, sizeof(dst->pal1));
    for (int i = 0; i < 4; i++) {
        dst->has_main[i] = src->has_main[i];
        if (src->has_main[i]) memcpy(dst->main_en[i], src->main_en[i], sizeof(dst->main_en[i]));
        dst->has_scroll_x[i] = src->has_scroll_x[i];
        if (src->has_scroll_x[i]) memcpy(dst->scroll_x[i], src->scroll_x[i], sizeof(dst->scroll_x[i]));
        dst->has_scroll_y[i] = src->has_scroll_y[i];
        if (src->has_scroll_y[i]) memcpy(dst->scroll_y[i], src->scroll_y[i], sizeof(dst->scroll_y[i]));
    }
    dst->has_win1_l = src->has_win1_l;
    if (src->has_win1_l) memcpy(dst->win1_l, src->win1_l, sizeof(dst->win1_l));
    dst->has_win1_r = src->has_win1_r;
    if (src->has_win1_r) memcpy(dst->win1_r, src->win1_r, sizeof(dst->win1_r));
    for (int i = 0; i < 5; i++) {
        dst->has_win_use[i] = src->has_win_use[i];
        if (src->has_win_use[i]) memcpy(dst->win_use[i], src->win_use[i], sizeof(dst->win_use[i]));
        dst->has_mask_main[i] = src->has_mask_main[i];
        if (src->has_mask_main[i]) memcpy(dst->mask_main[i], src->mask_main[i], sizeof(dst->mask_main[i]));
    }
}

static void apply_line_range(uint32_t first, uint32_t end, nshvc_line_field f, int32_t val, const int32_t *vals)
{
    if (first >= ORIG_H) return;
    if (end > ORIG_H) end = ORIG_H;
    if (first >= end) return;

    if (f == NSHVC_LINE_SPRITES_MAIN) {
        if (!g_lines_cur.has_spr_main) {
            memset(g_lines_cur.spr_main, g_sprites_main ? 1 : 0, ORIG_H);
            g_lines_cur.has_spr_main = 1;
        }
        for (uint32_t y = first; y < end; y++)
            g_lines_cur.spr_main[y] = (vals ? vals[y - first] : val) ? 1 : 0;
    } else if (f == NSHVC_LINE_BLANK) {
        if (!g_lines_cur.has_blank) {
            memset(g_lines_cur.blank, g_screen.blank ? 1 : 0, ORIG_H);
            g_lines_cur.has_blank = 1;
        }
        for (uint32_t y = first; y < end; y++)
            g_lines_cur.blank[y] = (vals ? vals[y - first] : val) ? 1 : 0;
    } else if (f == (nshvc_line_field)(NSHVC_LINE_PALETTE + 1)) {
        if (!g_lines_cur.has_pal1) {
            for (int y = 0; y < ORIG_H; y++) g_lines_cur.pal1[y] = g_raw_bgr15[1];
            g_lines_cur.has_pal1 = 1;
        }
        for (uint32_t y = first; y < end; y++)
            g_lines_cur.pal1[y] = (uint16_t)(vals ? vals[y - first] : val);
    } else if (f >= NSHVC_LINE_MAIN && f < (nshvc_line_field)(NSHVC_LINE_MAIN + 4)) {
        int l = (int)(f - NSHVC_LINE_MAIN);
        if (!g_lines_cur.has_main[l]) {
            memset(g_lines_cur.main_en[l], g_layers[l].enabled_main ? 1 : 0, ORIG_H);
            g_lines_cur.has_main[l] = 1;
        }
        for (uint32_t y = first; y < end; y++)
            g_lines_cur.main_en[l][y] = (vals ? vals[y - first] : val) ? 1 : 0;
    } else if (f >= NSHVC_LINE_SCROLL_X && f < (nshvc_line_field)(NSHVC_LINE_SCROLL_X + 4)) {
        int l = (int)(f - NSHVC_LINE_SCROLL_X);
        if (!g_lines_cur.has_scroll_x[l]) {
            for (int y = 0; y < ORIG_H; y++) g_lines_cur.scroll_x[l][y] = g_layers[l].scroll_x;
            g_lines_cur.has_scroll_x[l] = 1;
        }
        for (uint32_t y = first; y < end; y++)
            g_lines_cur.scroll_x[l][y] = vals ? vals[y - first] : val;
    } else if (f >= NSHVC_LINE_SCROLL_Y && f < (nshvc_line_field)(NSHVC_LINE_SCROLL_Y + 4)) {
        int l = (int)(f - NSHVC_LINE_SCROLL_Y);
        if (!g_lines_cur.has_scroll_y[l]) {
            for (int y = 0; y < ORIG_H; y++) g_lines_cur.scroll_y[l][y] = g_layers[l].scroll_y;
            g_lines_cur.has_scroll_y[l] = 1;
        }
        for (uint32_t y = first; y < end; y++)
            g_lines_cur.scroll_y[l][y] = vals ? vals[y - first] : val;
    } else if (f == NSHVC_LINE_WIN1_LEFT) {
        if (!g_lines_cur.has_win1_l) {
            for (int y = 0; y < ORIG_H; y++) g_lines_cur.win1_l[y] = g_windows.w[0].left;
            g_lines_cur.has_win1_l = 1;
        }
        for (uint32_t y = first; y < end; y++)
            g_lines_cur.win1_l[y] = vals ? vals[y - first] : val;
    } else if (f == NSHVC_LINE_WIN1_RIGHT) {
        if (!g_lines_cur.has_win1_r) {
            for (int y = 0; y < ORIG_H; y++) g_lines_cur.win1_r[y] = g_windows.w[0].right;
            g_lines_cur.has_win1_r = 1;
        }
        for (uint32_t y = first; y < end; y++)
            g_lines_cur.win1_r[y] = vals ? vals[y - first] : val;
    } else if (f >= NSHVC_LINE_WIN_USE && f < (nshvc_line_field)(NSHVC_LINE_WIN_USE + 5)) {
        int l = (int)(f - NSHVC_LINE_WIN_USE);
        if (!g_lines_cur.has_win_use[l]) {
            memset(g_lines_cur.win_use[l], g_windows.layer_use[l], ORIG_H);
            g_lines_cur.has_win_use[l] = 1;
        }
        for (uint32_t y = first; y < end; y++)
            g_lines_cur.win_use[l][y] = (uint8_t)(vals ? vals[y - first] : val);
    } else if (f >= NSHVC_LINE_MASK_MAIN && f < (nshvc_line_field)(NSHVC_LINE_MASK_MAIN + 5)) {
        int l = (int)(f - NSHVC_LINE_MASK_MAIN);
        if (!g_lines_cur.has_mask_main[l]) {
            memset(g_lines_cur.mask_main[l], g_windows.mask_main[l] ? 1 : 0, ORIG_H);
            g_lines_cur.has_mask_main[l] = 1;
        }
        for (uint32_t y = first; y < end; y++)
            g_lines_cur.mask_main[l][y] = (vals ? vals[y - first] : val) ? 1 : 0;
    }
}

void nshvc_line(uint32_t line, nshvc_line_field f, int32_t val)
{
    apply_line_range(line, ORIG_H, f, val, NULL);
}

void nshvc_line_from(uint32_t line, int32_t col, nshvc_line_field f, int32_t val)
{
    uint32_t s = (col >= 128) ? line + 1 : line;
    apply_line_range(s, ORIG_H, f, val, NULL);
}

void nshvc_lines(uint32_t first, uint32_t count, nshvc_line_field f, const int32_t *vals)
{
    if (!vals || count == 0) return;
    apply_line_range(first, first + count, f, 0, vals);
}

/* ---- 3D draw lists ----------------------------------------------------------- */

#define MAX_DL_CMDS   6144
#define MAX_DL_MESHES 32

enum { CMD_TRI_SHADE = 0, CMD_TRI_TEX = 1, CMD_QUAD_IMG = 2, CMD_TRI_FLAT = 3, CMD_MESH = 4 };

typedef struct {
    uint32_t mesh_id;
    nshvc_view view;
    uint32_t inst_first, inst_count;
    uint8_t cull, front_ccw, depth_keep;
} N64MeshCmd;

typedef struct {
    uint8_t  type;
    uint8_t  depth_keep;
    uint8_t  direct_rgb;
    uint8_t  is_2d;
    uint16_t img_id;
    uint16_t z16[3];
    float    x[3], y[3];
    union {
        struct {
            uint8_t r[3], g[3], b[3], a[3];
        } shade;
        struct {
            uint32_t rgba;
        } flat;
        struct {
            float u[3], v[3], inv_w[3];
            uint16_t s0, t0, s1, t1;
            uint8_t repeat;
        } tex;
        struct {
            float dx, dy, sx, sy;
            int16_t s0, t0, sw, sh;
            uint8_t flip_x, flip_y;
        } quad;
        struct {
            uint16_t mesh_cmd_idx;
        } mesh;
    } u;
} N64DrawCmd;

typedef struct {
    uint32_t width, height;
    uint32_t cmd_count, cmd_cap;
    N64DrawCmd *cmds;
    N64MeshCmd *mesh_cmds;
    uint32_t mesh_cmd_count;
    nshvc_instance *mesh_insts;
    uint32_t mesh_inst_count, mesh_inst_cap;
    nshvc_draw_state cur_state;
    uint8_t depth_own;
    nshvc_depth_order depth_order;
} N64DrawList;

static N64DrawList g_dlists[MAX_DLISTS];
static uint32_t g_num_dlists = 0;

nshvc_shader nshvc_shader_load(const char *name) { (void)name; nshvc_shader s = { 0 }; return s; }

nshvc_draw_list nshvc_draw_list_create(void)
{
    nshvc_draw_list d = { 0 };
    if (g_num_dlists >= MAX_DLISTS) return d;
    uint32_t idx = g_num_dlists++;
    g_dlists[idx].width = ORIG_W;
    g_dlists[idx].height = ORIG_H;
    g_dlists[idx].cmd_count = 0;
    g_dlists[idx].cmd_cap = 0;
    g_dlists[idx].cmds = NULL; /* allocated lazily on first draw */
    memset(&g_dlists[idx].cur_state, 0, sizeof(nshvc_draw_state));
    g_dlists[idx].depth_own = 0;
    g_dlists[idx].depth_order = NSHVC_DEPTH_NEAR_0;
    d.id = idx + 1;
    return d;
}

static int ensure_dlist_cap(N64DrawList *dl, uint32_t need)
{
    if (need <= dl->cmd_cap && dl->cmds)
        return 1;
    if (need > MAX_DL_CMDS)
        return 0;
    uint32_t ncap = dl->cmd_cap ? dl->cmd_cap : 256u;
    while (ncap < need)
        ncap += 256u;
    if (ncap > MAX_DL_CMDS)
        ncap = MAX_DL_CMDS;
    N64DrawCmd *nb = realloc(dl->cmds, ncap * sizeof(N64DrawCmd));
    if (!nb && ncap > need) {
        ncap = need;
        nb = realloc(dl->cmds, ncap * sizeof(N64DrawCmd));
    }
    if (!nb)
        return 0;
    dl->cmds = nb;
    dl->cmd_cap = ncap;
    return 1;
}

static N64DrawCmd *ensure_dlist_cmds(N64DrawList *dl)
{
    if (!ensure_dlist_cap(dl, 1u))
        return NULL;
    return dl->cmds;
}

static inline N64DrawCmd *dl_alloc_cmd(N64DrawList *dl)
{
    if (dl->cmd_count >= dl->cmd_cap && !ensure_dlist_cap(dl, dl->cmd_count + 1u))
        return NULL;
    return &dl->cmds[dl->cmd_count++];
}

void nshvc_draw_list_clear(nshvc_draw_list d, uint32_t w, uint32_t h)
{
    if (d.id == 0 || d.id > g_num_dlists) return;
    N64DrawList *dl = &g_dlists[d.id - 1];
    dl->width = w ? w : ORIG_W;
    dl->height = h ? h : ORIG_H;
    dl->cmd_count = 0;
    dl->mesh_cmd_count = 0;
    dl->mesh_inst_count = 0;
    memset(&dl->cur_state, 0, sizeof(nshvc_draw_state));
}

static uint32_t sample_indexed_colour(const N64Image *im, float u, float v)
{
    if (!im || !im->data || im->fmt != NSHVC_IMAGE_INDEXED || im->w == 0 || im->h == 0)
        return 0;
    int tx = (int)floorf(u) % (int)im->w; if (tx < 0) tx += (int)im->w;
    int ty = (int)floorf(v) % (int)im->h; if (ty < 0) ty += (int)im->h;
    uint8_t idx = im->data[(uint32_t)ty * im->stride + (uint32_t)tx];
    return idx ? g_pal8888[idx] : 0;
}

static uint32_t resolve_vertex_colour(const nshvc_vertex *v, const nshvc_material *m)
{
    if (m && m->image.id > 0 && m->image.id <= g_num_images) {
        const N64Image *im = &g_images[m->image.id - 1];
        if (im->w == 256 && im->h == 1) {
            uint8_t idx = (uint8_t)((int)v->u & 0xFF);
            return g_pal8888[idx];
        }
        if (im->data && im->fmt == NSHVC_IMAGE_INDEXED)
            return sample_indexed_colour(im, v->u, v->v);
    }
    return v->colour;
}

static void unpack_rgba(uint32_t col, uint8_t *r, uint8_t *g, uint8_t *b, uint8_t *a)
{
    uint8_t alpha = (uint8_t)((col >> 24) & 0xFF);
    if (alpha == 0 && (col & 0xFFFFFFu) != 0) alpha = 255;
    *r = (uint8_t)((col >> 16) & 0xFF);
    *g = (uint8_t)((col >>  8) & 0xFF);
    *b = (uint8_t)((col >>  0) & 0xFF);
    *a = alpha;
}

static inline uint16_t map_n64_z16(float z_in, nshvc_depth_order order, float bias)
{
    if (__builtin_expect(order == NSHVC_DEPTH_NEAR_1, 1)) {
        if (z_in >= 0.999f)
            return 0;
        if (z_in <= 1.5e-6f)
            return 32764;
        if (z_in <= 1.0e-5f) {
            int32_t mzi = 32762 - (int32_t)((z_in - 2.0e-6f) * 4500000.0f);
            return (uint16_t)(mzi < 32728 ? 32728 : (mzi > 32762 ? 32762 : mzi));
        }
        float z_base  = N64_Z_BASE_SHARED - bias * 2.0f;
        float z_slope = N64_Z_SLOPE_SHARED + bias * 256.0f;
        int32_t zi = (int32_t)(z_base - z_slope * z_in);
        return (uint16_t)(zi <= 0 ? 0 : (zi >= 32720 ? 32720 : zi));
    } else {
        float zn = z_in;
        if (zn < 0.0f) zn = 0.0f;
        else if (zn > 0.99992f) zn = 0.99992f;
        int32_t zi = (int32_t)(zn * 32767.0f - bias * 2.5f);
        return (uint16_t)(zi <= 0 ? 0 : (zi >= 32764 ? 32764 : zi));
    }
}

static void emit_quad_img(N64DrawList *dl, uint16_t img_id, const N64Image *im,
                          float xl, float yt, float xr, float yb,
                          float ul, float vt, float ur, float vb, float z)
{
    if (!im || !im->data || im->fmt != NSHVC_IMAGE_INDEXED)
        return;
    if (xr < xl) { float t = xl; xl = xr; xr = t; t = ul; ul = ur; ur = t; }
    if (yb < yt) { float t = yt; yt = yb; yb = t; t = vt; vt = vb; vb = t; }

    float dw = xr - xl, dh = yb - yt;
    if (dw <= 0.25f || dh <= 0.25f) return;

    uint8_t fx = (ur < ul) ? 1 : 0;
    uint8_t fy = (vb < vt) ? 1 : 0;
    float su0 = fx ? ur : ul, su1 = fx ? ul : ur;
    float sv0 = fy ? vb : vt, sv1 = fy ? vt : vb;
    if (su1 <= 0.0f || su0 >= (float)im->w || sv1 <= 0.0f || sv0 >= (float)im->h) return;

    if (su0 < 0.0f) {
        float frac = (0.0f - su0) / (su1 - su0);
        if (!fx) xl += dw * frac; else xr -= dw * frac;
        dw = xr - xl; su0 = 0.0f;
    }
    if (su1 > (float)im->w) {
        float frac = ((float)im->w - su0) / (su1 - su0);
        if (!fx) xr = xl + dw * frac; else xl = xr - dw * frac;
        dw = xr - xl; su1 = (float)im->w;
    }
    if (sv0 < 0.0f) {
        float frac = (0.0f - sv0) / (sv1 - sv0);
        if (!fy) yt += dh * frac; else yb -= dh * frac;
        dh = yb - yt; sv0 = 0.0f;
    }
    if (sv1 > (float)im->h) {
        float frac = ((float)im->h - sv0) / (sv1 - sv0);
        if (!fy) yb = yt + dh * frac; else yt = yb - dh * frac;
        dh = yb - yt; sv1 = (float)im->h;
    }

    int s0 = (int)floorf(su0); if (s0 < 0) s0 = 0;
    int t0 = (int)floorf(sv0); if (t0 < 0) t0 = 0;
    int s1 = (int)ceilf(su1 - 1e-3f);  if (s1 > (int)im->w) s1 = (int)im->w;
    int t1 = (int)ceilf(sv1 - 1e-3f);  if (t1 > (int)im->h) t1 = (int)im->h;
    int sw = s1 - s0, sh = t1 - t0;
    if (sw <= 0 || sh <= 0 || dw <= 0.25f || dh <= 0.25f) return;

    N64DrawCmd *cmd = dl_alloc_cmd(dl);
    if (!cmd) return;
    cmd->type = CMD_QUAD_IMG;
    cmd->depth_keep = dl->cur_state.depth_keep;
    cmd->direct_rgb = 0;
    cmd->is_2d = (uint8_t)(dl->depth_order == NSHVC_DEPTH_NEAR_1 && z >= 0.999f);
    cmd->img_id = img_id;
    uint16_t zq = map_n64_z16(z, dl->depth_order, dl->cur_state.depth_bias);
    cmd->z16[0] = cmd->z16[1] = cmd->z16[2] = zq;
    cmd->u.quad.dx = xl;
    cmd->u.quad.dy = yt;
    cmd->u.quad.sx = dw / (float)sw;
    cmd->u.quad.sy = dh / (float)sh;
    cmd->u.quad.s0 = (int16_t)s0;
    cmd->u.quad.t0 = (int16_t)t0;
    cmd->u.quad.sw = (int16_t)sw;
    cmd->u.quad.sh = (int16_t)sh;
    cmd->u.quad.flip_x = fx;
    cmd->u.quad.flip_y = fy;
}

static void emit_shade_tri(N64DrawList *dl, const float x[3], const float y[3], const float z[3], const uint32_t cols[3], uint8_t direct_rgb)
{
    if ((cols[0] | cols[1] | cols[2]) == 0) return;
    if ((x[0] < 0.0f && x[1] < 0.0f && x[2] < 0.0f) || (x[0] >= (float)OUT_W && x[1] >= (float)OUT_W && x[2] >= (float)OUT_W) ||
        (y[0] < 0.0f && y[1] < 0.0f && y[2] < 0.0f) || (y[0] >= (float)OUT_H && y[1] >= (float)OUT_H && y[2] >= (float)OUT_H))
        return;
    N64DrawCmd *cmd = dl_alloc_cmd(dl);
    if (!cmd) return;
    cmd->type = CMD_TRI_SHADE;
    cmd->depth_keep = dl->cur_state.depth_keep;
    cmd->direct_rgb = direct_rgb;
    cmd->is_2d = (uint8_t)(dl->depth_order == NSHVC_DEPTH_NEAR_1 && z[0] >= 0.999f && z[1] >= 0.999f && z[2] >= 0.999f);
    cmd->img_id = 0;
    int any_vis = 0;
    for (int k = 0; k < 3; k++) {
        cmd->x[k] = x[k]; cmd->y[k] = y[k];
        cmd->z16[k] = map_n64_z16(z[k], dl->depth_order, dl->cur_state.depth_bias);
        unpack_rgba(cols[k], &cmd->u.shade.r[k], &cmd->u.shade.g[k], &cmd->u.shade.b[k], &cmd->u.shade.a[k]);
        if (cmd->u.shade.a[k]) any_vis = 1;
    }
    if (!any_vis) dl->cmd_count--;
}

static int tri_culled(const nshvc_draw_state *st, const float x[3], const float y[3])
{
    if (st->cull == NSHVC_CULL_NONE) return 0;
    float cross = (x[1] - x[0]) * (y[2] - y[0]) - (y[1] - y[0]) * (x[2] - x[0]);
    if (cross == 0.0f) return 1;
    int is_front = st->front_ccw ? (cross < 0.0f) : (cross > 0.0f);
    if (st->cull == NSHVC_CULL_BACK) return !is_front;
    if (st->cull == NSHVC_CULL_FRONT) return is_front;
    return 0;
}

static inline void dl_viewport(const N64DrawList *dl, float *sx, float *sy, float *ox, float *oy)
{
    if (g_n64_cfg.aspect_16_9 && dl->width <= ORIG_W) {
        float pw = (float)((OUT_W * 3) / 4);
        *sx = pw / (float)dl->width;
        *sy = (float)OUT_H / (float)dl->height;
        *ox = (float)((OUT_W - ((OUT_W * 3) / 4)) / 2);
        *oy = 0.0f;
        return;
    }
    *sx = (float)OUT_W / (float)dl->width;
    *sy = (float)OUT_H / (float)dl->height;
    *ox = (float)OUT_OFF_X;
    *oy = (float)OUT_OFF_Y;
}

static inline int fast_floor_i(float x)
{
    if (__builtin_expect(x >= -32768.0f && x <= 32768.0f, 1)) {
        int i = (int)x;
        return (x < (float)i) ? (i - 1) : i;
    }
    return (int)floorf(x);
}

static inline int fast_ceil_i(float x)
{
    if (__builtin_expect(x >= -32768.0f && x <= 32768.0f, 1)) {
        int i = (int)x;
        return (x > (float)i) ? (i + 1) : i;
    }
    return (int)ceilf(x);
}

static inline uint16_t map_tex_z16_fast(float z_in, int is_near1, float db_tex, float z_base, float z_slope)
{
    if (__builtin_expect(is_near1 && z_in > 1.0e-5f && z_in < 0.999f, 1)) {
        int32_t zi = (int32_t)(z_base - z_slope * z_in);
        return (uint16_t)(zi <= 0 ? 0 : (zi >= 32720 ? 32720 : zi));
    }
    return map_n64_z16(z_in, is_near1 ? NSHVC_DEPTH_NEAR_1 : NSHVC_DEPTH_NEAR_0, db_tex);
}

void nshvc_draw_tris(nshvc_draw_list d, const nshvc_vertex *v, uint32_t count, const nshvc_material *m)
{
    if (d.id == 0 || d.id > g_num_dlists || !v) return;
#ifdef N64_MICRO_PROF
    uint32_t _dt0; __asm__ volatile("mfc0 %0, $9" : "=r"(_dt0));
#endif
    N64DrawList *dl = &g_dlists[d.id - 1];
    if (!ensure_dlist_cmds(dl)) return;
    {
        uint32_t want_cmds = dl->cmd_count + (count / 3u);
        if (want_cmds > MAX_DL_CMDS) want_cmds = MAX_DL_CMDS;
        ensure_dlist_cap(dl, want_cmds);
    }
    float sx, sy, ox, oy;
    dl_viewport(dl, &sx, &sy, &ox, &oy);

    const N64Image *im = NULL;
    uint16_t img_id = 0;
    if (m && m->image.id > 0 && m->image.id <= g_num_images) {
        img_id = (uint16_t)m->image.id;
        im = &g_images[img_id - 1];
    }

    const float fw = (float)OUT_W, fh = (float)OUT_H;
    const uint8_t cull = dl->cur_state.cull;
    const uint8_t front_ccw = dl->cur_state.front_ccw;
    const uint8_t dk = dl->cur_state.depth_keep;
    const float db = dl->cur_state.depth_bias;
    const int is_near1 = (dl->depth_order == NSHVC_DEPTH_NEAR_1);
    const int identity = (dl->width == (uint32_t)OUT_W && dl->height == (uint32_t)OUT_H && ox == 0.0f && oy == 0.0f);

    if (!im || (im->w == 256 && im->h == 1)) {
        const int is_pal = (im != NULL);
        const float z_base  = is_near1 ? (N64_Z_BASE_SHARED - db * 5.0f) : (-db * 2.5f);
        const float z_slope = is_near1 ? (N64_Z_SLOPE_SHARED + db * 1024.0f) : (-32767.0f);
        const int32_t zmax = is_near1 ? 32720 : 32764;
        for (uint32_t i = 0; i + 2 < count; i += 3) {
            uint32_t c0, c1, c2;
            int is_flat = 0;
            if (!is_pal) {
                c0 = v[i].colour; c1 = v[i + 1].colour; c2 = v[i + 2].colour;
                if ((c0 | c1 | c2) == 0) continue;
                is_flat = (c0 == c1 && c1 == c2);
            } else {
                float u0 = v[i].u, u1 = v[i + 1].u, u2 = v[i + 2].u;
                if (u0 == u1 && u1 == u2) {
                    c0 = c1 = c2 = g_pal8888[(uint8_t)(int)u0];
                    if (c0 == 0) continue;
                    is_flat = 1;
                } else {
                    c0 = g_pal8888[(uint8_t)(int)u0];
                    c1 = g_pal8888[(uint8_t)(int)u1];
                    c2 = g_pal8888[(uint8_t)(int)u2];
                    if ((c0 | c1 | c2) == 0) continue;
                    is_flat = (c0 == c1 && c1 == c2);
                }
            }
            float rx0 = v[i + 0].x, ry0 = v[i + 0].y;
            float rx1 = v[i + 1].x, ry1 = v[i + 1].y;
            float rx2 = v[i + 2].x, ry2 = v[i + 2].y;
            if ((rx0 == rx1 && rx1 == rx2) || (ry0 == ry1 && ry1 == ry2)) continue;
            if (cull != NSHVC_CULL_NONE) {
                float cross = (rx1 - rx0) * (ry2 - ry0) - (ry1 - ry0) * (rx2 - rx0);
                if (cross == 0.0f) continue;
                int is_front = front_ccw ? (cross < 0.0f) : (cross > 0.0f);
                if (cull == NSHVC_CULL_BACK ? !is_front : (cull == NSHVC_CULL_FRONT ? is_front : 0)) continue;
            }
            float x0, y0, x1, y1, x2, y2;
            if (identity) {
                x0 = rx0; y0 = ry0;
                x1 = rx1; y1 = ry1;
                x2 = rx2; y2 = ry2;
            } else {
                x0 = rx0 * sx + ox; y0 = ry0 * sy + oy;
                x1 = rx1 * sx + ox; y1 = ry1 * sy + oy;
                x2 = rx2 * sx + ox; y2 = ry2 * sy + oy;
            }
            if ((x0 < 0.0f && x1 < 0.0f && x2 < 0.0f) || (x0 >= fw && x1 >= fw && x2 >= fw) ||
                (y0 < 0.0f && y1 < 0.0f && y2 < 0.0f) || (y0 >= fh && y1 >= fh && y2 >= fh))
                continue;
            if (is_flat) {
                uint8_t a = (uint8_t)((c0 >> 24) & 0xFF);
                if (a == 0) a = 255;
                N64DrawCmd *cmd = dl_alloc_cmd(dl);
                if (!cmd) break;
                cmd->type = CMD_TRI_FLAT;
                cmd->depth_keep = dk;
                cmd->direct_rgb = (uint8_t)(!is_pal);
                float vz0 = v[i].z, vz1 = v[i + 1].z, vz2 = v[i + 2].z;
                cmd->is_2d = (uint8_t)(is_near1 && vz0 >= 0.999f && vz1 >= 0.999f && vz2 >= 0.999f);
                cmd->img_id = 0;
                cmd->x[0] = x0; cmd->x[1] = x1; cmd->x[2] = x2;
                cmd->y[0] = y0; cmd->y[1] = y1; cmd->y[2] = y2;
                if (__builtin_expect(is_near1 && (vz0 <= 1.0e-5f || vz1 <= 1.0e-5f || vz2 <= 1.0e-5f), 0)) {
                    cmd->z16[0] = map_n64_z16(vz0, NSHVC_DEPTH_NEAR_1, db);
                    cmd->z16[1] = map_n64_z16(vz1, NSHVC_DEPTH_NEAR_1, db);
                    cmd->z16[2] = map_n64_z16(vz2, NSHVC_DEPTH_NEAR_1, db);
                } else {
                    int32_t zi0 = (int32_t)(z_base - z_slope * vz0);
                    int32_t zi1 = (int32_t)(z_base - z_slope * vz1);
                    int32_t zi2 = (int32_t)(z_base - z_slope * vz2);
                    cmd->z16[0] = (uint16_t)(zi0 <= 0 ? 0 : (zi0 >= zmax ? zmax : zi0));
                    cmd->z16[1] = (uint16_t)(zi1 <= 0 ? 0 : (zi1 >= zmax ? zmax : zi1));
                    cmd->z16[2] = (uint16_t)(zi2 <= 0 ? 0 : (zi2 >= zmax ? zmax : zi2));
                }
                cmd->u.flat.rgba = ((c0 & 0xFFFFFFu) << 8) | (uint32_t)a;
            } else {
                float px[3] = { x0, x1, x2 }, py[3] = { y0, y1, y2 };
                float pz[3] = { v[i].z, v[i + 1].z, v[i + 2].z };
                uint32_t cols[3] = { c0, c1, c2 };
                emit_shade_tri(dl, px, py, pz, cols, (uint8_t)(!is_pal));
            }
        }
#ifdef N64_MICRO_PROF
        { extern uint32_t g_p_dt_t; uint32_t _dt1; __asm__ volatile("mfc0 %0, $9" : "=r"(_dt1)); g_p_dt_t += (_dt1 - _dt0); }
#endif
        return;
    }

    if (im->data && im->fmt == NSHVC_IMAGE_INDEXED) {
        const float db_tex = db + 0.5f;
        const float z_base_tex = is_near1 ? (N64_Z_BASE_SHARED - db_tex * 2.0f) : (-db_tex * 2.5f);
        const float z_slope_tex = is_near1 ? (N64_Z_SLOPE_SHARED + db_tex * 256.0f) : 32767.0f;
        const int is_pow2 = (im->w >= 8 && im->h >= 8 &&
                             (im->w & (im->w - 1)) == 0 && (im->h & (im->h - 1)) == 0);
        const int small_pow2 = (is_pow2 && im->w * im->h <= 2048);
        const float im_w_f = (float)im->w, im_h_f = (float)im->h;
        const float inv_im_w = 1.0f / im_w_f, inv_im_h = 1.0f / im_h_f;
        const int im_w_i = (int)im->w, im_h_i = (int)im->h;

        uint32_t i = 0;
        while (i + 2 < count) {
            if (dl->cmd_count >= MAX_DL_CMDS)
                break;
            /* Detect axis-aligned 6-vertex quads used by race_video boxes and 3D billboards */
            if (i + 5 < count &&
                v[i + 0].y == v[i + 1].y && v[i + 1].x == v[i + 2].x &&
                v[i + 3].x == v[i + 0].x && v[i + 3].y == v[i + 0].y &&
                v[i + 4].x == v[i + 2].x && v[i + 4].y == v[i + 2].y &&
                v[i + 5].x == v[i + 0].x && v[i + 5].y == v[i + 2].y &&
                v[i + 0].v == v[i + 1].v && v[i + 1].u == v[i + 2].u &&
                v[i + 5].u == v[i + 0].u && v[i + 5].v == v[i + 2].v) {
                emit_quad_img(dl, img_id, im,
                              v[i + 0].x * sx + ox, v[i + 0].y * sy + oy,
                              v[i + 2].x * sx + ox, v[i + 2].y * sy + oy,
                              v[i + 0].u, v[i + 0].v, v[i + 2].u, v[i + 2].v, v[i + 0].z);
                i += 6;
                continue;
            }

            float rx0 = v[i + 0].x, ry0 = v[i + 0].y;
            float rx1 = v[i + 1].x, ry1 = v[i + 1].y;
            float rx2 = v[i + 2].x, ry2 = v[i + 2].y;
            if (cull != NSHVC_CULL_NONE) {
                float cross = (rx1 - rx0) * (ry2 - ry0) - (ry1 - ry0) * (rx2 - rx0);
                if (cross == 0.0f) { i += 3; continue; }
                int is_front = front_ccw ? (cross < 0.0f) : (cross > 0.0f);
                if (cull == NSHVC_CULL_BACK ? !is_front : (cull == NSHVC_CULL_FRONT ? is_front : 0)) {
                    i += 3;
                    continue;
                }
            }
            float px0, py0, px1, py1, px2, py2;
            if (identity) {
                px0 = rx0; py0 = ry0;
                px1 = rx1; py1 = ry1;
                px2 = rx2; py2 = ry2;
            } else {
                px0 = rx0 * sx + ox; py0 = ry0 * sy + oy;
                px1 = rx1 * sx + ox; py1 = ry1 * sy + oy;
                px2 = rx2 * sx + ox; py2 = ry2 * sy + oy;
            }
            if ((px0 < 0.0f && px1 < 0.0f && px2 < 0.0f) || (px0 >= fw && px1 >= fw && px2 >= fw) ||
                (py0 < 0.0f && py1 < 0.0f && py2 < 0.0f) || (py0 >= fh && py1 >= fh && py2 >= fh)) {
                i += 3;
                continue;
            }

            float pz0 = v[i + 0].z, pz1 = v[i + 1].z, pz2 = v[i + 2].z;
            float pu0 = v[i + 0].u, pu1 = v[i + 1].u, pu2 = v[i + 2].u;
            float pv0 = v[i + 0].v, pv1 = v[i + 1].v, pv2 = v[i + 2].v;
            float pinvw0, pinvw1, pinvw2;
            if (__builtin_expect(v[i + 0].w <= 0.001f || v[i + 1].w <= 0.001f || v[i + 2].w <= 0.001f, 1)) {
                pinvw0 = pinvw1 = pinvw2 = 1.0f;
            } else {
                pinvw0 = 1.0f / v[i + 0].w;
                pinvw1 = 1.0f / v[i + 1].w;
                pinvw2 = 1.0f / v[i + 2].w;
            }
            float umin = pu0 < pu1 ? (pu0 < pu2 ? pu0 : pu2) : (pu1 < pu2 ? pu1 : pu2);
            float umax = pu0 > pu1 ? (pu0 > pu2 ? pu0 : pu2) : (pu1 > pu2 ? pu1 : pu2);
            float vmin = pv0 < pv1 ? (pv0 < pv2 ? pv0 : pv2) : (pv1 < pv2 ? pv1 : pv2);
            float vmax = pv0 > pv1 ? (pv0 > pv2 ? pv0 : pv2) : (pv1 > pv2 ? pv1 : pv2);

            if (small_pow2 &&
                (umin < 0.0f || umax > im_w_f || vmin < 0.0f || vmax > im_h_f)) {
                /* Compact power-of-2 sheet (e.g. 32x32 / 64x32) fits in 2 KB CI8 TMEM:
                 * tile with REPEAT_INFINITE instead of clamping repeating track/wall UVs. */
                float u_base = (float)fast_floor_i(umin * inv_im_w) * im_w_f;
                float v_base = (float)fast_floor_i(vmin * inv_im_h) * im_h_f;
                if ((umax - u_base) < 1020.0f && (vmax - v_base) < 1020.0f) {
                    N64DrawCmd *cmd = dl_alloc_cmd(dl);
                    if (!cmd) break;
                    cmd->type = CMD_TRI_TEX;
                    cmd->depth_keep = dk;
                    cmd->direct_rgb = 0;
                    cmd->is_2d = (uint8_t)(is_near1 && pz0 >= 0.999f && pz1 >= 0.999f && pz2 >= 0.999f);
                    cmd->img_id = img_id;
                    cmd->x[0] = px0; cmd->x[1] = px1; cmd->x[2] = px2;
                    cmd->y[0] = py0; cmd->y[1] = py1; cmd->y[2] = py2;
                    cmd->z16[0] = map_tex_z16_fast(pz0, is_near1, db_tex, z_base_tex, z_slope_tex);
                    cmd->z16[1] = map_tex_z16_fast(pz1, is_near1, db_tex, z_base_tex, z_slope_tex);
                    cmd->z16[2] = map_tex_z16_fast(pz2, is_near1, db_tex, z_base_tex, z_slope_tex);
                    cmd->u.tex.u[0] = pu0 - u_base; cmd->u.tex.u[1] = pu1 - u_base; cmd->u.tex.u[2] = pu2 - u_base;
                    cmd->u.tex.v[0] = pv0 - v_base; cmd->u.tex.v[1] = pv1 - v_base; cmd->u.tex.v[2] = pv2 - v_base;
                    cmd->u.tex.inv_w[0] = pinvw0; cmd->u.tex.inv_w[1] = pinvw1; cmd->u.tex.inv_w[2] = pinvw2;
                    cmd->u.tex.s0 = 0; cmd->u.tex.t0 = 0;
                    cmd->u.tex.s1 = (uint16_t)im_w_i; cmd->u.tex.t1 = (uint16_t)im_h_i;
                    cmd->u.tex.repeat = 1;
                    i += 3;
                    continue;
                }
            }
            if (is_pow2) {
                if ((umin < 0.0f || umax > im_w_f) && (umax - umin) <= im_w_f) {
                    float u_wrap = (float)fast_floor_i(umin * inv_im_w) * im_w_f;
                    if ((umax - u_wrap) <= im_w_f) {
                        pu0 -= u_wrap; pu1 -= u_wrap; pu2 -= u_wrap;
                        umin -= u_wrap; umax -= u_wrap;
                    }
                }
                if ((vmin < 0.0f || vmax > im_h_f) && (vmax - vmin) <= im_h_f) {
                    float v_wrap = (float)fast_floor_i(vmin * inv_im_h) * im_h_f;
                    if ((vmax - v_wrap) <= im_h_f) {
                        pv0 -= v_wrap; pv1 -= v_wrap; pv2 -= v_wrap;
                        vmin -= v_wrap; vmax -= v_wrap;
                    }
                }
            }
            float cmin_u = umin < 0.0f ? 0.0f : umin;
            float cmax_u = umax > im_w_f ? im_w_f : umax;
            float cmin_v = vmin < 0.0f ? 0.0f : vmin;
            float cmax_v = vmax > im_h_f ? im_h_f : vmax;
            int s0 = fast_floor_i(cmin_u) & ~7;
            if (s0 < 0) s0 = 0;
            int t0 = fast_floor_i(cmin_v);
            if (t0 < 0) t0 = 0;
            int s1 = (fast_ceil_i(cmax_u) + 7) & ~7;
            if (s1 > im_w_i) s1 = im_w_i;
            if (s1 <= s0) s1 = (s0 < im_w_i) ? s0 + 1 : im_w_i;
            int t1 = fast_ceil_i(cmax_v);
            if (t1 > im_h_i) t1 = im_h_i;
            if (t1 <= t0) t1 = (t0 < im_h_i) ? t0 + 1 : im_h_i;

            int w_box = s1 - s0, h_box = t1 - t0;
            if (w_box == 128 && h_box == 17) {
                /* 128x16 strips (e.g. 0xE1 checkpoint spinner) straddling one extra row fit 2 KB TMEM */
                if ((cmax_v - (float)(t1 - 1)) <= ((float)(t0 + 1) - cmin_v))
                    t1 = t0 + 16;
                else
                    t0 = t1 - 16;
                h_box = 16;
            }
            int row_bytes = (w_box + 7) & ~7;
            if (is_pow2 && im_w_i == 128 && im_h_i >= 32 &&
                (umin < 0.0f || umax > 128.0f) && (umax - (float)fast_floor_i(umin * (1.0f / 128.0f)) * 128.0f) < 1020.0f &&
                (t0 >> 4) == ((t1 - 1) >> 4)) {
                int band_t0 = t0 & ~15;
                N64DrawCmd *cmd = dl_alloc_cmd(dl);
                if (!cmd) break;
                cmd->type = CMD_TRI_TEX;
                cmd->depth_keep = dk;
                cmd->direct_rgb = 0;
                cmd->is_2d = (uint8_t)(is_near1 && pz0 >= 0.999f && pz1 >= 0.999f && pz2 >= 0.999f);
                cmd->img_id = img_id;
                float u_base = (float)fast_floor_i(umin * (1.0f / 128.0f)) * 128.0f;
                float f_bt0 = (float)band_t0, v_hi = (float)(band_t0 + 16) - 0.01f;
                float vk0 = pv0 < f_bt0 ? f_bt0 : (pv0 > v_hi ? v_hi : pv0);
                float vk1 = pv1 < f_bt0 ? f_bt0 : (pv1 > v_hi ? v_hi : pv1);
                float vk2 = pv2 < f_bt0 ? f_bt0 : (pv2 > v_hi ? v_hi : pv2);
                cmd->x[0] = px0; cmd->x[1] = px1; cmd->x[2] = px2;
                cmd->y[0] = py0; cmd->y[1] = py1; cmd->y[2] = py2;
                cmd->z16[0] = map_tex_z16_fast(pz0, is_near1, db_tex, z_base_tex, z_slope_tex);
                cmd->z16[1] = map_tex_z16_fast(pz1, is_near1, db_tex, z_base_tex, z_slope_tex);
                cmd->z16[2] = map_tex_z16_fast(pz2, is_near1, db_tex, z_base_tex, z_slope_tex);
                cmd->u.tex.u[0] = pu0 - u_base; cmd->u.tex.u[1] = pu1 - u_base; cmd->u.tex.u[2] = pu2 - u_base;
                cmd->u.tex.v[0] = vk0 - f_bt0;  cmd->u.tex.v[1] = vk1 - f_bt0;  cmd->u.tex.v[2] = vk2 - f_bt0;
                cmd->u.tex.inv_w[0] = pinvw0; cmd->u.tex.inv_w[1] = pinvw1; cmd->u.tex.inv_w[2] = pinvw2;
                cmd->u.tex.s0 = 0; cmd->u.tex.t0 = (uint16_t)band_t0;
                cmd->u.tex.s1 = 128; cmd->u.tex.t1 = (uint16_t)(band_t0 + 16);
                cmd->u.tex.repeat = 1;
            } else if (w_box > 0 && h_box > 0 && w_box <= 256 && h_box <= 256 && row_bytes * h_box <= 2048) {
                N64DrawCmd *cmd = dl_alloc_cmd(dl);
                if (!cmd) break;
                cmd->type = CMD_TRI_TEX;
                cmd->depth_keep = dk;
                cmd->direct_rgb = 0;
                cmd->is_2d = (uint8_t)(is_near1 && pz0 >= 0.999f && pz1 >= 0.999f && pz2 >= 0.999f);
                cmd->img_id = img_id;
                float fs0 = (float)s0, ft0 = (float)t0;
                float u_hi = (float)s1 - 0.01f, v_hi = (float)t1 - 0.01f;
                if (u_hi < fs0) u_hi = fs0;
                if (v_hi < ft0) v_hi = ft0;
                cmd->x[0] = px0; cmd->x[1] = px1; cmd->x[2] = px2;
                cmd->y[0] = py0; cmd->y[1] = py1; cmd->y[2] = py2;
                cmd->z16[0] = map_tex_z16_fast(pz0, is_near1, db_tex, z_base_tex, z_slope_tex);
                cmd->z16[1] = map_tex_z16_fast(pz1, is_near1, db_tex, z_base_tex, z_slope_tex);
                cmd->z16[2] = map_tex_z16_fast(pz2, is_near1, db_tex, z_base_tex, z_slope_tex);
                cmd->u.tex.u[0] = pu0 < fs0 ? fs0 : (pu0 > u_hi ? u_hi : pu0);
                cmd->u.tex.u[1] = pu1 < fs0 ? fs0 : (pu1 > u_hi ? u_hi : pu1);
                cmd->u.tex.u[2] = pu2 < fs0 ? fs0 : (pu2 > u_hi ? u_hi : pu2);
                cmd->u.tex.v[0] = pv0 < ft0 ? ft0 : (pv0 > v_hi ? v_hi : pv0);
                cmd->u.tex.v[1] = pv1 < ft0 ? ft0 : (pv1 > v_hi ? v_hi : pv1);
                cmd->u.tex.v[2] = pv2 < ft0 ? ft0 : (pv2 > v_hi ? v_hi : pv2);
                cmd->u.tex.inv_w[0] = pinvw0; cmd->u.tex.inv_w[1] = pinvw1; cmd->u.tex.inv_w[2] = pinvw2;
                cmd->u.tex.s0 = (uint16_t)s0; cmd->u.tex.t0 = (uint16_t)t0;
                cmd->u.tex.s1 = (uint16_t)s1; cmd->u.tex.t1 = (uint16_t)t1;
                cmd->u.tex.repeat = 0;
            } else if (im_w_i >= 64 && im_h_i >= 32) {
                /* Wide/repeating 16-bit texture (e.g. stadium crowd stands, tunnel banners) exceeds
                 * 2 KB CI8 TMEM: upload a power-of-2 64x32 repeating tile with hardware REPEAT_INFINITE
                 * instead of degrading into a 3-corner Gouraud streak! */
                int rs0 = s0 & ~63;
                int rt0 = t0 & ~31;
                if (rs0 > im_w_i - 64) rs0 = im_w_i - 64;
                if (rt0 > im_h_i - 32) rt0 = im_h_i - 32;
                if (rs0 < 0) rs0 = 0;
                if (rt0 < 0) rt0 = 0;
                N64DrawCmd *cmd = dl_alloc_cmd(dl);
                if (!cmd) break;
                cmd->type = CMD_TRI_TEX;
                cmd->depth_keep = dk;
                cmd->direct_rgb = 0;
                cmd->is_2d = (uint8_t)(is_near1 && pz0 >= 0.999f && pz1 >= 0.999f && pz2 >= 0.999f);
                cmd->img_id = img_id;
                float u_base = (float)fast_floor_i(umin * (1.0f / 64.0f)) * 64.0f;
                float v_base = (float)fast_floor_i(vmin * (1.0f / 32.0f)) * 32.0f;
                cmd->x[0] = px0; cmd->x[1] = px1; cmd->x[2] = px2;
                cmd->y[0] = py0; cmd->y[1] = py1; cmd->y[2] = py2;
                cmd->z16[0] = map_tex_z16_fast(pz0, is_near1, db_tex, z_base_tex, z_slope_tex);
                cmd->z16[1] = map_tex_z16_fast(pz1, is_near1, db_tex, z_base_tex, z_slope_tex);
                cmd->z16[2] = map_tex_z16_fast(pz2, is_near1, db_tex, z_base_tex, z_slope_tex);
                cmd->u.tex.u[0] = pu0 - u_base; cmd->u.tex.u[1] = pu1 - u_base; cmd->u.tex.u[2] = pu2 - u_base;
                cmd->u.tex.v[0] = pv0 - v_base; cmd->u.tex.v[1] = pv1 - v_base; cmd->u.tex.v[2] = pv2 - v_base;
                cmd->u.tex.inv_w[0] = pinvw0; cmd->u.tex.inv_w[1] = pinvw1; cmd->u.tex.inv_w[2] = pinvw2;
                cmd->u.tex.s0 = (uint16_t)rs0; cmd->u.tex.t0 = (uint16_t)rt0;
                cmd->u.tex.s1 = (uint16_t)(rs0 + 64); cmd->u.tex.t1 = (uint16_t)(rt0 + 32);
                cmd->u.tex.repeat = 1;
            } else {
                float px[3] = { px0, px1, px2 }, py[3] = { py0, py1, py2 }, pz[3] = { pz0, pz1, pz2 };
                uint32_t cols[3];
                cols[0] = sample_indexed_colour(im, pu0, pv0);
                cols[1] = sample_indexed_colour(im, pu1, pv1);
                cols[2] = sample_indexed_colour(im, pu2, pv2);
                if ((cols[0] | cols[1] | cols[2]) == 0) {
                    uint32_t cc = sample_indexed_colour(im, (pu0 + pu1 + pu2) * (1.0f / 3.0f),
                                                        (pv0 + pv1 + pv2) * (1.0f / 3.0f));
                    cols[0] = cols[1] = cols[2] = cc;
                }
                emit_shade_tri(dl, px, py, pz, cols, 0);
            }
            i += 3;
        }
    }
#ifdef N64_MICRO_PROF
    { extern uint32_t g_p_dt_t; uint32_t _dt1; __asm__ volatile("mfc0 %0, $9" : "=r"(_dt1)); g_p_dt_t += (_dt1 - _dt0); }
#endif
}

void nshvc_draw_lines(nshvc_draw_list d, const nshvc_vertex *v, uint32_t count, const nshvc_material *m)
{
    if (d.id == 0 || d.id > g_num_dlists || !v) return;
    N64DrawList *dl = &g_dlists[d.id - 1];
    if (!ensure_dlist_cmds(dl)) return;
    float sx, sy, vox, voy;
    dl_viewport(dl, &sx, &sy, &vox, &voy);

    float prev_bias = dl->cur_state.depth_bias;
    dl->cur_state.depth_bias = prev_bias + 2.0f;
    for (uint32_t i = 0; i + 1 < count && dl->cmd_count + 2 <= MAX_DL_CMDS; i += 2) {
        float x0 = v[i].x * sx + vox, y0 = v[i].y * sy + voy;
        float x1 = v[i + 1].x * sx + vox, y1 = v[i + 1].y * sy + voy;
        uint32_t col = resolve_vertex_colour(&v[i], m);
        uint8_t r, g, b, a;
        unpack_rgba(col, &r, &g, &b, &a);
        if (a == 0) continue;
        float dx = x1 - x0, dy = y1 - y0;
        float ox = (fabsf(dx) >= fabsf(dy)) ? 0.0f : 1.0f;
        float oy = (fabsf(dx) >= fabsf(dy)) ? 1.0f : 0.0f;
        float px[4] = { x0 - ox, x1 - ox, x1 + ox, x0 + ox };
        float py[4] = { y0 - oy, y1 - oy, y1 + oy, y0 + oy };
        float pz[4] = { v[i].z, v[i + 1].z, v[i + 1].z, v[i].z };
        int idx[2][3] = { { 0, 1, 2 }, { 0, 2, 3 } };
        for (int tri = 0; tri < 2; tri++) {
            float tx[3] = { px[idx[tri][0]], px[idx[tri][1]], px[idx[tri][2]] };
            float ty[3] = { py[idx[tri][0]], py[idx[tri][1]], py[idx[tri][2]] };
            float tz[3] = { pz[idx[tri][0]], pz[idx[tri][1]], pz[idx[tri][2]] };
            uint32_t cols[3] = { col, col, col };
            emit_shade_tri(dl, tx, ty, tz, cols, (uint8_t)(!(m && m->image.id > 0 && m->image.id <= g_num_images)));
        }
    }
    dl->cur_state.depth_bias = prev_bias;
}

void nshvc_draw_image(nshvc_draw_list d, nshvc_image i, const nshvc_rect *to, const nshvc_material *m)
{
    (void)m;
    if (d.id == 0 || d.id > g_num_dlists || i.id == 0 || i.id > g_num_images || !to) return;
    N64DrawList *dl = &g_dlists[d.id - 1];
    N64Image *im = &g_images[i.id - 1];
    if (!im->data || im->fmt != NSHVC_IMAGE_INDEXED || !ensure_dlist_cmds(dl)) return;
    float sx, sy, ox, oy;
    dl_viewport(dl, &sx, &sy, &ox, &oy);
    float nearest_z = (dl->depth_order == NSHVC_DEPTH_NEAR_1) ? 1.0f : 0.0f;
    emit_quad_img(dl, (uint16_t)i.id, im,
                  to->x0 * sx + ox, to->y0 * sy + oy,
                  to->x1 * sx + ox, to->y1 * sy + oy,
                  0.0f, 0.0f, (float)im->w, (float)im->h, nearest_z);
}
void nshvc_draw_rule(nshvc_draw_list d, nshvc_fill_rule r) { (void)d; (void)r; }
void nshvc_draw_samples(nshvc_draw_list d, uint32_t s) { (void)d; (void)s; }
void nshvc_draw_state_set(nshvc_draw_list d, const nshvc_draw_state *s)
{
    if (d.id == 0 || d.id > g_num_dlists) return;
    N64DrawList *dl = &g_dlists[d.id - 1];
    if (s) dl->cur_state = *s;
    else memset(&dl->cur_state, 0, sizeof(nshvc_draw_state));
}
void nshvc_draw_depth_own(nshvc_draw_list d, uint32_t on)
{
    if (d.id > 0 && d.id <= g_num_dlists) g_dlists[d.id - 1].depth_own = on ? 1 : 0;
}
void nshvc_draw_depth_order(nshvc_draw_list d, nshvc_depth_order order)
{
    if (d.id > 0 && d.id <= g_num_dlists) g_dlists[d.id - 1].depth_order = order;
}

void nshvc_draw_mesh(nshvc_draw_list d, nshvc_mesh m, const nshvc_view *v, const nshvc_instance *inst, uint32_t count, const nshvc_material *mat)
{
    (void)mat;
    if (d.id == 0 || d.id > g_num_dlists || m.id == 0 || !v || !inst || count == 0)
        return;
    N64DrawList *dl = &g_dlists[d.id - 1];
    if (!ensure_dlist_cmds(dl)) return;
    if (!ensure_dlist_cap(dl, dl->cmd_count + 1u) || dl->mesh_cmd_count >= MAX_DL_MESHES)
        return;
    if (!dl->mesh_cmds) {
        dl->mesh_cmds = malloc(MAX_DL_MESHES * sizeof(N64MeshCmd));
        if (!dl->mesh_cmds) return;
    }
    if (dl->mesh_inst_count + count > dl->mesh_inst_cap) {
        uint32_t ncap = dl->mesh_inst_cap ? dl->mesh_inst_cap : 128;
        while (ncap < dl->mesh_inst_count + count) ncap *= 2;
        nshvc_instance *nb = realloc(dl->mesh_insts, ncap * sizeof(nshvc_instance));
        if (!nb) return;
        dl->mesh_insts = nb;
        dl->mesh_inst_cap = ncap;
    }
    uint32_t m_idx = dl->mesh_cmd_count++;
    N64MeshCmd *mc = &dl->mesh_cmds[m_idx];
    mc->mesh_id = m.id;
    mc->view = *v;
    mc->inst_first = dl->mesh_inst_count;
    mc->inst_count = count;
    mc->cull = dl->cur_state.cull;
    mc->front_ccw = dl->cur_state.front_ccw;
    mc->depth_keep = dl->cur_state.depth_keep;
    memcpy(dl->mesh_insts + dl->mesh_inst_count, inst, count * sizeof(nshvc_instance));
    dl->mesh_inst_count += count;

    N64DrawCmd *cmd = dl_alloc_cmd(dl);
    if (!cmd) return;
    cmd->type = CMD_MESH;
    cmd->u.mesh.mesh_cmd_idx = (uint16_t)m_idx;
}

/* ---- Hardware FMT_CI8 2D tilemap cache + sprite compositor ---------------- */

#define MAX_BAKE_SLOTS 8
#define BAKE_POOL_MAX  (g_out_h >= 480 ? (192u * 1024u) : (320u * 1024u))

typedef struct {
    uint32_t tiles_id;
    uint32_t map_id;
    uint32_t tiles_ver;
    uint32_t map_ver;
    uint32_t last_use;
    uint16_t min_tile, max_tile;
    uint8_t  pal_off;
    uint8_t  prio_filter; /* 0 = all tiles, 1 = prio 0 only, 2 = prio 1 only */
    uint8_t  is_viewport;
    uint8_t  is_band;
    uint8_t  allow_idx1;
    uint8_t  is_empty;
    uint8_t  vp_fallback;
    uint8_t  is_periodic;
    uint8_t  has_hole;
    uint8_t  hole_is_prio;
    int16_t  hole_x0, hole_y0, hole_x1, hole_y1;
    uint16_t periodic_pat[16];
    int32_t  vp_sx, vp_sy, vp_w;
    int32_t  full_w, full_h;
    int32_t  band_y0, band_h;
    uint64_t row_mask;
    uint32_t w, h;
    size_t   bytes;
    uint8_t *buf;
    surface_t surf;
} N64BakedLayer;

static N64BakedLayer g_bake_slots[MAX_BAKE_SLOTS];

static void invalidate_baked_slots_for_tiles(uint32_t tiles_id, uint32_t old_ver, uint32_t new_ver, uint32_t first, uint32_t count)
{
    if (count == 0) return;
    uint32_t end = first + count;
    for (int i = 0; i < MAX_BAKE_SLOTS; i++) {
        N64BakedLayer *s = &g_bake_slots[i];
        if (!s->buf || s->is_empty || s->tiles_id != tiles_id || s->tiles_ver != old_ver)
            continue;
        if (s->min_tile <= s->max_tile && (end <= (uint32_t)s->min_tile || first > (uint32_t)s->max_tile))
            s->tiles_ver = new_ver;
    }
}
#define MAX_BAND_CACHE 4
typedef struct {
    uint8_t  valid;
    uint8_t  brc;
    uint8_t  pal_off;
    uint8_t  prio_filter;
    uint8_t  allow_idx1;
    uint32_t tiles_id;
    uint32_t tiles_ver;
    uint32_t map_id;
    uint32_t map_ver;
    uint32_t last_use;
    int32_t  r0, r1;
    int32_t  band_cols;
    uint64_t row_mask;
} N64BandCache;
static N64BandCache g_band_cache[MAX_BAND_CACHE];
static uint32_t g_band_cache_tick = 1;
static uint32_t g_bake_tick = 1;
static uint32_t g_bake_frame_tick = 0;
size_t g_bake_pool_bytes = 0;
static uint32_t g_dbg_rebake_cnt = 0;
static uint32_t g_dbg_miss_why = 0;
static uint32_t g_dbg_miss_sz = 0;

static inline int tile_entry_is_blank(const N64Tileset *ts, uint16_t word, uint8_t pal_off,
                                      int pal_stride, uint8_t prio_filter, int allow_idx1)
{
    if (prio_filter == 1 && (word & 0x2000u) != 0) return 1;
    if (prio_filter == 2 && (word & 0x2000u) == 0) return 1;
    uint16_t tile = word & 0x3FFu;
    if (tile >= ts->count || ts->tile_flags[tile] == TILE_EMPTY) return 1;
    if (allow_idx1 && ts->tile_flags[tile] == TILE_SKY_ONLY) {
        int pal_base = (pal_off + (((word >> 10) & 7u) * pal_stride)) & 0xFF;
        if (pal_base == 0) return 1;
    }
    return 0;
}

static void patch_baked_tile(uint32_t map_id, uint32_t tx, uint32_t ty, uint16_t word, uint32_t old_ver, uint32_t new_ver)
{
    for (int s = 0; s < MAX_BAKE_SLOTS; s++) {
        N64BakedLayer *slot = &g_bake_slots[s];
        if (!slot->buf || slot->is_viewport || slot->is_periodic || slot->map_id != map_id)
            continue;
        if (slot->map_ver != old_ver && slot->map_ver != new_ver)
            continue;
        if (slot->tiles_id == 0 || slot->tiles_id > g_num_tilesets)
            continue;
        const N64Tileset *ts = &g_tilesets[slot->tiles_id - 1];
        if (!ts->texels || slot->tiles_ver != ts->ver)
            continue;

        int pal_stride = (ts->bpp == 2) ? 4 : (ts->bpp == 4 ? 16 : 0);
        int is_blank = tile_entry_is_blank(ts, word, slot->pal_off, pal_stride, slot->prio_filter, slot->allow_idx1);
        int py0 = slot->is_band ? ((int)ty * 8 - slot->band_y0) : ((int)ty * 8);
        if (slot->is_band && (py0 < 0 || py0 + 8 > slot->band_h)) {
            if (is_blank) {
                slot->map_ver = new_ver;
            } else {
                uint32_t inv = new_ver ^ 0x80000000u;
                if (inv == old_ver) inv ^= 1u;
                slot->map_ver = inv;
            }
            continue;
        }

        slot->map_ver = new_ver;
        int W = (int)slot->w;
        if (is_blank) {
            for (int py = 0; py < 8; py++) {
                uint8_t *drow = slot->buf + (py0 + py) * W + (int)tx * 8;
                memset(drow, 0, 8);
                data_cache_hit_writeback((void *)(((uintptr_t)drow) & ~15u), 32);
            }
        } else {
            if (ty < 64u)
                slot->row_mask |= (1ULL << ty);
            uint16_t tile = word & 0x3FFu;
            if (tile < slot->min_tile) slot->min_tile = tile;
            if (tile > slot->max_tile) slot->max_tile = tile;
            uint8_t palette = (word >> 10) & 7u;
            uint8_t hflip = (word >> 14) & 1u;
            uint8_t vflip = (word >> 15) & 1u;
            const uint8_t *tpx = ts->texels + (uint32_t)tile * 64;
            int pal_base = (slot->pal_off + palette * pal_stride) & 0xFF;
            for (int py = 0; py < 8; py++) {
                int fy = vflip ? (7 - py) : py;
                const uint8_t *srow = tpx + fy * 8;
                uint8_t *drow = slot->buf + (py0 + py) * W + (int)tx * 8;
                if (pal_base == 0 && !hflip) {
                    ((uint32_t *)drow)[0] = ((const uint32_t *)srow)[0];
                    ((uint32_t *)drow)[1] = ((const uint32_t *)srow)[1];
                } else {
                    for (int px = 0; px < 8; px++) {
                        uint8_t cidx = srow[hflip ? (7 - px) : px];
                        drow[px] = (uint8_t)((pal_base + cidx) & -(cidx != 0));
                    }
                }
                data_cache_hit_writeback((void *)(((uintptr_t)drow) & ~15u), 32);
            }
        }
    }
}

static void free_bake_slot(N64BakedLayer *slot)
{
    if (slot->buf) {
        free(slot->buf);
        g_bake_pool_bytes -= slot->bytes;
    }
    memset(slot, 0, sizeof(*slot));
}

static void trim_stale_bake_slots(uint32_t max_age)
{
    for (int i = 0; i < MAX_BAKE_SLOTS; i++) {
        N64BakedLayer *s = &g_bake_slots[i];
        if ((s->buf || s->is_empty) && (uint32_t)(g_bake_tick - s->last_use) > max_age)
            free_bake_slot(s);
    }
}

void nshvc_n64_release_bake_slots(void)
{
    int any_buf = 0, any = 0;
    for (int i = 0; i < MAX_BAKE_SLOTS; i++) {
        if (g_bake_slots[i].buf) { any_buf = 1; any = 1; }
        else if (g_bake_slots[i].is_empty) { any = 1; }
    }
    if (!any) return;
    if (any_buf)
        rspq_wait();
    for (int i = 0; i < MAX_BAKE_SLOTS; i++) {
        if (g_bake_slots[i].buf || g_bake_slots[i].is_empty)
            free_bake_slot(&g_bake_slots[i]);
    }
}

/* ---- cached FMT_CI4 HUD & Tour Banner overlay (zero rdp_block CPU-RDP stall) - */

#define OV_BAN_W      320
#define OV_BAN_H      8
#define OV_BAN_STRIDE (OV_BAN_W / 2)
#define OV_PERF_W     304
#define OV_PERF_H     60
#define OV_PERF_STRIDE (OV_PERF_W / 2)

__attribute__((aligned(16))) static uint16_t g_ov_tlut[16];
static int g_ov_tlut_init = 0;

static uint8_t *g_ov_ban_buf[3]  = { NULL, NULL, NULL };
static char     g_ov_ban_str[96] = { 0 };
static int      g_ov_ban_cur     = 0;
static int      g_ov_ban_w_al    = 16;

static uint8_t *g_ov_perf_buf[3] = { NULL, NULL, NULL };
static uint32_t g_ov_perf_rev    = 0;
static int      g_ov_perf_mode   = -1;
static int      g_ov_perf_cur    = 0;
static int      g_ov_perf_w_al   = 16;
static int      g_ov_perf_h_used = 10;
static int      g_ov_perf_box_w  = 120;

static void ov_tlut_init(void)
{
    if (g_ov_tlut_init) return;
    memset(g_ov_tlut, 0, sizeof(g_ov_tlut));
    g_ov_tlut[1] = color_to_packed16(RGBA32(245, 248, 255, 255)) | 1u; /* white */
    g_ov_tlut[2] = color_to_packed16(RGBA32(255, 220,  64, 255)) | 1u; /* gold */
    g_ov_tlut[3] = color_to_packed16(RGBA32( 96, 252, 136, 255)) | 1u; /* green */
    g_ov_tlut[4] = color_to_packed16(RGBA32( 96, 232, 255, 255)) | 1u; /* cyan */
    g_ov_tlut[5] = color_to_packed16(RGBA32(255, 110,  96, 255)) | 1u; /* red-orange */
    g_ov_tlut[6] = color_to_packed16(RGBA32(  0,   0,   0, 255)) | 1u; /* shadow */
    data_cache_hit_writeback(g_ov_tlut, sizeof(g_ov_tlut));
    g_ov_tlut_init = 1;
}

static void ov_free_caches(void)
{
    for (int i = 0; i < 3; i++) {
        if (g_ov_ban_buf[i])  { free(g_ov_ban_buf[i]);  g_ov_ban_buf[i]  = NULL; }
        if (g_ov_perf_buf[i]) { free(g_ov_perf_buf[i]); g_ov_perf_buf[i] = NULL; }
    }
    g_ov_ban_str[0]  = '\0';
    g_ov_ban_cur     = 0;
    g_ov_ban_w_al    = 16;
    g_ov_perf_rev    = 0;
    g_ov_perf_mode   = -1;
    g_ov_perf_cur    = 0;
    g_ov_perf_w_al   = 16;
    g_ov_perf_h_used = 10;
    g_ov_perf_box_w  = 120;
}

static surface_t ov_prepare_banner(const char *str)
{
    ov_tlut_init();
    if (!g_ov_ban_buf[g_ov_ban_cur] || strcmp(str, g_ov_ban_str) != 0) {
        int next = g_ov_ban_buf[g_ov_ban_cur] ? ((g_ov_ban_cur + 1) % 3) : g_ov_ban_cur;
        if (!g_ov_ban_buf[next]) {
            g_ov_ban_buf[next] = memalign(64, OV_BAN_H * OV_BAN_STRIDE);
            if (!g_ov_ban_buf[next]) return (surface_t){ 0 };
        }
        uint8_t *buf = g_ov_ban_buf[next];
        memset(buf, 0, OV_BAN_H * OV_BAN_STRIDE);
        ov_ci4_draw_str(buf, OV_BAN_STRIDE, OV_BAN_W, OV_BAN_H, 0, 0, str, 1, 6);
        int len = (int)strlen(str);
        int raw_w = len * 6 + 1;
        if (raw_w > OV_BAN_W) raw_w = OV_BAN_W;
        int w_al = (raw_w + 15) & ~15;
        if (w_al < 16) w_al = 16;
        if (w_al > OV_BAN_W) w_al = OV_BAN_W;
        data_cache_hit_writeback(buf, OV_BAN_H * OV_BAN_STRIDE);
        g_ov_ban_cur  = next;
        g_ov_ban_w_al = w_al;
        snprintf(g_ov_ban_str, sizeof(g_ov_ban_str), "%s", str);
    }
    return surface_make(g_ov_ban_buf[g_ov_ban_cur], FMT_CI4, OV_BAN_W, OV_BAN_H, OV_BAN_STRIDE);
}

void nshvc_n64_release_transient_ram(void)
{
    rspq_wait();
    ov_free_caches();
    memset(g_band_cache, 0, sizeof(g_band_cache));
    for (int i = 0; i < MAX_BAKE_SLOTS; i++) {
        if (g_bake_slots[i].buf || g_bake_slots[i].is_empty)
            free_bake_slot(&g_bake_slots[i]);
    }
    for (uint32_t i = 0; i < g_num_dlists; i++) {
        N64DrawList *dl = &g_dlists[i];
        if (dl->cmds) {
            free(dl->cmds);
            dl->cmds = NULL;
        }
        dl->cmd_cap = 0;
        if (dl->mesh_cmds) {
            free(dl->mesh_cmds);
            dl->mesh_cmds = NULL;
        }
        if (dl->mesh_insts) {
            free(dl->mesh_insts);
            dl->mesh_insts = NULL;
            dl->mesh_inst_cap = 0;
        }
        dl->cmd_count = 0;
        dl->mesh_cmd_count = 0;
        dl->mesh_inst_count = 0;
    }
}

static int evict_oldest_bake_slot(N64BakedLayer *keep)
{
    int victim = -1;
    uint32_t best_use = 0xFFFFFFFFu;
    for (int i = 0; i < MAX_BAKE_SLOTS; i++) {
        if (&g_bake_slots[i] == keep || !g_bake_slots[i].buf) continue;
        if (g_bake_frame_tick != 0 && g_bake_slots[i].last_use >= g_bake_frame_tick) continue;
        if (g_bake_slots[i].last_use < best_use) {
            best_use = g_bake_slots[i].last_use;
            victim = i;
        }
    }
    if (victim >= 0) {
        free_bake_slot(&g_bake_slots[victim]);
        return 1;
    }
    return 0;
}

static uint8_t get_map_prio_mask(N64Map *mp)
{
    if (!mp || !mp->entries) return 0;
    if (mp->prio_ver == mp->ver) return mp->prio_mask;
    uint8_t mask = 0;
    uint32_t n = mp->w * mp->h;
    for (uint32_t i = 0; i < n; i++) {
        uint16_t w = mp->entries[i];
        if (w == 0) continue;
        mask |= (w & 0x2000u) ? 2u : 1u;
        if (mask == 3u) break;
    }
    mp->prio_mask = mask;
    mp->prio_ver = mp->ver;
    return mask;
}

static void bake_full_tilemap_ci8(uint8_t *dst, const N64Tileset *ts, const N64Map *mp,
                                  uint8_t pal_off, uint8_t prio_filter,
                                  uint16_t *out_min_t, uint16_t *out_max_t)
{
    int mw = (int)mp->w, mh = (int)mp->h;
    int W = mw * 8, H = mh * 8;
    int pal_stride = (ts->bpp == 2) ? 4 : (ts->bpp == 4 ? 16 : 0);
    uint16_t min_t = 0xFFFFu, max_t = 0;

    memset(dst, 0, (size_t)W * H);
    if (!ts->texels || !mp->entries) {
        if (out_min_t) *out_min_t = 0;
        if (out_max_t) *out_max_t = 0x3FFu;
        data_cache_hit_writeback(dst, (size_t)W * H);
        return;
    }
    for (int ty = 0; ty < mh; ty++) {
        const uint16_t *mrow = mp->entries + ty * mw;
        for (int tx = 0; tx < mw; tx++) {
            uint16_t word = mrow[tx];
            if (prio_filter == 1 && (word & 0x2000u) != 0) continue;
            if (prio_filter == 2 && (word & 0x2000u) == 0) continue;
            uint16_t tile = word & 0x3FFu;
            if (tile < min_t) min_t = tile;
            if (tile > max_t) max_t = tile;
            if (tile >= ts->count) continue;
            if (ts->tile_flags[tile] == TILE_EMPTY) continue;
            uint8_t palette = (word >> 10) & 7u;
            uint8_t hflip = (word >> 14) & 1u;
            uint8_t vflip = (word >> 15) & 1u;
            const uint8_t *tpx = ts->texels + (uint32_t)tile * 64;
            int pal_base = (pal_off + palette * pal_stride) & 0xFF;

            for (int py = 0; py < 8; py++) {
                int fy = vflip ? (7 - py) : py;
                const uint8_t *srow = tpx + fy * 8;
                uint8_t *drow = dst + (ty * 8 + py) * W + tx * 8;
                if (pal_base == 0 && !hflip) {
                    ((uint32_t *)drow)[0] = ((const uint32_t *)srow)[0];
                    ((uint32_t *)drow)[1] = ((const uint32_t *)srow)[1];
                } else if (!hflip) {
                    for (int px = 0; px < 8; px++) {
                        uint8_t cidx = srow[px];
                        drow[px] = (uint8_t)((pal_base + cidx) & -(cidx != 0));
                    }
                } else {
                    for (int px = 0; px < 8; px++) {
                        uint8_t cidx = srow[7 - px];
                        drow[px] = (uint8_t)((pal_base + cidx) & -(cidx != 0));
                    }
                }
            }
        }
    }
    if (out_min_t) *out_min_t = min_t;
    if (out_max_t) *out_max_t = max_t;
    data_cache_hit_writeback(dst, (size_t)W * H);
}

static int bake_viewport_tilemap_ci8(uint8_t *dst, const N64Tileset *ts, const N64Map *mp,
                                     uint8_t pal_off, uint8_t prio_filter, int sx0, int sy0, int vp_w,
                                     uint16_t *out_min_t, uint16_t *out_max_t)
{
    int mw = (int)mp->w, mh = (int)mp->h;
    int mw_pow2 = (mw & (mw - 1)) == 0;
    int mh_pow2 = (mh & (mh - 1)) == 0;
    int pal_stride = (ts->bpp == 2) ? 4 : (ts->bpp == 4 ? 16 : 0);
    uint16_t min_t = 0xFFFFu, max_t = 0;
    int cleared = 0, drawn = 0;

    if (!ts->texels || !mp->entries) {
        if (out_min_t) *out_min_t = 0;
        if (out_max_t) *out_max_t = 0x3FFu;
        return 0;
    }
    for (int ty_scr = -1; ty_scr <= (ORIG_H >> 3); ty_scr++) {
        int y_base = ty_scr * 8 - (sy0 & 7);
        int y_start = (y_base < 0) ? -y_base : 0;
        int y_end = (y_base + 8 > ORIG_H) ? (ORIG_H - y_base) : 8;
        if (y_start >= y_end) continue;
        int ty_raw = (sy0 >> 3) + ty_scr;
        int ty = mh_pow2 ? (ty_raw & (mh - 1)) : ((ty_raw % mh + mh) % mh);
        const uint16_t *mrow = mp->entries + ty * mw;

        for (int tx_scr = -1; tx_scr <= (vp_w >> 3); tx_scr++) {
            int x_base = tx_scr * 8 - (sx0 & 7);
            int x_start = (x_base < 0) ? -x_base : 0;
            int x_end = (x_base + 8 > vp_w) ? (vp_w - x_base) : 8;
            if (x_start >= x_end) continue;
            int tx_raw = (sx0 >> 3) + tx_scr;
            int tx = mw_pow2 ? (tx_raw & (mw - 1)) : ((tx_raw % mw + mw) % mw);

            uint16_t word = mrow[tx];
            if (prio_filter == 1 && (word & 0x2000u) != 0) continue;
            if (prio_filter == 2 && (word & 0x2000u) == 0) continue;
            uint16_t tile = word & 0x3FFu;
            if (tile < min_t) min_t = tile;
            if (tile > max_t) max_t = tile;
            if (tile >= ts->count || ts->tile_flags[tile] == TILE_EMPTY) continue;

            if (!cleared) {
                memset(dst, 0, (size_t)vp_w * ORIG_H);
                cleared = 1;
            }
            drawn++;

            uint8_t palette = (word >> 10) & 7u;
            uint8_t hflip = (word >> 14) & 1u;
            uint8_t vflip = (word >> 15) & 1u;
            const uint8_t *tpx = ts->texels + (uint32_t)tile * 64;
            int pal_base = (pal_off + palette * pal_stride) & 0xFF;

            if (pal_base == 0 && !hflip && !vflip && y_start == 0 && y_end == 8 && x_start == 0 && x_end == 8) {
                uint8_t *drow = dst + y_base * vp_w + x_base;
                uintptr_t d_al = ((uintptr_t)drow) & 7u;
                if (d_al == 0) {
                    const uint64_t *s64 = (const uint64_t *)tpx;
                    for (int py = 0; py < 8; py++) {
                        *(uint64_t *)drow = s64[py];
                        drow += vp_w;
                    }
                } else if ((d_al & 3u) == 0) {
                    const uint32_t *s32 = (const uint32_t *)tpx;
                    for (int py = 0; py < 8; py++) {
                        ((uint32_t *)drow)[0] = s32[0];
                        ((uint32_t *)drow)[1] = s32[1];
                        s32 += 2;
                        drow += vp_w;
                    }
                } else if ((d_al & 1u) == 0) {
                    const uint16_t *s16 = (const uint16_t *)tpx;
                    for (int py = 0; py < 8; py++) {
                        uint16_t *d16 = (uint16_t *)drow;
                        d16[0] = s16[0]; d16[1] = s16[1]; d16[2] = s16[2]; d16[3] = s16[3];
                        s16 += 4;
                        drow += vp_w;
                    }
                } else {
                    const uint8_t *s8 = tpx;
                    for (int py = 0; py < 8; py++) {
                        drow[0] = s8[0]; drow[1] = s8[1]; drow[2] = s8[2]; drow[3] = s8[3];
                        drow[4] = s8[4]; drow[5] = s8[5]; drow[6] = s8[6]; drow[7] = s8[7];
                        s8 += 8;
                        drow += vp_w;
                    }
                }
                continue;
            }

            for (int py = y_start; py < y_end; py++) {
                int fy = vflip ? (7 - py) : py;
                const uint8_t *srow = tpx + fy * 8;
                uint8_t *drow = dst + (y_base + py) * vp_w + x_base;
                if (pal_base == 0 && !hflip && x_start == 0 && x_end == 8) {
                    uintptr_t d_al = ((uintptr_t)drow) & 7u;
                    if (d_al == 0) {
                        *(uint64_t *)drow = *(const uint64_t *)srow;
                    } else if ((d_al & 3u) == 0) {
                        ((uint32_t *)drow)[0] = ((const uint32_t *)srow)[0];
                        ((uint32_t *)drow)[1] = ((const uint32_t *)srow)[1];
                    } else if ((d_al & 1u) == 0) {
                        uint16_t *d16 = (uint16_t *)drow;
                        const uint16_t *s16 = (const uint16_t *)srow;
                        d16[0] = s16[0]; d16[1] = s16[1]; d16[2] = s16[2]; d16[3] = s16[3];
                    } else {
                        drow[0] = srow[0]; drow[1] = srow[1]; drow[2] = srow[2]; drow[3] = srow[3];
                        drow[4] = srow[4]; drow[5] = srow[5]; drow[6] = srow[6]; drow[7] = srow[7];
                    }
                } else {
                    for (int px = x_start; px < x_end; px++) {
                        uint8_t cidx = srow[hflip ? (7 - px) : px];
                        if (cidx) drow[px] = (uint8_t)((pal_base + cidx) & 0xFF);
                    }
                }
            }
        }
    }
    if (out_min_t) *out_min_t = min_t;
    if (out_max_t) *out_max_t = max_t;
    if (drawn)
        data_cache_hit_writeback(dst, (size_t)vp_w * ORIG_H);
    return drawn;
}

static int find_tilemap_band(uint32_t tiles_id, const N64Tileset *ts, uint32_t map_id, const N64Map *mp,
                             uint8_t pal_off, uint8_t prio_filter, int allow_idx1_pad,
                             int *out_r0, int *out_r1, int *out_cols, uint64_t *out_row_mask)
{
    int mw = (int)mp->w, mh = (int)mp->h;
    if (mw <= 0 || mh <= 0) {
        if (out_row_mask) *out_row_mask = 0;
        return 2;
    }

    int oldest_idx = 0;
    uint32_t oldest_use = 0xFFFFFFFFu;
    for (int i = 0; i < MAX_BAND_CACHE; i++) {
        N64BandCache *e = &g_band_cache[i];
        if (e->valid && e->tiles_id == tiles_id && e->tiles_ver == ts->ver &&
            e->map_id == map_id && e->map_ver == mp->ver &&
            e->pal_off == pal_off && e->prio_filter == prio_filter &&
            e->allow_idx1 == (uint8_t)allow_idx1_pad) {
            e->last_use = ++g_band_cache_tick;
            if (out_row_mask) *out_row_mask = e->row_mask;
            if (e->brc == 1) {
                *out_r0 = e->r0;
                *out_r1 = e->r1;
                if (out_cols) *out_cols = e->band_cols;
            }
            return e->brc;
        }
        if (!e->valid) {
            oldest_idx = i;
            oldest_use = 0;
        } else if (oldest_use != 0 && e->last_use < oldest_use) {
            oldest_use = e->last_use;
            oldest_idx = i;
        }
    }

    int pal_stride = (ts->bpp == 2) ? 4 : (ts->bpp == 4 ? 16 : 0);

    uint64_t mask = 0;
    int r0 = mh, r1 = -1;
    int have_blank_word = 0;
    uint16_t blank_word = 0;
    for (int ty = 0; ty < mh; ty++) {
        const uint16_t *mrow = mp->entries + ty * mw;
        for (int tx = 0; tx < mw; tx++) {
            uint16_t w = mrow[tx];
            if (have_blank_word && w == blank_word)
                continue;
            if (tile_entry_is_blank(ts, w, pal_off, pal_stride, prio_filter, allow_idx1_pad)) {
                if (!have_blank_word) {
                    blank_word = w;
                    have_blank_word = 1;
                }
                continue;
            }
            if (ty < r0) r0 = ty;
            if (ty > r1) r1 = ty;
            if (ty < 64) mask |= (1ULL << ty);
            break;
        }
    }
    uint64_t final_mask = (mh <= 64) ? mask : ~0ULL;
    if (out_row_mask) *out_row_mask = final_mask;

    int brc;
    int band_cols = mw;
    if (r0 > r1) {
        brc = 2;
    } else {
        static const int k_periods[] = { 8, 16, 32, 64 };
        for (size_t pi = 0; pi < sizeof(k_periods) / sizeof(k_periods[0]); pi++) {
            int p = k_periods[pi];
            if (p >= mw || (mw % p) != 0) continue;
            int ok = 1;
            for (int ty = r0; ty <= r1 && ok; ty++) {
                const uint16_t *mrow = mp->entries + ty * mw;
                for (int tx = p; tx < mw; tx++) {
                    if (mrow[tx] != mrow[tx - p]) { ok = 0; break; }
                }
            }
            if (ok) { band_cols = p; break; }
        }
        size_t band_bytes = (size_t)(band_cols * 8) * (size_t)((r1 - r0 + 1) * 8);
        if (band_bytes > 262144u) {
            brc = 0;
        } else {
            *out_r0 = r0;
            *out_r1 = r1;
            if (out_cols) *out_cols = band_cols;
            brc = 1;
        }
    }

    N64BandCache *dst = &g_band_cache[oldest_idx];
    dst->valid = 1;
    dst->brc = (uint8_t)brc;
    dst->pal_off = pal_off;
    dst->prio_filter = prio_filter;
    dst->allow_idx1 = (uint8_t)allow_idx1_pad;
    dst->tiles_id = tiles_id;
    dst->tiles_ver = ts->ver;
    dst->map_id = map_id;
    dst->map_ver = mp->ver;
    dst->last_use = ++g_band_cache_tick;
    dst->r0 = r0;
    dst->r1 = r1;
    dst->band_cols = band_cols;
    dst->row_mask = final_mask;
    return brc;
}

static void bake_band_tilemap_ci8(uint8_t *dst, const N64Tileset *ts, const N64Map *mp,
                                  uint8_t pal_off, uint8_t prio_filter, int allow_idx1_pad, int r0, int r1, int band_cols,
                                  uint16_t *out_min_t, uint16_t *out_max_t)
{
    int mw = (int)mp->w, mh = (int)mp->h;
    if (band_cols <= 0 || band_cols > mw) band_cols = mw;
    int W = band_cols * 8, H = (r1 - r0 + 1) * 8;
    int pal_stride = (ts->bpp == 2) ? 4 : (ts->bpp == 4 ? 16 : 0);
    uint16_t min_t = 0xFFFFu, max_t = 0;

    memset(dst, 0, (size_t)W * H);
    if (!ts->texels || !mp->entries) {
        if (out_min_t) *out_min_t = 0;
        if (out_max_t) *out_max_t = 0x3FFu;
        data_cache_hit_writeback(dst, (size_t)W * H);
        return;
    }
    for (int ty = 0; ty < mh; ty++) {
        const uint16_t *mrow = mp->entries + ty * mw;
        if (ty < r0 || ty > r1) {
            for (int tx = 0; tx < mw; tx++) {
                uint16_t word = mrow[tx];
                if (prio_filter == 1 && (word & 0x2000u) != 0) continue;
                if (prio_filter == 2 && (word & 0x2000u) == 0) continue;
                uint16_t tile = word & 0x3FFu;
                if (tile < min_t) min_t = tile;
                if (tile > max_t) max_t = tile;
            }
            continue;
        }
        int dy_tile = (ty - r0) * 8;
        for (int tx = 0; tx < band_cols; tx++) {
            uint16_t word = mrow[tx];
            if (!(prio_filter == 1 && (word & 0x2000u) != 0) &&
                !(prio_filter == 2 && (word & 0x2000u) == 0)) {
                uint16_t mt = word & 0x3FFu;
                if (mt < min_t) min_t = mt;
                if (mt > max_t) max_t = mt;
            }
            if (tile_entry_is_blank(ts, word, pal_off, pal_stride, prio_filter, allow_idx1_pad))
                continue;
            uint16_t tile = word & 0x3FFu;
            uint8_t palette = (word >> 10) & 7u;
            uint8_t hflip = (word >> 14) & 1u;
            uint8_t vflip = (word >> 15) & 1u;
            const uint8_t *tpx = ts->texels + (uint32_t)tile * 64;
            int pal_base = (pal_off + palette * pal_stride) & 0xFF;

            for (int py = 0; py < 8; py++) {
                int fy = vflip ? (7 - py) : py;
                const uint8_t *srow = tpx + fy * 8;
                uint8_t *drow = dst + (dy_tile + py) * W + tx * 8;
                if (pal_base == 0 && !hflip) {
                    ((uint32_t *)drow)[0] = ((const uint32_t *)srow)[0];
                    ((uint32_t *)drow)[1] = ((const uint32_t *)srow)[1];
                } else if (!hflip) {
                    for (int px = 0; px < 8; px++) {
                        uint8_t cidx = srow[px];
                        drow[px] = (uint8_t)((pal_base + cidx) & -(cidx != 0));
                    }
                } else {
                    for (int px = 0; px < 8; px++) {
                        uint8_t cidx = srow[7 - px];
                        drow[px] = (uint8_t)((pal_base + cidx) & -(cidx != 0));
                    }
                }
            }
        }
    }
    if (out_min_t) *out_min_t = min_t;
    if (out_max_t) *out_max_t = max_t;
    data_cache_hit_writeback(dst, (size_t)W * H);
}

static int detect_viewport_periodic_4x4(const N64Tileset *ts, const N64Map *mp,
                                        uint8_t pal_off, uint8_t prio_filter, int allow_idx1,
                                        int sx0, int sy0, int vp_w,
                                        uint16_t out_pat[16], int *out_has_hole,
                                        uint8_t *out_hole_is_prio,
                                        int16_t *out_hx0, int16_t *out_hy0,
                                        int16_t *out_hx1, int16_t *out_hy1,
                                        uint16_t *out_min_t, uint16_t *out_max_t)
{
    int mw = (int)mp->w, mh = (int)mp->h;
    if (mw < 4 || mh < 4 || (mw & 3) != 0 || (mh & 3) != 0 || !ts->texels || !mp->entries)
        return 0;

    int mw_pow2 = (mw & (mw - 1)) == 0;
    int mh_pow2 = (mh & (mh - 1)) == 0;
    int pal_stride = (ts->bpp == 2) ? 4 : (ts->bpp == 4 ? 16 : 0);

    uint16_t pat[16] = { 0 };
    uint8_t  seen[16] = { 0 };
    int non_blank = 0, blank_cnt = 0;
    int hole_prio_only = 1;
    int b_tx0 = 0x7FFF, b_tx1 = -0x7FFF, b_ty0 = 0x7FFF, b_ty1 = -0x7FFF;
    uint16_t min_t = 0xFFFFu, max_t = 0;

    for (int ty_scr = -1; ty_scr <= (ORIG_H >> 3); ty_scr++) {
        int y_base = ty_scr * 8 - (sy0 & 7);
        if (y_base >= ORIG_H || y_base + 8 <= 0) continue;
        int ty_raw = (sy0 >> 3) + ty_scr;
        int ty = mh_pow2 ? (ty_raw & (mh - 1)) : ((ty_raw % mh + mh) % mh);
        const uint16_t *mrow = mp->entries + ty * mw;

        for (int tx_scr = -1; tx_scr <= (vp_w >> 3); tx_scr++) {
            int x_base = tx_scr * 8 - (sx0 & 7);
            if (x_base >= vp_w || x_base + 8 <= 0) continue;
            int tx_raw = (sx0 >> 3) + tx_scr;
            int tx = mw_pow2 ? (tx_raw & (mw - 1)) : ((tx_raw % mw + mw) % mw);

            uint16_t word = mrow[tx];
            if (!(prio_filter == 1 && (word & 0x2000u) != 0) &&
                !(prio_filter == 2 && (word & 0x2000u) == 0)) {
                uint16_t mt = word & 0x3FFu;
                if (mt < min_t) min_t = mt;
                if (mt > max_t) max_t = mt;
            }

            if (!tile_entry_is_blank(ts, word, pal_off, pal_stride, prio_filter, allow_idx1)) {
                int idx = ((ty & 3) << 2) | (tx & 3);
                if (!seen[idx]) {
                    seen[idx] = 1;
                    pat[idx] = word;
                } else if (pat[idx] != word) {
                    return 0;
                }
                non_blank++;
            } else {
                if (!((prio_filter == 1 && (word & 0x2000u) != 0) ||
                      (prio_filter == 2 && (word & 0x2000u) == 0)))
                    hole_prio_only = 0;
                if (tx_scr < b_tx0) b_tx0 = tx_scr;
                if (tx_scr > b_tx1) b_tx1 = tx_scr;
                if (ty_scr < b_ty0) b_ty0 = ty_scr;
                if (ty_scr > b_ty1) b_ty1 = ty_scr;
                blank_cnt++;
            }
        }
    }

    if (out_min_t) *out_min_t = min_t;
    if (out_max_t) *out_max_t = max_t;
    if (non_blank == 0)
        return -1;
    if (blank_cnt == 0) {
        memcpy(out_pat, pat, sizeof(pat));
        *out_has_hole = 0;
        *out_hole_is_prio = 1;
        *out_hx0 = *out_hy0 = *out_hx1 = *out_hy1 = 0;
        return 1;
    }
    if (blank_cnt == (b_tx1 - b_tx0 + 1) * (b_ty1 - b_ty0 + 1)) {
        int hx0 = b_tx0 * 8 - (sx0 & 7); if (hx0 < 0) hx0 = 0;
        int hx1 = (b_tx1 + 1) * 8 - (sx0 & 7); if (hx1 > vp_w) hx1 = vp_w;
        int hy0 = b_ty0 * 8 - (sy0 & 7); if (hy0 < 0) hy0 = 0;
        int hy1 = (b_ty1 + 1) * 8 - (sy0 & 7); if (hy1 > ORIG_H) hy1 = ORIG_H;
        memcpy(out_pat, pat, sizeof(pat));
        *out_has_hole = (hx1 > hx0 && hy1 > hy0);
        *out_hole_is_prio = (uint8_t)hole_prio_only;
        *out_hx0 = (int16_t)hx0;
        *out_hy0 = (int16_t)hy0;
        *out_hx1 = (int16_t)hx1;
        *out_hy1 = (int16_t)hy1;
        return 1;
    }
    return 0;
}

static void bake_periodic_4x4_ci8(uint8_t *dst, const N64Tileset *ts, const uint16_t pat[16], uint8_t pal_off)
{
    int pal_stride = (ts->bpp == 2) ? 4 : (ts->bpp == 4 ? 16 : 0);
    memset(dst, 0, 1024);
    if (!ts->texels) {
        data_cache_hit_writeback(dst, 1024);
        return;
    }
    for (int ty = 0; ty < 4; ty++) {
        for (int tx = 0; tx < 4; tx++) {
            uint16_t word = pat[(ty << 2) | tx];
            if (word == 0) continue;
            uint16_t tile = word & 0x3FFu;
            if (tile >= ts->count || ts->tile_flags[tile] == TILE_EMPTY) continue;
            uint8_t palette = (word >> 10) & 7u;
            uint8_t hflip = (word >> 14) & 1u;
            uint8_t vflip = (word >> 15) & 1u;
            const uint8_t *tpx = ts->texels + (uint32_t)tile * 64;
            int pal_base = (pal_off + palette * pal_stride) & 0xFF;

            for (int py = 0; py < 8; py++) {
                int fy = vflip ? (7 - py) : py;
                const uint8_t *srow = tpx + fy * 8;
                uint8_t *drow = dst + (ty * 8 + py) * 32 + tx * 8;
                if (pal_base == 0 && !hflip) {
                    *(uint64_t *)drow = *(const uint64_t *)srow;
                } else if (!hflip) {
                    for (int px = 0; px < 8; px++) {
                        uint8_t cidx = srow[px];
                        drow[px] = (uint8_t)((pal_base + cidx) & -(cidx != 0));
                    }
                } else {
                    for (int px = 0; px < 8; px++) {
                        uint8_t cidx = srow[7 - px];
                        drow[px] = (uint8_t)((pal_base + cidx) & -(cidx != 0));
                    }
                }
            }
        }
    }
    data_cache_hit_writeback(dst, 1024);
}

static N64BakedLayer *get_baked_tilemap(uint32_t tiles_id, uint32_t map_id, uint8_t pal_off,
                                        uint8_t prio_filter, int allow_idx1, int sx, int sy, int vp_w,
                                        int has_hdma_scroll)
{
    if (tiles_id == 0 || tiles_id > g_num_tilesets || map_id == 0 || map_id > g_num_maps)
        return NULL;
    N64Tileset *ts = &g_tilesets[tiles_id - 1];
    N64Map *mp = &g_maps[map_id - 1];
    if (!ts->texels || !mp->entries)
        return NULL;

    int vp_w_al = (vp_w + 7) & ~7;
    for (int i = 0; i < MAX_BAKE_SLOTS; i++) {
        N64BakedLayer *s = &g_bake_slots[i];
        if ((s->buf || s->is_empty) && s->tiles_id == tiles_id && s->map_id == map_id &&
            s->pal_off == pal_off && s->prio_filter == prio_filter && s->allow_idx1 == (uint8_t)allow_idx1 &&
            s->tiles_ver == ts->ver && s->map_ver == mp->ver &&
            ((!s->is_viewport && !s->is_periodic) || (s->vp_sx == sx && s->vp_sy == sy && s->vp_w == vp_w_al))) {
            s->last_use = ++g_bake_tick;
            return s->is_empty ? NULL : s;
        }
    }

    N64BakedLayer *match = NULL, *empty = NULL, *oldest = NULL;
    uint32_t best_use = 0xFFFFFFFFu;
    for (int i = 0; i < MAX_BAKE_SLOTS; i++) {
        N64BakedLayer *s = &g_bake_slots[i];
        if ((s->buf || s->is_empty) && s->tiles_id == tiles_id && s->map_id == map_id &&
            s->pal_off == pal_off && s->prio_filter == prio_filter && s->allow_idx1 == (uint8_t)allow_idx1) {
            match = s;
            break;
        }
        if (!s->buf && !s->is_empty && !empty) empty = s;
        if ((s->buf || s->is_empty) && (g_bake_frame_tick == 0 || s->last_use < g_bake_frame_tick) && s->last_use < best_use) {
            best_use = s->last_use;
            oldest = s;
        }
    }

    N64BakedLayer *slot = match ? match : (empty ? empty : oldest);
    if (!slot) return NULL;

    uint32_t full_w = mp->w * 8, full_h = mp->h * 8;
    int large_map = ((size_t)full_w * full_h > 262144);
    int use_band = 0, use_viewport = 0, use_periodic = 0, is_empty = 0, vp_fallback = 0;
    int band_r0 = 0, band_r1 = 0, band_cols = (int)mp->w;
    uint64_t row_mask = ~0ULL;
    uint16_t per_pat[16] = { 0 };
    int per_has_hole = 0;
    uint8_t per_hole_is_prio = 0;
    int16_t per_hx0 = 0, per_hy0 = 0, per_hx1 = 0, per_hy1 = 0;
    uint16_t per_min_t = 0xFFFFu, per_max_t = 0;
    int have_per_range = 0;
    if (match && match->buf && match->vp_fallback &&
        match->tiles_ver == ts->ver && match->map_ver == mp->ver) {
        use_viewport = 1;
        vp_fallback = 1;
    } else if (ts->anim_streak >= 2 && (g_n64_frame_no - ts->last_write_frame <= 4u) &&
               !has_hdma_scroll && (size_t)full_w * full_h >= 65536u) {
        use_viewport = 1;
    } else {
        int brc = find_tilemap_band(tiles_id, ts, map_id, mp, pal_off, prio_filter, allow_idx1, &band_r0, &band_r1, &band_cols, &row_mask);
        if (brc == 2) {
            is_empty = 1;
        } else if (brc == 1 && (large_map || (band_r1 - band_r0 + 1) < (int)mp->h || band_cols < (int)mp->w)) {
            use_band = 1;
        } else if (large_map) {
            use_viewport = 1;
        }
    }

    if (use_viewport && !is_empty &&
        match && match->buf && match->is_periodic &&
        match->map_ver == mp->ver &&
        match->vp_sx == sx && match->vp_sy == sy && match->vp_w == vp_w_al &&
        (!match->has_hole || match->hole_is_prio)) {
        int pal_stride = (ts->bpp == 2) ? 4 : (ts->bpp == 4 ? 16 : 0);
        int pat_ok = 1;
        for (int k = 0; k < 16; k++) {
            uint16_t pw = match->periodic_pat[k];
            if (pw != 0 && tile_entry_is_blank(ts, pw, pal_off, pal_stride, prio_filter, allow_idx1)) {
                pat_ok = 0;
                break;
            }
        }
        if (pat_ok) {
            slot->tiles_ver = ts->ver;
            slot->last_use = ++g_bake_tick;
            g_dbg_rebake_cnt++;
            g_dbg_miss_sz = 1;
            g_dbg_miss_why = 2;
            bake_periodic_4x4_ci8(slot->buf, ts, slot->periodic_pat, pal_off);
            return slot;
        }
    }

    int empty_is_vp = 0;
    if (use_viewport && !is_empty) {
        int prc = detect_viewport_periodic_4x4(ts, mp, pal_off, prio_filter, allow_idx1,
                                               sx, sy, vp_w_al, per_pat, &per_has_hole,
                                               &per_hole_is_prio,
                                               &per_hx0, &per_hy0, &per_hx1, &per_hy1,
                                               &per_min_t, &per_max_t);
        if (prc < 0) {
            is_empty = 1;
            empty_is_vp = 1;
            have_per_range = 1;
        } else if (prc > 0) {
            use_periodic = 1;
            use_viewport = 0;
            have_per_range = 1;
        }
    }

    uint32_t need_w = use_periodic ? 32u : (use_viewport ? (uint32_t)vp_w_al : (use_band ? (uint32_t)(band_cols * 8) : full_w));
    uint32_t need_h = use_periodic ? 32u : (use_band ? (uint32_t)((band_r1 - band_r0 + 1) * 8) : (use_viewport ? ORIG_H : full_h));
    size_t need_bytes = is_empty ? 0 : (size_t)need_w * need_h;

    slot->last_use = ++g_bake_tick;

    if (is_empty) {
        if (slot->buf) {
            free(slot->buf);
            g_bake_pool_bytes -= slot->bytes;
            slot->buf = NULL;
            slot->bytes = 0;
        }
        slot->tiles_id = tiles_id;
        slot->map_id = map_id;
        slot->tiles_ver = ts->ver;
        slot->map_ver = mp->ver;
        slot->min_tile = have_per_range ? per_min_t : 0u;
        slot->max_tile = have_per_range ? per_max_t : 0x3FFu;
        slot->pal_off = pal_off;
        slot->prio_filter = prio_filter;
        slot->allow_idx1 = (uint8_t)allow_idx1;
        slot->is_viewport = (uint8_t)empty_is_vp;
        slot->is_band = 0;
        slot->is_empty = 1;
        slot->vp_fallback = 0;
        slot->is_periodic = 0;
        slot->has_hole = 0;
        slot->hole_is_prio = 0;
        slot->hole_x0 = slot->hole_y0 = slot->hole_x1 = slot->hole_y1 = 0;
        slot->vp_sx = sx;
        slot->vp_sy = sy;
        slot->vp_w = vp_w_al;
        slot->row_mask = 0;
        return NULL;
    }

    g_dbg_rebake_cnt++;
    g_dbg_miss_sz = (uint32_t)(need_bytes / 1024);
    if (slot != match) g_dbg_miss_why = 1;
    else if (slot->tiles_ver != ts->ver) g_dbg_miss_why = 2;
    else if (slot->map_ver != mp->ver) g_dbg_miss_why = 3;
    else g_dbg_miss_why = 4;

    if (!slot->buf || slot->bytes != need_bytes) {
        if (slot->buf) free_bake_slot(slot);
        while (g_bake_pool_bytes + need_bytes > BAKE_POOL_MAX && evict_oldest_bake_slot(slot)) {}
        size_t alloc_sz = (need_bytes + 63u) & ~63u;
        if (!use_viewport && !use_periodic && need_bytes > (size_t)vp_w_al * ORIG_H) {
            while (n64_heap_free_bytes() < alloc_sz + 80u * 1024u && evict_oldest_bake_slot(slot)) {}
            if (n64_heap_free_bytes() >= alloc_sz + 80u * 1024u) {
                slot->buf = memalign(64, alloc_sz);
                while (!slot->buf && evict_oldest_bake_slot(slot))
                    slot->buf = memalign(64, alloc_sz);
            }
        } else {
            slot->buf = memalign(64, alloc_sz);
            while (!slot->buf && evict_oldest_bake_slot(slot))
                slot->buf = memalign(64, alloc_sz);
        }
        if (!slot->buf && !use_viewport && !use_periodic) {
            use_viewport = 1;
            use_band = 0;
            vp_fallback = 1;
            need_w = (uint32_t)vp_w_al;
            need_h = ORIG_H;
            need_bytes = (size_t)need_w * need_h;
            alloc_sz = (need_bytes + 63u) & ~63u;
            slot->buf = memalign(64, alloc_sz);
        }
        if (!slot->buf) {
            return NULL;
        }
        slot->bytes = need_bytes;
        g_bake_pool_bytes += need_bytes;
    }
    slot->last_use = ++g_bake_tick;

    slot->tiles_id = tiles_id;
    slot->map_id = map_id;
    slot->tiles_ver = ts->ver;
    slot->map_ver = mp->ver;
    slot->pal_off = pal_off;
    slot->prio_filter = prio_filter;
    slot->allow_idx1 = (uint8_t)allow_idx1;
    slot->is_viewport = (uint8_t)use_viewport;
    slot->is_band = (uint8_t)use_band;
    slot->is_empty = 0;
    slot->vp_fallback = (uint8_t)vp_fallback;
    slot->is_periodic = (uint8_t)use_periodic;
    slot->has_hole = (uint8_t)per_has_hole;
    slot->hole_is_prio = per_hole_is_prio;
    slot->hole_x0 = per_hx0;
    slot->hole_y0 = per_hy0;
    slot->hole_x1 = per_hx1;
    slot->hole_y1 = per_hy1;
    if (use_periodic)
        memcpy(slot->periodic_pat, per_pat, sizeof(per_pat));
    slot->vp_sx = sx;
    slot->vp_sy = sy;
    slot->vp_w = vp_w_al;
    slot->full_w = use_periodic ? 32 : (int32_t)need_w;
    slot->full_h = use_periodic ? 32 : (use_viewport ? (int32_t)need_h : (int32_t)full_h);
    slot->band_y0 = use_band ? (int32_t)(band_r0 * 8) : 0;
    slot->band_h = (int32_t)need_h;
    slot->row_mask = (use_viewport || use_periodic) ? ~0ULL : row_mask;
    slot->w = need_w;
    slot->h = need_h;
    slot->surf = surface_make(slot->buf, FMT_CI8, need_w, need_h, need_w);

    uint16_t bmin_t = 0xFFFFu, bmax_t = 0;
    if (use_periodic) {
        bake_periodic_4x4_ci8(slot->buf, ts, per_pat, pal_off);
        bmin_t = per_min_t;
        bmax_t = per_max_t;
    } else if (use_band) {
        bake_band_tilemap_ci8(slot->buf, ts, mp, pal_off, prio_filter, allow_idx1, band_r0, band_r1, band_cols, &bmin_t, &bmax_t);
    } else if (use_viewport) {
        int drawn = bake_viewport_tilemap_ci8(slot->buf, ts, mp, pal_off, prio_filter, sx, sy, vp_w_al, &bmin_t, &bmax_t);
        if (drawn == 0) {
            free(slot->buf);
            g_bake_pool_bytes -= slot->bytes;
            slot->buf = NULL;
            slot->bytes = 0;
            slot->is_empty = 1;
            slot->min_tile = 0xFFFFu;
            slot->max_tile = 0;
            return NULL;
        }
    } else {
        bake_full_tilemap_ci8(slot->buf, ts, mp, pal_off, prio_filter, &bmin_t, &bmax_t);
    }
    slot->min_tile = bmin_t;
    slot->max_tile = bmax_t;

    return slot;
}

static void blit_wrapped_ci8(const surface_t *surf, int tex_w, int tex_h,
                             int sx, int sy, int x0_scr, int x1_scr, int y0_scr, int y1_scr,
                             float off_x, float off_y, float scale_x, float scale_y)
{
    if (!surf || tex_w <= 0 || tex_h <= 0 || x0_scr >= x1_scr || y0_scr >= y1_scr) return;
    int sy_mod = ((y0_scr + sy) % tex_h + tex_h) % tex_h;
    int sx_mod = (sx % tex_w + tex_w) % tex_w;
    int cur_y = y0_scr;
    float px_sx = (scale_x == 1.0f) ? 0.0f : scale_x;
    float px_sy = (scale_y == 1.0f) ? 0.0f : scale_y;

    while (cur_y < y1_scr) {
        int ch = y1_scr - cur_y;
        if (sy_mod + ch > tex_h) ch = tex_h - sy_mod;

        int cur_x = x0_scr;
        int cur_sx = sx_mod;
        while (cur_x < x1_scr) {
            int cw = x1_scr - cur_x;
            if (cur_sx + cw > tex_w) cw = tex_w - cur_sx;

            if (cur_sx + cw >= 1024 || sy_mod + ch >= 1024) {
                int aligned_sx = cur_sx & ~7;
                int s0 = cur_sx - aligned_sx;
                surface_t sub = surface_make((uint8_t *)surf->buffer + (size_t)sy_mod * surf->stride + aligned_sx,
                                             FMT_CI8, (uint16_t)(s0 + cw), (uint16_t)ch, surf->stride);
                rdpq_tex_blit(&sub, off_x + (float)cur_x * scale_x, off_y + (float)cur_y * scale_y,
                    &(rdpq_blitparms_t){
                        .s0 = s0,
                        .t0 = 0,
                        .width = cw,
                        .height = ch,
                        .scale_x = px_sx,
                        .scale_y = px_sy,
                    });
            } else {
                rdpq_tex_blit(surf, off_x + (float)cur_x * scale_x, off_y + (float)cur_y * scale_y,
                    &(rdpq_blitparms_t){
                        .s0 = cur_sx,
                        .t0 = sy_mod,
                        .width = cw,
                        .height = ch,
                        .scale_x = px_sx,
                        .scale_y = px_sy,
                    });
            }

            cur_x += cw;
            cur_sx = 0;
        }
        cur_y += ch;
        sy_mod = 0;
    }
}

static inline void blit_periodic_rect_ci8(int sp_bx, int by, int x0_scr, int x1_scr, int y0_scr, int y1_scr,
                                          float off_x, float off_y, float scale_x, float scale_y)
{
    if (x0_scr >= x1_scr || y0_scr >= y1_scr) return;
    int s0 = sp_bx & 31;
    int t0 = (y0_scr + by) & 31;
    int s1 = s0 + (x1_scr - x0_scr);
    int t1 = t0 + (y1_scr - y0_scr);
    float rx0 = off_x + (float)x0_scr * scale_x;
    float ry0 = off_y + (float)y0_scr * scale_y;
    float rx1 = off_x + (float)x1_scr * scale_x;
    float ry1 = off_y + (float)y1_scr * scale_y;
    if (rx1 > rx0 && ry1 > ry0)
        rdpq_texture_rectangle_scaled(TILE0, rx0, ry0, rx1, ry1, (float)s0, (float)t0, (float)s1, (float)t1);
}

static void blit_periodic_ci8(int has_hole, int hx0, int hy0, int hx1, int hy1,
                              int sp_bx, int by, int x0_scr, int x1_scr, int y0_scr, int y1_scr,
                              float off_x, float off_y, float scale_x, float scale_y)
{
    if (x0_scr >= x1_scr || y0_scr >= y1_scr) return;
    if (!has_hole) {
        blit_periodic_rect_ci8(sp_bx, by, x0_scr, x1_scr, y0_scr, y1_scr, off_x, off_y, scale_x, scale_y);
        return;
    }
    int cx0 = (hx0 > x0_scr) ? hx0 : x0_scr;
    int cx1 = (hx1 < x1_scr) ? hx1 : x1_scr;
    int cy0 = (hy0 > y0_scr) ? hy0 : y0_scr;
    int cy1 = (hy1 < y1_scr) ? hy1 : y1_scr;
    if (cx0 >= cx1 || cy0 >= cy1) {
        blit_periodic_rect_ci8(sp_bx, by, x0_scr, x1_scr, y0_scr, y1_scr, off_x, off_y, scale_x, scale_y);
        return;
    }
    if (y0_scr < cy0)
        blit_periodic_rect_ci8(sp_bx, by, x0_scr, x1_scr, y0_scr, cy0, off_x, off_y, scale_x, scale_y);
    if (cy1 < y1_scr)
        blit_periodic_rect_ci8(sp_bx, by, x0_scr, x1_scr, cy1, y1_scr, off_x, off_y, scale_x, scale_y);
    if (x0_scr < cx0)
        blit_periodic_rect_ci8(sp_bx, by, x0_scr, cx0, cy0, cy1, off_x, off_y, scale_x, scale_y);
    if (cx1 < x1_scr)
        blit_periodic_rect_ci8(sp_bx + (cx1 - x0_scr), by, cx1, x1_scr, cy0, cy1, off_x, off_y, scale_x, scale_y);
}

static void blit_band_ci8(const surface_t *surf, int tex_w, int full_h, int band_y0, int band_h,
                          uint64_t row_mask, int sx, int sy, int x0_scr, int x1_scr, int y0_scr, int y1_scr,
                          float off_x, float off_y, float scale_x, float scale_y)
{
    if (!surf || tex_w <= 0 || full_h <= 0 || band_h <= 0 || x0_scr >= x1_scr || y0_scr >= y1_scr) return;
    int sx_mod = (sx % tex_w + tex_w) % tex_w;
    int cur_y = y0_scr;
    float px_sx = (scale_x == 1.0f) ? 0.0f : scale_x;
    float px_sy = (scale_y == 1.0f) ? 0.0f : scale_y;

    while (cur_y < y1_scr) {
        int my = ((cur_y + sy) % full_h + full_h) % full_h;
        if (my < band_y0) {
            int step = band_y0 - my;
            int rem = y1_scr - cur_y;
            cur_y += (step < rem) ? step : rem;
            continue;
        }
        int lim = band_y0 + band_h;
        if (my >= lim) {
            int step = full_h - my;
            int rem = y1_scr - cur_y;
            cur_y += (step < rem) ? step : rem;
            continue;
        }
        int ty = my >> 3;
        int rem = y1_scr - cur_y;
        int avail = lim - my;
        int ch = (rem < avail) ? rem : avail;
        if (row_mask != ~0ULL && ty < 64) {
            if (!(row_mask & (1ULL << ty))) {
                int step = ((ty + 1) << 3) - my;
                for (int nty = ty + 1; nty < 64 && (nty << 3) < lim && step < ch; nty++) {
                    if (row_mask & (1ULL << nty)) break;
                    step += 8;
                }
                cur_y += (step < ch) ? step : ch;
                continue;
            }
            int span = ((ty + 1) << 3) - my;
            for (int nty = ty + 1; nty < 64 && span < ch; nty++) {
                if (!(row_mask & (1ULL << nty))) break;
                span += 8;
            }
            if (span < ch) ch = span;
        }

        int cur_x = x0_scr;
        int cur_sx = sx_mod;
        while (cur_x < x1_scr) {
            int cw = x1_scr - cur_x;
            if (cur_sx + cw > tex_w) cw = tex_w - cur_sx;

            int aligned_sx = cur_sx & ~7;
            int s0 = cur_sx - aligned_sx;
            surface_t sub = surface_make((uint8_t *)surf->buffer + (size_t)(my - band_y0) * surf->stride + aligned_sx,
                                         FMT_CI8, (uint16_t)(s0 + cw), (uint16_t)ch, surf->stride);
            rdpq_tex_blit(&sub, off_x + (float)cur_x * scale_x, off_y + (float)cur_y * scale_y,
                &(rdpq_blitparms_t){
                    .s0 = s0,
                    .t0 = 0,
                    .width = cw,
                    .height = ch,
                    .scale_x = px_sx,
                    .scale_y = px_sy,
                });

            cur_x += cw;
            cur_sx = 0;
        }
        cur_y += ch;
    }
}

#define MAX_SPR_BANDS 14
#define SPR_STRIP_CNT (ORIG_H >> 3)

typedef struct {
    int16_t x0, y0, x1, y1;
} N64SprBand;

typedef struct {
    int        count;
    N64SprBand bands[MAX_SPR_BANDS];
} N64SprBands;

static void pack_spr_bands(N64SprBands *out, uint32_t mask,
                           const int16_t *sx0, const int16_t *sy0,
                           const int16_t *sx1, const int16_t *sy1)
{
    if (!out) return;
    if (!mask) {
        out->count = 0;
        return;
    }
    N64SprBand tmp[SPR_STRIP_CNT];
    int n = 0;
    for (int st = 0; st < SPR_STRIP_CNT; st++) {
        if (mask & (1u << st)) {
            tmp[n].x0 = sx0[st];
            tmp[n].y0 = sy0[st];
            tmp[n].x1 = sx1[st];
            tmp[n].y1 = sy1[st];
            n++;
        }
    }
    while (n > MAX_SPR_BANDS) {
        int best_i = n - 2;
        int best_waste = 0x7FFFFFFF;
        for (int i = 0; i < n - 1; i++) {
            int ux0 = (tmp[i].x0 < tmp[i + 1].x0) ? tmp[i].x0 : tmp[i + 1].x0;
            int ux1 = (tmp[i].x1 > tmp[i + 1].x1) ? tmp[i].x1 : tmp[i + 1].x1;
            int uy0 = (tmp[i].y0 < tmp[i + 1].y0) ? tmp[i].y0 : tmp[i + 1].y0;
            int uy1 = (tmp[i].y1 > tmp[i + 1].y1) ? tmp[i].y1 : tmp[i + 1].y1;
            int area_u = (ux1 - ux0) * (uy1 - uy0);
            int area_a = (tmp[i].x1 - tmp[i].x0) * (tmp[i].y1 - tmp[i].y0);
            int area_b = (tmp[i + 1].x1 - tmp[i + 1].x0) * (tmp[i + 1].y1 - tmp[i + 1].y0);
            int waste = area_u - (area_a + area_b);
            if (waste < best_waste) {
                best_waste = waste;
                best_i = i;
            }
        }
        if (tmp[best_i + 1].x0 < tmp[best_i].x0) tmp[best_i].x0 = tmp[best_i + 1].x0;
        if (tmp[best_i + 1].y0 < tmp[best_i].y0) tmp[best_i].y0 = tmp[best_i + 1].y0;
        if (tmp[best_i + 1].x1 > tmp[best_i].x1) tmp[best_i].x1 = tmp[best_i + 1].x1;
        if (tmp[best_i + 1].y1 > tmp[best_i].y1) tmp[best_i].y1 = tmp[best_i + 1].y1;
        for (int j = best_i + 1; j < n - 1; j++)
            tmp[j] = tmp[j + 1];
        n--;
    }
    out->count = n;
    for (int i = 0; i < n; i++)
        out->bands[i] = tmp[i];
}

static void blit_sprite_bands(const surface_t *surf, const N64SprBands *bands,
                              int scr_w, int off_x, float px_sx, float px_sy)
{
    if (!bands || bands->count <= 0) {
        rdpq_tex_blit(surf, (float)off_x, (float)OUT_OFF_Y, &(rdpq_blitparms_t){
            .width = scr_w, .height = ORIG_H, .scale_x = px_sx, .scale_y = px_sy,
        });
        return;
    }
    for (int i = 0; i < bands->count; i++) {
        int x0 = bands->bands[i].x0 & ~7;
        int x1 = (bands->bands[i].x1 + 7) & ~7;
        int y0 = bands->bands[i].y0;
        int y1 = bands->bands[i].y1;
        if (x0 < 0) x0 = 0;
        if (x1 > scr_w) x1 = scr_w;
        if (x1 <= x0 || y1 <= y0) continue;
        rdpq_tex_blit(surf, (float)off_x, (float)OUT_OFF_Y, &(rdpq_blitparms_t){
            .s0 = x0, .t0 = y0,
            .cx = -x0, .cy = -y0,
            .width = x1 - x0, .height = y1 - y0,
            .scale_x = px_sx, .scale_y = px_sy,
        });
    }
}

static void clear_spr_strips_tight(uint8_t *fb, uint32_t mask,
                                   const int16_t *x0, const int16_t *y0,
                                   const int16_t *x1, const int16_t *y1)
{
    for (int st = 0; st < SPR_STRIP_CNT; st++) {
        if (!(mask & (1u << st))) continue;
        int cx0 = x0[st] & ~7;
        int cx1 = (x1[st] + 7) & ~7;
        int cy0 = y0[st];
        int cy1 = y1[st];
        if (cx0 < 0) cx0 = 0;
        if (cx1 > MAX_VIRT_W) cx1 = MAX_VIRT_W;
        if (cy0 < 0) cy0 = 0;
        if (cy1 > ORIG_H) cy1 = ORIG_H;
        if (cx0 >= cx1 || cy0 >= cy1) continue;
        int n64 = (cx1 - cx0) >> 3;
        for (int y = cy0; y < cy1; y++) {
            uint64_t *p = (uint64_t *)(fb + y * MAX_VIRT_W + cx0);
            for (int k = 0; k < n64; k++)
                p[k] = 0;
        }
    }
}

static void wb_spr_strips_tight(uint8_t *fb,
                                uint32_t old_mask, const int16_t *ox0, const int16_t *oy0, const int16_t *ox1, const int16_t *oy1,
                                uint32_t new_mask, const int16_t *nx0, const int16_t *ny0, const int16_t *nx1, const int16_t *ny1)
{
    uint32_t umask = old_mask | new_mask;
    for (int st = 0; st < SPR_STRIP_CNT; st++) {
        uint32_t sbit = 1u << st;
        if (!(umask & sbit)) continue;
        int in_old = (old_mask & sbit) != 0;
        int in_new = (new_mask & sbit) != 0;
        int ux0 = MAX_VIRT_W, ux1 = 0, uy0 = ORIG_H, uy1 = 0;
        if (in_old) {
            int cx0 = ox0[st] & ~7;
            int cx1 = (ox1[st] + 7) & ~7;
            if (cx0 < ux0) ux0 = cx0;
            if (cx1 > ux1) ux1 = cx1;
            if (oy0[st] < uy0) uy0 = oy0[st];
            if (oy1[st] > uy1) uy1 = oy1[st];
        }
        if (in_new) {
            if (nx0[st] < ux0) ux0 = nx0[st];
            if (nx1[st] > ux1) ux1 = nx1[st];
            if (ny0[st] < uy0) uy0 = ny0[st];
            if (ny1[st] > uy1) uy1 = ny1[st];
        }
        ux0 &= ~15;
        ux1 = (ux1 + 15) & ~15;
        if (ux0 < 0) ux0 = 0;
        if (ux1 > MAX_VIRT_W) ux1 = MAX_VIRT_W;
        if (uy0 < 0) uy0 = 0;
        if (uy1 > ORIG_H) uy1 = ORIG_H;
        if (ux0 >= ux1 || uy0 >= uy1) continue;
        if (ux1 - ux0 >= MAX_VIRT_W - 32) {
            data_cache_hit_writeback(fb + uy0 * MAX_VIRT_W, (size_t)(uy1 - uy0) * MAX_VIRT_W);
        } else {
            uint32_t wbytes = (uint32_t)(ux1 - ux0);
            for (int y = uy0; y < uy1; y++)
                data_cache_hit_writeback(fb + y * MAX_VIRT_W + ux0, wbytes);
        }
    }
}

static inline uint64_t fnv64_u32(uint64_t h, uint32_t v)
{
    h ^= v;
    h *= 1099511628211ULL;
    return h;
}

static void draw_sprites_to_ci8(uint8_t *behind_fb, uint8_t *front_fb, int *has_behind, int *has_front,
                                N64SprBands *beh_bands, N64SprBands *frt_bands,
                                const uint8_t *spr_vis, int clip_x0, int clip_x1)
{
    static uint32_t prev_beh_mask = 0, prev_frt_mask = 0;
    static int16_t  prev_bx0[SPR_STRIP_CNT], prev_by0[SPR_STRIP_CNT], prev_bx1[SPR_STRIP_CNT], prev_by1[SPR_STRIP_CNT];
    static int16_t  prev_fx0[SPR_STRIP_CNT], prev_fy0[SPR_STRIP_CNT], prev_fx1[SPR_STRIP_CNT], prev_fy1[SPR_STRIP_CNT];
    static uint64_t prev_beh_sig = 0, prev_frt_sig = 0;
    static uint32_t prev_beh_cnt = 0, prev_frt_cnt = 0;
    static int      prev_beh_valid = 0, prev_frt_valid = 0;

    int any_vis = 0, all_vis = 1;
    uint32_t vis_hash = 2166136261u;
    if (g_sprite_count != 0 && spr_vis) {
        if ((((uintptr_t)spr_vis) & 3u) == 0 && (ORIG_H & 3) == 0) {
            const uint32_t *vp = (const uint32_t *)spr_vis;
            for (int y4 = 0; y4 < (ORIG_H >> 2); y4++) {
                uint32_t w = vp[y4];
                if (w) {
                    any_vis = 1;
                    if (!((w & 0x000000FFu) && (w & 0x0000FF00u) && (w & 0x00FF0000u) && (w & 0xFF000000u)))
                        all_vis = 0;
                } else {
                    all_vis = 0;
                }
                vis_hash ^= w;
                vis_hash *= 16777619u;
            }
        } else {
            for (int y = 0; y < ORIG_H; y++) {
                uint8_t v = spr_vis[y];
                if (v) any_vis = 1; else all_vis = 0;
                vis_hash ^= v;
                vis_hash *= 16777619u;
            }
        }
    } else {
        all_vis = 0;
    }

    uint64_t beh_sig = 14695981039346656037ULL;
    uint64_t frt_sig = 14695981039346656037ULL;
    beh_sig = fnv64_u32(fnv64_u32(fnv64_u32(fnv64_u32(beh_sig, (uint32_t)clip_x0), (uint32_t)clip_x1), (uint32_t)any_vis), vis_hash);
    frt_sig = fnv64_u32(fnv64_u32(fnv64_u32(fnv64_u32(frt_sig, (uint32_t)clip_x0), (uint32_t)clip_x1), (uint32_t)any_vis), vis_hash);
    uint32_t beh_cnt = 0, frt_cnt = 0;

    if (any_vis) {
        for (int i = 0; i < (int)g_sprite_count; i++) {
            const nshvc_sprite *sp = &g_sprites[i];
            if (sp->tiles.id == 0 || sp->tiles.id > g_num_tilesets) continue;
            int w_px = (int)sp->width * 8;
            int h_px = (int)sp->height * 8;
            if (sp->y >= ORIG_H || sp->y + h_px <= 0 || sp->x >= clip_x1 || sp->x + w_px <= clip_x0)
                continue;
            const N64Tileset *ts = &g_tilesets[sp->tiles.id - 1];
            if (!ts->texels) continue;
            uint32_t p0 = ((uint32_t)(uint16_t)sp->x << 16) | (uint16_t)sp->y;
            uint32_t p1 = ((uint32_t)sp->tile << 16) | ((uint32_t)sp->width << 8) | sp->height;
            uint32_t p2 = ((uint32_t)sp->palette << 24) | ((uint32_t)sp->priority << 16) |
                          ((uint32_t)(sp->hflip ? 1u : 0u) << 8) | (sp->vflip ? 1u : 0u);
            if (sp->priority >= 2) {
                frt_sig = fnv64_u32(fnv64_u32(fnv64_u32(fnv64_u32(fnv64_u32(frt_sig, p0), p1), p2), sp->tiles.id), ts->ver);
                frt_cnt++;
            } else {
                beh_sig = fnv64_u32(fnv64_u32(fnv64_u32(fnv64_u32(fnv64_u32(beh_sig, p0), p1), p2), sp->tiles.id), ts->ver);
                beh_cnt++;
            }
        }
    }

    int need_beh = !prev_beh_valid || beh_cnt != prev_beh_cnt || beh_sig != prev_beh_sig;
    int need_frt = !prev_frt_valid || frt_cnt != prev_frt_cnt || frt_sig != prev_frt_sig;
    if (!need_beh && !need_frt)
        return;

    uint32_t clr_beh_mask = 0, clr_frt_mask = 0;
    if (need_beh && *has_behind) {
        if (prev_beh_mask) {
            clear_spr_strips_tight(behind_fb, prev_beh_mask, prev_bx0, prev_by0, prev_bx1, prev_by1);
            clr_beh_mask = prev_beh_mask;
        }
        *has_behind = 0;
    }
    if (need_frt && *has_front) {
        if (prev_frt_mask) {
            clear_spr_strips_tight(front_fb, prev_frt_mask, prev_fx0, prev_fy0, prev_fx1, prev_fy1);
            clr_frt_mask = prev_frt_mask;
        }
        *has_front = 0;
    }

    uint32_t beh_mask = 0, frt_mask = 0;
    int16_t bx0[SPR_STRIP_CNT], by0[SPR_STRIP_CNT], bx1[SPR_STRIP_CNT], by1[SPR_STRIP_CNT];
    int16_t fx0[SPR_STRIP_CNT], fy0[SPR_STRIP_CNT], fx1[SPR_STRIP_CNT], fy1[SPR_STRIP_CNT];

    if (any_vis) {
        for (int i = (int)g_sprite_count - 1; i >= 0; i--) {
            const nshvc_sprite *sp = &g_sprites[i];
            int is_front = (sp->priority >= 2);
            if (is_front ? !need_frt : !need_beh) continue;
            if (sp->tiles.id == 0 || sp->tiles.id > g_num_tilesets) continue;
            int w_tiles = (int)sp->width;
            int h_tiles = (int)sp->height;
            int w_px = w_tiles * 8;
            int h_px = h_tiles * 8;
            if (sp->y >= ORIG_H || sp->y + h_px <= 0 || sp->x >= clip_x1 || sp->x + w_px <= clip_x0)
                continue;
            N64Tileset *ts = &g_tilesets[sp->tiles.id - 1];
            if (!ts->texels) continue;

            uint8_t *fb = is_front ? front_fb : behind_fb;
            int *has_flag = is_front ? has_front : has_behind;
            uint32_t *smask = is_front ? &frt_mask : &beh_mask;
            int16_t *sx0 = is_front ? fx0 : bx0;
            int16_t *sy0 = is_front ? fy0 : by0;
            int16_t *sx1 = is_front ? fx1 : bx1;
            int16_t *sy1 = is_front ? fy1 : by1;
            int pal_base = 128 + (sp->palette & 7) * 16;
            uint8_t  pb1 = (uint8_t)pal_base;
            uint32_t pb4 = (uint32_t)pb1 * 0x01010101u;
            uint64_t pb8 = (uint64_t)pb1 * 0x0101010101010101ULL;

            for (int ty_s = 0; ty_s < h_tiles; ty_s++) {
                int y_base = sp->y + ty_s * 8;
                if (y_base >= ORIG_H || y_base + 8 <= 0) continue;
                int fy_tile = sp->vflip ? (h_tiles - 1 - ty_s) : ty_s;
                int y_start = (y_base < 0) ? -y_base : 0;
                int y_end = (y_base + 8 > ORIG_H) ? (ORIG_H - y_base) : 8;

                for (int tx_s = 0; tx_s < w_tiles; tx_s++) {
                    int x_base = sp->x + tx_s * 8;
                    if (x_base >= clip_x1 || x_base + 8 <= clip_x0) continue;
                    int fx_tile = sp->hflip ? (w_tiles - 1 - tx_s) : tx_s;
                    uint32_t tile_idx = (uint32_t)sp->tile + (uint32_t)(fy_tile * 16 + fx_tile);
                    if (tile_idx >= ts->count) continue;
                    uint8_t tflag = ts->tile_flags[tile_idx];
                    if (tflag == TILE_EMPTY) continue;

                    int x_start = (x_base < clip_x0) ? (clip_x0 - x_base) : 0;
                    int x_end = (x_base + 8 > clip_x1) ? (clip_x1 - x_base) : 8;
                    if (x_start >= x_end) continue;
                    const uint8_t *tile_px = ts->texels + tile_idx * 64;
                    int drew_y0 = ORIG_H, drew_y1 = -1;

                    for (int py = y_start; py < y_end; py++) {
                        int yy = y_base + py;
                        if (!all_vis && !spr_vis[yy]) continue;
                        int fy = sp->vflip ? (7 - py) : py;
                        const uint8_t *src_row = tile_px + fy * 8;
                        uint64_t r64 = *(const uint64_t *)src_row;
                        if (r64 == 0) continue;
                        if (yy < drew_y0) drew_y0 = yy;
                        drew_y1 = yy + 1;

                        uint8_t *dst_row = fb + yy * MAX_VIRT_W + x_base;
                        if (tflag == TILE_OPAQUE && !sp->hflip && x_start == 0 && x_end == 8) {
                            uintptr_t d_al = ((uintptr_t)dst_row) & 7u;
                            if (d_al == 0) {
                                *(uint64_t *)dst_row = r64 + pb8;
                            } else if ((d_al & 3u) == 0) {
                                const uint32_t *s32 = (const uint32_t *)src_row;
                                ((uint32_t *)dst_row)[0] = s32[0] + pb4;
                                ((uint32_t *)dst_row)[1] = s32[1] + pb4;
                            } else {
                                dst_row[0] = (uint8_t)(pb1 + src_row[0]);
                                dst_row[1] = (uint8_t)(pb1 + src_row[1]);
                                dst_row[2] = (uint8_t)(pb1 + src_row[2]);
                                dst_row[3] = (uint8_t)(pb1 + src_row[3]);
                                dst_row[4] = (uint8_t)(pb1 + src_row[4]);
                                dst_row[5] = (uint8_t)(pb1 + src_row[5]);
                                dst_row[6] = (uint8_t)(pb1 + src_row[6]);
                                dst_row[7] = (uint8_t)(pb1 + src_row[7]);
                            }
                        } else if (!sp->hflip && x_start == 0 && x_end == 8) {
                            const uint32_t *s32 = (const uint32_t *)src_row;
                            if (s32[0]) {
                                if (src_row[0]) dst_row[0] = (uint8_t)(pb1 + src_row[0]);
                                if (src_row[1]) dst_row[1] = (uint8_t)(pb1 + src_row[1]);
                                if (src_row[2]) dst_row[2] = (uint8_t)(pb1 + src_row[2]);
                                if (src_row[3]) dst_row[3] = (uint8_t)(pb1 + src_row[3]);
                            }
                            if (s32[1]) {
                                if (src_row[4]) dst_row[4] = (uint8_t)(pb1 + src_row[4]);
                                if (src_row[5]) dst_row[5] = (uint8_t)(pb1 + src_row[5]);
                                if (src_row[6]) dst_row[6] = (uint8_t)(pb1 + src_row[6]);
                                if (src_row[7]) dst_row[7] = (uint8_t)(pb1 + src_row[7]);
                            }
                        } else if (sp->hflip && x_start == 0 && x_end == 8) {
                            const uint32_t *s32 = (const uint32_t *)src_row;
                            if (s32[0]) {
                                if (src_row[0]) dst_row[7] = (uint8_t)(pb1 + src_row[0]);
                                if (src_row[1]) dst_row[6] = (uint8_t)(pb1 + src_row[1]);
                                if (src_row[2]) dst_row[5] = (uint8_t)(pb1 + src_row[2]);
                                if (src_row[3]) dst_row[4] = (uint8_t)(pb1 + src_row[3]);
                            }
                            if (s32[1]) {
                                if (src_row[4]) dst_row[3] = (uint8_t)(pb1 + src_row[4]);
                                if (src_row[5]) dst_row[2] = (uint8_t)(pb1 + src_row[5]);
                                if (src_row[6]) dst_row[1] = (uint8_t)(pb1 + src_row[6]);
                                if (src_row[7]) dst_row[0] = (uint8_t)(pb1 + src_row[7]);
                            }
                        } else if (!sp->hflip) {
                            for (int px = x_start; px < x_end; px++) {
                                uint8_t cidx = src_row[px];
                                if (cidx) dst_row[px] = (uint8_t)(pb1 + cidx);
                            }
                        } else {
                            for (int px = x_start; px < x_end; px++) {
                                uint8_t cidx = src_row[7 - px];
                                if (cidx) dst_row[px] = (uint8_t)(pb1 + cidx);
                            }
                        }
                    }

                    if (drew_y0 < drew_y1) {
                        *has_flag = 1;
                        int dx0 = x_base + x_start;
                        int dx1 = x_base + x_end;
                        int st0 = drew_y0 >> 3;
                        int st1 = (drew_y1 - 1) >> 3;
                        for (int st = st0; st <= st1; st++) {
                            int sy_a = st << 3;
                            int sy_b = sy_a + 8;
                            int uy0 = (drew_y0 > sy_a) ? drew_y0 : sy_a;
                            int uy1 = (drew_y1 < sy_b) ? drew_y1 : sy_b;
                            uint32_t sbit = 1u << st;
                            if (!(*smask & sbit)) {
                                *smask |= sbit;
                                sx0[st] = (int16_t)dx0;
                                sx1[st] = (int16_t)dx1;
                                sy0[st] = (int16_t)uy0;
                                sy1[st] = (int16_t)uy1;
                            } else {
                                if (dx0 < sx0[st]) sx0[st] = (int16_t)dx0;
                                if (dx1 > sx1[st]) sx1[st] = (int16_t)dx1;
                                if (uy0 < sy0[st]) sy0[st] = (int16_t)uy0;
                                if (uy1 > sy1[st]) sy1[st] = (int16_t)uy1;
                            }
                        }
                    }
                }
            }
        }
    }

    if (need_beh) {
        pack_spr_bands(beh_bands, beh_mask, bx0, by0, bx1, by1);
        wb_spr_strips_tight(behind_fb, clr_beh_mask, prev_bx0, prev_by0, prev_bx1, prev_by1,
                            beh_mask, bx0, by0, bx1, by1);
        prev_beh_mask = beh_mask;
        if (beh_mask) {
            memcpy(prev_bx0, bx0, sizeof(bx0));
            memcpy(prev_by0, by0, sizeof(by0));
            memcpy(prev_bx1, bx1, sizeof(bx1));
            memcpy(prev_by1, by1, sizeof(by1));
        }
        prev_beh_sig = beh_sig;
        prev_beh_cnt = beh_cnt;
        prev_beh_valid = 1;
    }
    if (need_frt) {
        pack_spr_bands(frt_bands, frt_mask, fx0, fy0, fx1, fy1);
        wb_spr_strips_tight(front_fb, clr_frt_mask, prev_fx0, prev_fy0, prev_fx1, prev_fy1,
                            frt_mask, fx0, fy0, fx1, fy1);
        prev_frt_mask = frt_mask;
        if (frt_mask) {
            memcpy(prev_fx0, fx0, sizeof(fx0));
            memcpy(prev_fy0, fy0, sizeof(fy0));
            memcpy(prev_fx1, fx1, sizeof(fx1));
            memcpy(prev_fy1, fy1, sizeof(fy1));
        }
        prev_frt_sig = frt_sig;
        prev_frt_cnt = frt_cnt;
        prev_frt_valid = 1;
    }
}

/* ---- input ------------------------------------------------------------------- */

static int s_tour_hk_next = 0;
static int s_tour_hk_prev = 0;
static int s_tour_hk_hold = 0;
static int s_tour_hk_cam  = 0;
static int s_tour_hk_fwd  = 0;
static int s_tour_hk_back = 0;
static int s_tour_hk_exit = 0;

void n64_tour_consume_hotkeys(int *next_trk, int *prev_trk, int *toggle_hold, int *toggle_cam,
                              int *step_fwd, int *step_back, int *exit_tour)
{
    if (next_trk)    *next_trk    = s_tour_hk_next;
    if (prev_trk)    *prev_trk    = s_tour_hk_prev;
    if (toggle_hold) *toggle_hold = s_tour_hk_hold;
    if (toggle_cam)  *toggle_cam  = s_tour_hk_cam;
    if (step_fwd)    *step_fwd    = s_tour_hk_fwd;
    if (step_back)   *step_back   = s_tour_hk_back;
    if (exit_tour)   *exit_tour   = s_tour_hk_exit;
    s_tour_hk_next = s_tour_hk_prev = s_tour_hk_hold = s_tour_hk_cam = s_tour_hk_fwd = s_tour_hk_back = s_tour_hk_exit = 0;
}

static void poll_n64_input(nshvc_input *out)
{
    static float steer_acc[2] = { 0.0f, 0.0f };
    static int s_combo_held = 0;
    static int s_perf_combo_held = 0;
    memset(out, 0, sizeof(*out));
    joypad_poll();

    joypad_buttons_t held = joypad_get_buttons(JOYPAD_PORT_1);
    joypad_buttons_t pr   = joypad_get_buttons_pressed(JOYPAD_PORT_1);

    /* Universal L + R + START combo returns to Boot Menu from anywhere */
    int combo_now = (held.l && held.r && held.start);
    if (combo_now && !s_combo_held) {
        s_combo_held = 1;
        g_n64_reopen_launcher = 1;
        out->controller[0].on = 1;
        out->controller[0].style = NSHVC_STYLE_ORIG;
        return;
    }
    if (!combo_now)
        s_combo_held = 0;

    /* Live L + R + C-DOWN combo cycles PERF HUD: OFF -> FPS ONLY -> FULL STATS */
    int perf_combo = (held.l && held.r && held.c_down);
    if (perf_combo && !s_perf_combo_held) {
        s_perf_combo_held = 1;
        g_n64_cfg.perf_hud = (g_n64_cfg.perf_hud + 1) % N64_PERF_MODE_COUNT;
    }
    if (!perf_combo)
        s_perf_combo_held = 0;

    if (g_n64_tour_active) {
        if (pr.r) s_tour_hk_next = 1;
        if (pr.l) s_tour_hk_prev = 1;
        if (g_n64_tour_paused) {
            if (pr.d_right || pr.c_right) s_tour_hk_fwd  = 1;
            if (pr.d_left  || pr.c_left)  s_tour_hk_back = 1;
        } else {
            if (pr.c_right || pr.d_right) s_tour_hk_next = 1;
            if (pr.c_left  || pr.d_left)  s_tour_hk_prev = 1;
        }
        if (pr.b || pr.a)                     s_tour_hk_hold = 1;
        if (pr.c_up)                          s_tour_hk_cam  = 1;
        if (pr.start || pr.z)                 s_tour_hk_exit = 1;
        /* Keep game controller buttons clear so Demo Tour drives uninterrupted */
        out->controller[0].on = 1;
        out->controller[0].style = NSHVC_STYLE_ORIG;
        return;
    }

#ifdef N64_TEST_GAMESEL
    /* Automated full-flow test: Title -> Game Sel -> Vehicle Sel -> Map Sel -> Race */
    if (g_updates >= 615 && g_updates <= 628) {
        out->controller[0].on = 1; out->controller[0].style = NSHVC_STYLE_ORIG;
        out->controller[0].buttons = NSHVC_CTL_MENU; /* Start on Title */
        return;
    }
    if (g_updates >= 780 && g_updates <= 792) {
        out->controller[0].on = 1; out->controller[0].style = NSHVC_STYLE_ORIG;
        out->controller[0].buttons = NSHVC_CTL_SOUTH; /* A on SPEED TRAX */
        return;
    }
    if (g_updates >= 940 && g_updates <= 952) {
        out->controller[0].on = 1; out->controller[0].style = NSHVC_STYLE_ORIG;
        out->controller[0].buttons = NSHVC_CTL_RIGHT; /* Next Vehicle */
        return;
    }
    if (g_updates >= 1080 && g_updates <= 1092) {
        out->controller[0].on = 1; out->controller[0].style = NSHVC_STYLE_ORIG;
        out->controller[0].buttons = NSHVC_CTL_SOUTH; /* Confirm Vehicle -> Course/Map Sel */
        return;
    }
    if (g_updates >= 1240 && g_updates <= 1252) {
        out->controller[0].on = 1; out->controller[0].style = NSHVC_STYLE_ORIG;
        out->controller[0].buttons = NSHVC_CTL_SOUTH; /* Confirm Initials / Novice Class */
        return;
    }
    if (g_updates >= 1400 && g_updates <= 1412) {
        out->controller[0].on = 1; out->controller[0].style = NSHVC_STYLE_ORIG;
        out->controller[0].buttons = NSHVC_CTL_SOUTH; /* Confirm / Advance */
        return;
    }
    if (g_updates >= 1560 && g_updates <= 1572) {
        out->controller[0].on = 1; out->controller[0].style = NSHVC_STYLE_ORIG;
        out->controller[0].buttons = NSHVC_CTL_SOUTH; /* Advance Map / Start Race */
        return;
    }
    if (g_updates >= 1720 && g_updates <= 1732) {
        out->controller[0].on = 1; out->controller[0].style = NSHVC_STYLE_ORIG;
        out->controller[0].buttons = NSHVC_CTL_SOUTH; /* Confirm AAA -> SPEED TRAX */
        return;
    }
    if (g_updates >= 1920 && g_updates <= 1932) {
        out->controller[0].on = 1; out->controller[0].style = NSHVC_STYLE_ORIG;
        out->controller[0].buttons = NSHVC_CTL_SOUTH; /* Select NOVICE -> NOVICE CLASS BEST TOTAL */
        return;
    }
    if (g_updates >= 2140 && g_updates <= 2152) {
        out->controller[0].on = 1; out->controller[0].style = NSHVC_STYLE_ORIG;
        out->controller[0].buttons = NSHVC_CTL_SOUTH; /* Select PLAY -> Start Normal Race! */
        return;
    }
#endif

    for (int p = 0; p < 2; p++) {
        joypad_port_t port = (p == 0) ? JOYPAD_PORT_1 : JOYPAD_PORT_2;
        if (!joypad_is_connected(port))
            continue;

        joypad_inputs_t in = joypad_get_inputs(port);
        out->controller[p].on = 1;
        out->controller[p].style = NSHVC_STYLE_ORIG;

        uint16_t b = 0;
        if (in.btn.a)                        b |= NSHVC_CTL_SOUTH; /* Accelerate / Confirm */
        if (in.btn.b)                        b |= NSHVC_CTL_EAST;  /* Brake / Reverse */
        if (in.btn.z || (in.btn.c_down && !perf_combo)) b |= NSHVC_CTL_WEST; /* Boost / Back */
        if (in.btn.c_up)                     b |= NSHVC_CTL_NORTH; /* Camera / View */
        if (in.btn.l)                        b |= NSHVC_CTL_LB;    /* Hard Turn Left */
        if (in.btn.r)                        b |= NSHVC_CTL_RB;    /* Hard Turn Right */
        if (in.btn.c_left || in.btn.c_right) b |= NSHVC_CTL_BACK;  /* Select */
        if (in.btn.start)                    b |= NSHVC_CTL_MENU;  /* Start / Pause */
        if (in.btn.d_up)                     b |= NSHVC_CTL_UP;
        if (in.btn.d_right)                  b |= NSHVC_CTL_RIGHT;
        if (in.btn.d_down)                   b |= NSHVC_CTL_DOWN;
        if (in.btn.d_left)                   b |= NSHVC_CTL_LEFT;

        int sx = in.stick_x;
        int abs_x = (sx < 0) ? -sx : sx;
        if (abs_x > 10) {
            if (steer_acc[p] == 0.0f) steer_acc[p] = 0.999f;
            float duty = (float)(abs_x - 10) / 62.0f;
            if (duty > 1.0f) duty = 1.0f;
            steer_acc[p] += duty;
            if (steer_acc[p] >= 1.0f) {
                steer_acc[p] -= 1.0f;
                b |= (sx < 0) ? NSHVC_CTL_LEFT : NSHVC_CTL_RIGHT;
            }
            if (abs_x > 64)
                b |= (sx < 0) ? NSHVC_CTL_LB : NSHVC_CTL_RB;
        } else {
            steer_acc[p] = 0.0f;
        }
        out->controller[p].buttons = b;

        /* Leave lx=0 so controls.c's binary |lx|>0.5 threshold does not bypass analog PWM */
        out->controller[p].lx = 0.0f;
        out->controller[p].ly = (in.stick_y > 24) ? -1.0f : ((in.stick_y < -24) ? 1.0f : 0.0f);
    }
}

const char *nshvc_key_name(nshvc_key key) { (void)key; return ""; }
const char *nshvc_controller_name(uint32_t c) { return (c < 2) ? "N64 Controller" : ""; }
const char *nshvc_controller_label(uint32_t c, uint32_t ctl)
{
    (void)c;
    switch (ctl) {
    case NSHVC_CTL_SOUTH: return "A";
    case NSHVC_CTL_EAST:  return "B";
    case NSHVC_CTL_WEST:  return "Z / C-Dn";
    case NSHVC_CTL_NORTH: return "C-Up";
    case NSHVC_CTL_LB:    return "L";
    case NSHVC_CTL_RB:    return "R";
    case NSHVC_CTL_BACK:  return "C-L / C-R";
    case NSHVC_CTL_MENU:  return "Start";
    default:              return "";
    }
}
int nshvc_window_to_picture(float x, float y, int32_t *px, int32_t *py) { (void)x; (void)y; (void)px; (void)py; return 0; }
uint32_t nshvc_text_read(char *buffer, uint32_t max) { (void)buffer; (void)max; return 0; }
void nshvc_text_input(int on) { (void)on; }

/* ---- saves and assets -------------------------------------------------------- */

#define EEP_MAGIC 0x50533634u /* "PS64" */

static const eepfs_entry_t k_eep_files[6] = {
    { "/save",     1032 },
    { "/options",    16 },
    { "/keys",       24 },
    { "/buttons",    32 },
    { "/buttons2",   32 },
    { "/n64cfg",     32 },
};
static int g_eep_ok = 0;
static uint8_t s_eep_ram_save[1032];
static uint8_t s_eep_ram_small[5][32];
static uint8_t s_eep_buf[1032];
static uint8_t s_eep_cur[1032];

static int find_eep_slot(const char *name)
{
    if (!name) return -1;
    for (int i = 0; i < 6; i++) {
        if (strcmp(name, k_eep_files[i].path + 1) == 0) return i;
    }
    return -1;
}

static uint8_t *eep_ram_ptr(int slot)
{
    return (slot == 0) ? s_eep_ram_save : s_eep_ram_small[slot - 1];
}

int nshvc_save_write(const char *name, const void *data, uint32_t size)
{
    int slot = find_eep_slot(name);
    if (slot < 0 || !data) return -1;
    size_t entry_sz = k_eep_files[slot].size;
    size_t max_pay = entry_sz - 8;
    if (size > max_pay) return -1;

    memset(s_eep_buf, 0, entry_sz);
    uint32_t hdr[2] = { EEP_MAGIC, size };
    memcpy(s_eep_buf, hdr, 8);
    if (size) memcpy(s_eep_buf + 8, data, size);
    memcpy(eep_ram_ptr(slot), s_eep_buf, entry_sz);

    if (g_eep_ok) {
        if (eepfs_read(k_eep_files[slot].path, s_eep_cur, entry_sz) == EEPFS_ESUCCESS &&
            memcmp(s_eep_cur, s_eep_buf, entry_sz) == 0) {
            return 0;
        }
        return (eepfs_write(k_eep_files[slot].path, s_eep_buf, entry_sz) == EEPFS_ESUCCESS) ? 0 : -1;
    }
    return 0;
}

int nshvc_save_read(const char *name, void *data, uint32_t size)
{
    int slot = find_eep_slot(name);
    if (slot < 0 || !data) return -1;
    size_t entry_sz = k_eep_files[slot].size;
    size_t max_pay = entry_sz - 8;

    int ok = 0;
    if (g_eep_ok && eepfs_read(k_eep_files[slot].path, s_eep_buf, entry_sz) == EEPFS_ESUCCESS) {
        ok = 1;
    } else if (!g_eep_ok) {
        memcpy(s_eep_buf, eep_ram_ptr(slot), entry_sz);
        ok = 1;
    }
    if (!ok) return -1;

    uint32_t hdr[2];
    memcpy(hdr, s_eep_buf, 8);
    if (hdr[0] != EEP_MAGIC || hdr[1] > max_pay) return -1;
    uint32_t n = (hdr[1] < size) ? hdr[1] : size;
    if (n) memcpy(data, s_eep_buf + 8, n);
    return (int)n;
}

void nshvc_save_delete(const char *name)
{
    int slot = find_eep_slot(name);
    if (slot < 0) return;
    memset(eep_ram_ptr(slot), 0, k_eep_files[slot].size);
    if (g_eep_ok) eepfs_erase(k_eep_files[slot].path);
}

#define N64_PERSIST_MAGIC_V1 0x4E363443u /* "N64C" */
#define N64_PERSIST_MAGIC_V2 0x4E363444u /* "N64D" */

typedef struct {
    uint32_t magic;
    int16_t  overscan;
    uint8_t  aspect_16_9;
    uint8_t  video_mode;
    uint8_t  music_mode;
    uint8_t  demo_npcs;
    uint8_t  tour_start_course;
    uint8_t  launch_mode;
    uint8_t  solid_flags;      /* bit0=wheels, bit1=eyes, bit2=trees */
    uint8_t  pad[3];
} N64PersistCfg;

void n64_cfg_load(void)
{
    N64PersistCfg p;
    memset(&p, 0, sizeof(p));
    int n = nshvc_save_read("n64cfg", &p, sizeof(p));
    int is_v2 = (n == (int)sizeof(p) && p.magic == N64_PERSIST_MAGIC_V2);
    int is_v1 = (n >= 12 && p.magic == N64_PERSIST_MAGIC_V1);
    if (is_v2 || is_v1) {
        if (p.overscan >= 0 && p.overscan <= 24)
            g_n64_cfg.overscan = (int)p.overscan;
        g_n64_cfg.aspect_16_9 = p.aspect_16_9 ? 1 : 0;
        if (p.video_mode < N64_VIDEO_MODE_COUNT)
            g_n64_cfg.video_mode = p.video_mode;
        if (p.music_mode < N64_MUSIC_MODE_COUNT)
            g_n64_cfg.music_mode = p.music_mode;
        g_n64_cfg.demo_npcs = p.demo_npcs ? 1 : 0;
        if (p.tour_start_course < N64_TOUR_COURSE_COUNT)
            g_n64_cfg.tour_start_course = p.tour_start_course;
        if (p.launch_mode <= N64_LAUNCH_PLAY_TRACK)
            g_n64_cfg.launch_mode = p.launch_mode;
        if (is_v2) {
            g_n64_cfg.solid_wheels = (p.solid_flags & 0x01u) ? 1 : 0;
            g_n64_cfg.solid_eyes   = (p.solid_flags & 0x02u) ? 1 : 0;
            g_n64_cfg.solid_trees  = (p.solid_flags & 0x04u) ? 1 : 0;
            g_n64_cfg.fast_render  = (p.solid_flags & 0x08u) ? 1 : 0;
            if (p.pad[0] >= 1 && p.pad[0] <= N64_PERF_MODE_COUNT)
                g_n64_cfg.perf_hud = (int)(p.pad[0] - 1);
        }
    }
#ifdef N64_TEST_ALL_3D
    g_n64_cfg.solid_wheels = 1;
    g_n64_cfg.solid_eyes   = 1;
    g_n64_cfg.solid_trees  = 1;
#elif defined(N64_TEST_ALL_SPRITE)
    g_n64_cfg.solid_wheels = 0;
    g_n64_cfg.solid_eyes   = 0;
    g_n64_cfg.solid_trees  = 0;
#endif
#ifdef N64_TEST_43
    g_n64_cfg.aspect_16_9 = 0;
#endif
#ifdef N64_TEST_16_9
    g_n64_cfg.aspect_16_9 = 1;
#endif
#ifdef N64_TEST_480I
    g_n64_cfg.video_mode = N64_VIDEO_480I_AA;
#elif defined(N64_TEST_480I_SHARP)
    g_n64_cfg.video_mode = N64_VIDEO_480I_SHARP;
#elif defined(N64_TEST_448_480I)
    g_n64_cfg.video_mode = N64_VIDEO_448x480I_SHARP;
#elif defined(N64_TEST_384_480I)
    g_n64_cfg.video_mode = N64_VIDEO_384x480I_SHARP;
#elif defined(N64_TEST_320_480I)
    g_n64_cfg.video_mode = N64_VIDEO_320x480I_SHARP;
#elif defined(N64_TEST_240P_SHARP)
    g_n64_cfg.video_mode = N64_VIDEO_240P_SHARP;
#endif
#ifdef N64_TEST_FAST_RENDER
    g_n64_cfg.fast_render = 1;
#endif
#ifdef N64_TEST_PERF_HUD
    g_n64_cfg.perf_hud = N64_TEST_PERF_HUD;
#endif
#ifdef N64_TEST_TOUR_ALL12
    g_n64_cfg.launch_mode = N64_LAUNCH_TOUR;
#ifdef N64_TEST_TOUR_START
    g_n64_cfg.tour_start_course = N64_TEST_TOUR_START;
#endif
#endif
}

void n64_cfg_save(void)
{
    N64PersistCfg p;
    memset(&p, 0, sizeof(p));
    p.magic             = N64_PERSIST_MAGIC_V2;
    p.overscan          = (int16_t)g_n64_cfg.overscan;
    p.aspect_16_9       = (uint8_t)(g_n64_cfg.aspect_16_9 ? 1 : 0);
    p.video_mode        = (uint8_t)g_n64_cfg.video_mode;
    p.music_mode        = (uint8_t)g_n64_cfg.music_mode;
    p.demo_npcs         = (uint8_t)(g_n64_cfg.demo_npcs ? 1 : 0);
    p.tour_start_course = (uint8_t)g_n64_cfg.tour_start_course;
    p.launch_mode       = (uint8_t)g_n64_cfg.launch_mode;
    p.solid_flags       = (uint8_t)((g_n64_cfg.solid_wheels ? 0x01u : 0u) |
                                    (g_n64_cfg.solid_eyes   ? 0x02u : 0u) |
                                    (g_n64_cfg.solid_trees  ? 0x04u : 0u) |
                                    (g_n64_cfg.fast_render  ? 0x08u : 0u));
    p.pad[0]            = (uint8_t)(g_n64_cfg.perf_hud + 1);
    nshvc_save_write("n64cfg", &p, sizeof(p));
}

#define MAX_ASSETS 8
static int g_asset_fds[MAX_ASSETS];

nshvc_asset nshvc_asset_open(const char *path)
{
    nshvc_asset a = { 0 };
    char dfs_path[128];
    snprintf(dfs_path, sizeof(dfs_path), "/%s", path);
    int fd = dfs_open(dfs_path);
    if (fd < 0) return a;
    for (int i = 0; i < MAX_ASSETS; i++) {
        if (g_asset_fds[i] == 0) {
            g_asset_fds[i] = fd + 1;
            a.id = (uint32_t)(i + 1);
            return a;
        }
    }
    dfs_close(fd);
    return a;
}

uint32_t nshvc_asset_read(nshvc_asset a, void *data, uint32_t size)
{
    if (a.id == 0 || a.id > MAX_ASSETS) return 0;
    int fd = g_asset_fds[a.id - 1] - 1;
    if (fd < 0) return 0;
    int n = dfs_read(data, 1, (int)size, fd);
    return (n > 0) ? (uint32_t)n : 0;
}

void nshvc_asset_close(nshvc_asset a)
{
    if (a.id == 0 || a.id > MAX_ASSETS) return;
    int fd = g_asset_fds[a.id - 1] - 1;
    if (fd >= 0) dfs_close(fd);
    g_asset_fds[a.id - 1] = 0;
}

/* ---- game loop --------------------------------------------------------------- */

static char g_last_dbg[128] = "No banner";

void dbg_banner(const char *msg)
{
    if (msg) {
        strncpy(g_last_dbg, msg, sizeof(g_last_dbg) - 1);
        g_last_dbg[sizeof(g_last_dbg) - 1] = 0;
    }
    surface_t *disp = display_get();
    graphics_fill_screen(disp, graphics_make_color(0, 40, 120, 255));
    graphics_draw_text(disp, 12, 12, g_last_dbg);
    display_show(disp);
}

void abort(void)
{
    void *ra = __builtin_return_address(0);
    surface_t *disp = display_try_get();
    for (int tries = 0; !disp && tries < 12; tries++) {
        wait_ms(16);
        disp = display_try_get();
    }
    if (disp) {
        graphics_fill_screen(disp, graphics_make_color(140, 0, 80, 255));
        char buf[64];
        snprintf(buf, sizeof(buf), "ABORT! RA=%p", ra);
        graphics_draw_text(disp, 12, 16, buf);

        /* Split g_last_dbg by newlines */
        int y = 36;
        char line[64];
        const char *p = g_last_dbg;
        while (*p && y < 220) {
            int len = 0;
            while (*p && *p != '\n' && len < (int)sizeof(line) - 1) {
                line[len++] = *p++;
            }
            line[len] = 0;
            if (*p == '\n') p++;
            graphics_draw_text(disp, 12, y, line);
            y += 18;
        }
        display_show(disp);
    }
    while (1) {}
}

static void n64_exc_handler(exception_t *ex)
{
    surface_t *disp = display_try_get();
    if (disp) {
        graphics_fill_screen(disp, graphics_make_color(140, 0, 0, 255));
        char buf[128];
        snprintf(buf, sizeof(buf), "EXC %d (%s) EPC=%08lx BAD=%08lx",
                 (int)ex->code, ex->info ? ex->info : "",
                 (unsigned long)ex->regs->epc, (unsigned long)ex->regs->cr);
        graphics_draw_text(disp, 8, 16, buf);
        snprintf(buf, sizeof(buf), "RA=%08lx SP=%08lx",
                 (unsigned long)ex->regs->gpr[31], (unsigned long)ex->regs->gpr[29]);
        graphics_draw_text(disp, 8, 32, buf);
        display_show(disp);
    }
    while (1) {}
}

static uint32_t g_prof_far_us = 0, g_prof_near_us = 0, g_prof_cmp_us = 0, g_prof_tw_us = 0, g_prof_v2_us = 0, g_prof_gnd_us = 0, g_prof_frm_us = 0;
uint32_t g_p_mod_t = 0, g_p_spr_t = 0, g_p_fac_t = 0, g_p_sh_t = 0, g_p_sol_t = 0;
uint32_t g_p_trk_t = 0, g_p_see_t = 0, g_p_mf_t = 0;
uint32_t g_p_clr_t = 0, g_p_wat_t = 0;
uint32_t g_p_eff_t = 0, g_p_vbt_t = 0, g_p_lay_t = 0;
static int g_p_up_steps = 0;
uint8_t g_n64_micro_prof = 0;
extern uint32_t g_p_dx_pt, g_p_dx_pj, g_p_dx_fc, g_p_dx_ds, g_p_dx_mf, g_p_dx_mo;
uint32_t g_p_mod_n = 0, g_p_spr_n = 0, g_p_fac_n = 0;
static uint32_t g_p_rdl_us = 0, g_p_dl_cmds = 0;
uint32_t g_p_pre_us = 0;
static uint32_t g_p_rdl_only_us = 0;
static uint32_t g_p_n_sh = 0, g_p_n_flat = 0, g_p_n_tx = 0, g_p_n_qd = 0;
static uint32_t g_p_rdl_sh_t = 0, g_p_rdl_tx_t = 0, g_p_rdl_qd_t = 0;
uint32_t g_p_v2_hl = 0, g_p_v2_ly = 0, g_p_v2_sp = 0, g_p_v2_fx = 0;
uint32_t g_p_cmp_3d = 0, g_p_cmp_hud = 0, g_p_dt_t = 0;
uint32_t g_p_rvp_po = 0, g_p_rvp_vu = 0;
uint32_t g_p_tw_sav = 0, g_p_tw_obj = 0, g_p_tw_rec = 0, g_p_tw_res = 0;
uint32_t g_p_up_ph = 0, g_p_up_hn = 0, g_p_up_vu = 0, g_p_up_fp = 0, g_p_up_ke = 0;

static float k_u8_to_f[256];
static int   k_u8_to_f_init = 0;

static inline void emit_rdpq_flat_tri(float x0, float y0, uint16_t z0,
                                      float x1, float y1, uint16_t z1,
                                      float x2, float y2, uint16_t z2,
                                      int want_z)
{
    /* Use official rdpq_triangle() which writes RSPQ arguments before command header
     * and emits AUTOSYNC_PIPE — avoiding real-N64 RSP concurrent-polling races! */
    if (want_z) {
        const float inv_32767 = 1.0f / 32767.0f;
        float v0[3] = { x0, y0, (float)z0 * inv_32767 };
        float v1[3] = { x1, y1, (float)z1 * inv_32767 };
        float v2[3] = { x2, y2, (float)z2 * inv_32767 };
        rdpq_triangle(&TRIFMT_ZBUF, v0, v1, v2);
    } else {
        float v0[2] = { x0, y0 };
        float v1[2] = { x1, y1 };
        float v2[2] = { x2, y2 };
        rdpq_triangle(&TRIFMT_FILL, v0, v1, v2);
    }
}

static inline uint32_t scale_rgba_br(uint32_t rgba, int br)
{
    uint32_t r = ((rgba >> 24) & 0xFFu) * (uint32_t)br / 15u;
    uint32_t g = ((rgba >> 16) & 0xFFu) * (uint32_t)br / 15u;
    uint32_t b = ((rgba >>  8) & 0xFFu) * (uint32_t)br / 15u;
    return (r << 24) | (g << 16) | (b << 8) | (rgba & 0xFFu);
}

static uint8_t blend_darken_alpha(void)
{
    if (!(g_blend.use_fixed && g_blend.subtract && (g_blend.layers & 0x03) == 0x03 &&
          !(g_blend.layers & 0x10) && g_blend.fixed_bgr15 != 0))
        return 0;
    uint8_t lr = (uint8_t)(g_blend.fixed_bgr15 & 31u);
    uint8_t lg = (uint8_t)((g_blend.fixed_bgr15 >> 5) & 31u);
    uint8_t lb = (uint8_t)((g_blend.fixed_bgr15 >> 10) & 31u);
    uint8_t lvl = lr;
    if (lg > lvl) lvl = lg;
    if (lb > lvl) lvl = lb;
    if (lvl == 0) return 0;
    if (g_blend.prevent == 1)
        return (uint8_t)(((uint32_t)lvl * 76u) / 31u);
    return (lvl >= 31) ? 255 : (uint8_t)((lvl * 255u) / 31u);
}

static void draw_darken_rect(int act_ox, int act_w, uint8_t alpha)
{
    if (alpha == 0) return;
    rdpq_set_mode_standard();
    rdpq_mode_combiner(RDPQ_COMBINER_FLAT);
    rdpq_mode_blender(RDPQ_BLENDER_MULTIPLY);
    rdpq_set_prim_color(RGBA32(0, 0, 0, alpha));
    rdpq_fill_rectangle(act_ox, 0, act_ox + act_w, OUT_H);
    rdpq_set_mode_standard();
    rdpq_mode_tlut(TLUT_RGBA16);
    rdpq_mode_alphacompare(1);
}

static void fill_darken_span(int act_ox, int act_w, int scr_w, float scale_x,
                             int s0, int s1, int py0, int py1)
{
    if (s0 < 0) s0 = 0;
    if (s1 > scr_w) s1 = scr_w;
    if (s1 <= s0) return;
    int px0 = act_ox + (int)floorf((float)s0 * scale_x);
    int px1 = act_ox + (int)ceilf((float)s1 * scale_x);
    if (px0 < act_ox) px0 = act_ox;
    if (px1 > act_ox + act_w) px1 = act_ox + act_w;
    if (px1 > px0)
        rdpq_fill_rectangle(px0, py0, px1, py1);
}

static void draw_darken_windowed(int act_ox, int act_w, int scr_w, float scale_x, uint8_t alpha)
{
    if (alpha == 0 || g_blend.prevent == 3)
        return;
    if (g_blend.prevent == 0 || !(g_windows.layer_use[5] & NSHVC_WIN1)) {
        draw_darken_rect(act_ox, act_w, alpha);
        return;
    }

    int inv = (g_windows.layer_use[5] & NSHVC_WIN1_INVERT) != 0;
    int darken_inside = ((g_blend.prevent == 1) != inv);

    rdpq_set_mode_standard();
    rdpq_mode_combiner(RDPQ_COMBINER_FLAT);
    rdpq_mode_blender(RDPQ_BLENDER_MULTIPLY);
    rdpq_set_prim_color(RGBA32(0, 0, 0, alpha));

    int y = 0;
    while (y < ORIG_H) {
        int wl = g_lines_cur.has_win1_l ? g_lines_cur.win1_l[y] : g_windows.w[0].left;
        int wr = g_lines_cur.has_win1_r ? g_lines_cur.win1_r[y] : g_windows.w[0].right;
        int y0 = y++;
        while (y < ORIG_H) {
            int nwl = g_lines_cur.has_win1_l ? g_lines_cur.win1_l[y] : g_windows.w[0].left;
            int nwr = g_lines_cur.has_win1_r ? g_lines_cur.win1_r[y] : g_windows.w[0].right;
            if (nwl != wl || nwr != wr)
                break;
            y++;
        }
        int py0 = OUT_OFF_Y + (y0 * OUT_H) / ORIG_H;
        int py1 = OUT_OFF_Y + (y * OUT_H) / ORIG_H;
        if (py1 <= py0) continue;

        if (darken_inside) {
            if (wl <= wr)
                fill_darken_span(act_ox, act_w, scr_w, scale_x, wl, wr + 1, py0, py1);
        } else {
            if (wl > wr) {
                rdpq_fill_rectangle(act_ox, py0, act_ox + act_w, py1);
            } else {
                fill_darken_span(act_ox, act_w, scr_w, scale_x, 0, wl, py0, py1);
                fill_darken_span(act_ox, act_w, scr_w, scale_x, wr + 1, scr_w, py0, py1);
            }
        }
    }

    rdpq_set_mode_standard();
    rdpq_mode_tlut(TLUT_RGBA16);
    rdpq_mode_alphacompare(1);
}

static inline int dl_cmd_ortho_fits(const N64DrawCmd *nc)
{
    return nc->x[0] >= -2040.0f && nc->x[0] <= 2040.0f &&
           nc->x[1] >= -2040.0f && nc->x[1] <= 2040.0f &&
           nc->x[2] >= -2040.0f && nc->x[2] <= 2040.0f &&
           nc->y[0] >= -2040.0f && nc->y[0] <= 2040.0f &&
           nc->y[1] >= -2040.0f && nc->y[1] <= 2040.0f &&
           nc->y[2] >= -2040.0f && nc->y[2] <= 2040.0f;
}

static inline int dl_should_use_ortho(const N64DrawList *dl, uint32_t c,
                                      int post_3d_pending, int darken_pending)
{
    int run = 0;
    for (uint32_t k = c; k < dl->cmd_count && run < 2; k++) {
        const N64DrawCmd *nc = &dl->cmds[k];
        if ((post_3d_pending || darken_pending) && nc->is_2d)
            break;
        if ((nc->type == CMD_TRI_FLAT || nc->type == CMD_TRI_SHADE) && dl_cmd_ortho_fits(nc))
            run++;
        else
            break;
    }
    return (run >= 2);
}

static void render_draw_list(const N64DrawList *dl, uint8_t tunnel_alpha, int act_ox, int act_w)
{
    int mode = -1;
    int cur_zcmp = -1, cur_zwrt = -1;
    int br = g_screen.blank ? 0 : (g_screen.brightness & 15);
    int dl_z = (dl->depth_own != 0);
    const rdpq_antialias_t aa_mode = n64_cfg_aa_enabled() ? AA_STANDARD : AA_NONE;
    const float inv_32767 = 1.0f / 32767.0f;
    uint32_t last_prim_rgba = 0;
    uint16_t last_img = 0, last_s0 = 0, last_t0 = 0, last_s1 = 0, last_t1 = 0;
    int last_repeat = -1;
    int post_3d_pending = (dl_z && nshvc_rsp_has_post_3d());
    int darken_pending = (tunnel_alpha != 0);
    if (!k_u8_to_f_init) {
        for (int i = 0; i < 256; i++) k_u8_to_f[i] = (float)i * (1.0f / 255.0f);
        k_u8_to_f_init = 1;
    }
    if (br == 0)
        return;

    for (uint32_t c = 0; c < dl->cmd_count; c++) {
        const N64DrawCmd *cmd = &dl->cmds[c];
        if (post_3d_pending && cmd->is_2d) {
            if (mode == 4) {
                nshvc_rsp_ortho_end();
                mode = -1; cur_zcmp = -1; cur_zwrt = -1; last_img = 0;
            }
            float psx, psy, pox, poy;
            dl_viewport(dl, &psx, &psy, &pox, &poy);
            nshvc_rsp_run_post_3d(psx, psy, pox, poy, br);
            post_3d_pending = 0;
            mode = -1; cur_zcmp = -1; cur_zwrt = -1; last_img = 0;
        }
        if (darken_pending && cmd->is_2d) {
            if (mode == 4) {
                nshvc_rsp_ortho_end();
                mode = -1; cur_zcmp = -1; cur_zwrt = -1; last_img = 0;
            }
            draw_darken_rect(act_ox, act_w, tunnel_alpha);
            mode = -1; cur_zcmp = -1; cur_zwrt = -1; last_img = 0;
            darken_pending = 0;
        }
        if (cmd->type == CMD_TRI_FLAT) {
            g_p_n_sh++;
            g_p_n_flat++;
#if N64_PROF_LOG || N64_PERF_HUD
            uint32_t _t0 = TICKS_READ();
#endif
            uint32_t rgba = cmd->u.flat.rgba;
            if (cmd->direct_rgb && br < 15)
                rgba = scale_rgba_br(rgba, br);
            int want_z = dl_z && !cmd->is_2d;
            int want_zw = want_z && !cmd->depth_keep;
            uint32_t col3[3] = { rgba, rgba, rgba };
            int ortho_ok = 0;
            if (mode == 4) {
                ortho_ok = (want_z == cur_zcmp && want_zw == cur_zwrt)
                         ? 1 : nshvc_rsp_ortho_begin(want_z, want_zw, aa_mode == AA_STANDARD);
            } else if (dl_should_use_ortho(dl, c, post_3d_pending, darken_pending)) {
                ortho_ok = nshvc_rsp_ortho_begin(want_z, want_zw, aa_mode == AA_STANDARD);
            }
            if (ortho_ok) {
                if (nshvc_rsp_ortho_push_tri(cmd->x, cmd->y, cmd->z16, col3)) {
                    mode = 4; cur_zcmp = want_z; cur_zwrt = want_zw;
#if N64_PROF_LOG || N64_PERF_HUD
                    g_p_rdl_sh_t += (TICKS_READ() - _t0);
#endif
                    continue;
                }
                nshvc_rsp_ortho_end();
                mode = -1; cur_zcmp = -1; cur_zwrt = -1; last_img = 0; last_repeat = -1;
            }
            if (mode != 3 || want_z != cur_zcmp || want_zw != cur_zwrt) {
                rdpq_set_mode_standard();
                rdpq_mode_antialias(aa_mode);
                rdpq_mode_zbuf(want_z != 0, want_zw != 0);
                rdpq_mode_combiner(RDPQ_COMBINER_FLAT);
                rdpq_set_prim_color(color_from_packed32(rgba));
                if (want_z) {
                    float v0[3] = { cmd->x[0], cmd->y[0], (float)cmd->z16[0] * inv_32767 };
                    float v1[3] = { cmd->x[1], cmd->y[1], (float)cmd->z16[1] * inv_32767 };
                    float v2[3] = { cmd->x[2], cmd->y[2], (float)cmd->z16[2] * inv_32767 };
                    rdpq_triangle(&TRIFMT_ZBUF, v0, v1, v2);
                } else {
                    float v0[2] = { cmd->x[0], cmd->y[0] };
                    float v1[2] = { cmd->x[1], cmd->y[1] };
                    float v2[2] = { cmd->x[2], cmd->y[2] };
                    rdpq_triangle(&TRIFMT_FILL, v0, v1, v2);
                }
                mode = 3;
                cur_zcmp = want_z;
                cur_zwrt = want_zw;
                last_prim_rgba = rgba;
            } else {
                if (rgba != last_prim_rgba) {
                    rdpq_set_prim_color(color_from_packed32(rgba));
                    last_prim_rgba = rgba;
                }
                emit_rdpq_flat_tri(cmd->x[0], cmd->y[0], cmd->z16[0],
                                   cmd->x[1], cmd->y[1], cmd->z16[1],
                                   cmd->x[2], cmd->y[2], cmd->z16[2], want_z);
            }
#if N64_PROF_LOG || N64_PERF_HUD
            g_p_rdl_sh_t += (TICKS_READ() - _t0);
#endif
        } else if (cmd->type == CMD_TRI_SHADE) {
            g_p_n_sh++;
#if N64_PROF_LOG || N64_PERF_HUD
            uint32_t _t0 = TICKS_READ();
#endif
            int want_z = dl_z && !cmd->is_2d;
            int want_zw = want_z && !cmd->depth_keep;
            int ortho_ok = 0;
            if (mode == 4) {
                ortho_ok = (want_z == cur_zcmp && want_zw == cur_zwrt)
                         ? 1 : nshvc_rsp_ortho_begin(want_z, want_zw, aa_mode == AA_STANDARD);
            } else if (dl_should_use_ortho(dl, c, post_3d_pending, darken_pending)) {
                ortho_ok = nshvc_rsp_ortho_begin(want_z, want_zw, aa_mode == AA_STANDARD);
            }
            if (ortho_ok) {
                uint32_t col3[3];
                for (int k = 0; k < 3; k++) {
                    uint32_t c32 = ((uint32_t)cmd->u.shade.r[k] << 24) | ((uint32_t)cmd->u.shade.g[k] << 16) |
                                   ((uint32_t)cmd->u.shade.b[k] << 8)  | (uint32_t)cmd->u.shade.a[k];
                    if (cmd->direct_rgb && br < 15)
                        c32 = scale_rgba_br(c32, br);
                    col3[k] = c32;
                }
                if (nshvc_rsp_ortho_push_tri(cmd->x, cmd->y, cmd->z16, col3)) {
                    mode = 4; cur_zcmp = want_z; cur_zwrt = want_zw;
#if N64_PROF_LOG || N64_PERF_HUD
                    g_p_rdl_sh_t += (TICKS_READ() - _t0);
#endif
                    continue;
                }
                nshvc_rsp_ortho_end();
                mode = -1; cur_zcmp = -1; cur_zwrt = -1; last_img = 0; last_repeat = -1;
            }
            if (cmd->u.shade.r[0] == cmd->u.shade.r[1] && cmd->u.shade.r[1] == cmd->u.shade.r[2] &&
                cmd->u.shade.g[0] == cmd->u.shade.g[1] && cmd->u.shade.g[1] == cmd->u.shade.g[2] &&
                cmd->u.shade.b[0] == cmd->u.shade.b[1] && cmd->u.shade.b[1] == cmd->u.shade.b[2] &&
                cmd->u.shade.a[0] == cmd->u.shade.a[1] && cmd->u.shade.a[1] == cmd->u.shade.a[2]) {
                g_p_n_flat++;
                uint32_t rgba = ((uint32_t)cmd->u.shade.r[0] << 24) | ((uint32_t)cmd->u.shade.g[0] << 16) |
                                ((uint32_t)cmd->u.shade.b[0] << 8)  | (uint32_t)cmd->u.shade.a[0];
                if (cmd->direct_rgb && br < 15)
                    rgba = scale_rgba_br(rgba, br);
                if (mode != 3 || want_z != cur_zcmp || want_zw != cur_zwrt) {
                    rdpq_set_mode_standard();
                    rdpq_mode_antialias(aa_mode);
                    rdpq_mode_zbuf(want_z != 0, want_zw != 0);
                    rdpq_mode_combiner(RDPQ_COMBINER_FLAT);
                    rdpq_set_prim_color(color_from_packed32(rgba));
                    if (want_z) {
                        float v0[3] = { cmd->x[0], cmd->y[0], (float)cmd->z16[0] * inv_32767 };
                        float v1[3] = { cmd->x[1], cmd->y[1], (float)cmd->z16[1] * inv_32767 };
                        float v2[3] = { cmd->x[2], cmd->y[2], (float)cmd->z16[2] * inv_32767 };
                        rdpq_triangle(&TRIFMT_ZBUF, v0, v1, v2);
                    } else {
                        float v0[2] = { cmd->x[0], cmd->y[0] };
                        float v1[2] = { cmd->x[1], cmd->y[1] };
                        float v2[2] = { cmd->x[2], cmd->y[2] };
                        rdpq_triangle(&TRIFMT_FILL, v0, v1, v2);
                    }
                    mode = 3;
                    cur_zcmp = want_z;
                    cur_zwrt = want_zw;
                    last_prim_rgba = rgba;
                } else {
                    if (rgba != last_prim_rgba) {
                        rdpq_set_prim_color(color_from_packed32(rgba));
                        last_prim_rgba = rgba;
                    }
                    emit_rdpq_flat_tri(cmd->x[0], cmd->y[0], cmd->z16[0],
                                       cmd->x[1], cmd->y[1], cmd->z16[1],
                                       cmd->x[2], cmd->y[2], cmd->z16[2], want_z);
                }
            } else {
                if (mode != 0 || want_z != cur_zcmp || want_zw != cur_zwrt) {
                    rdpq_set_mode_standard();
                    rdpq_mode_antialias(aa_mode);
                    rdpq_mode_zbuf(want_z != 0, want_zw != 0);
                    rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
                    mode = 0;
                    cur_zcmp = want_z;
                    cur_zwrt = want_zw;
                }
                float scale_br = (cmd->direct_rgb && br < 15) ? ((float)br * (1.0f / 15.0f)) : 1.0f;
                if (want_z) {
                    float v0[7] = { cmd->x[0], cmd->y[0], (float)cmd->z16[0] * inv_32767, k_u8_to_f[cmd->u.shade.r[0]] * scale_br, k_u8_to_f[cmd->u.shade.g[0]] * scale_br, k_u8_to_f[cmd->u.shade.b[0]] * scale_br, k_u8_to_f[cmd->u.shade.a[0]] };
                    float v1[7] = { cmd->x[1], cmd->y[1], (float)cmd->z16[1] * inv_32767, k_u8_to_f[cmd->u.shade.r[1]] * scale_br, k_u8_to_f[cmd->u.shade.g[1]] * scale_br, k_u8_to_f[cmd->u.shade.b[1]] * scale_br, k_u8_to_f[cmd->u.shade.a[1]] };
                    float v2[7] = { cmd->x[2], cmd->y[2], (float)cmd->z16[2] * inv_32767, k_u8_to_f[cmd->u.shade.r[2]] * scale_br, k_u8_to_f[cmd->u.shade.g[2]] * scale_br, k_u8_to_f[cmd->u.shade.b[2]] * scale_br, k_u8_to_f[cmd->u.shade.a[2]] };
                    rdpq_triangle(&TRIFMT_ZBUF_SHADE, v0, v1, v2);
                } else {
                    float v0[6] = { cmd->x[0], cmd->y[0], k_u8_to_f[cmd->u.shade.r[0]] * scale_br, k_u8_to_f[cmd->u.shade.g[0]] * scale_br, k_u8_to_f[cmd->u.shade.b[0]] * scale_br, k_u8_to_f[cmd->u.shade.a[0]] };
                    float v1[6] = { cmd->x[1], cmd->y[1], k_u8_to_f[cmd->u.shade.r[1]] * scale_br, k_u8_to_f[cmd->u.shade.g[1]] * scale_br, k_u8_to_f[cmd->u.shade.b[1]] * scale_br, k_u8_to_f[cmd->u.shade.a[1]] };
                    float v2[6] = { cmd->x[2], cmd->y[2], k_u8_to_f[cmd->u.shade.r[2]] * scale_br, k_u8_to_f[cmd->u.shade.g[2]] * scale_br, k_u8_to_f[cmd->u.shade.b[2]] * scale_br, k_u8_to_f[cmd->u.shade.a[2]] };
                    rdpq_triangle(&TRIFMT_SHADE, v0, v1, v2);
                }
            }
#if N64_PROF_LOG || N64_PERF_HUD
            g_p_rdl_sh_t += (TICKS_READ() - _t0);
#endif
        } else if (cmd->type == CMD_TRI_TEX) {
            if (mode == 4) {
                nshvc_rsp_ortho_end();
                mode = -1; cur_zcmp = -1; cur_zwrt = -1; last_img = 0; last_repeat = -1;
            }
            if (cmd->img_id == 0 || cmd->img_id > g_num_images) continue;
            const N64Image *im = &g_images[cmd->img_id - 1];
            if (!im->data) continue;
            g_p_n_tx++;
#if N64_PROF_LOG || N64_PERF_HUD
            uint32_t _t0 = TICKS_READ();
#endif
            int want_z = dl_z && !cmd->is_2d;
            int want_zw = want_z && !cmd->depth_keep;
            if (mode != 1 || want_z != cur_zcmp || want_zw != cur_zwrt) {
                rdpq_set_mode_standard();
                rdpq_mode_antialias(aa_mode);
                rdpq_mode_zbuf(want_z != 0, want_zw != 0);
                rdpq_mode_combiner(RDPQ_COMBINER_TEX);
                rdpq_mode_tlut(TLUT_RGBA16);
                rdpq_mode_alphacompare(1);
                rdpq_mode_persp(true);
                mode = 1;
                cur_zcmp = want_z;
                cur_zwrt = want_zw;
            }
            if (last_img != cmd->img_id || last_s0 != cmd->u.tex.s0 || last_t0 != cmd->u.tex.t0 ||
                last_s1 != cmd->u.tex.s1 || last_t1 != cmd->u.tex.t1 || last_repeat != (int)cmd->u.tex.repeat) {
                if (cmd->u.tex.repeat) {
                    surface_t tile_surf = surface_make(
                        im->data + (size_t)cmd->u.tex.t0 * im->stride + cmd->u.tex.s0,
                        FMT_CI8, (uint16_t)(cmd->u.tex.s1 - cmd->u.tex.s0),
                        (uint16_t)(cmd->u.tex.t1 - cmd->u.tex.t0), im->stride);
                    rdpq_texparms_t tp = { .s.repeats = REPEAT_INFINITE, .t.repeats = REPEAT_INFINITE };
                    rdpq_tex_upload(TILE0, &tile_surf, &tp);
                } else {
                    surface_t im_surf = surface_make(im->data, FMT_CI8, im->w, im->h, im->stride);
                    rdpq_tex_upload_sub(TILE0, &im_surf, NULL, cmd->u.tex.s0, cmd->u.tex.t0, cmd->u.tex.s1, cmd->u.tex.t1);
                }
                last_img = cmd->img_id;
                last_s0 = cmd->u.tex.s0; last_t0 = cmd->u.tex.t0;
                last_s1 = cmd->u.tex.s1; last_t1 = cmd->u.tex.t1;
                last_repeat = (int)cmd->u.tex.repeat;
            }
            if (want_z) {
                float v0[6] = { cmd->x[0], cmd->y[0], (float)cmd->z16[0] * inv_32767, cmd->u.tex.u[0], cmd->u.tex.v[0], cmd->u.tex.inv_w[0] };
                float v1[6] = { cmd->x[1], cmd->y[1], (float)cmd->z16[1] * inv_32767, cmd->u.tex.u[1], cmd->u.tex.v[1], cmd->u.tex.inv_w[1] };
                float v2[6] = { cmd->x[2], cmd->y[2], (float)cmd->z16[2] * inv_32767, cmd->u.tex.u[2], cmd->u.tex.v[2], cmd->u.tex.inv_w[2] };
                rdpq_triangle(&TRIFMT_ZBUF_TEX, v0, v1, v2);
            } else {
                float v0[5] = { cmd->x[0], cmd->y[0], cmd->u.tex.u[0], cmd->u.tex.v[0], cmd->u.tex.inv_w[0] };
                float v1[5] = { cmd->x[1], cmd->y[1], cmd->u.tex.u[1], cmd->u.tex.v[1], cmd->u.tex.inv_w[1] };
                float v2[5] = { cmd->x[2], cmd->y[2], cmd->u.tex.u[2], cmd->u.tex.v[2], cmd->u.tex.inv_w[2] };
                rdpq_triangle(&TRIFMT_TEX, v0, v1, v2);
            }
#if N64_PROF_LOG || N64_PERF_HUD
            g_p_rdl_tx_t += (TICKS_READ() - _t0);
#endif
        } else if (cmd->type == CMD_QUAD_IMG) {
            if (mode == 4) {
                nshvc_rsp_ortho_end();
                mode = -1; cur_zcmp = -1; cur_zwrt = -1; last_img = 0; last_repeat = -1;
            }
            if (cmd->img_id == 0 || cmd->img_id > g_num_images) continue;
            const N64Image *im = &g_images[cmd->img_id - 1];
            if (!im->data) continue;
            g_p_n_qd++;
#if N64_PROF_LOG || N64_PERF_HUD
            uint32_t _t0 = TICKS_READ();
#endif
            float psx = (fabsf(cmd->u.quad.sx - 1.0f) < 1e-4f) ? 0.0f : cmd->u.quad.sx;
            float psy = (fabsf(cmd->u.quad.sy - 1.0f) < 1e-4f) ? 0.0f : cmd->u.quad.sy;
            int qs0 = cmd->u.quad.s0, qt0 = cmd->u.quad.t0;
            int qs1 = qs0 + cmd->u.quad.sw, qt1 = qt0 + cmd->u.quad.sh;
            float sx_eff = (psx == 0.0f) ? 1.0f : psx;
            float sy_eff = (psy == 0.0f) ? 1.0f : psy;
            float dx1 = cmd->u.quad.dx + (float)cmd->u.quad.sw * sx_eff;
            float dy1 = cmd->u.quad.dy + (float)cmd->u.quad.sh * sy_eff;
            if (dx1 <= 0.0f || cmd->u.quad.dx >= (float)OUT_W ||
                dy1 <= 0.0f || cmd->u.quad.dy >= (float)OUT_H) {
#if N64_PROF_LOG || N64_PERF_HUD
                g_p_rdl_qd_t += (TICKS_READ() - _t0);
#endif
                continue;
            }
            int want_z = dl_z && !cmd->is_2d;
            int want_zw = want_z && !cmd->depth_keep;
            if (mode != 2 || want_z != cur_zcmp || want_zw != cur_zwrt) {
                rdpq_mode_begin();
                    rdpq_set_mode_standard();
                    rdpq_mode_antialias(AA_NONE);
                    rdpq_mode_zbuf(want_z != 0, want_zw != 0);
                    rdpq_mode_combiner(RDPQ_COMBINER_TEX);
                    rdpq_mode_tlut(TLUT_RGBA16);
                    rdpq_mode_alphacompare(1);
                    if (want_z)
                        rdpq_mode_zoverride(true, (float)cmd->z16[0] * inv_32767, 0);
                rdpq_mode_end();
                mode = 2;
                cur_zcmp = want_z;
                cur_zwrt = want_zw;
            } else if (want_z) {
                rdpq_set_prim_depth_raw(cmd->z16[0], 0);
            }
            surface_t im_surf = surface_make(im->data, FMT_CI8, im->w, im->h, im->stride);
            if (cmd->u.quad.sw > 0 && cmd->u.quad.sh > 0 &&
                (im->stride & 7) == 0 &&
                (uint32_t)(((qs1 + 7) & ~7) - (qs0 & ~7)) * (uint32_t)cmd->u.quad.sh <= 2048u &&
                qs1 <= im->w && qt1 <= im->h) {
                if (last_img != cmd->img_id || last_s0 != qs0 || last_t0 != qt0 ||
                    last_s1 != qs1 || last_t1 != qt1 || last_repeat != 0) {
                    rdpq_tex_upload_sub(TILE0, &im_surf, NULL, qs0, qt0, qs1, qt1);
                    last_img = cmd->img_id;
                    last_s0 = qs0; last_t0 = qt0;
                    last_s1 = qs1; last_t1 = qt1;
                    last_repeat = 0;
                }
                if (!cmd->u.quad.flip_x && !cmd->u.quad.flip_y &&
                    psx == 0.0f && psy == 0.0f &&
                    cmd->u.quad.dx >= 0.0f && cmd->u.quad.dy >= 0.0f &&
                    dx1 <= (float)OUT_W && dy1 <= (float)OUT_H) {
                    rdpq_texture_rectangle(TILE0, cmd->u.quad.dx, cmd->u.quad.dy,
                        dx1, dy1, (float)qs0, (float)qt0);
                } else {
                    float fx0 = ceilf(cmd->u.quad.dx - 1e-4f);
                    float fy0 = ceilf(cmd->u.quad.dy - 1e-4f);
                    float fx1 = ceilf(dx1 - 1e-4f);
                    float fy1 = ceilf(dy1 - 1e-4f);
                    if (fx0 < 0.0f) fx0 = 0.0f;
                    if (fy0 < 0.0f) fy0 = 0.0f;
                    if (fx1 > (float)OUT_W) fx1 = (float)OUT_W;
                    if (fy1 > (float)OUT_H) fy1 = (float)OUT_H;
                    if (fx1 > fx0 && fy1 > fy0) {
                        float inv_sx = 1.0f / sx_eff;
                        float inv_sy = 1.0f / sy_eff;
                        float rx0, rx1, rs0, rs1;
                        float ry0, ry1, rt0, rt1;
                        if (!cmd->u.quad.flip_x) {
                            rx0 = fx0; rx1 = fx1;
                            rs0 = (float)qs0 + (fx0 - cmd->u.quad.dx) * inv_sx;
                            rs1 = (float)qs1 + (fx1 - dx1) * inv_sx;
                            if (rs0 < (float)qs0) rs0 = (float)qs0;
                        } else {
                            rx0 = fx1; rx1 = fx0;
                            rs0 = (float)qs0 + (dx1 - fx1) * inv_sx;
                            rs1 = (float)qs1 - (fx0 - cmd->u.quad.dx) * inv_sx;
                            if (rs1 > (float)qs1) rs1 = (float)qs1;
                            if (fx1 - fx0 < 1.5f && rs0 < (float)qs0) rs0 = (float)qs0;
                        }
                        if (!cmd->u.quad.flip_y) {
                            ry0 = fy0; ry1 = fy1;
                            rt0 = (float)qt0 + (fy0 - cmd->u.quad.dy) * inv_sy;
                            rt1 = (float)qt1 + (fy1 - dy1) * inv_sy;
                            if (rt0 < (float)qt0) rt0 = (float)qt0;
                        } else {
                            ry0 = fy1; ry1 = fy0;
                            rt0 = (float)qt0 + (dy1 - fy1) * inv_sy;
                            rt1 = (float)qt1 - (fy0 - cmd->u.quad.dy) * inv_sy;
                            if (rt1 > (float)qt1) rt1 = (float)qt1;
                            if (fy1 - fy0 < 1.5f && rt0 < (float)qt0) rt0 = (float)qt0;
                        }
                        if (rs1 > rs0 && rt1 > rt0) {
                            rdpq_texture_rectangle_scaled(TILE0, rx0, ry0, rx1, ry1,
                                rs0, rt0, rs1, rt1);
                        }
                    }
                }
            } else {
                last_img = 0; last_repeat = -1;
                rdpq_tex_blit(&im_surf, cmd->u.quad.dx, cmd->u.quad.dy, &(rdpq_blitparms_t){
                    .s0 = qs0,
                    .t0 = qt0,
                    .width = cmd->u.quad.sw,
                    .height = cmd->u.quad.sh,
                    .scale_x = psx,
                    .scale_y = psy,
                    .flip_x = cmd->u.quad.flip_x != 0,
                    .flip_y = cmd->u.quad.flip_y != 0,
                });
                mode = -1; cur_zcmp = -1; cur_zwrt = -1;
            }
#if N64_PROF_LOG || N64_PERF_HUD
            g_p_rdl_qd_t += (TICKS_READ() - _t0);
#endif
        } else if (cmd->type == CMD_MESH) {
            if (mode == 4) {
                nshvc_rsp_ortho_end();
                mode = -1; cur_zcmp = -1; cur_zwrt = -1; last_img = 0;
            }
            uint16_t mi = cmd->u.mesh.mesh_cmd_idx;
            if (dl->mesh_cmds && mi < dl->mesh_cmd_count) {
                const N64MeshCmd *mc = &dl->mesh_cmds[mi];
                float msx, msy, mox, moy;
                dl_viewport(dl, &msx, &msy, &mox, &moy);
                nshvc_rsp_draw_mesh_now(mc->mesh_id, &mc->view,
                                        dl->mesh_insts + mc->inst_first, mc->inst_count,
                                        msx, msy, mox, moy, br,
                                        mc->cull, mc->front_ccw, mc->depth_keep);
                /* Tiny3D overwrote RDP state; invalidate cached mode/tex */
                mode = -1;
                cur_zcmp = -1;
                cur_zwrt = -1;
                last_img = 0;
                last_repeat = -1;
            }
        }
    }
    if (mode == 4) {
        nshvc_rsp_ortho_end();
        mode = -1;
    }
    if (post_3d_pending) {
        float psx, psy, pox, poy;
        dl_viewport(dl, &psx, &psy, &pox, &poy);
        nshvc_rsp_run_post_3d(psx, psy, pox, poy, br);
    }
    if (darken_pending) {
        if (mode == 4) {
            nshvc_rsp_ortho_end();
            mode = -1;
        }
        draw_darken_rect(act_ox, act_w, tunnel_alpha);
    }
    rdpq_set_mode_standard();
}

static void fast_clear_z(const surface_t *disp, const surface_t *zbuf, uint16_t zval)
{
    if (!disp || !zbuf || !zbuf->buffer) return;
    rdpq_mode_push();
        rdpq_set_color_image(zbuf);
        rdpq_set_mode_fill(color_from_packed16(zval));
        rdpq_fill_rectangle(0, 0, zbuf->width, zbuf->height);
        rdpq_set_color_image(disp);
    rdpq_mode_pop();
}

static inline uint16_t sky_scaled_rgb555(uint16_t c15, int br)
{
    c15 &= 0x7FFFu;
    if (br >= 15) return c15;
    uint32_t r5 = ((c15 & 31u) * (uint32_t)br) / 15u;
    uint32_t g5 = (((c15 >> 5) & 31u) * (uint32_t)br) / 15u;
    uint32_t b5 = (((c15 >> 10) & 31u) * (uint32_t)br) / 15u;
    return (uint16_t)((b5 << 10) | (g5 << 5) | r5);
}

static void draw_sky_gradient(int ox, int aw)
{
    if (!g_lines_cur.has_pal1 || g_screen.blank) return;
    int br = g_screen.brightness & 15;
    if (br == 0) return;

    int started = 0;
    int y = 0;
    while (y < ORIG_H) {
        if (g_lines_cur.has_blank && g_lines_cur.blank[y]) {
            y++;
            continue;
        }
        uint16_t col = sky_scaled_rgb555(g_lines_cur.pal1[y], br);
        int y0 = y++;
        while (y < ORIG_H &&
               !(g_lines_cur.has_blank && g_lines_cur.blank[y]) &&
               sky_scaled_rgb555(g_lines_cur.pal1[y], br) == col) {
            y++;
        }
        int dy0 = OUT_OFF_Y + (y0 * OUT_H) / ORIG_H;
        int dy1 = OUT_OFF_Y + (y * OUT_H) / ORIG_H;
        if (dy1 > dy0) {
            color_t fc = RGBA32((col & 31u) << 3, ((col >> 5) & 31u) << 3, ((col >> 10) & 31u) << 3, 255);
            if (!started) {
                rdpq_set_mode_fill(fc);
                started = 1;
            } else {
                rdpq_set_fill_color_stripes(fc, fc);
            }
            rdpq_fill_rectangle(ox, dy0, ox + aw, dy1);
        }
    }
    if (started) {
        rdpq_mode_begin();
            rdpq_set_mode_standard();
            rdpq_mode_tlut(TLUT_RGBA16);
            rdpq_mode_alphacompare(1);
        rdpq_mode_end();
    }
}

static void draw_blank_bars(int ox, int aw)
{
    if (!g_lines_cur.has_blank) return;
    int started = 0;
    int y = 0;
    while (y < ORIG_H) {
        if (!g_lines_cur.blank[y]) { y++; continue; }
        int y0 = y++;
        while (y < ORIG_H && g_lines_cur.blank[y]) y++;
        int dy0 = OUT_OFF_Y + (y0 * OUT_H) / ORIG_H;
        int dy1 = OUT_OFF_Y + (y * OUT_H) / ORIG_H;
        if (dy1 > dy0) {
            if (!started) {
                rdpq_set_mode_fill(RGBA32(0, 0, 0, 255));
                started = 1;
            }
            rdpq_fill_rectangle(ox, dy0, ox + aw, dy1);
        }
    }
    if (started) rdpq_set_mode_standard();
}

static int layer_any_enabled(int li)
{
    if (g_lines_cur.has_main[li]) {
        for (int y = 0; y < ORIG_H; y++) {
            if (g_lines_cur.main_en[li][y]) return 1;
        }
        return 0;
    }
    return g_layers[li].enabled_main != 0;
}

static int g_frame_has_3d = 0;

static void emit_band_span(const N64BakedLayer *bk, const surface_t *surf, int w, int h, int is_viewport,
                           int full_h, int band_y0, int band_h, uint64_t row_mask, int bx, int by,
                           int base_x0, int sp_x0, int sp_x1, int y0, int y1,
                           int off_x, float scale_x, float scale_y)
{
    if (sp_x0 >= sp_x1 || y0 >= y1) return;
    int sp_bx = is_viewport ? sp_x0 : (bx + (sp_x0 - base_x0));
    if (bk && bk->is_periodic)
        blit_periodic_ci8(bk->has_hole, base_x0 + bk->hole_x0, bk->hole_y0,
                          base_x0 + bk->hole_x1, bk->hole_y1,
                          sp_bx, by, sp_x0, sp_x1, y0, y1, (float)off_x, (float)OUT_OFF_Y, scale_x, scale_y);
    else if (band_h < full_h || (!is_viewport && row_mask != ~0ULL))
        blit_band_ci8(surf, w, full_h, band_y0, band_h, row_mask, sp_bx, by, sp_x0, sp_x1, y0, y1, (float)off_x, (float)OUT_OFF_Y, scale_x, scale_y);
    else
        blit_wrapped_ci8(surf, w, h, sp_bx, by, sp_x0, sp_x1, y0, y1, (float)off_x, (float)OUT_OFF_Y, scale_x, scale_y);
}

static void draw_layer_bands(int li, const N64BakedLayer *bk, const surface_t *surf, int w, int h, int is_viewport,
                             int full_h, int band_y0, int band_h, uint64_t row_mask, int scr_w, int off_x, float scale_x, float scale_y)
{
    int use_add_blend = (!g_frame_has_3d && !g_blend.use_fixed && !g_blend.subtract &&
                         (g_blend.layers & (1u << li)) != 0);
    if (use_add_blend)
        rdpq_mode_blender(RDPQ_BLENDER_ADDITIVE);
    if (bk && bk->is_periodic) {
        rdpq_texparms_t tp = { .s.repeats = REPEAT_INFINITE, .t.repeats = REPEAT_INFINITE };
        rdpq_tex_upload(TILE0, surf, &tp);
    }
    int clipped = (scr_w > ORIG_W) && g_limits.layer_clip[li];
    int x0_scr = clipped ? (int)g_screen.origin_x : 0;
    int x1_scr = clipped ? ((int)g_screen.origin_x + ORIG_W) : scr_w;
    int sx_adj = clipped ? 0 : (int)g_screen.origin_x;
    int sy_adj = clipped ? 0 : (int)g_screen.origin_y;
    int use_win1 = (!g_frame_has_3d || g_mode == 3) && (li >= 0 && li < 4);
    int y = 0;
    while (y < ORIG_H) {
        uint8_t bl = g_lines_cur.has_blank ? g_lines_cur.blank[y] : (g_screen.blank ? 1 : 0);
        uint8_t me = g_lines_cur.has_main[li] ? g_lines_cur.main_en[li][y] : (g_layers[li].enabled_main ? 1 : 0);
        if (bl || !me) { y++; continue; }
        int bx = is_viewport ? 0 : ((g_lines_cur.has_scroll_x[li] ? g_lines_cur.scroll_x[li][y] : g_layers[li].scroll_x) - sx_adj);
        int by = is_viewport ? 0 : ((g_lines_cur.has_scroll_y[li] ? g_lines_cur.scroll_y[li][y] : g_layers[li].scroll_y) + (bk ? 1 : 0) - sy_adj);
        int wm = 0, wu = 0, wl = 0, wr = scr_w - 1;
        if (use_win1) {
            wm = g_lines_cur.has_mask_main[li] ? g_lines_cur.mask_main[li][y] : (g_windows.mask_main[li] ? 1 : 0);
            wu = g_lines_cur.has_win_use[li] ? g_lines_cur.win_use[li][y] : g_windows.layer_use[li];
            if (wm && (wu & NSHVC_WIN1)) {
                wl = g_lines_cur.has_win1_l ? g_lines_cur.win1_l[y] : g_windows.w[0].left;
                wr = g_lines_cur.has_win1_r ? g_lines_cur.win1_r[y] : g_windows.w[0].right;
            } else {
                wm = 0;
            }
        }
        int y0 = y++;
        while (y < ORIG_H) {
            uint8_t nbl = g_lines_cur.has_blank ? g_lines_cur.blank[y] : (g_screen.blank ? 1 : 0);
            uint8_t nme = g_lines_cur.has_main[li] ? g_lines_cur.main_en[li][y] : (g_layers[li].enabled_main ? 1 : 0);
            if (nbl || !nme) break;
            int nbx = is_viewport ? 0 : ((g_lines_cur.has_scroll_x[li] ? g_lines_cur.scroll_x[li][y] : g_layers[li].scroll_x) - sx_adj);
            int nby = is_viewport ? 0 : ((g_lines_cur.has_scroll_y[li] ? g_lines_cur.scroll_y[li][y] : g_layers[li].scroll_y) + (bk ? 1 : 0) - sy_adj);
            if (nbx != bx || nby != by) break;
            if (use_win1) {
                int nwm = g_lines_cur.has_mask_main[li] ? g_lines_cur.mask_main[li][y] : (g_windows.mask_main[li] ? 1 : 0);
                int nwu = g_lines_cur.has_win_use[li] ? g_lines_cur.win_use[li][y] : g_windows.layer_use[li];
                int nwl = 0, nwr = scr_w - 1;
                if (nwm && (nwu & NSHVC_WIN1)) {
                    nwl = g_lines_cur.has_win1_l ? g_lines_cur.win1_l[y] : g_windows.w[0].left;
                    nwr = g_lines_cur.has_win1_r ? g_lines_cur.win1_r[y] : g_windows.w[0].right;
                } else {
                    nwm = 0;
                }
                if (nwm != wm || (wm && ((nwu & (NSHVC_WIN1 | NSHVC_WIN1_INVERT)) != (wu & (NSHVC_WIN1 | NSHVC_WIN1_INVERT)) || nwl != wl || nwr != wr)))
                    break;
            }
            y++;
        }
        if (!wm) {
            emit_band_span(bk, surf, w, h, is_viewport, full_h, band_y0, band_h, row_mask, bx, by, x0_scr, x0_scr, x1_scr, y0, y, off_x, scale_x, scale_y);
        } else if (wu & NSHVC_WIN1_INVERT) {
            /* Masked OUTSIDE [wl..wr] => visible INSIDE [wl, wr+1) */
            if (wl <= wr) {
                int s0 = (wl > x0_scr) ? wl : x0_scr;
                int s1 = (wr + 1 < x1_scr) ? (wr + 1) : x1_scr;
                emit_band_span(bk, surf, w, h, is_viewport, full_h, band_y0, band_h, row_mask, bx, by, x0_scr, s0, s1, y0, y, off_x, scale_x, scale_y);
            }
        } else {
            /* Masked INSIDE [wl..wr] => visible OUTSIDE [wl, wr+1) */
            if (wl > wr) {
                emit_band_span(bk, surf, w, h, is_viewport, full_h, band_y0, band_h, row_mask, bx, by, x0_scr, x0_scr, x1_scr, y0, y, off_x, scale_x, scale_y);
            } else {
                int l1 = (wl < x1_scr) ? wl : x1_scr;
                int r0 = (wr + 1 > x0_scr) ? (wr + 1) : x0_scr;
                emit_band_span(bk, surf, w, h, is_viewport, full_h, band_y0, band_h, row_mask, bx, by, x0_scr, x0_scr, l1, y0, y, off_x, scale_x, scale_y);
                emit_band_span(bk, surf, w, h, is_viewport, full_h, band_y0, band_h, row_mask, bx, by, x0_scr, r0, x1_scr, y0, y, off_x, scale_x, scale_y);
            }
        }
    }
    if (use_add_blend)
        rdpq_mode_blender(0);
}

uint32_t g_n64_draw_frame = 0;

static void boot_fatal(const char *msg)
{
    surface_t *fb = display_get();
    graphics_fill_screen(fb, graphics_make_color(48, 8, 8, 255));
    graphics_draw_text(fb, 16, 16, "POLYSTUNT 64 - HARDWARE ERROR");
    graphics_draw_text(fb, 16, 40, msg);
    display_show(fb);
    while (1) {}
}

/* Place the Z-buffer in a separate 1 MiB RDRAM bank from preceding color buffers
   so Z tests/writes avoid DRAM row-precharge conflicts with color RMW traffic. */
#define N64_FB_ARENA_BYTES (1000u * 1024u)
static uintptr_t g_fb_arena_lo = 0, g_fb_arena_hi = 0;
static void *g_fb_plugs[128];
static int   g_fb_plug_count = 0;
static surface_t g_zbuf_backing = { 0 };

static void fb_arena_free_plugs(void)
{
    for (int i = 0; i < g_fb_plug_count; i++) {
        free(g_fb_plugs[i]);
        g_fb_plugs[i] = NULL;
    }
    g_fb_plug_count = 0;
}

static void fb_arena_seal(void)
{
    if (!g_fb_arena_lo || g_fb_arena_hi <= g_fb_arena_lo)
        return;
    static const size_t sizes[] = {
        512*1024, 256*1024, 128*1024, 64*1024, 32*1024, 16*1024,
        8*1024, 4*1024, 2*1024, 1024, 512, 256, 128,
        64, 56, 48, 40, 32, 24, 16, 8, 1
    };
    for (size_t si = 0; si < sizeof(sizes) / sizeof(sizes[0]) && g_fb_plug_count < 128; si++) {
        void *outside[256];
        int n_out = 0;
        while (g_fb_plug_count < 128 && n_out < 256) {
            void *p = malloc(sizes[si]);
            if (!p) break;
            uintptr_t pa = (uintptr_t)p;
            if (pa >= g_fb_arena_lo && pa < g_fb_arena_hi)
                g_fb_plugs[g_fb_plug_count++] = p;
            else
                outside[n_out++] = p;
        }
        for (int k = 0; k < n_out; k++)
            free(outside[k]);
    }
}

static void apply_video_mode(int vmode, surface_t *zbuf)
{
    rspq_wait();
    display_close();
    fb_arena_free_plugs();

    resolution_t res = RESOLUTION_320x240;
    uint32_t nbuf = 3;
    filter_options_t flt = FILTERS_RESAMPLE_ANTIALIAS;

    switch (vmode) {
    case N64_VIDEO_240P_AA:
        res = RESOLUTION_320x240; nbuf = 3; flt = FILTERS_RESAMPLE_ANTIALIAS;
        g_out_w = 320; g_out_h = 240;
        break;
    case N64_VIDEO_240P_SHARP:
        res = RESOLUTION_320x240; nbuf = 3; flt = FILTERS_RESAMPLE;
        g_out_w = 320; g_out_h = 240;
        break;
    case N64_VIDEO_320x480I_SHARP:
        res = (resolution_t){ 320, 480, true }; nbuf = 2; flt = FILTERS_RESAMPLE;
        g_out_w = 320; g_out_h = 480;
        break;
    case N64_VIDEO_384x480I_SHARP:
        res = (resolution_t){ 384, 480, true }; nbuf = 2; flt = FILTERS_RESAMPLE;
        g_out_w = 384; g_out_h = 480;
        break;
    case N64_VIDEO_448x480I_SHARP:
        res = (resolution_t){ 448, 480, true }; nbuf = 2; flt = FILTERS_RESAMPLE;
        g_out_w = 448; g_out_h = 480;
        break;
    case N64_VIDEO_480I_AA:
        res = RESOLUTION_512x480; nbuf = 2; flt = FILTERS_RESAMPLE_ANTIALIAS_DEDITHER;
        g_out_w = 512; g_out_h = 480;
        break;
    case N64_VIDEO_480I_SHARP:
        res = RESOLUTION_512x480; nbuf = 2; flt = FILTERS_RESAMPLE;
        g_out_w = 512; g_out_h = 480;
        break;
    default:
        g_out_w = 320; g_out_h = 240;
        break;
    }

    display_init(res, DEPTH_16_BPP, nbuf, GAMMA_NONE, flt);
    fb_arena_seal();
    nshvc_rsp_set_resolution(g_out_w, g_out_h);
    if (zbuf)
        *zbuf = surface_make(g_zbuf_backing.buffer, FMT_RGBA16, g_out_w, g_out_h, g_out_w * 2);
}

typedef struct {
    uint32_t win_wall_us;
    uint32_t win_frames;
    uint32_t win_updates;
    uint32_t max_ft_us;

    uint32_t sum_up_us;
    uint32_t sum_dr_us;
    uint32_t sum_2d_us;
    uint32_t sum_dl_us;
    uint32_t sum_pre_us;
    uint32_t sum_rdl_us;
    uint32_t sum_ov_us;
    uint32_t sum_wt_us;
    uint32_t sum_aud_us;

    uint32_t sum_gnd_us;
    uint32_t sum_far_us;
    uint32_t sum_near_us;
    uint32_t sum_cmp_us;
    uint32_t sum_tw_us;
    uint32_t sum_v2_us;

    uint32_t sum_up_ph;
    uint32_t sum_up_hn;
    uint32_t sum_up_vu;
    uint32_t sum_up_fp;
    uint32_t sum_up_ke;
    uint32_t sum_cmp_3d;
    uint32_t sum_cmp_hud;
    uint32_t sum_mod_us;
    uint32_t sum_mod_n;
    uint32_t sum_mf_us;
    uint32_t sum_fac_us;
    uint32_t sum_fac_n;
    uint32_t sum_spr_us;
    uint32_t sum_spr_n;
    uint32_t sum_sol_us;
    uint32_t sum_dx_pt;
    uint32_t sum_dx_pj;
    uint32_t sum_dx_fc;
    uint32_t sum_trk_us;
    uint32_t sum_lay_us;
    uint32_t sum_sh_us;

    uint32_t sum_sh;
    uint32_t sum_tx;
    uint32_t sum_qd;
    uint32_t sum_ch_d;
    uint32_t sum_inst;
    uint32_t sum_wh;
    uint32_t sum_tr;
    uint16_t last_ch_tot;

    uint64_t sum_dp_clk;
    uint64_t sum_dp_busy;
    uint64_t sum_dp_pipe;
    uint64_t sum_dp_tmem;
    uint32_t prev_dp_clk;
    uint32_t prev_dp_busy;
    uint32_t prev_dp_pipe;
    uint32_t prev_dp_tmem;
    uint8_t  dp_valid;

    uint32_t prev_aud_tot;
    uint8_t  has_snap;
    int      prev_hud_mode;
    uint32_t rev;

    uint8_t  l0_style;
    uint8_t  l3_style;
    char     l0[64];
    char     l1[64];
    char     l2[64];
    char     l3[64];
    char     l4[64];
    char     l5[64];
} N64PerfState;

static uint32_t perf_us_to_ms_x10(uint64_t sum_us, uint32_t frames)
{
    return (uint32_t)((sum_us + (uint64_t)frames * 50ULL) / ((uint64_t)frames * 100ULL));
}

static uint32_t perf_dp_to_ms_x10(uint64_t sum_dp, uint32_t frames)
{
    /* 62.5 MHz RDP clock = 6250 cycles per 0.1 ms */
    return (uint32_t)((sum_dp + (uint64_t)frames * 3125ULL) / ((uint64_t)frames * 6250ULL));
}

static void perf_reset_window(N64PerfState *p, int reset_dp)
{
    p->win_wall_us = 0;
    p->win_frames  = 0;
    p->win_updates = 0;
    p->max_ft_us   = 0;
    p->sum_up_us = p->sum_dr_us = p->sum_2d_us = 0;
    p->sum_dl_us = p->sum_pre_us = p->sum_rdl_us = p->sum_ov_us = p->sum_wt_us = p->sum_aud_us = 0;
    p->sum_gnd_us = p->sum_far_us = p->sum_near_us = p->sum_cmp_us = p->sum_tw_us = p->sum_v2_us = 0;
    p->sum_up_ph = p->sum_up_hn = p->sum_up_vu = p->sum_up_fp = p->sum_up_ke = 0;
    p->sum_cmp_3d = p->sum_cmp_hud = 0;
    p->sum_mod_us = p->sum_mod_n = p->sum_mf_us = p->sum_fac_us = p->sum_fac_n = 0;
    p->sum_spr_us = p->sum_spr_n = p->sum_sol_us = 0;
    p->sum_dx_pt = p->sum_dx_pj = p->sum_dx_fc = p->sum_trk_us = p->sum_lay_us = p->sum_sh_us = 0;
    p->sum_sh = p->sum_tx = p->sum_qd = 0;
    p->sum_ch_d = p->sum_inst = p->sum_wh = p->sum_tr = 0;
    p->sum_dp_clk = p->sum_dp_busy = p->sum_dp_pipe = p->sum_dp_tmem = 0;
    if (reset_dp) {
        p->dp_valid = 0;
        p->prev_aud_tot = g_aud_dbg_total_us;
    }
}

static const char *perf_vmode_str(void)
{
    const char *vstr = "240AA";
    switch (g_n64_cfg.video_mode) {
    case N64_VIDEO_240P_AA:        vstr = "240AA"; break;
    case N64_VIDEO_240P_SHARP:     vstr = "240SH"; break;
    case N64_VIDEO_320x480I_SHARP: vstr = "320iS"; break;
    case N64_VIDEO_384x480I_SHARP: vstr = "384iS"; break;
    case N64_VIDEO_448x480I_SHARP: vstr = "448iS"; break;
    case N64_VIDEO_480I_AA:        vstr = "512iA"; break;
    case N64_VIDEO_480I_SHARP:     vstr = "512iS"; break;
    }
    if (n64_cfg_is_480i() && g_out_h < 480)
        vstr = "240FB";
    return vstr;
}

static void perf_format_cfg_line(N64PerfState *p)
{
    const char *vstr = perf_vmode_str();
    const char *mstr = "16k";
    switch (g_n64_cfg.music_mode) {
    case N64_MUSIC_16KHZ:      mstr = "16k"; break;
    case N64_MUSIC_16KHZ_ECHO: mstr = "16E"; break;
    case N64_MUSIC_32KHZ_HIFI: mstr = "32k"; break;
    case N64_MUSIC_8KHZ_FAST:  mstr = "8k";  break;
    case N64_MUSIC_SFX_ONLY:   mstr = "SFX"; break;
    case N64_MUSIC_OFF:        mstr = "OFF"; break;
    }
    snprintf(p->l5, sizeof(p->l5), "CFG %s %s %s 3D:%c%c%c %s [B40]",
             vstr,
             g_n64_cfg.aspect_16_9 ? "16:9" : "4:3",
             g_n64_cfg.fast_render ? "FAST" : "QUAL",
             g_n64_cfg.solid_wheels ? 'W' : '-',
             g_n64_cfg.solid_eyes   ? 'E' : '-',
             g_n64_cfg.solid_trees  ? 'T' : '-',
             mstr);
}

static void perf_format_prof_placeholders(N64PerfState *p)
{
    snprintf(p->l2, sizeof(p->l2), "UP ph-.- hn-.- vu-.- fp-.- ke-.- c-.-/-.-");
    snprintf(p->l3, sizeof(p->l3), "NR mo-.--(-) mf-.- fa-.--(-) sp-.--(-) sl-.-");
    snprintf(p->l4, sizeof(p->l4), "DX pt-.- pj-.- fc-.- tk-.- ly-.- sh-.-");
    snprintf(p->l5, sizeof(p->l5), "RDP ... %s %s %s 3D:%c%c%c [B40]",
             perf_vmode_str(),
             g_n64_cfg.aspect_16_9 ? "16:9" : "4:3",
             g_n64_cfg.fast_render ? "FAST" : "QUAL",
             g_n64_cfg.solid_wheels ? 'W' : '-',
             g_n64_cfg.solid_eyes   ? 'E' : '-',
             g_n64_cfg.solid_trees  ? 'T' : '-');
}

static void perf_init(N64PerfState *p)
{
    memset(p, 0, sizeof(*p));
    p->prev_aud_tot = g_aud_dbg_total_us;
    p->prev_hud_mode = g_n64_cfg.perf_hud;
    p->rev = 1;
    p->l0_style = 1;
    p->l3_style = 3;
    snprintf(p->l0, sizeof(p->l0), "FPS --.-  --.-ms pk--  SPD ---%% s-.-");
    snprintf(p->l1, sizeof(p->l1), "CPU u-.- d-.- b-.- dl-.-(p-r-) o-.- w-.- a--%%");
    if (g_n64_cfg.perf_hud == N64_PERF_PROF) {
        perf_format_prof_placeholders(p);
    } else {
        snprintf(p->l2, sizeof(p->l2), "DR g-.- f-.- n-.- c-.- t-.- 2d-.-");
        snprintf(p->l3, sizeof(p->l3), "RDP measuring...");
        snprintf(p->l4, sizeof(p->l4), "GEO sh- tx- qd- c-/- i- w- t-");
        perf_format_cfg_line(p);
    }
}

static void perf_sample_dp(N64PerfState *p, uint32_t loop_us)
{
    uint32_t c_clk  = (*DP_CLOCK)     & 0x00FFFFFFu;
    uint32_t c_busy = (*DP_BUSY)      & 0x00FFFFFFu;
    uint32_t c_pipe = (*DP_PIPE_BUSY) & 0x00FFFFFFu;
    uint32_t c_tmem = (*DP_TMEM_BUSY) & 0x00FFFFFFu;
    if (p->dp_valid && loop_us > 0u && loop_us < 180000u) {
        p->sum_dp_clk  += (uint32_t)((c_clk  - p->prev_dp_clk)  & 0x00FFFFFFu);
        p->sum_dp_busy += (uint32_t)((c_busy - p->prev_dp_busy) & 0x00FFFFFFu);
        p->sum_dp_pipe += (uint32_t)((c_pipe - p->prev_dp_pipe) & 0x00FFFFFFu);
        p->sum_dp_tmem += (uint32_t)((c_tmem - p->prev_dp_tmem) & 0x00FFFFFFu);
    }
    p->prev_dp_clk  = c_clk;
    p->prev_dp_busy = c_busy;
    p->prev_dp_pipe = c_pipe;
    p->prev_dp_tmem = c_tmem;
    p->dp_valid = 1;
}

static void perf_step_and_format(N64PerfState *p, uint32_t wall_us, int steps,
                                 uint32_t us_up, uint32_t us_dr, uint32_t us_2d,
                                 uint32_t us_dl, uint32_t us_ov, uint32_t us_wt, int has_3d)
{
    uint32_t aud_now = g_aud_dbg_total_us;
    uint32_t delta_aud = aud_now - p->prev_aud_tot;
    p->prev_aud_tot = aud_now;

    if (g_n64_cfg.perf_hud != p->prev_hud_mode) {
        p->prev_hud_mode = g_n64_cfg.perf_hud;
        if (g_n64_cfg.perf_hud == N64_PERF_PROF)
            perf_format_prof_placeholders(p);
        else
            perf_format_cfg_line(p);
    if (++p->rev == 0) p->rev = 1;
        if (g_n64_cfg.perf_hud != N64_PERF_OFF)
            perf_reset_window(p, 0);
        return;
    }

    if (wall_us < 1000u || wall_us >= 400000u)
        return;

    p->win_wall_us += wall_us;
    p->win_frames++;
    p->win_updates += (uint32_t)(steps > 0 ? steps : 0);
    if (wall_us > p->max_ft_us)
        p->max_ft_us = wall_us;

    p->sum_up_us   += us_up;
    p->sum_dr_us   += us_dr;
    p->sum_2d_us   += us_2d;
    p->sum_dl_us   += us_dl;
    p->sum_pre_us  += g_p_pre_us;
    p->sum_rdl_us  += g_p_rdl_only_us;
    p->sum_ov_us   += us_ov;
    p->sum_wt_us   += us_wt;
    p->sum_aud_us  += delta_aud;

    if (g_n64_cfg.perf_hud == N64_PERF_FULL) {
        p->sum_gnd_us  += g_prof_gnd_us;
        p->sum_far_us  += g_prof_far_us;
        p->sum_near_us += g_prof_near_us;
        p->sum_cmp_us  += g_prof_cmp_us;
        p->sum_tw_us   += g_prof_tw_us;
        p->sum_v2_us   += g_prof_v2_us;

        uint16_t ch_d = 0, ch_t = 0, inst_d = 0, wh_d = 0, tr_d = 0;
        if (has_3d)
            fx_bake_get_perf(&ch_d, &ch_t, &inst_d, &wh_d, &tr_d);
        p->sum_sh   += g_p_n_sh;
        p->sum_tx   += g_p_n_tx;
        p->sum_qd   += g_p_n_qd;
        p->sum_ch_d += ch_d;
        p->sum_inst += inst_d;
        p->sum_wh   += wh_d;
        p->sum_tr   += tr_d;
        p->last_ch_tot = ch_t;
    } else if (g_n64_cfg.perf_hud == N64_PERF_PROF) {
        p->sum_up_ph   += TICKS_TO_US(g_p_up_ph);
        p->sum_up_hn   += TICKS_TO_US(g_p_up_hn);
        p->sum_up_vu   += TICKS_TO_US(g_p_up_vu);
        p->sum_up_fp   += TICKS_TO_US(g_p_up_fp);
        p->sum_up_ke   += TICKS_TO_US(g_p_up_ke);
        p->sum_cmp_3d  += TICKS_TO_US(g_p_cmp_3d);
        p->sum_cmp_hud += TICKS_TO_US(g_p_cmp_hud);
        p->sum_mod_us  += TICKS_TO_US(g_p_mod_t);
        p->sum_mod_n   += g_p_mod_n;
        p->sum_mf_us   += TICKS_TO_US(g_p_mf_t);
        p->sum_fac_us  += TICKS_TO_US(g_p_fac_t);
        p->sum_fac_n   += g_p_fac_n;
        p->sum_spr_us  += TICKS_TO_US(g_p_spr_t);
        p->sum_spr_n   += g_p_spr_n;
        p->sum_sol_us  += TICKS_TO_US(g_p_sol_t);
        p->sum_dx_pt   += TICKS_TO_US(g_p_dx_pt);
        p->sum_dx_pj   += TICKS_TO_US(g_p_dx_pj);
        p->sum_dx_fc   += TICKS_TO_US(g_p_dx_fc);
        p->sum_trk_us  += TICKS_TO_US(g_p_trk_t);
        p->sum_lay_us  += TICKS_TO_US(g_p_lay_t);
        p->sum_sh_us   += TICKS_TO_US(g_p_sh_t);
    }

    uint32_t win_thresh = p->has_snap ? 500000u : 200000u;
    if (p->win_wall_us < win_thresh || p->win_frames == 0u)
        return;

    uint32_t w = p->win_wall_us;
    uint32_t f = p->win_frames;
    uint32_t fps_x10 = (uint32_t)(((uint64_t)f * 10000000ULL + (w >> 1)) / w);
    uint32_t ft_x10  = perf_us_to_ms_x10(w, f);
    uint32_t pk_ms   = (p->max_ft_us + 500u) / 1000u;
    uint32_t spd_pct = (uint32_t)(((uint64_t)p->win_updates * 100000000ULL + ((uint64_t)w * 30ULL))
                                  / ((uint64_t)w * 60ULL));
    uint32_t st_x10  = (p->win_updates * 10u + (f >> 1)) / f;

    if (fps_x10 >= 295u && spd_pct >= 97u)
        p->l0_style = 2; /* green */
    else if (fps_x10 >= 200u && spd_pct >= 90u)
        p->l0_style = 1; /* gold */
    else
        p->l0_style = 4; /* red-orange */

    snprintf(p->l0, sizeof(p->l0), "FPS %lu.%lu %lu.%ums pk%lu SPD %lu%% s%lu.%lu",
             (unsigned long)(fps_x10 / 10u), (unsigned long)(fps_x10 % 10u),
             (unsigned long)(ft_x10 / 10u),  (unsigned long)(ft_x10 % 10u),
             (unsigned long)pk_ms,
             (unsigned long)spd_pct,
             (unsigned long)(st_x10 / 10u),  (unsigned long)(st_x10 % 10u));

    if (g_n64_cfg.perf_hud == N64_PERF_FULL || g_n64_cfg.perf_hud == N64_PERF_PROF) {
        uint32_t u_x10  = perf_us_to_ms_x10(p->sum_up_us, f);
        uint32_t d_x10  = perf_us_to_ms_x10(p->sum_dr_us, f);
        uint32_t b_x10  = perf_us_to_ms_x10(p->sum_2d_us, f);
        uint32_t dl_x10 = perf_us_to_ms_x10(p->sum_dl_us, f);
        uint32_t pr_ms  = (uint32_t)((p->sum_pre_us + (uint64_t)f * 500ULL) / ((uint64_t)f * 1000ULL));
        uint32_t rd_ms  = (uint32_t)((p->sum_rdl_us + (uint64_t)f * 500ULL) / ((uint64_t)f * 1000ULL));
        uint32_t ov_x10 = perf_us_to_ms_x10(p->sum_ov_us, f);
        uint32_t wt_x10 = perf_us_to_ms_x10(p->sum_wt_us, f);
        uint32_t au_pct = (uint32_t)(((uint64_t)p->sum_aud_us * 100ULL + (w >> 1)) / w);
        snprintf(p->l1, sizeof(p->l1), "CPU u%lu.%lu d%lu.%lu b%lu.%lu dl%lu.%lu(p%lur%lu) o%lu.%lu w%lu.%lu a%lu%%",
                 (unsigned long)(u_x10 / 10u),  (unsigned long)(u_x10 % 10u),
                 (unsigned long)(d_x10 / 10u),  (unsigned long)(d_x10 % 10u),
                 (unsigned long)(b_x10 / 10u),  (unsigned long)(b_x10 % 10u),
                 (unsigned long)(dl_x10 / 10u), (unsigned long)(dl_x10 % 10u),
                 (unsigned long)pr_ms, (unsigned long)rd_ms,
                 (unsigned long)(ov_x10 / 10u), (unsigned long)(ov_x10 % 10u),
                 (unsigned long)(wt_x10 / 10u), (unsigned long)(wt_x10 % 10u),
                 (unsigned long)au_pct);

        if (g_n64_cfg.perf_hud == N64_PERF_FULL) {
            uint32_t gn_x10 = perf_us_to_ms_x10(p->sum_gnd_us, f);
            uint32_t fa_x10 = perf_us_to_ms_x10(p->sum_far_us, f);
            uint32_t nr_x10 = perf_us_to_ms_x10(p->sum_near_us, f);
            uint32_t cm_x10 = perf_us_to_ms_x10(p->sum_cmp_us, f);
            uint32_t tw_x10 = perf_us_to_ms_x10(p->sum_tw_us, f);
            uint32_t v2_x10 = perf_us_to_ms_x10(p->sum_v2_us, f);
            snprintf(p->l2, sizeof(p->l2), "DR g%lu.%lu f%lu.%lu n%lu.%lu c%lu.%lu t%lu.%lu 2d%lu.%lu",
                     (unsigned long)(gn_x10 / 10u), (unsigned long)(gn_x10 % 10u),
                     (unsigned long)(fa_x10 / 10u), (unsigned long)(fa_x10 % 10u),
                     (unsigned long)(nr_x10 / 10u), (unsigned long)(nr_x10 % 10u),
                     (unsigned long)(cm_x10 / 10u), (unsigned long)(cm_x10 % 10u),
                     (unsigned long)(tw_x10 / 10u), (unsigned long)(tw_x10 % 10u),
                     (unsigned long)(v2_x10 / 10u), (unsigned long)(v2_x10 % 10u));

            if (p->sum_dp_clk > 0ULL) {
                uint32_t pp_x10 = perf_dp_to_ms_x10(p->sum_dp_pipe, f);
                uint32_t bf_x10 = perf_dp_to_ms_x10(p->sum_dp_busy, f);
                uint32_t tm_x10 = perf_dp_to_ms_x10(p->sum_dp_tmem, f);
                uint32_t rdp_pct = (uint32_t)((p->sum_dp_pipe * 100ULL + (p->sum_dp_clk >> 1)) / p->sum_dp_clk);
                if (rdp_pct > 100u) rdp_pct = 100u;
                p->l3_style = (rdp_pct >= 90u) ? 4 : 3;
                snprintf(p->l3, sizeof(p->l3), "RDP pipe%lu.%lu buf%lu.%lu tm%lu.%lu (%lu%%)",
                         (unsigned long)(pp_x10 / 10u), (unsigned long)(pp_x10 % 10u),
                         (unsigned long)(bf_x10 / 10u), (unsigned long)(bf_x10 % 10u),
                         (unsigned long)(tm_x10 / 10u), (unsigned long)(tm_x10 % 10u),
                         (unsigned long)rdp_pct);
            } else {
                p->l3_style = 3;
                snprintf(p->l3, sizeof(p->l3), "RDP emu (no HW DP_CLK counter)");
            }

            uint32_t sh_a = (p->sum_sh   + (f >> 1)) / f;
            uint32_t tx_a = (p->sum_tx   + (f >> 1)) / f;
            uint32_t qd_a = (p->sum_qd   + (f >> 1)) / f;
            uint32_t ch_a = (p->sum_ch_d + (f >> 1)) / f;
            uint32_t in_a = (p->sum_inst + (f >> 1)) / f;
            uint32_t wh_a = (p->sum_wh   + (f >> 1)) / f;
            uint32_t tr_a = (p->sum_tr   + (f >> 1)) / f;
            snprintf(p->l4, sizeof(p->l4), "GEO sh%lu tx%lu qd%lu c%lu/%u i%lu w%lu t%lu",
                     (unsigned long)sh_a, (unsigned long)tx_a, (unsigned long)qd_a,
                     (unsigned long)ch_a, (unsigned)p->last_ch_tot,
                     (unsigned long)in_a, (unsigned long)wh_a, (unsigned long)tr_a);

            perf_format_cfg_line(p);
        } else {
            uint32_t ph_x = perf_us_to_ms_x10(p->sum_up_ph, f);
            uint32_t hn_x = perf_us_to_ms_x10(p->sum_up_hn, f);
            uint32_t vu_x = perf_us_to_ms_x10(p->sum_up_vu, f);
            uint32_t fp_x = perf_us_to_ms_x10(p->sum_up_fp, f);
            uint32_t ke_x = perf_us_to_ms_x10(p->sum_up_ke, f);
            uint32_t c3_x = perf_us_to_ms_x10(p->sum_cmp_3d, f);
            uint32_t ch_x = perf_us_to_ms_x10(p->sum_cmp_hud, f);
            snprintf(p->l2, sizeof(p->l2), "UP ph%lu.%lu hn%lu.%lu vu%lu.%lu fp%lu.%lu ke%lu.%lu c%lu.%lu/%lu.%lu",
                     (unsigned long)(ph_x / 10u), (unsigned long)(ph_x % 10u),
                     (unsigned long)(hn_x / 10u), (unsigned long)(hn_x % 10u),
                     (unsigned long)(vu_x / 10u), (unsigned long)(vu_x % 10u),
                     (unsigned long)(fp_x / 10u), (unsigned long)(fp_x % 10u),
                     (unsigned long)(ke_x / 10u), (unsigned long)(ke_x % 10u),
                     (unsigned long)(c3_x / 10u), (unsigned long)(c3_x % 10u),
                     (unsigned long)(ch_x / 10u), (unsigned long)(ch_x % 10u));

            uint32_t mo_x = perf_us_to_ms_x10(p->sum_mod_us, f);
            uint32_t mo_n = (p->sum_mod_n + (f >> 1)) / f;
            uint32_t mf_x = perf_us_to_ms_x10(p->sum_mf_us, f);
            uint32_t fa_x = perf_us_to_ms_x10(p->sum_fac_us, f);
            uint32_t fa_n = (p->sum_fac_n + (f >> 1)) / f;
            uint32_t sp_x = perf_us_to_ms_x10(p->sum_spr_us, f);
            uint32_t sp_n = (p->sum_spr_n + (f >> 1)) / f;
            uint32_t sl_x = perf_us_to_ms_x10(p->sum_sol_us, f);
            snprintf(p->l3, sizeof(p->l3), "NR mo%lu.%lu(%lu) mf%lu.%lu fa%lu.%lu(%lu) sp%lu.%lu(%lu) sl%lu.%lu",
                     (unsigned long)(mo_x / 10u), (unsigned long)(mo_x % 10u), (unsigned long)mo_n,
                     (unsigned long)(mf_x / 10u), (unsigned long)(mf_x % 10u),
                     (unsigned long)(fa_x / 10u), (unsigned long)(fa_x % 10u), (unsigned long)fa_n,
                     (unsigned long)(sp_x / 10u), (unsigned long)(sp_x % 10u), (unsigned long)sp_n,
                     (unsigned long)(sl_x / 10u), (unsigned long)(sl_x % 10u));

            uint32_t pt_x = perf_us_to_ms_x10(p->sum_dx_pt, f);
            uint32_t pj_x = perf_us_to_ms_x10(p->sum_dx_pj, f);
            uint32_t fc_x = perf_us_to_ms_x10(p->sum_dx_fc, f);
            uint32_t tk_x = perf_us_to_ms_x10(p->sum_trk_us, f);
            uint32_t ly_x = perf_us_to_ms_x10(p->sum_lay_us, f);
            uint32_t sh_x = perf_us_to_ms_x10(p->sum_sh_us, f);
            snprintf(p->l4, sizeof(p->l4), "DX pt%lu.%lu pj%lu.%lu fc%lu.%lu tk%lu.%lu ly%lu.%lu sh%lu.%lu",
                     (unsigned long)(pt_x / 10u), (unsigned long)(pt_x % 10u),
                     (unsigned long)(pj_x / 10u), (unsigned long)(pj_x % 10u),
                     (unsigned long)(fc_x / 10u), (unsigned long)(fc_x % 10u),
                     (unsigned long)(tk_x / 10u), (unsigned long)(tk_x % 10u),
                     (unsigned long)(ly_x / 10u), (unsigned long)(ly_x % 10u),
                     (unsigned long)(sh_x / 10u), (unsigned long)(sh_x % 10u));

            if (p->sum_dp_clk > 0ULL) {
                uint32_t pp_x10 = perf_dp_to_ms_x10(p->sum_dp_pipe, f);
                uint32_t rdp_pct = (uint32_t)((p->sum_dp_pipe * 100ULL + (p->sum_dp_clk >> 1)) / p->sum_dp_clk);
                if (rdp_pct > 100u) rdp_pct = 100u;
                p->l3_style = (rdp_pct >= 90u) ? 4 : 3;
                snprintf(p->l5, sizeof(p->l5), "RDP p%lu.%lu(%lu%%) %s %s %s 3D:%c%c%c [B40]",
                         (unsigned long)(pp_x10 / 10u), (unsigned long)(pp_x10 % 10u), (unsigned long)rdp_pct,
                         perf_vmode_str(),
                         g_n64_cfg.aspect_16_9 ? "16:9" : "4:3",
                         g_n64_cfg.fast_render ? "FAST" : "QUAL",
                         g_n64_cfg.solid_wheels ? 'W' : '-',
                         g_n64_cfg.solid_eyes   ? 'E' : '-',
                         g_n64_cfg.solid_trees  ? 'T' : '-');
            } else {
                p->l3_style = 3;
                snprintf(p->l5, sizeof(p->l5), "RDP emu %s %s %s 3D:%c%c%c [B40]",
                         perf_vmode_str(),
                         g_n64_cfg.aspect_16_9 ? "16:9" : "4:3",
                         g_n64_cfg.fast_render ? "FAST" : "QUAL",
                         g_n64_cfg.solid_wheels ? 'W' : '-',
                         g_n64_cfg.solid_eyes   ? 'E' : '-',
                         g_n64_cfg.solid_trees  ? 'T' : '-');
            }
        }
    }

    if (++p->rev == 0) p->rev = 1;
    p->has_snap = 1;
    perf_reset_window(p, 0);
}

static surface_t ov_prepare_perf(const N64PerfState *p, int mode)
{
    ov_tlut_init();
    static const uint8_t s_style_col[5] = { 1, 2, 3, 4, 5 };
    int multi = (mode == N64_PERF_FULL || mode == N64_PERF_PROF);
    int nlines = multi ? 6 : 1;
    int h_used = nlines * 10;

    if (!g_ov_perf_buf[g_ov_perf_cur] || p->rev != g_ov_perf_rev || mode != g_ov_perf_mode) {
        int next = g_ov_perf_buf[g_ov_perf_cur] ? ((g_ov_perf_cur + 1) % 3) : g_ov_perf_cur;
        if (!g_ov_perf_buf[next]) {
            g_ov_perf_buf[next] = memalign(64, OV_PERF_H * OV_PERF_STRIDE);
            if (!g_ov_perf_buf[next]) return (surface_t){ 0 };
        }
        uint8_t *buf = g_ov_perf_buf[next];
        memset(buf, 0, (size_t)h_used * OV_PERF_STRIDE);

        const char *lines[6] = { p->l0, p->l1, p->l2, p->l3, p->l4, p->l5 };
        uint8_t c0 = s_style_col[(p->l0_style < 5) ? p->l0_style : 0];
        uint8_t cr = s_style_col[(p->l3_style < 5) ? p->l3_style : 3];
        uint8_t cols[6];
        if (!multi) {
            cols[0] = c0;
        } else if (mode == N64_PERF_FULL) {
            cols[0] = c0; cols[1] = 1; cols[2] = 1; cols[3] = cr; cols[4] = 2; cols[5] = 3;
        } else {
            cols[0] = c0; cols[1] = 1; cols[2] = 2; cols[3] = 4;  cols[4] = 1; cols[5] = cr;
        }

        int max_len = 0;
        for (int i = 0; i < nlines; i++) {
            int len = (int)strlen(lines[i]);
            if (len > max_len) max_len = len;
            ov_ci4_draw_str(buf, OV_PERF_STRIDE, OV_PERF_W, h_used, 0, i * 10, lines[i], cols[i], 6);
        }
        int raw_w = max_len * 6 + 1;
        if (raw_w > OV_PERF_W) raw_w = OV_PERF_W;
        int w_al = (raw_w + 15) & ~15;
        if (w_al < 16) w_al = 16;
        if (w_al > OV_PERF_W) w_al = OV_PERF_W;
        int box_w = raw_w + 8;
        if (box_w < 120) box_w = 120;

        data_cache_hit_writeback(buf, (size_t)h_used * OV_PERF_STRIDE);
        g_ov_perf_cur    = next;
        g_ov_perf_w_al   = w_al;
        g_ov_perf_h_used = h_used;
        g_ov_perf_box_w  = box_w;
        g_ov_perf_rev    = p->rev;
        g_ov_perf_mode   = mode;
    }
    return surface_make(g_ov_perf_buf[g_ov_perf_cur], FMT_CI4, OV_PERF_W, OV_PERF_H, OV_PERF_STRIDE);
}

int nshvc_run(const nshvc_game *game, int argc, char **argv)
{
    (void)argc; (void)argv;

#if N64_PROF_LOG
    debug_init_isviewer();
    debug_init_usblog();
#endif
    if (get_memory_size() < 0x800000) {
        display_init(RESOLUTION_320x240, DEPTH_16_BPP, 2, GAMMA_NONE, FILTERS_RESAMPLE);
        boot_fatal("8MB EXPANSION PAK REQUIRED");
    }
    {
        void *fb_slot = memalign(64, N64_FB_ARENA_BYTES);
        if (fb_slot) {
            g_fb_arena_lo = (uintptr_t)fb_slot;
            g_fb_arena_hi = g_fb_arena_lo + N64_FB_ARENA_BYTES;
        }
        g_zbuf_backing = surface_alloc(FMT_RGBA16, 512, 480);
        if (fb_slot)
            free(fb_slot);
    }
    display_init(RESOLUTION_320x240, DEPTH_16_BPP, 3, GAMMA_NONE, FILTERS_RESAMPLE_ANTIALIAS);
    fb_arena_seal();
    /* Keep libdragon's built-in exception_default_handler (safe with interrupts off) */
    (void)n64_exc_handler;
    if (!g_zbuf_backing.buffer)
        boot_fatal("ZBUF ALLOC FAILED");
    int dfs_err = dfs_init(DFS_DEFAULT_LOCATION);
    if (dfs_err != DFS_ESUCCESS)
        boot_fatal("DFS INIT FAILED");
    rdpq_init();
    ov_tlut_init();
    nshvc_rsp_init();
    joypad_init();
    timer_init();
    if (eepfs_init(k_eep_files, 6) == EEPFS_ESUCCESS) {
        if (!eepfs_verify_signature())
            eepfs_wipe();
        g_eep_ok = 1;
    }
    n64_cfg_load();

    /* Show PolyStunt 64 Launcher before starting audio/game so Video Mode, Aspect Ratio,
       Music Render mode, Overscan, and Normal vs Demo Tour take effect immediately. */
    n64_launcher_run(12);

    surface_t g_zbuf = { 0 };
    int active_vmode = g_n64_cfg.video_mode;
    if (active_vmode == N64_VIDEO_240P_AA) {
        g_out_w = 320;
        g_out_h = 240;
        nshvc_rsp_set_resolution(320, 240);
        g_zbuf = surface_make(g_zbuf_backing.buffer, FMT_RGBA16, 320, 240, 640);
    } else {
        apply_video_mode(active_vmode, &g_zbuf);
    }

    nshvc_audio_set_mode(g_n64_cfg.music_mode);
    nshvc_audio_init_n64();

    /* Allocate 2D sprite CI8 surfaces in CACHED (KSEG0) memory and flush initial zeroes */
    uint8_t *spr_behind_buf = memalign(64, MAX_VIRT_W * ORIG_H);
    uint8_t *spr_front_buf  = memalign(64, MAX_VIRT_W * ORIG_H);
    if (!spr_behind_buf || !spr_front_buf)
        boot_fatal("SPRITE BUFFER ALLOC FAILED");
    memset(spr_behind_buf, 0, MAX_VIRT_W * ORIG_H);
    memset(spr_front_buf,  0, MAX_VIRT_W * ORIG_H);
    data_cache_hit_writeback(spr_behind_buf, MAX_VIRT_W * ORIG_H);
    data_cache_hit_writeback(spr_front_buf,  MAX_VIRT_W * ORIG_H);
    surface_t spr_behind = surface_make(spr_behind_buf, FMT_CI8, MAX_VIRT_W, ORIG_H, MAX_VIRT_W);
    surface_t spr_front  = surface_make(spr_front_buf,  FMT_CI8, MAX_VIRT_W, ORIG_H, MAX_VIRT_W);
    int has_spr_behind = 0, has_spr_front = 0;
    N64SprBands spr_beh_bands = {0}, spr_frt_bands = {0};
    uint32_t prev_spr_clip_key = 0xFFFFFFFFu;

    g_start_ticks = timer_ticks();
    if (game->init)
        game->init();
    nshvc_audio_pump(game->music.tick);

    /* 3-frame Demo Tour history ring buffer for backward/forward frame stepping */
    #define TOUR_HIST_FRAMES 3
    typedef struct {
        uint32_t     cmd_count;
        uint32_t     cmd_cap;
        N64DrawCmd  *cmds;
        uint8_t      bake_snap[4800];
        uint16_t     tlut[256];
        N64LineState lines;
    } TourHistFrame;
    TourHistFrame *tour_hist = NULL;
    int tour_hist_head = 0;
    int tour_hist_prev_course = -1;
    int tour_was_paused = 0;
    extern size_t fx_bake_snapshot_size(void);
    extern void fx_bake_snapshot_get(void *out_buf);
    extern void fx_bake_snapshot_restore(const void *in_buf);
    extern void n64_tour_update_banner(void);

    nshvc_input input;
    N64PerfState perf;
    perf_init(&perf);
    uint32_t prev_ov_us = 0;
    uint32_t prev_us_aud2 = 0;
    uint32_t prev_loop_t = TICKS_READ();
    uint32_t prev_loop_us = 0;
    uint32_t accum_us = 0;
#ifdef N64_TEST_SWITCH_480I
    int test_switch_pending = 0;
#endif
    while (!g_quit) {
        g_n64_frame_no++;
#ifdef N64_TEST_SWITCH_480I
        if (g_n64_frame_no == 90u) {
            test_switch_pending = 1;
            g_n64_reopen_launcher = 1;
        }
#endif
        if (g_n64_reopen_launcher) {
            g_n64_reopen_launcher = 0;
            g_n64_tour_paused = 0;
            g_n64_tour_hist_offset = 0;
            g_n64_tour_hist_count = 0;
            if (tour_hist) {
                for (int _k = 0; _k < TOUR_HIST_FRAMES; _k++) {
                    if (tour_hist[_k].cmds) { free(tour_hist[_k].cmds); tour_hist[_k].cmds = NULL; }
                    tour_hist[_k].cmd_cap = 0;
                    tour_hist[_k].cmd_count = 0;
                }
                free(tour_hist);
                tour_hist = NULL;
            }
            tour_was_paused = 0;
            int prev_music = g_n64_cfg.music_mode;
            nshvc_sound_mute(1);
            {
                /* Free recordings, textures, baked chunks/meshes, RSP buffers, tilemap cache, and
                   draw lists before mode switches so 480i framebuffers reuse the clean FB arena. */
                extern void fx_draw_release_buffers(void);
                extern void race_steps_end(void);
                fx_draw_release_buffers();
                nshvc_n64_release_transient_ram();
                race_steps_end();
            }
            if (g_out_w != 320 || g_out_h != 240)
                apply_video_mode(N64_VIDEO_240P_AA, &g_zbuf);
#ifdef N64_TEST_SWITCH_480I
            if (test_switch_pending) {
                test_switch_pending = 0;
                g_n64_cfg.video_mode = N64_VIDEO_480I_SHARP;
                g_n64_cfg.launch_mode = N64_LAUNCH_TOUR;
                g_n64_cfg.tour_start_course = 2;
            } else
#endif
            n64_launcher_run(0);
            if (g_n64_cfg.video_mode != active_vmode ||
                g_out_w != n64_cfg_target_w(g_n64_cfg.video_mode) ||
                g_out_h != n64_cfg_target_h(g_n64_cfg.video_mode)) {
                active_vmode = g_n64_cfg.video_mode;
                apply_video_mode(active_vmode, &g_zbuf);
            }
            if (g_n64_cfg.music_mode != prev_music)
                nshvc_audio_set_mode(g_n64_cfg.music_mode);
            nshvc_sound_mute(g_n64_cfg.music_mode == N64_MUSIC_OFF ? 1 : 0);
            g_n64_session_reset_req = 1;
            accum_us = 0;
            prev_loop_t = TICKS_READ();
            perf_init(&perf);
            perf_reset_window(&perf, 1);
        }
        uint32_t t0 = TICKS_READ();
        prev_loop_us = TICKS_TO_US(t0 - prev_loop_t);
        prev_loop_t = t0;
        perf_sample_dp(&perf, prev_loop_us);
        poll_n64_input(&input);
        g_n64_micro_prof = (uint8_t)(g_n64_cfg.perf_hud == N64_PERF_PROF ? 1 : 0);

        if (g_n64_tour_active && !n64_cfg_is_480i()) {
            if (!tour_hist) {
                tour_hist = calloc(TOUR_HIST_FRAMES, sizeof(TourHistFrame));
                tour_hist_head = 0;
            }
        } else if (tour_hist) {
            for (int _k = 0; _k < TOUR_HIST_FRAMES; _k++) {
                if (tour_hist[_k].cmds) { free(tour_hist[_k].cmds); tour_hist[_k].cmds = NULL; }
            }
            free(tour_hist);
            tour_hist = NULL;
            g_n64_tour_hist_count = 0;
            g_n64_tour_hist_offset = 0;
        }

        if (g_n64_tour_active && g_n64_tour_course != tour_hist_prev_course) {
            tour_hist_prev_course = g_n64_tour_course;
            g_n64_tour_hist_count = 0;
            g_n64_tour_hist_offset = 0;
            if (tour_hist) {
                for (int _k = 0; _k < TOUR_HIST_FRAMES; _k++) {
                    if (tour_hist[_k].cmds) { free(tour_hist[_k].cmds); tour_hist[_k].cmds = NULL; }
                    tour_hist[_k].cmd_cap = 0;
                    tour_hist[_k].cmd_count = 0;
                }
            }
        }
        if (g_n64_tour_active && g_n64_tour_paused != tour_was_paused) {
            tour_was_paused = g_n64_tour_paused;
            nshvc_sound_mute(g_n64_tour_paused ? 1 : (g_n64_cfg.music_mode == N64_MUSIC_OFF ? 1 : 0));
        }

        int was_paused_before = g_n64_tour_paused;
        int tour_did_live_draw = 0;
        int tour_restored_hist = 0;
        int frame_steps = 0;
        if (g_n64_micro_prof) {
            g_p_up_ph = 0; g_p_up_hn = 0; g_p_up_vu = 0; g_p_up_fp = 0; g_p_up_ke = 0;
            g_p_mod_t = 0; g_p_spr_t = 0; g_p_fac_t = 0; g_p_sh_t = 0; g_p_sol_t = 0;
            g_p_trk_t = 0; g_p_mf_t  = 0; g_p_lay_t = 0;
            g_p_cmp_3d = 0; g_p_cmp_hud = 0;
            g_p_mod_n = 0; g_p_spr_n = 0; g_p_fac_n = 0;
            g_p_dx_pt = 0; g_p_dx_pj = 0; g_p_dx_fc = 0; g_p_dx_ds = 0; g_p_dx_mf = 0; g_p_dx_mo = 0;
        }
        if (g_n64_tour_active && g_n64_tour_paused) {
            int have_hk = (s_tour_hk_hold || s_tour_hk_next || s_tour_hk_prev || s_tour_hk_cam || s_tour_hk_exit);
            if (have_hk && game->update) {
                game->update(&input);
                g_updates++;
                if (!g_n64_tour_paused) {
                    if (game->draw) game->draw(1.0f);
                    tour_did_live_draw = 1;
                }
            } else if (s_tour_hk_back && tour_hist && g_n64_tour_hist_count > 1) {
                s_tour_hk_back = 0;
                if (g_n64_tour_hist_offset + 1 < g_n64_tour_hist_count) {
                    g_n64_tour_hist_offset++;
                    n64_tour_update_banner();
                }
            } else if (s_tour_hk_fwd) {
                s_tour_hk_fwd = 0;
                if (g_n64_tour_hist_offset > 0) {
                    g_n64_tour_hist_offset--;
                    n64_tour_update_banner();
                } else if (game->update) {
                    /* Advance exactly 1 simulation step at the live frontier */
                    g_n64_tour_paused = 0;
                    game->update(&input);
                    g_updates++;
                    g_n64_tour_paused = 1;
                    if (game->draw) game->draw(1.0f);
                    tour_did_live_draw = 1;
                    n64_tour_update_banner();
                }
            }
            if (!tour_did_live_draw && tour_hist && g_n64_tour_hist_count > 0 && g_num_dlists > 0) {
                int slot = (tour_hist_head - 1 - g_n64_tour_hist_offset + TOUR_HIST_FRAMES * 2) % TOUR_HIST_FRAMES;
                TourHistFrame *hf = &tour_hist[slot];
                N64DrawList *dl0 = &g_dlists[0];
                if (hf->cmds && ensure_dlist_cap(dl0, hf->cmd_count)) {
                    memcpy(dl0->cmds, hf->cmds, hf->cmd_count * sizeof(N64DrawCmd));
                    dl0->cmd_count = hf->cmd_count;
                    if (fx_bake_snapshot_size() <= sizeof(hf->bake_snap))
                        fx_bake_snapshot_restore(hf->bake_snap);
                    memcpy(g_tlut5551, hf->tlut, sizeof(g_tlut5551));
                    g_tlut_dirty = 1;
                    lines_copy_active(&g_lines_cur, &hf->lines);
                    tour_restored_hist = 1;
                }
            }
        } else if (!g_paused && game->update) {
            g_n64_draw_frame++;
            if (g_updates == 0) {
                game->update(&input);
                g_updates++;
                frame_steps = 1;
            } else {
                accum_us += prev_loop_us;
                if (accum_us > 66668u) accum_us = 66668u;
                int steps = 0;
                while (accum_us >= 16667u && steps < 4) {
                    game->update(&input);
                    g_updates++;
                    accum_us -= 16667u;
                    steps++;
                }
                g_p_up_steps = steps;
                if (steps == 0) {
                    /* Ensure at least 1 update if vblank ran slightly under 16.67ms */
                    game->update(&input);
                    g_updates++;
                    accum_us = 0;
                    steps = 1;
                }
                frame_steps = steps;
            }
            tour_did_live_draw = 1;
        }
        uint32_t t1 = TICKS_READ();
        int just_paused = (g_n64_tour_active && !was_paused_before && g_n64_tour_paused);

        if (!tour_restored_hist && (!(g_n64_tour_active && g_n64_tour_paused) || just_paused))
            lines_reset();
        g_p_rdl_us = 0;
        g_p_pre_us = 0;
        g_p_rdl_only_us = 0;
        g_p_dl_cmds = 0;
        g_p_n_sh = 0; g_p_n_flat = 0; g_p_n_tx = 0; g_p_n_qd = 0;
#if N64_PROF_LOG || N64_PERF_HUD
        g_prof_far_us = 0; g_prof_near_us = 0; g_prof_cmp_us = 0;
        g_prof_tw_us = 0; g_prof_v2_us = 0; g_prof_gnd_us = 0; g_prof_frm_us = 0;
        g_p_see_t = 0;
        g_p_clr_t = 0; g_p_wat_t = 0;
        g_p_eff_t = 0; g_p_vbt_t = 0;
        g_p_rdl_sh_t = 0; g_p_rdl_tx_t = 0; g_p_rdl_qd_t = 0;
        g_p_v2_hl = 0; g_p_v2_ly = 0; g_p_v2_sp = 0; g_p_v2_fx = 0;
        g_p_dt_t = 0;
        g_p_rvp_po = 0; g_p_rvp_vu = 0;
        g_p_tw_sav = 0; g_p_tw_obj = 0; g_p_tw_rec = 0; g_p_tw_res = 0;
#else
        if (g_n64_cfg.perf_hud == N64_PERF_FULL) {
            g_prof_far_us = 0; g_prof_near_us = 0; g_prof_cmp_us = 0;
            g_prof_tw_us = 0; g_prof_v2_us = 0; g_prof_gnd_us = 0; g_prof_frm_us = 0;
        }
#endif
        if (!tour_restored_hist && (!(g_n64_tour_active && g_n64_tour_paused) || just_paused)) {
            if (game->draw)
                game->draw(1.0f);
        }
        if (g_n64_tour_active && tour_did_live_draw && tour_hist && g_num_dlists > 0 &&
            (g_n64_tour_paused || just_paused)) {
            N64DrawList *dl0 = &g_dlists[0];
            if (dl0->cmds && dl0->cmd_count > 0) {
                TourHistFrame *hf = &tour_hist[tour_hist_head];
                if (dl0->cmd_count > hf->cmd_cap) {
                    N64DrawCmd *nc = realloc(hf->cmds, dl0->cmd_count * sizeof(N64DrawCmd));
                    if (nc) { hf->cmds = nc; hf->cmd_cap = dl0->cmd_count; }
                }
                if (hf->cmds && hf->cmd_cap >= dl0->cmd_count) {
                    memcpy(hf->cmds, dl0->cmds, dl0->cmd_count * sizeof(N64DrawCmd));
                    hf->cmd_count = dl0->cmd_count;
                    if (fx_bake_snapshot_size() <= sizeof(hf->bake_snap))
                        fx_bake_snapshot_get(hf->bake_snap);
                    memcpy(hf->tlut, g_tlut5551, sizeof(hf->tlut));
                    lines_copy_active(&hf->lines, &g_lines_cur);
                    tour_hist_head = (tour_hist_head + 1) % TOUR_HIST_FRAMES;
                    if (g_n64_tour_hist_count < TOUR_HIST_FRAMES)
                        g_n64_tour_hist_count++;
                    g_n64_tour_hist_offset = 0;
                }
            }
        }
        uint32_t t2 = TICKS_READ();

        uint32_t taud0 = TICKS_READ();
        nshvc_audio_pump(game->music.tick);
        uint32_t t2a = TICKS_READ();
        uint32_t us_aud = TICKS_TO_US(t2a - taud0);

        /* Evaluate effective per-scanline sprite visibility */
        static int spr_vis_uniform = -1;
        if (!g_lines_cur.has_spr_main && !g_lines_cur.has_blank) {
            int v = (g_sprites_main && !g_screen.blank) ? 1 : 0;
            if (!g_spr_vis_init || spr_vis_uniform != v) {
                memset(g_prev_spr_vis, v, ORIG_H);
                spr_vis_uniform = v;
                g_spr_vis_init = 1;
                g_sprites_dirty = 1;
            }
        } else {
            spr_vis_uniform = -1;
            uint8_t cur_spr_vis[ORIG_H];
            for (int y = 0; y < ORIG_H; y++) {
                uint8_t spr_on = g_lines_cur.has_spr_main ? g_lines_cur.spr_main[y] : (g_sprites_main ? 1 : 0);
                uint8_t bl_on  = g_lines_cur.has_blank    ? g_lines_cur.blank[y]    : (g_screen.blank ? 1 : 0);
                cur_spr_vis[y] = (spr_on && !bl_on) ? 1 : 0;
            }
            if (!g_spr_vis_init || memcmp(cur_spr_vis, g_prev_spr_vis, ORIG_H) != 0) {
                memcpy(g_prev_spr_vis, cur_spr_vis, ORIG_H);
                g_spr_vis_init = 1;
                g_sprites_dirty = 1;
            }
        }

        /* CPU 2D prep: only bake dirty tilemaps and re-rasterize sprites if changed */
        int scr_w = (g_screen.width > ORIG_W && g_screen.width <= MAX_VIRT_W) ? (int)g_screen.width : ORIG_W;
        int act_w = (g_n64_cfg.aspect_16_9 && scr_w <= ORIG_W) ? ((OUT_W * 3) / 4) : OUT_W;
        int act_ox = (OUT_W - act_w) >> 1;
        uint32_t spr_clip_key = ((uint32_t)scr_w << 16) | ((uint32_t)g_limits.layer_clip[4] << 8) | ((uint32_t)g_screen.origin_x & 0xFFu);
        if (spr_clip_key != prev_spr_clip_key) {
            prev_spr_clip_key = spr_clip_key;
            g_sprites_dirty = 1;
        }
        int has_3d_layer = 0;
        for (int li = 0; li < 4; li++) {
            if (layer_any_enabled(li) && g_layers[li].draw_list.id != 0) {
                has_3d_layer = 1;
                break;
            }
        }
        static int prev_has_3d_layer = 0;
        g_frame_has_3d = has_3d_layer;
        if (prev_has_3d_layer && !has_3d_layer)
            trim_stale_bake_slots(0u);
        prev_has_3d_layer = has_3d_layer;

        N64BakedLayer *layer_bake[4] = { NULL, NULL, NULL, NULL };
        N64BakedLayer *layer_bake_hi[4] = { NULL, NULL, NULL, NULL };
        int use_prio_2pass = 0;
        if (!has_3d_layer || g_mode == 3) {
            for (int li = 3; li >= 0; li--) {
                const nshvc_layer *l = &g_layers[li];
                if (!layer_any_enabled(li) || l->draw_list.id != 0) continue;
                if (l->image.id == 0 && l->tiles.id != 0 && l->map.id > 0 && l->map.id <= g_num_maps) {
                    if (get_map_prio_mask(&g_maps[l->map.id - 1]) & 2u) {
                        use_prio_2pass = 1;
                        break;
                    }
                }
            }
        }
        uint32_t us_bake = 0, us_spr = 0;
        g_bake_frame_tick = g_bake_tick + 1;
        for (int li = 3; li >= 0; li--) {
            const nshvc_layer *l = &g_layers[li];
            if (!layer_any_enabled(li) || l->draw_list.id != 0) continue;
            if (l->image.id == 0 && l->tiles.id != 0 && l->map.id != 0) {
                uint32_t ta = TICKS_READ();
                uint8_t pal_off = (g_mode == 0 && l->tiles.id <= g_num_tilesets && g_tilesets[l->tiles.id - 1].bpp == 2)
                                  ? (uint8_t)(li * 32) : 0;
                int vp_sx = l->scroll_x - ((scr_w > ORIG_W && !g_limits.layer_clip[li]) ? (int)g_screen.origin_x : 0);
                int vp_sy = l->scroll_y + 1 - ((scr_w > ORIG_W && !g_limits.layer_clip[li]) ? (int)g_screen.origin_y : 0);
                int allow_idx1 = (li == 1 && g_mode == 1 && g_lines_cur.has_pal1);
                int has_hdma_scroll = (g_lines_cur.has_scroll_x[li] || g_lines_cur.has_scroll_y[li]);
                if (use_prio_2pass && l->map.id <= g_num_maps) {
                    uint8_t pmask = get_map_prio_mask(&g_maps[l->map.id - 1]);
                    if (pmask == 2u) {
                        layer_bake_hi[li] = get_baked_tilemap(l->tiles.id, l->map.id, pal_off, 0, allow_idx1, vp_sx, vp_sy, scr_w, has_hdma_scroll);
                    } else if (pmask == 3u) {
                        layer_bake[li]    = get_baked_tilemap(l->tiles.id, l->map.id, pal_off, 1, allow_idx1, vp_sx, vp_sy, scr_w, has_hdma_scroll);
                        layer_bake_hi[li] = get_baked_tilemap(l->tiles.id, l->map.id, pal_off, 2, allow_idx1, vp_sx, vp_sy, scr_w, has_hdma_scroll);
                    } else {
                        layer_bake[li]    = get_baked_tilemap(l->tiles.id, l->map.id, pal_off, 0, allow_idx1, vp_sx, vp_sy, scr_w, has_hdma_scroll);
                    }
                } else {
                    layer_bake[li] = get_baked_tilemap(l->tiles.id, l->map.id, pal_off, 0, allow_idx1, vp_sx, vp_sy, scr_w, has_hdma_scroll);
                }
                us_bake += TICKS_TO_US(TICKS_READ() - ta);
            }
        }
        g_bake_frame_tick = 0;
        if (has_3d_layer)
            trim_stale_bake_slots(g_mode == 3 ? 16u : 4u);
        else if ((g_updates % 30u) == 0u)
            trim_stale_bake_slots(60u);
        if (g_sprites_dirty) {
            uint32_t ta = TICKS_READ();
            int clip_x0 = (scr_w > ORIG_W && g_limits.layer_clip[4]) ? (int)g_screen.origin_x : 0;
            int clip_x1 = (scr_w > ORIG_W && g_limits.layer_clip[4]) ? ((int)g_screen.origin_x + ORIG_W) : scr_w;
            draw_sprites_to_ci8(spr_behind_buf, spr_front_buf, &has_spr_behind, &has_spr_front,
                                &spr_beh_bands, &spr_frt_bands, g_prev_spr_vis, clip_x0, clip_x1);
            g_sprites_dirty = 0;
            us_spr = TICKS_TO_US(TICKS_READ() - ta);
        }
        if (g_tlut_dirty) {
            data_cache_hit_writeback(g_tlut5551, sizeof(g_tlut5551));
            data_cache_hit_writeback(g_tlut5551_bg2, sizeof(g_tlut5551_bg2));
            g_tlut_dirty = 0;
        }
        uint32_t t3 = TICKS_READ();

        surface_t *disp = display_get();
        uint32_t t3b = TICKS_READ();
        rdpq_attach(disp, &g_zbuf);

        int scr_br = g_screen.blank ? 0 : (g_screen.brightness & 15);
        if (g_screen.blank || scr_br == 0) {
            rdpq_clear(RGBA32(0, 0, 0, 255));
        } else {
            int idx_3d = -1;
            int defer_menu_3d = 0;
            for (int li = 3; li >= 0; li--) {
                if (g_layers[li].enabled_main && g_layers[li].draw_list.id != 0) {
                    idx_3d = li;
                    break;
                }
            }

            if (!(idx_3d >= 0 && g_lines_cur.has_pal1 && !has_spr_behind && !g_lines_cur.has_blank && act_ox == 0 && OUT_OFF_Y == 0)) {
                uint32_t bg = g_pal8888[0];
                rdpq_clear(RGBA32((bg >> 16) & 0xFF, (bg >> 8) & 0xFF, bg & 0xFF, 0xFF));
            }

            /* Upload 256-entry 16-bit TLUT for CI8 hardware blits */
            rdpq_tex_upload_tlut(g_tlut5551, 0, 256);

            float scale_x = (float)act_w / (float)scr_w;
            float scale_y = (float)OUT_H / (float)ORIG_H;
            float px_sx = (fabsf(scale_x - 1.0f) < 1e-4f) ? 0.0f : scale_x;
            float px_sy = (fabsf(scale_y - 1.0f) < 1e-4f) ? 0.0f : scale_y;

            rdpq_set_mode_standard();
            rdpq_mode_tlut(TLUT_RGBA16);
            rdpq_mode_alphacompare(1);

            if (idx_3d >= 0) {
                /* On Mode 3 Car/Course Preview menus (idx_3d == 2), the 3D spinning car preview
                   sits inside the PLAYER 1 black box of BG2 and must draw AFTER BG1/BG2 (before spr_front). */
                defer_menu_3d = (g_mode == 3 && idx_3d == 2);

                /* 1. Priority 0/1 sprites first if HDMA sky covers them; otherwise after BG2 */
                int spr_drawn = 0;
                if (g_lines_cur.has_pal1) {
                    if (has_spr_behind) {
                        blit_sprite_bands(&spr_behind, &spr_beh_bands, scr_w, act_ox, px_sx, px_sy);
                    }
                    spr_drawn = 1;
                    draw_sky_gradient(act_ox, act_w);
                }

                /* 2. Layers behind 3D (low priority) */
                for (int li = 3; li > idx_3d; li--) {
                    if (!layer_any_enabled(li)) continue;
                    const nshvc_layer *l = &g_layers[li];
                    if (li == 1 && g_lines_cur.has_pal1)
                        rdpq_tex_upload_tlut(g_tlut5551_bg2, 0, 256);
                    if (l->image.id != 0 && l->image.id <= g_num_images) {
                        N64Image *im = &g_images[l->image.id - 1];
                        if (im->data && im->fmt == NSHVC_IMAGE_INDEXED) {
                            surface_t im_surf = surface_make(im->data, FMT_CI8, im->w, im->h, im->stride);
                            draw_layer_bands(li, NULL, &im_surf, (int)im->w, (int)im->h, 0, (int)im->h, 0, (int)im->h, ~0ULL, scr_w, act_ox, scale_x, scale_y);
                        }
                    } else if (layer_bake[li]) {
                        N64BakedLayer *bk = layer_bake[li];
                        draw_layer_bands(li, bk, &bk->surf, (int)bk->w, (int)bk->h, bk->is_viewport, bk->full_h, bk->band_y0, bk->band_h, bk->row_mask, scr_w, act_ox, scale_x, scale_y);
                    }
                    if (li == 1 && g_lines_cur.has_pal1)
                        rdpq_tex_upload_tlut(g_tlut5551, 0, 256);
                }
                if (!spr_drawn && has_spr_behind) {
                    blit_sprite_bands(&spr_behind, &spr_beh_bands, scr_w, act_ox, px_sx, px_sy);
                }

                /* 3. 3D FX chip scene (unless deferred on Mode 3 Car Preview menu) */
                if (!defer_menu_3d && g_layers[idx_3d].draw_list.id <= g_num_dlists) {
                    const N64DrawList *dl3 = &g_dlists[g_layers[idx_3d].draw_list.id - 1];
                    g_p_dl_cmds = dl3->cmd_count;
                    uint32_t trdl0 = TICKS_READ();
                    nshvc_rsp_begin_frame_ring();
                    uint32_t tpre0 = TICKS_READ();
                    if (dl3->depth_own) {
                        fast_clear_z(disp, &g_zbuf, ZBUF_MAX);
                        float dsx, dsy, dox, doy;
                        dl_viewport(dl3, &dsx, &dsy, &dox, &doy);
                        nshvc_rsp_run_pre_3d(dsx, dsy, dox, doy, scr_br);
                    }
                    uint32_t trdl_only0 = TICKS_READ();
                    g_p_pre_us = TICKS_TO_US(trdl_only0 - tpre0);
                    render_draw_list(dl3, (g_blend.prevent == 1) ? blend_darken_alpha() : 0, act_ox, act_w);
                    uint32_t trdl_end = TICKS_READ();
                    g_p_rdl_only_us = TICKS_TO_US(trdl_end - trdl_only0);
                    g_p_rdl_us = TICKS_TO_US(trdl_end - trdl0);
                }

                /* 4. Layers in front of 3D (low-prio layers li < idx_3d, then ALL high-prio Mode 3 layers!) */
                rdpq_mode_begin();
                    rdpq_mode_tlut(TLUT_RGBA16);
                    rdpq_mode_alphacompare(1);
                rdpq_mode_end();
                for (int li = idx_3d - 1; li >= 0; li--) {
                    if (!layer_any_enabled(li)) continue;
                    const nshvc_layer *l = &g_layers[li];
                    if (l->image.id != 0 && l->image.id <= g_num_images) {
                        N64Image *im = &g_images[l->image.id - 1];
                        if (im->data && im->fmt == NSHVC_IMAGE_INDEXED) {
                            surface_t im_surf = surface_make(im->data, FMT_CI8, im->w, im->h, im->stride);
                            draw_layer_bands(li, NULL, &im_surf, (int)im->w, (int)im->h, 0, (int)im->h, 0, (int)im->h, ~0ULL, scr_w, act_ox, scale_x, scale_y);
                        }
                    } else if (layer_bake[li]) {
                        N64BakedLayer *bk = layer_bake[li];
                        draw_layer_bands(li, bk, &bk->surf, (int)bk->w, (int)bk->h, bk->is_viewport, bk->full_h, bk->band_y0, bk->band_h, bk->row_mask, scr_w, act_ox, scale_x, scale_y);
                    }
                }
                if (use_prio_2pass) {
                    /* Draw ALL high-priority tilemap layers (including BG2 over BG1 static on Course Select!) */
                    for (int li = 3; li >= 0; li--) {
                        if (!layer_any_enabled(li)) continue;
                        if (layer_bake_hi[li]) {
                            N64BakedLayer *bk = layer_bake_hi[li];
                            draw_layer_bands(li, bk, &bk->surf, (int)bk->w, (int)bk->h, bk->is_viewport, bk->full_h, bk->band_y0, bk->band_h, bk->row_mask, scr_w, act_ox, scale_x, scale_y);
                        }
                    }
                }
                if (defer_menu_3d && g_layers[idx_3d].draw_list.id <= g_num_dlists) {
                    const N64DrawList *dl3 = &g_dlists[g_layers[idx_3d].draw_list.id - 1];
                    g_p_dl_cmds = dl3->cmd_count;
                    uint32_t trdl0 = TICKS_READ();
                    nshvc_rsp_begin_frame_ring();
                    uint32_t tpre0 = TICKS_READ();
                    if (dl3->depth_own) {
                        fast_clear_z(disp, &g_zbuf, ZBUF_MAX);
                        float dsx, dsy, dox, doy;
                        dl_viewport(dl3, &dsx, &dsy, &dox, &doy);
                        nshvc_rsp_run_pre_3d(dsx, dsy, dox, doy, scr_br);
                    }
                    uint32_t trdl_only0 = TICKS_READ();
                    g_p_pre_us = TICKS_TO_US(trdl_only0 - tpre0);
                    render_draw_list(dl3, 0, act_ox, act_w);
                    uint32_t trdl_end = TICKS_READ();
                    g_p_rdl_only_us = TICKS_TO_US(trdl_end - trdl_only0);
                    g_p_rdl_us = TICKS_TO_US(trdl_end - trdl0);
                    rdpq_mode_begin();
                        rdpq_mode_tlut(TLUT_RGBA16);
                        rdpq_mode_alphacompare(1);
                    rdpq_mode_end();
                }
            } else if (use_prio_2pass) {
                /* 16-bit hardware 2-pass priority: BG3/2/1 prio 0 -> spr_behind -> BG3/2/1 prio 1 -> spr_front */
                for (int li = 3; li >= 0; li--) {
                    if (!layer_any_enabled(li)) continue;
                    const nshvc_layer *l = &g_layers[li];
                    if (l->image.id != 0 && l->image.id <= g_num_images) {
                        N64Image *im = &g_images[l->image.id - 1];
                        if (im->data && im->fmt == NSHVC_IMAGE_INDEXED) {
                            surface_t im_surf = surface_make(im->data, FMT_CI8, im->w, im->h, im->stride);
                            draw_layer_bands(li, NULL, &im_surf, (int)im->w, (int)im->h, 0, (int)im->h, 0, (int)im->h, ~0ULL, scr_w, act_ox, scale_x, scale_y);
                        }
                    } else if (layer_bake[li]) {
                        N64BakedLayer *bk = layer_bake[li];
                        draw_layer_bands(li, bk, &bk->surf, (int)bk->w, (int)bk->h, bk->is_viewport, bk->full_h, bk->band_y0, bk->band_h, bk->row_mask, scr_w, act_ox, scale_x, scale_y);
                    }
                }
                if (has_spr_behind) {
                    blit_sprite_bands(&spr_behind, &spr_beh_bands, scr_w, act_ox, px_sx, px_sy);
                }
                for (int li = 3; li >= 0; li--) {
                    if (!layer_any_enabled(li)) continue;
                    if (layer_bake_hi[li]) {
                        N64BakedLayer *bk = layer_bake_hi[li];
                        draw_layer_bands(li, bk, &bk->surf, (int)bk->w, (int)bk->h, bk->is_viewport, bk->full_h, bk->band_y0, bk->band_h, bk->row_mask, scr_w, act_ox, scale_x, scale_y);
                    }
                }
            } else {
                int spr_drawn = 0;
                for (int li = 3; li >= 0; li--) {
                    if (!spr_drawn && li <= 1) {
                        if (has_spr_behind) {
                            blit_sprite_bands(&spr_behind, &spr_beh_bands, scr_w, act_ox, px_sx, px_sy);
                        }
                        spr_drawn = 1;
                    }
                    if (!layer_any_enabled(li)) continue;
                    const nshvc_layer *l = &g_layers[li];
                    if (l->image.id != 0 && l->image.id <= g_num_images) {
                        N64Image *im = &g_images[l->image.id - 1];
                        if (im->data && im->fmt == NSHVC_IMAGE_INDEXED) {
                            surface_t im_surf = surface_make(im->data, FMT_CI8, im->w, im->h, im->stride);
                            draw_layer_bands(li, NULL, &im_surf, (int)im->w, (int)im->h, 0, (int)im->h, 0, (int)im->h, ~0ULL, scr_w, act_ox, scale_x, scale_y);
                        }
                    } else if (layer_bake[li]) {
                        N64BakedLayer *bk = layer_bake[li];
                        draw_layer_bands(li, bk, &bk->surf, (int)bk->w, (int)bk->h, bk->is_viewport, bk->full_h, bk->band_y0, bk->band_h, bk->row_mask, scr_w, act_ox, scale_x, scale_y);
                    }
                }
            }

            /* 16-bit ColourFadeBg12 (0x23) / ColourFadeBg123Start (0x27): darken BG1+BG2
             * behind foreground sprites (e.g. Speed Trax Novice Class Best Total / Play popup,
             * Stunt/Battle records popups). Exclude OBJ-bit 0x10 (WindowsAllInverted 0x3F).
             * Race tunnel darkening (prevent == 1) already ran before dl3's 2D HUD pass. */
            if (!(has_3d_layer && !defer_menu_3d && g_blend.prevent == 1)) {
                uint8_t alpha = blend_darken_alpha();
                if (alpha > 0)
                    draw_darken_windowed(act_ox, act_w, scr_w, scale_x, alpha);
            }

            /* 5. Priority 2/3 sprites in front of all layers */
            if (has_spr_front) {
                blit_sprite_bands(&spr_front, &spr_frt_bands, scr_w, act_ox, px_sx, px_sy);
            }

            draw_blank_bars(act_ox, act_w);
            if (act_ox > 0) {
                rdpq_set_mode_fill(RGBA32(0, 0, 0, 255));
                rdpq_fill_rectangle(0, 0, act_ox, OUT_H);
                rdpq_fill_rectangle(act_ox + act_w, 0, OUT_W, OUT_H);
                rdpq_set_mode_standard();
            }
        }

#if N64_PERF_HUD
        rdpq_detach_wait();
        (void)prev_us_aud2; (void)prev_loop_us; (void)g_prof_far_us; (void)g_prof_cmp_us;
        {
            uint32_t t4 = TICKS_READ();
            char dbg[96], dbg2[96], dbg3[96], bkd[96];
            extern void fx_bake_debug_str(char *buf, size_t sz);
            extern uint32_t g_p_pre_us;
            snprintf(dbg2, sizeof(dbg2), "sh=%lu:%lu tx=%lu:%lu qd=%lu:%lu",
                     (unsigned long)g_p_n_sh, (unsigned long)TICKS_TO_US(g_p_rdl_sh_t),
                     (unsigned long)g_p_n_tx, (unsigned long)TICKS_TO_US(g_p_rdl_tx_t),
                     (unsigned long)g_p_n_qd, (unsigned long)TICKS_TO_US(g_p_rdl_qd_t));
            snprintf(dbg3, sizeof(dbg3), "g=%lu f=%lu n=%lu tw=%lu c=%lu 2d=%lu",
                     (unsigned long)g_prof_gnd_us, (unsigned long)g_prof_far_us,
                     (unsigned long)g_prof_near_us, (unsigned long)g_prof_tw_us,
                     (unsigned long)g_prof_cmp_us, (unsigned long)g_prof_v2_us);
            snprintf(dbg, sizeof(dbg), "up:%lu dr:%lu n:%lu dl:%lu r:%lu",
                     (unsigned long)TICKS_TO_US(t1 - t0),
                     (unsigned long)TICKS_TO_US(t2 - t1),
                     (unsigned long)g_prof_near_us,
                     (unsigned long)g_p_rdl_us,
                     (unsigned long)TICKS_TO_US(t4 - t3));
            fx_bake_debug_str(bkd, sizeof bkd);
            graphics_draw_text(disp, 4, 4, dbg2);
            graphics_draw_text(disp, 4, 14, dbg3);
            graphics_draw_text(disp, 4, 24, bkd);
#ifdef N64_MICRO_PROF
            {
                char mpd[96], mpd2[96];
                snprintf(mpd, sizeof mpd, "mo=%lu(%lu) mf=%lu fa=%lu(%lu) sh=%lu sp=%lu(%lu)",
                         (unsigned long)TICKS_TO_US(g_p_mod_t), (unsigned long)g_p_mod_n,
                         (unsigned long)TICKS_TO_US(g_p_mf_t),
                         (unsigned long)TICKS_TO_US(g_p_fac_t), (unsigned long)g_p_fac_n,
                         (unsigned long)TICKS_TO_US(g_p_sh_t),
                         (unsigned long)TICKS_TO_US(g_p_spr_t), (unsigned long)g_p_spr_n);
                snprintf(mpd2, sizeof mpd2, "sol=%lu tr=%lu lay=%lu pt=%lu pj=%lu fc=%lu",
                         (unsigned long)TICKS_TO_US(g_p_sol_t),
                         (unsigned long)TICKS_TO_US(g_p_trk_t),
                         (unsigned long)TICKS_TO_US(g_p_lay_t),
                         (unsigned long)TICKS_TO_US(g_p_dx_pt),
                         (unsigned long)TICKS_TO_US(g_p_dx_pj),
                         (unsigned long)TICKS_TO_US(g_p_dx_fc));
                graphics_draw_text(disp, 4, 34, mpd);
                graphics_draw_text(disp, 4, 44, mpd2);
            }
#endif
            graphics_draw_text(disp, 4, 228, dbg);
        }
        display_show(disp);
#else
        (void)t2a; (void)us_aud; (void)prev_us_aud2;
        {
            uint32_t t_sub_end = TICKS_READ();
            uint32_t us_up = TICKS_TO_US(t1 - t0);
            uint32_t us_dr = TICKS_TO_US(t2 - t1);
            uint32_t us_2d = us_bake + us_spr;
            uint32_t us_wt = TICKS_TO_US(t3b - t3);
            uint32_t us_dl = TICKS_TO_US(t_sub_end - t3b);
            perf_step_and_format(&perf, prev_loop_us, frame_steps, us_up, us_dr, us_2d, us_dl, prev_ov_us, us_wt, has_3d_layer);
        }

        uint32_t t_ov0 = TICKS_READ();
#ifdef N64_TEST_NO_BANNER
        int show_banner = 0;
#else
        int show_banner = (g_n64_tour_active && g_n64_tour_banner[0]);
#endif
        int show_perf   = (g_n64_cfg.perf_hud != N64_PERF_OFF);
        if (show_banner || show_perf) {
            int ov_y = (g_n64_cfg.overscan > 0) ? (g_n64_cfg.overscan * (OUT_H / 240)) : 0;
            if (OUT_H >= 480 && ov_y < 12) ov_y = 12;
            int ov_x = (g_n64_cfg.overscan > 0) ? (g_n64_cfg.overscan * (OUT_W / 320)) : 0;
            if (OUT_W >= 448 && ov_x < 12) ov_x = 12;

            rdpq_set_scissor(0, 0, OUT_W, OUT_H);

            int perf_y0 = ov_y + 2;
            surface_t ban_surf  = { 0 };
            surface_t perf_surf = { 0 };

            if (show_banner) {
                int bh = 14;
                int ul = (OUT_H >= 480) ? 2 : 1;
                rdpq_set_mode_fill(RGBA32(8, 12, 24, 255));
                rdpq_fill_rectangle(0, ov_y, OUT_W, ov_y + bh);
                rdpq_set_mode_fill(RGBA32(255, 204, 48, 255));
                rdpq_fill_rectangle(0, ov_y + bh, OUT_W, ov_y + bh + ul);
                ban_surf = ov_prepare_banner(g_n64_tour_banner);
                perf_y0 = ov_y + bh + ul + 2;
            }

            int bx0 = ov_x + 2;
            int by0 = perf_y0;
            if (show_perf) {
                int multi  = (g_n64_cfg.perf_hud == N64_PERF_FULL || g_n64_cfg.perf_hud == N64_PERF_PROF);
                int nlines = multi ? 6 : 1;
                int max_w  = OUT_W - ov_x * 2 - 4;
                perf_surf  = ov_prepare_perf(&perf, g_n64_cfg.perf_hud);
                int bw     = g_ov_perf_box_w;
                if (bw < 120) bw = 120;
                if (bw > max_w) bw = max_w;
                int bx1 = bx0 + bw;
                int by1 = by0 + nlines * 10 + 5;

                rdpq_set_mode_standard();
                rdpq_mode_zbuf(false, false);
                rdpq_mode_combiner(RDPQ_COMBINER_FLAT);
                rdpq_mode_blender(RDPQ_BLENDER_MULTIPLY);
                rdpq_set_prim_color(RGBA32(6, 10, 18, 192));
                rdpq_fill_rectangle(bx0, by0, bx1, by1);
            }

            if (ban_surf.buffer || perf_surf.buffer) {
                rdpq_set_mode_standard();
                rdpq_mode_zbuf(false, false);
                rdpq_mode_tlut(TLUT_RGBA16);
                rdpq_mode_alphacompare(1);
                rdpq_tex_upload_tlut(g_ov_tlut, 0, 16);
                if (ban_surf.buffer) {
                    int max_ban = (OUT_W - (4 + ov_x)) & ~15;
                    int bw_blit = (g_ov_ban_w_al <= max_ban) ? g_ov_ban_w_al : max_ban;
                    if (bw_blit >= 16) {
                        rdpq_tex_blit(&ban_surf, (float)(4 + ov_x), (float)(ov_y + 3), &(rdpq_blitparms_t){
                            .width = bw_blit, .height = OV_BAN_H,
                        });
                    }
                }
                if (perf_surf.buffer) {
                    int max_pw  = (OUT_W - (bx0 + 4)) & ~15;
                    int pw_blit = (g_ov_perf_w_al <= max_pw) ? g_ov_perf_w_al : max_pw;
                    if (pw_blit >= 16) {
                        rdpq_tex_blit(&perf_surf, (float)(bx0 + 4), (float)(by0 + 3), &(rdpq_blitparms_t){
                            .width = pw_blit, .height = g_ov_perf_h_used,
                        });
                    }
                }
            }
        }
        rdpq_detach_show();
        prev_ov_us = TICKS_TO_US(TICKS_READ() - t_ov0);
#if N64_PROF_LOG
        {
            uint32_t tdet0 = TICKS_READ();
            static uint32_t log_cnt = 0;
            if ((++log_cnt % 15u) == 0u) {
                uint32_t t_end = TICKS_READ();
                uint32_t frame_us = TICKS_TO_US(t_end - t0);
                debugf("F u=%lu st=%d tot=%lu up=%lu dr=%lu (frm=%lu gnd=%lu far=%lu near=%lu tw=%lu cmp=%lu v2=%lu eff=%lu vbt=%lu wat=%lu) m=%lu(%lu,pt=%lu,pj=%lu,fc=%lu,ds=%lu,dmf=%lu,mo=%lu,mf=%lu) trk=%lu lay=%lu s=%lu(sol=%lu) f=%lu(%lu) dl=%lu rdl=%lu(sh=%lu/%lu:%lu,tx=%lu:%lu,qd=%lu:%lu) bg=%lu aud=%lu\n",
                       (unsigned long)g_updates, g_p_up_steps,
                       (unsigned long)prev_loop_us,
                       (unsigned long)TICKS_TO_US(t1 - t0),
                       (unsigned long)TICKS_TO_US(t2 - t1),
                       (unsigned long)g_prof_frm_us,
                       (unsigned long)g_prof_gnd_us,
                       (unsigned long)g_prof_far_us,
                       (unsigned long)g_prof_near_us,
                       (unsigned long)g_prof_tw_us,
                       (unsigned long)g_prof_cmp_us,
                       (unsigned long)g_prof_v2_us,
                       (unsigned long)TICKS_TO_US(g_p_eff_t),
                       (unsigned long)TICKS_TO_US(g_p_vbt_t),
                       (unsigned long)TICKS_TO_US(g_p_wat_t),
                       (unsigned long)TICKS_TO_US(g_p_mod_t), (unsigned long)g_p_mod_n,
                       (unsigned long)TICKS_TO_US(g_p_dx_pt),
                       (unsigned long)TICKS_TO_US(g_p_dx_pj),
                       (unsigned long)TICKS_TO_US(g_p_dx_fc),
                       (unsigned long)TICKS_TO_US(g_p_dx_ds),
                       (unsigned long)TICKS_TO_US(g_p_dx_mf),
                       (unsigned long)TICKS_TO_US(g_p_dx_mo),
                       (unsigned long)TICKS_TO_US(g_p_mf_t),
                       (unsigned long)TICKS_TO_US(g_p_trk_t),
                       (unsigned long)TICKS_TO_US(g_p_lay_t),
                       (unsigned long)TICKS_TO_US(g_p_spr_t),
                       (unsigned long)TICKS_TO_US(g_p_sol_t),
                       (unsigned long)TICKS_TO_US(g_p_fac_t), (unsigned long)g_p_fac_n,
                       (unsigned long)TICKS_TO_US(g_p_sh_t),
                       (unsigned long)g_p_rdl_us,
                       (unsigned long)g_p_n_flat, (unsigned long)g_p_n_sh, (unsigned long)TICKS_TO_US(g_p_rdl_sh_t),
                       (unsigned long)g_p_n_tx, (unsigned long)TICKS_TO_US(g_p_rdl_tx_t),
                       (unsigned long)g_p_n_qd, (unsigned long)TICKS_TO_US(g_p_rdl_qd_t),
                       (unsigned long)TICKS_TO_US(tdet0 - t3b - (g_p_rdl_us * (TICKS_PER_SECOND / 1000000))),
                       (unsigned long)g_aud_dbg_mix_us);
                debugf("A m=%lu t=%lu v=%lu b=%lu s=%lu act=%lu | rdl=%lu(sh=%lu/%lu:%lu tx=%lu:%lu qd=%lu:%lu)\n",
                       (unsigned long)g_aud_dbg_mix_us, (unsigned long)g_aud_dbg_tick_us,
                       (unsigned long)g_aud_dbg_vox_us, (unsigned long)g_aud_dbg_blk_call,
                       (unsigned long)g_aud_dbg_samples, (unsigned long)g_aud_dbg_active,
                       (unsigned long)g_p_rdl_us,
                       (unsigned long)g_p_n_flat, (unsigned long)g_p_n_sh, (unsigned long)TICKS_TO_US(g_p_rdl_sh_t),
                       (unsigned long)g_p_n_tx, (unsigned long)TICKS_TO_US(g_p_rdl_tx_t),
                       (unsigned long)g_p_n_qd, (unsigned long)TICKS_TO_US(g_p_rdl_qd_t));
                debugf("P v2(hl=%lu ly=%lu sp=%lu fx=%lu) cmp(3d=%lu hud=%lu dt=%lu) rvp(po=%lu vu=%lu) tw(sav=%lu obj=%lu rec=%lu res=%lu) up15(ph=%lu hn=%lu vu=%lu fp=%lu ke=%lu)\n",
                       (unsigned long)TICKS_TO_US(g_p_v2_hl),
                       (unsigned long)TICKS_TO_US(g_p_v2_ly),
                       (unsigned long)TICKS_TO_US(g_p_v2_sp),
                       (unsigned long)TICKS_TO_US(g_p_v2_fx),
                       (unsigned long)TICKS_TO_US(g_p_cmp_3d),
                       (unsigned long)TICKS_TO_US(g_p_cmp_hud),
                       (unsigned long)TICKS_TO_US(g_p_dt_t),
                       (unsigned long)TICKS_TO_US(g_p_rvp_po),
                       (unsigned long)TICKS_TO_US(g_p_rvp_vu),
                       (unsigned long)TICKS_TO_US(g_p_tw_sav),
                       (unsigned long)TICKS_TO_US(g_p_tw_obj),
                       (unsigned long)TICKS_TO_US(g_p_tw_rec),
                       (unsigned long)TICKS_TO_US(g_p_tw_res),
                       (unsigned long)TICKS_TO_US(g_p_up_ph),
                       (unsigned long)TICKS_TO_US(g_p_up_hn),
                       (unsigned long)TICKS_TO_US(g_p_up_vu),
                       (unsigned long)TICKS_TO_US(g_p_up_fp),
                       (unsigned long)TICKS_TO_US(g_p_up_ke));
                g_p_up_ph = 0; g_p_up_hn = 0; g_p_up_vu = 0; g_p_up_fp = 0; g_p_up_ke = 0;
            }
        }
#endif
#endif
    }

    if (game->shutdown)
        game->shutdown();
    return 0;
}

uint64_t nshvc_updates(void) { return g_updates; }
double nshvc_seconds(void) { return (double)(timer_ticks() - g_start_ticks) / (double)TICKS_PER_SECOND; }
void nshvc_quit(void) { g_quit = 1; }
void nshvc_pause(int on) { g_paused = on; }

/* ---- profiling / jobs / display stubs ---------------------------------------- */

#define MAX_PROF_STACK 8
static struct { uint8_t tag; uint32_t t0; } g_prof_stk[MAX_PROF_STACK];
static int g_prof_sp = 0;

void nshvc_profile_begin(const char *zone)
{
#if !(N64_PERF_HUD || N64_PROF_LOG)
    if (g_n64_cfg.perf_hud != N64_PERF_FULL)
        return;
#endif
    uint8_t tag = 0;
    if (zone) {
        switch (zone[0]) {
        case 'f': tag = (zone[1] == 'a') ? 1 : 7; break;
        case 'n': tag = 2; break;
        case 'c': tag = 3; break;
        case 't': tag = 4; break;
        case '2': tag = 5; break;
        case 'g': tag = 6; break;
        default:  tag = 0; break;
        }
    }
    if (g_prof_sp < MAX_PROF_STACK) {
        g_prof_stk[g_prof_sp].tag = tag;
        g_prof_stk[g_prof_sp].t0 = TICKS_READ();
    }
    g_prof_sp++;
}

void nshvc_profile_end(void)
{
#if !(N64_PERF_HUD || N64_PROF_LOG)
    if (g_n64_cfg.perf_hud != N64_PERF_FULL && g_prof_sp == 0)
        return;
#endif
    if (g_prof_sp <= 0) return;
    g_prof_sp--;
    if (g_prof_sp >= MAX_PROF_STACK) return;
    uint32_t dt = TICKS_TO_US(TICKS_READ() - g_prof_stk[g_prof_sp].t0);
    uint8_t tag = g_prof_stk[g_prof_sp].tag;
    if (tag == 1) g_prof_far_us += dt;
    else if (tag == 2) g_prof_near_us += dt;
    else if (tag == 3) g_prof_cmp_us += dt;
    else if (tag == 4) g_prof_tw_us += dt;
    else if (tag == 5) g_prof_v2_us += dt;
    else if (tag == 6) g_prof_gnd_us += dt;
    else if (tag == 7) g_prof_frm_us += dt;
}
nshvc_profile nshvc_profile_frame(void) { nshvc_profile p = {0}; return p; }
const uint32_t *nshvc_picture_read(int *w, int *h) { if (w) *w = 0; if (h) *h = 0; return NULL; }
void nshvc_jobs(nshvc_job_fn fn, void *ctx, uint32_t count) { for (uint32_t i = 0; i < count; i++) fn(ctx, i); }
nshvc_job_group nshvc_jobs_begin(nshvc_job_fn fn, void *ctx, uint32_t count) { nshvc_jobs(fn, ctx, count); nshvc_job_group g = {1}; return g; }
void nshvc_jobs_wait(nshvc_job_group g) { (void)g; }
uint32_t nshvc_cores(void) { return 1; }
nshvc_display nshvc_display_info(void)
{
    float ov = (float)(g_n64_cfg.overscan > 0 ? g_n64_cfg.overscan : 0);
    if (g_n64_cfg.aspect_16_9) {
        nshvc_display d = { 427, 240, ov, ov, ov, ov, 60.0f, 0, 1, 0 };
        return d;
    } else {
        nshvc_display d = { 320, 240, ov, ov, ov, ov, 60.0f, 0, 1, 0 };
        return d;
    }
}
void nshvc_full_screen(int on) { (void)on; }
void nshvc_overlay_set(uint32_t id, nshvc_image i, const float corners[6], float alpha) { (void)id; (void)i; (void)corners; (void)alpha; }
