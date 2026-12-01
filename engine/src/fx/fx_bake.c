/*
 * fx_bake.c: Pre-baked static course geometry for Tiny3D RSP hardware acceleration.
 *
 * Extracts every strictly static course object once on course load via the original
 * FxObjectsDraw / FxModel* pipeline, resolves coplanar decals once at bake time
 * (rendered with N64 hardware SOM_ZMODE_DECAL), deduplicates compact CI8 textures
 * (<= 2 KB TMEM), partitions triangles into 4096x4096 spatial AABB chunks, and
 * records rspq_block_t display lists for zero-CPU-overhead RSP rendering.
 */
#ifdef N64

#include <libdragon.h>
#include <t3d/t3d.h>
#include <t3d/t3dmath.h>
#include <malloc.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "data/cart.h"
#include "data/object_tables.h"
#include "fx/fx.h"
#include "fx/fx_bake.h"
#include "fx/fx_draw.h"
#include "fx/fx_face.h"
#include "fx/fx_ground.h"
#include "fx/fx_rt.h"
#include "fx/fx_track.h"
#include "fx/fx_view.h"
#include "nshvc_rsp_n64.h"
#include "n64_config.h"
#include "object/object.h"
#include "system/state.h"

#define BAKE_AHEAD          256.0f
#define BAKE_CHUNK_SIZE     8192.0f
#define MAX_BAKE_POLYS      5120
#define MAX_BAKE_CHUNKS     64
#define MAX_BAKE_TEX        256
#define MAX_BAKE_LINES      1024
#define BAKE_BATCH_TRIS     22
#define BAKE_BATCH_VERTS    (BAKE_BATCH_TRIS * 3) /* 66: divisible by 2 and 3 */

typedef struct {
    int16_t p0[3], p1[3];
    uint8_t pal_idx;
} BakeLine;

typedef struct {
    uint8_t  bank, colour, options, repeat;
    uint8_t  ush, vsh, has_alpha;
    uint16_t base, mask;
    uint16_t s0, t0, w, h, stride;
    uint8_t *pixels;
    surface_t surf;
} BakeTex;

/* Compact temporary polygon (~112 bytes each; freed immediately after chunk build) */
typedef struct {
    int16_t  v[8][3];       /* world FX coordinates */
    int16_t  su[8], sv[8];  /* 10.5 fixed-point texel coords */
    int16_t  bmin[3], bmax[3];
    float    n[3], d;
    uint32_t look_key;
    uint8_t  nv;
    uint8_t  pal_idx;       /* flat palette entry (1..255), 0 if textured */
    int8_t   tex_id;        /* -1 if flat, else index in g_tex[] */
    uint8_t  double_sided;
    uint8_t  flipped;
    uint8_t  decal_layer;   /* 0 = opaque host, 1..3 = stacked coplanar decal layers */
    uint8_t  is_front_offset;
    uint8_t  chunk_idx;
    int16_t  host_idx;
    uint16_t obj_id;
} BakePoly;

typedef struct {
    uint8_t decal_layer;
    uint8_t is_front_offset;
    uint8_t double_sided;
    int8_t  tex_id;
    uint32_t v_start;
    uint32_t v_count;
} ChunkRun;

typedef struct {
    int32_t  gx, gz;
    float    cx, cy, cz;
    T3DVec3  aabb_min;      /* in T3D world units (1/16 FX) */
    T3DVec3  aabb_max;
    T3DVertPacked *verts;
    uint8_t  *pal_idx;      /* per-vertex palette entry (0 = textured) */
    uint32_t vert_count;
    uint32_t pair_count;
    uint32_t pal_mask[8];
    rspq_block_t *dpl_shade_opaque;
    rspq_block_t *dpl_shade_decal;
    ChunkRun     *tex_runs;
    uint16_t      num_tex_opaque;
    uint16_t      num_tex_decal;
} BakeChunk;

typedef struct {
    nshvc_view view;
    int horizon_row;
    int clip_x0, clip_y0, clip_x1, clip_y1;
} BakeFrameView;

static int        g_baked_course = -1;
static int        g_baked_attempted_course = -1;
static int        g_baked_active = 0;
static uint32_t   g_baked_pal_ver = 0;
static uint32_t   g_baked_used_pal_mask[8];
static uint32_t   g_baked_pal_rgba[256];

static uint8_t    g_baked_slots[OBJECT_COUNT];
static uint16_t   g_baked_model[OBJECT_COUNT];
static uint16_t   g_baked_pos[OBJECT_COUNT][3];
static uint16_t   g_baked_slot_list[OBJECT_COUNT];
static uint32_t   g_baked_slot_count = 0;

static BakeTex    g_tex[MAX_BAKE_TEX];
static uint32_t   g_num_tex = 0;
static uint16_t   g_fp_models[16];
static uint32_t   g_num_fp_models = 0;
static uint16_t   g_bk_rfl, g_bk_rtn, g_bk_rfp, g_bk_rdy, g_bk_rov;

static BakeChunk  g_chunks[MAX_BAKE_CHUNKS];
static uint32_t   g_num_chunks = 0;
static BakeLine   g_lines[MAX_BAKE_LINES];
static uint32_t   g_num_lines = 0;
static T3DMat4FP *g_baked_world_mat = NULL;

static BakeFrameView g_frame_views[2];
static int        g_num_frame_views = 0;

/* RSP-accelerated ocean water + seabed state (replaces broken CPU ocean_shader quads on N64) */
#define BED_GRID_N       4
#define BED_GRID_VERTS   (BED_GRID_N * BED_GRID_N * 6)
#define BED_GRID_PAIRS   ((BED_GRID_VERTS + 1) >> 1)

#define WATER_GRID_N     6
#define WATER_GRID_VERTS (WATER_GRID_N * WATER_GRID_N * 6)
#define WATER_GRID_PAIRS ((WATER_GRID_VERTS + 1) >> 1)

static int           g_water_active = 0;
static int           g_water_under = 0;
static float         g_water_y = 0.0f;
static float         g_bed_y = 0.0f;
static uint32_t      g_water_rgba_a = 0;
static uint32_t      g_water_rgba_b = 0;
static uint32_t      g_bed_rgba = 0;
static uint32_t      g_water_mesh_rgba_a = 0;
static uint32_t      g_water_mesh_rgba_b = 0;
static uint32_t      g_bed_mesh_rgba = 0;
static T3DVertPacked *g_water_verts[3] = { NULL, NULL, NULL };
static rspq_block_t  *g_water_dpl[3]   = { NULL, NULL, NULL };
static int           g_water_buf_idx   = 0;
static T3DVertPacked *g_bed_verts[3]   = { NULL, NULL, NULL };
static rspq_block_t  *g_bed_dpl[3]     = { NULL, NULL, NULL };
static int           g_bed_buf_idx     = 0;

/* RSP-accelerated 8-sided beveled 3D wheel instancer (eliminates ~250 CPU tris/car!) */
#define MAX_RSP_WHEELS      32
#define MAX_WHEEL_VARIANTS  4
#define WHEEL_VERTS_CAP     360
#define WHEEL_PAIRS_CAP     ((WHEEL_VERTS_CAP + 1) >> 1)

typedef struct {
    float   pos[3];
    float   view[3][3];
    float   scale;
    uint8_t pal_hi;
} RspWheelInst;

typedef struct {
    uint8_t        inited;
    uint8_t        pal_hi;
    uint8_t        buf_idx;
    uint32_t       pal_ver;
    uint32_t       pal_rgba[16];
    T3DVertPacked *verts[3];
    rspq_block_t  *dpl[3];
} RspWheelVariant;

static RspWheelInst    g_wheels[MAX_RSP_WHEELS];
static uint32_t        g_num_wheels = 0;
static float           g_wheel_cx = 128.0f, g_wheel_cy = 96.0f, g_wheel_fx = 128.0f, g_wheel_fy = 128.0f;
static RspWheelVariant g_wheel_var[MAX_WHEEL_VARIANTS];
static int16_t         g_wheel_pos[WHEEL_VERTS_CAP][3];
static uint8_t         g_wheel_nib[WHEEL_VERTS_CAP];
static uint32_t        g_wheel_vcount = 0;

/* RSP-accelerated instanced 3D trees ($A104 trunk, $A120 canopy, $A0E8 bush) */
#define MAX_RSP_TREES      128
#define MAX_TREE_PAINTS    4
#define MAX_TREE_VARIANTS  8
#define TREE_VERTS_CAP     320
#define TREE_TRIS_CAP      (TREE_VERTS_CAP / 3)
#define TREE_PAIRS_CAP     ((TREE_VERTS_CAP + 1) >> 1)

typedef struct {
    uint32_t paint_gen;
    uint32_t vcount;
    int16_t  pos[TREE_VERTS_CAP][3];
    float    tri_nrm[TREE_TRIS_CAP][3];
    float    light[3];
    float    from_th[16];
    uint8_t  colours[16];
    int      ncolours;
} RspTreeGeom;

typedef struct {
    uint8_t        inited;
    uint8_t        paint_idx;
    uint8_t        pal_hi;
    uint8_t        buf_idx;
    uint32_t       paint_gen;
    uint32_t       pal_ver;
    uint32_t       vcount;
    uint32_t       pal_rgba[16];
    T3DVertPacked *verts[3];
    rspq_block_t  *dpl[3];
} RspTreeVariant;

typedef struct {
    float   pos[3];
    float   scale;
    uint8_t paint_idx;
    uint8_t pal_hi;
} RspTreeInst;

static RspTreeGeom    g_tree_geom[MAX_TREE_PAINTS];
static RspTreeVariant g_tree_var[MAX_TREE_VARIANTS];
static RspTreeInst    g_trees[MAX_RSP_TREES];
static uint32_t       g_num_trees = 0;
static float          g_tree_view[3][3];
static float          g_tree_cx = 128.0f, g_tree_cy = 96.0f, g_tree_fx = 128.0f, g_tree_fy = 128.0f;

/* RSP-accelerated instanced cache for dynamic/unbaked 3D models (arches, barriers, props) */
#define MAX_INST_MODELS 128
#define MAX_INST_QUEUE  128

typedef struct {
    uint16_t geom_ptr;
    uint16_t pts_ptr;
    uint16_t bank;
    uint16_t detail;
    uint16_t obj_kind;
    uint16_t mat_table;
    uint16_t shade_base;
    uint16_t rom_at;
    uint16_t model_1b6;
    uint16_t model_flags;
    uint16_t lod_mode;
    uint16_t tunnel_flags;
} InstModelKey;

typedef struct {
    InstModelKey   key;
    uint8_t        state; /* 0=empty, 1=ready, 2=rejected */
    uint8_t        fp_mod, fp_val;
    uint8_t        mp_mask, mp_val;
    T3DVertPacked *verts;
    uint8_t       *pal_idx;
    uint32_t       vert_count;
    uint32_t       pair_count;
    uint32_t       pal_mask[8];
    rspq_block_t  *dpl_shade_opaque;
    rspq_block_t  *dpl_shade_decal;
    ChunkRun      *tex_runs;
    uint16_t       num_tex_opaque;
    uint16_t       num_tex_decal;
} RspInstModel;

typedef struct {
    uint16_t model_idx;
    float    place[3];
    float    turn[3][3];
} RspInstDraw;

static RspInstModel g_inst_models[MAX_INST_MODELS];
static uint32_t     g_num_inst_models = 0;
static RspInstDraw  g_inst_draws[MAX_INST_QUEUE];
static uint32_t     g_num_inst_draws = 0;
static uint8_t      g_inst_builds_this_frame = 0;
static uint8_t      s_inst_kept[0x2500];

/* Scratch state active during fx_bake_course() and instanced model extraction */
typedef struct {
    BakePoly *polys;
    uint32_t  count;
    uint32_t  cap;
    float     obj_at[3];
    int       has_water;
    float     water_y;
    int       crossed_water;
    int       overflowed;
    uint16_t  cur_obj_id;
    uint8_t   reject_lines;
    uint8_t   saw_line;
} BakeGather;

static inline int16_t clamp_s16_bake(float x)
{
    int32_t i = (int32_t)roundf(x);
    if (i < -32767) return -32767;
    if (i >  32767) return  32767;
    return (int16_t)i;
}

static void put16_le(uint8_t *r, unsigned off, uint16_t v)
{
    r[off] = (uint8_t)v;
    r[off + 1] = (uint8_t)(v >> 8);
}

static int is_strictly_static_handler(ObjectHandler h)
{
    switch (h) {
    case H_NONE:
    case H_FLAGS_RECORD_SETUP:
    case H_FLAGS_RECORD:
    case H_FLAGS_RECORD_FRAME:
    case H_HEADING_90:
    case H_HEADING_315:
    case H_HEADING_225:
    case H_HEADING_45:
    case H_COLOUR_2:
    case H_COLOUR_3:
    case H_COLOUR_4:
    case H_COLOUR_5:
    case H_COLOUR_6:
    case H_COLOUR_7:
    case H_FINISH_GATE:
    case H_FINISH_GATE_RECORD:
    case H_FINISH_GATE_STEP:
    case H_CHIME_GATE:
    case H_CHIME_GATE_RECORD:
    case H_CHIME_GATE_STEP:
    case H_BRIGHT_GATE:
    case H_BRIGHT_GATE_RECORD:
    case H_BRIGHT_GATE_STEP:
    case H_DARK_GATE:
    case H_DARK_GATE_RECORD:
    case H_DARK_GATE_STEP:
    case H_CAR_FLAG_OFF_GATE:
    case H_CAR_FLAG_OFF_RECORD:
    case H_CAR_FLAG_OFF_STEP:
    case H_CAR_FLAG_ON_GATE:
    case H_CAR_FLAG_ON_RECORD:
    case H_CAR_FLAG_ON_STEP:
    case H_SLIDE_GATE:
    case H_SLIDE_GATE_RECORD:
    case H_SLIDE_GATE_STEP:
    case H_SLIDE_CHIME_GATE:
    case H_SLIDE_CHIME_RECORD:
    case H_SLIDE_CHIME_STEP:
    case H_FADE_GATE_0:
    case H_FADE_0_RECORD:
    case H_FADE_0_STEP:
    case H_FADE_GATE_1:
    case H_FADE_1_RECORD:
    case H_FADE_1_STEP:
    case H_FADE_GATE_2:
    case H_FADE_2_RECORD:
    case H_FADE_2_STEP:
    case H_SLIDE_ZONE:
    case H_SLIDE_ZONE_RECORD:
    case H_SLIDE_ZONE_STEP:
    case H_BONUS_GATE:
    case H_BONUS_GATE_RECORD:
    case H_BONUS_GATE_STEP:
    case H_BONUS_END_GATE:
    case H_BONUS_END_RECORD:
    case H_BONUS_END_STEP:
    case H_TIME_GATE_RECORD:
    case H_TIME_GATE_STEP:
    case H_TIME_GATE_SMALL_RECORD:
    case H_WINDOW_ON_GATE:
    case H_WINDOW_ON_RECORD:
    case H_WINDOW_ON_STEP:
    case H_WINDOW_OFF_GATE:
    case H_WINDOW_OFF_RECORD:
    case H_WINDOW_OFF_STEP:
    case H_BEEP_GATE_11:
    case H_BEEP_11_RECORD:
    case H_BEEP_11_STEP:
    case H_BEEP_GATE_10:
    case H_BEEP_10_RECORD:
    case H_BEEP_10_STEP:
    case H_SLIDE_BITS_GATE:
    case H_SLIDE_BITS_RECORD:
    case H_SLIDE_BITS_STEP:
    case H_SLIDE_BIT_GATE:
    case H_SLIDE_BIT_RECORD:
    case H_SLIDE_BIT_STEP:
    case H_WINDOW_SET_GATE:
    case H_WINDOW_SET_RECORD:
    case H_WINDOW_SET_STEP:
    case H_WINDOW_RESET_GATE:
    case H_WINDOW_RESET_RECORD:
    case H_WINDOW_RESET_STEP:
    case H_SLIDE_GATE_UP:
    case H_SLIDE_GATE_UP_RECORD:
    case H_SLIDE_GATE_UP_STEP:
    case H_TRAIL_ZONE:
    case H_TRAIL_ZONE_RECORD:
    case H_TRAIL_ZONE_STEP:
    case H_RECORD_FLAG4_STEP:
    case H_DUO_GATE:
    case H_DUO_RECORD:
    case H_DUO_STEP:
    case H_SCORE_GATE:
    case H_SCORE_GATE_RECORD:
    case H_SCORE_GATE_STEP:
    case H_CANNON_GATE:
    case H_CANNON_GATE_RECORD:
    case H_CANNON_GATE_STEP:
    case H_WAVE_GATE_A:
    case H_WAVE_GATE_B:
    case H_WAVE_GATE_C:
    case H_WAVE_GATE_RECORD:
    case H_WAVE_GATE_A_STEP:
    case H_WAVE_GATE_B_STEP:
    case H_WAVE_GATE_C_STEP:
        return 1;
    default:
        return 0;
    }
}

static uint8_t decode_texel(uint8_t bank, uint16_t base, uint16_t mask,
                            const uint8_t lut[256], uint16_t x, uint16_t y)
{
    uint16_t xm = (uint16_t)(mask & 0xFF);
    uint16_t ym = (uint16_t)(mask >> 8);
    uint8_t rx = (uint8_t)(x & xm);
    uint16_t ry = (uint16_t)(y & ym);
    uint16_t addr = (uint16_t)((uint16_t)(ry << 8 | rx) + base);
    if (bank >= 0x70) {
        const uint8_t *src = &fx_ram[(uint32_t)(bank & 1) << 16];
        return lut[src[addr]];
    } else {
        uint32_t bank_base = bank < 0x40 ? ((uint32_t)bank << 15) : ((uint32_t)(bank - 0x40) << 16);
        uint16_t a_mask = bank < 0x40 ? 0x7FFFu : 0xFFFFu;
        const uint8_t *src = &cart[bank_base & (CART_SIZE - 1)];
        return lut[src[addr & a_mask]];
    }
}

static void build_tex_lut(uint8_t colour, uint8_t options, uint8_t lut[256])
{
    for (int k = 0; k < 256; k++) {
        uint8_t v = (uint8_t)k, c = v;
        if (options & 0x04)
            c = (uint8_t)((colour & 0xF0) | (v >> 4));
        else if (options & 0x08)
            c = (uint8_t)((colour & 0xF0) | (v & 0x0F));
        if (!(options & 0x01) && ((options & 0x08) ? !(c & 0x0F) : !c))
            c = 0;
        lut[k] = fx_draw_ink(c);
    }
}

static int is_pow2_u16(uint16_t v)
{
    return v != 0 && (v & (v - 1)) == 0;
}

static int bake_find_or_create_tex(const FxMaterial *m,
                                   float *u_arr, float *v_arr, int nv,
                                   uint8_t *out_fallback_pal)
{
    uint8_t bank = m->bank;
    uint16_t base = m->base, mask = m->mask;
    uint8_t colour = (uint8_t)m->word;
    uint8_t options = (uint8_t)((m->word >> 8) & 0x1F);

    float umin = u_arr[0], umax = u_arr[0], vmin = v_arr[0], vmax = v_arr[0];
    for (int i = 1; i < nv; i++) {
        if (u_arr[i] < umin) umin = u_arr[i];
        if (u_arr[i] > umax) umax = u_arr[i];
        if (v_arr[i] < vmin) vmin = v_arr[i];
        if (v_arr[i] > vmax) vmax = v_arr[i];
    }

    uint16_t tw = (uint16_t)((mask & 0xFF) + 1);
    uint16_t th = (uint16_t)((mask >> 8) + 1);
    int use_repeat = 0;
    uint8_t ush = 0, vsh = 0;
    uint16_t s0 = 0, t0 = 0, w = 0, h = 0;

    int uv_wraps = (umin < -0.5f || umax > (float)tw + 0.5f ||
                    vmin < -0.5f || vmax > (float)th + 0.5f);
    if (tw >= 8 && th >= 4 && is_pow2_u16(tw) && is_pow2_u16(th) &&
        ((uint32_t)tw * (uint32_t)th <= 2048u || uv_wraps)) {
        use_repeat = 1;
        s0 = 0; t0 = 0;
        w = tw; h = th;
        while ((uint32_t)w * (uint32_t)h > 2048u) {
            if (w >= h && w > 8) { w >>= 1; ush++; }
            else if (h > 4)      { h >>= 1; vsh++; }
            else break;
        }
    } else {
        float cmin_u = umin < 0.0f ? 0.0f : (umin > 255.0f ? 255.0f : umin);
        float cmax_u = umax < 0.0f ? 0.0f : (umax > 256.0f ? 256.0f : umax);
        float cmin_v = vmin < 0.0f ? 0.0f : (vmin > 255.0f ? 255.0f : vmin);
        float cmax_v = vmax < 0.0f ? 0.0f : (vmax > 256.0f ? 256.0f : vmax);
        int is0 = ((int)floorf(cmin_u)) & ~7;
        int it0 = (int)floorf(cmin_v);
        int is1 = (((int)ceilf(cmax_u)) + 7) & ~7;
        int it1 = (int)ceilf(cmax_v);
        if (is0 < 0) is0 = 0;
        if (it0 < 0) it0 = 0;
        if (is1 > 256) is1 = 256;
        if (it1 > 256) it1 = 256;
        if (is1 <= is0) is1 = (is0 + 8 <= 256) ? is0 + 8 : 256;
        if (it1 <= it0) it1 = (it0 + 1 <= 256) ? it0 + 1 : 256;
        int bw = is1 - is0, bh = it1 - it0;
        while ((((bw + 7) & ~7) * bh) > 2048) {
            if (bw >= bh && bw > 16) { bw = (bw + 1) >> 1; ush++; }
            else if (bh > 8)         { bh = (bh + 1) >> 1; vsh++; }
            else break;
        }
        int stride = (bw + 7) & ~7;
        if (bw > 0 && bh > 0 && stride * bh <= 2048) {
            use_repeat = 0;
            s0 = (uint16_t)is0; t0 = (uint16_t)it0;
            w = (uint16_t)bw; h = (uint16_t)bh;
        }
    }

    uint8_t lut[256];
    build_tex_lut(colour, options, lut);

    if (w == 0 || h == 0) {
        float uc = 0.0f, vc = 0.0f;
        for (int i = 0; i < nv; i++) { uc += u_arr[i]; vc += v_arr[i]; }
        uc /= (float)nv; vc /= (float)nv;
        uint16_t sx = (uint16_t)((int)floorf(uc) & 0xFF);
        uint16_t sy = (uint16_t)((int)floorf(vc) & 0xFF);
        *out_fallback_pal = decode_texel(bank, base, mask, lut, sx, sy);
        return -1;
    }

    const float inv_us = 1.0f / (float)(1u << ush);
    const float inv_vs = 1.0f / (float)(1u << vsh);

    for (uint32_t i = 0; i < g_num_tex; i++) {
        BakeTex *t = &g_tex[i];
        if (t->bank == bank && t->base == base && t->mask == mask &&
            t->colour == colour && t->options == options &&
            t->repeat == (uint8_t)use_repeat && t->ush == ush && t->vsh == vsh &&
            t->s0 == s0 && t->t0 == t0 && t->w == w && t->h == h) {
            if (use_repeat) {
                float u_base = floorf(umin / (float)tw) * (float)tw;
                float v_base = floorf(vmin / (float)th) * (float)th;
                for (int k = 0; k < nv; k++) {
                    u_arr[k] = (u_arr[k] - u_base) * inv_us;
                    v_arr[k] = (v_arr[k] - v_base) * inv_vs;
                }
            } else {
                float u_hi = (float)w - 0.05f, v_hi = (float)h - 0.05f;
                for (int k = 0; k < nv; k++) {
                    float uu = (u_arr[k] - (float)s0) * inv_us;
                    float vv = (v_arr[k] - (float)t0) * inv_vs;
                    if (uu < 0.0f) uu = 0.0f; else if (uu > u_hi) uu = u_hi;
                    if (vv < 0.0f) vv = 0.0f; else if (vv > v_hi) vv = v_hi;
                    u_arr[k] = uu; v_arr[k] = vv;
                }
            }
            return (int)i;
        }
    }

    if (g_num_tex >= MAX_BAKE_TEX) {
        float uc = 0.0f, vc = 0.0f;
        for (int i = 0; i < nv; i++) { uc += u_arr[i]; vc += v_arr[i]; }
        uc /= (float)nv; vc /= (float)nv;
        *out_fallback_pal = decode_texel(bank, base, mask, lut, (uint16_t)((int)floorf(uc) & 0xFF), (uint16_t)((int)floorf(vc) & 0xFF));
        return -1;
    }

    uint16_t stride = (uint16_t)((w + 7u) & ~7u);
    uint8_t *px = memalign(16, (size_t)stride * (size_t)h);
    if (!px) {
        *out_fallback_pal = decode_texel(bank, base, mask, lut, s0, t0);
        return -1;
    }
    memset(px, 0, (size_t)stride * (size_t)h);
    int tex_has_alpha = 0;
    for (uint16_t y = 0; y < h; y++) {
        uint8_t *row = px + (size_t)y * stride;
        uint16_t sy_px = (uint16_t)(t0 + (y << vsh));
        for (uint16_t x = 0; x < w; x++) {
            uint8_t idx = decode_texel(bank, base, mask, lut, (uint16_t)(s0 + (x << ush)), sy_px);
            row[x] = idx;
            if (idx == 0 || (nshvc_n64_pal_raw_rgba(idx) & 0xFFu) == 0u)
                tex_has_alpha = 1;
        }
    }
    data_cache_hit_writeback(px, (size_t)stride * (size_t)h);

    BakeTex *t = &g_tex[g_num_tex];
    t->bank = bank; t->base = base; t->mask = mask;
    t->colour = colour; t->options = options; t->repeat = (uint8_t)use_repeat;
    t->ush = ush; t->vsh = vsh; t->has_alpha = (uint8_t)tex_has_alpha;
    t->s0 = s0; t->t0 = t0; t->w = w; t->h = h; t->stride = stride;
    t->pixels = px;
    t->surf = surface_make(px, FMT_CI8, w, h, stride);

    if (use_repeat) {
        float u_base = floorf(umin / (float)tw) * (float)tw;
        float v_base = floorf(vmin / (float)th) * (float)th;
        for (int k = 0; k < nv; k++) {
            u_arr[k] = (u_arr[k] - u_base) * inv_us;
            v_arr[k] = (v_arr[k] - v_base) * inv_vs;
        }
    } else {
        float u_hi = (float)w - 0.05f, v_hi = (float)h - 0.05f;
        for (int k = 0; k < nv; k++) {
            float uu = (u_arr[k] - (float)s0) * inv_us;
            float vv = (v_arr[k] - (float)t0) * inv_vs;
            if (uu < 0.0f) uu = 0.0f; else if (uu > u_hi) uu = u_hi;
            if (vv < 0.0f) vv = 0.0f; else if (vv > v_hi) vv = v_hi;
            u_arr[k] = uu; v_arr[k] = vv;
        }
    }
    return (int)(g_num_tex++);
}

static void bake_face_cb(const FxBakeCorner *corners, int n,
                         const FxMaterial *mat, uint8_t flag_index,
                         int8_t tint_kind, uint8_t tier, uint16_t tint_index,
                         float light, void *ctx)
{
    (void)tint_kind; (void)tier; (void)tint_index; (void)light;
    BakeGather *bg = (BakeGather *)ctx;
    if (n < 2 || n > 8) return;

    if (n == 2 && bg->reject_lines) {
        bg->saw_line = 1;
        return;
    }

    if (bg->count >= bg->cap) {
        if (bg->reject_lines || bg->cap >= MAX_BAKE_POLYS) {
            bg->overflowed = 1;
            return;
        }
        uint32_t ncap = bg->cap + 512;
        if (ncap > MAX_BAKE_POLYS) ncap = MAX_BAKE_POLYS;
        BakePoly *np = realloc(bg->polys, ncap * sizeof(BakePoly));
        if (!np) {
            bg->overflowed = 1;
            return;
        }
        bg->polys = np;
        bg->cap = ncap;
    }

    float wf[8][3], uf[8], vf[8];
    float bmin[3] = {  1e30f,  1e30f,  1e30f };
    float bmax[3] = { -1e30f, -1e30f, -1e30f };

    if (n == 2) {
        if (mat->textured) return;
        uint8_t col = fx_draw_ink(mat->colour);
        if (!col) return;
        if (g_num_lines >= MAX_BAKE_LINES) {
            bg->overflowed = 1;
            return;
        }
        float p0[3] = { bg->obj_at[0] + corners[0].x, bg->obj_at[1] + corners[0].y, bg->obj_at[2] + corners[0].z };
        float p1[3] = { bg->obj_at[0] + corners[1].x, bg->obj_at[1] + corners[1].y, bg->obj_at[2] + corners[1].z };
        BakeLine *ln = &g_lines[g_num_lines++];
        ln->p0[0] = clamp_s16_bake(p0[0]);
        ln->p0[1] = clamp_s16_bake(p0[1]);
        ln->p0[2] = clamp_s16_bake(p0[2]);
        ln->p1[0] = clamp_s16_bake(p1[0]);
        ln->p1[1] = clamp_s16_bake(p1[1]);
        ln->p1[2] = clamp_s16_bake(p1[2]);
        ln->pal_idx = col;
        return;
    } else {
        float u_off = mat->textured ? ((int16_t)(fx_ram[0x00C0] | (fx_ram[0x00C1] << 8)) / 256.0f) : 0.0f;
        float v_off = mat->textured ? ((int16_t)(fx_ram[0x00C2] | (fx_ram[0x00C3] << 8)) / 256.0f) : 0.0f;

        for (int i = 0; i < n; i++) {
            wf[i][0] = bg->obj_at[0] + corners[i].x;
            wf[i][1] = bg->obj_at[1] + corners[i].y;
            wf[i][2] = bg->obj_at[2] + corners[i].z;
            uf[i] = corners[i].u + u_off;
            vf[i] = corners[i].v + v_off;
        }
    }

    for (int i = 0; i < n; i++) {
        if (wf[i][0] < bmin[0]) bmin[0] = wf[i][0];
        if (wf[i][0] > bmax[0]) bmax[0] = wf[i][0];
        if (wf[i][1] < bmin[1]) bmin[1] = wf[i][1];
        if (wf[i][1] > bmax[1]) bmax[1] = wf[i][1];
        if (wf[i][2] < bmin[2]) bmin[2] = wf[i][2];
        if (wf[i][2] > bmax[2]) bmax[2] = wf[i][2];
    }

    if (bg->has_water && bmin[1] < bg->water_y && bmax[1] > bg->water_y) {
        bg->crossed_water = 1;
    }

    /* Newell's normal: sum((a-b)*(a+b)) has the exact same sign as (v1-v0) x (v2-v0),
     * matching fx_face_facing's front normal. */
    float nx = 0.0f, ny = 0.0f, nz = 0.0f;
    for (int i = 0; i < n; i++) {
        const float *a = wf[i], *b = wf[(i + 1) % n];
        nx += (a[1] - b[1]) * (a[2] + b[2]);
        ny += (a[2] - b[2]) * (a[0] + b[0]);
        nz += (a[0] - b[0]) * (a[1] + b[1]);
    }
    float len = sqrtf(nx * nx + ny * ny + nz * nz);
    if (len < 1e-4f) return;
    nx /= len; ny /= len; nz /= len;

    uint8_t double_sided = 1;
    uint8_t flipped = 0;
    float fn[3];
    if (fx_face_bake_get_facing(flag_index, fn)) {
        float dot = nx * fn[0] + ny * fn[1] + nz * fn[2];
        if (dot > 0.7f) {
            double_sided = 0;
        } else if (dot < -0.7f) {
            for (int i = 0; i < n / 2; i++) {
                int j = n - 1 - i;
                for (int k = 0; k < 3; k++) {
                    float tmp = wf[i][k]; wf[i][k] = wf[j][k]; wf[j][k] = tmp;
                }
                float tu = uf[i]; uf[i] = uf[j]; uf[j] = tu;
                float tv = vf[i]; vf[i] = vf[j]; vf[j] = tv;
            }
            nx = -nx; ny = -ny; nz = -nz;
            double_sided = 0;
            flipped = 1;
        }
    }

    BakePoly p;
    memset(&p, 0, sizeof p);
    p.nv = (uint8_t)n;
    p.double_sided = double_sided;
    p.flipped = flipped;
    p.obj_id = bg->cur_obj_id;
    p.n[0] = nx; p.n[1] = ny; p.n[2] = nz;
    {
        float d_sum = 0.0f;
        for (int k = 0; k < n; k++)
            d_sum += nx * wf[k][0] + ny * wf[k][1] + nz * wf[k][2];
        p.d = d_sum / (float)n;
    }

    if (mat->textured) {
        uint8_t fb_pal = 0;
        int tid = bake_find_or_create_tex(mat, uf, vf, n, &fb_pal);
        if (tid >= 0) {
            p.tex_id = (int8_t)tid;
            p.pal_idx = 0;
            p.look_key = 0x80000000u | (uint32_t)tid;
        } else {
            /* Reject the host object back to live unbaked drawing if the bake
             * texture pool fills rather than dropping decal faces. */
            fx_face_bake_mark_dynamic();
            return;
        }
    } else {
        uint8_t col = fx_draw_ink(mat->colour);
        if (!col) return;
        p.tex_id = -1;
        p.pal_idx = col;
        p.look_key = (uint32_t)col;
    }

    for (int i = 0; i < n; i++) {
        p.v[i][0] = clamp_s16_bake(wf[i][0]);
        p.v[i][1] = clamp_s16_bake(wf[i][1]);
        p.v[i][2] = clamp_s16_bake(wf[i][2]);
        p.su[i] = (p.tex_id >= 0) ? clamp_s16_bake(uf[i] * 32.0f) : 0;
        p.sv[i] = (p.tex_id >= 0) ? clamp_s16_bake(vf[i] * 32.0f) : 0;
    }
    for (int k = 0; k < 3; k++) {
        p.bmin[k] = clamp_s16_bake(bmin[k]);
        p.bmax[k] = clamp_s16_bake(bmax[k]);
    }

    bg->polys[bg->count++] = p;
}

static float poly2d_area(const float a[][2], int na)
{
    float area2 = 0.0f;
    for (int i = 0; i < na; i++) {
        int j = (i + 1) % na;
        area2 += a[i][0] * a[j][1] - a[j][0] * a[i][1];
    }
    return 0.5f * fabsf(area2);
}

static int poly2d_contained_in(const float a[][2], int na, const float b[][2], int nb, float tol)
{
    float area2 = 0.0f;
    for (int i = 0; i < nb; i++) {
        int j = (i + 1) % nb;
        area2 += b[i][0] * b[j][1] - b[j][0] * b[i][1];
    }
    if (fabsf(area2) < 1e-2f) return 0;
    float sign = (area2 > 0.0f) ? 1.0f : -1.0f;

    for (int i = 0; i < nb; i++) {
        int j = (i + 1) % nb;
        float ex = b[j][0] - b[i][0];
        float ey = b[j][1] - b[i][1];
        float elen = sqrtf(ex * ex + ey * ey);
        if (elen < 1e-4f) continue;
        float inv = sign / elen;
        for (int k = 0; k < na; k++) {
            float d = (ex * (a[k][1] - b[i][1]) - ey * (a[k][0] - b[i][0])) * inv;
            if (d < -tol)
                return 0;
        }
    }
    return 1;
}

/* Separating-axis overlap test for two 2D convex polygons; returns 1 only when strictly overlapping by > eps. */
static int polys2d_overlap(const float a[][2], int na, const float b[][2], int nb, float eps)
{
    if (na < 3 || nb < 3) return 0;
    for (int pass = 0; pass < 2; pass++) {
        const float (*p)[2] = pass ? b : a;
        int np = pass ? nb : na;
        for (int i = 0; i < np; i++) {
            int i1 = (i + 1) % np;
            float ex = p[i1][0] - p[i][0];
            float ey = p[i1][1] - p[i][1];
            float nx = -ey, ny = ex;
            float len = sqrtf(nx * nx + ny * ny);
            if (len < 1e-6f) continue;
            nx /= len; ny /= len;
            float amin = 1e30f, amax = -1e30f, bmin = 1e30f, bmax = -1e30f;
            for (int k = 0; k < na; k++) {
                float t = a[k][0] * nx + a[k][1] * ny;
                if (t < amin) amin = t;
                if (t > amax) amax = t;
            }
            for (int k = 0; k < nb; k++) {
                float t = b[k][0] * nx + b[k][1] * ny;
                if (t < bmin) bmin = t;
                if (t > bmax) bmax = t;
            }
            if (amax <= bmin + eps || bmax <= amin + eps)
                return 0;
        }
    }
    return 1;
}

/* Weld nearly-coincident vertices across adjacent static track segments (within 2 FX units)
 * so 16-bit trig/placement rounding never leaves hairline seams between road pieces or stripes. */
static void weld_baked_vertices(BakePoly *polys, uint32_t count)
{
    const int32_t TOL_SAME = 5;
    const int32_t TOL_CROSS = 8;
    for (uint32_t i = 0; i < count; i++) {
        BakePoly *pi = &polys[i];
        int changed = 0;
        for (uint32_t j = 0; j < i; j++) {
            const BakePoly *pj = &polys[j];
            int32_t tol = (pi->obj_id == pj->obj_id) ? TOL_SAME : TOL_CROSS;
            if ((int32_t)pj->bmax[0] + tol < (int32_t)pi->bmin[0] || (int32_t)pi->bmax[0] + tol < (int32_t)pj->bmin[0] ||
                (int32_t)pj->bmax[1] + tol < (int32_t)pi->bmin[1] || (int32_t)pi->bmax[1] + tol < (int32_t)pj->bmin[1] ||
                (int32_t)pj->bmax[2] + tol < (int32_t)pi->bmin[2] || (int32_t)pi->bmax[2] + tol < (int32_t)pj->bmin[2])
                continue;
            for (int a = 0; a < pi->nv; a++) {
                int32_t ax = pi->v[a][0], ay = pi->v[a][1], az = pi->v[a][2];
                for (int b = 0; b < pj->nv; b++) {
                    int32_t dx = ax - (int32_t)pj->v[b][0];
                    if (dx < -tol || dx > tol) continue;
                    int32_t dy = ay - (int32_t)pj->v[b][1];
                    if (dy < -tol || dy > tol) continue;
                    int32_t dz = az - (int32_t)pj->v[b][2];
                    if (dz < -tol || dz > tol) continue;
                    if ((dx | dy | dz) != 0) {
                        int dup = 0;
                        for (int c = 0; c < pi->nv; c++) {
                            if (c != a &&
                                pi->v[c][0] == pj->v[b][0] &&
                                pi->v[c][1] == pj->v[b][1] &&
                                pi->v[c][2] == pj->v[b][2]) {
                                dup = 1;
                                break;
                            }
                        }
                        if (dup) continue;
                        pi->v[a][0] = pj->v[b][0];
                        pi->v[a][1] = pj->v[b][1];
                        pi->v[a][2] = pj->v[b][2];
                        changed = 1;
                    }
                    break;
                }
            }
        }
        if (changed) {
            int16_t mn[3] = { pi->v[0][0], pi->v[0][1], pi->v[0][2] };
            int16_t mx[3] = { pi->v[0][0], pi->v[0][1], pi->v[0][2] };
            for (int a = 1; a < pi->nv; a++) {
                for (int k = 0; k < 3; k++) {
                    if (pi->v[a][k] < mn[k]) mn[k] = pi->v[a][k];
                    if (pi->v[a][k] > mx[k]) mx[k] = pi->v[a][k];
                }
            }
            for (int k = 0; k < 3; k++) { pi->bmin[k] = mn[k]; pi->bmax[k] = mx[k]; }
            float d_sum = 0.0f;
            for (int k = 0; k < pi->nv; k++)
                d_sum += pi->n[0] * (float)pi->v[k][0] + pi->n[1] * (float)pi->v[k][1] + pi->n[2] * (float)pi->v[k][2];
            pi->d = d_sum / (float)pi->nv;
        }
    }
}

typedef struct {
    int32_t best_j;
    float   best_ndot;
} DecalMeta;

static void recompute_poly_d(BakePoly *p)
{
    float d_sum = 0.0f;
    for (int k = 0; k < p->nv; k++)
        d_sum += p->n[0] * (float)p->v[k][0] + p->n[1] * (float)p->v[k][1] + p->n[2] * (float)p->v[k][2];
    p->d = d_sum / (float)p->nv;
}

static void solve_coplanar_decals(BakePoly *polys, uint32_t count)
{
    const int32_t PAD = 8;
    if (count == 0)
        return;

    DecalMeta *meta = malloc(count * sizeof(DecalMeta));
    for (uint32_t i = 0; i < count; i++) {
        polys[i].decal_layer = 0;
        polys[i].is_front_offset = 0;
        polys[i].host_idx = -1;
        if (meta) {
            meta[i].best_j = -1;
            meta[i].best_ndot = 1.0f;
        }
    }

    for (int pass = 0; pass < 3; pass++) {
        int changed = 0;
        for (uint32_t i = 0; i < count; i++) {
            BakePoly *pi = &polys[i];
            float anx = fabsf(pi->n[0]), any = fabsf(pi->n[1]), anz = fabsf(pi->n[2]);
            int ax0 = 0, ax1 = 2;
            if (anx >= any && anx >= anz) { ax0 = 1; ax1 = 2; }
            else if (anz >= anx && anz >= any) { ax0 = 0; ax1 = 1; }
            float a2[8][2];
            float cen[1][2] = { { 0.0f, 0.0f } };
            for (int k = 0; k < pi->nv; k++) {
                a2[k][0] = (float)pi->v[k][ax0];
                a2[k][1] = (float)pi->v[k][ax1];
                cen[0][0] += a2[k][0];
                cen[0][1] += a2[k][1];
            }
            cen[0][0] /= (float)pi->nv;
            cen[0][1] /= (float)pi->nv;
            float area_i = poly2d_area(a2, pi->nv);

            uint8_t vert_covered = 0;
            uint8_t cen_covered = 0;
            int16_t first_host = -1;
            uint8_t union_max_layer = 0;
            int32_t best_host_j = meta ? meta[i].best_j : -1;
            float best_ndot = meta ? meta[i].best_ndot : 1.0f;

            for (uint32_t j = 0; j < count; j++) {
                if (j == i) continue;
                const BakePoly *pj = &polys[j];
                if (pi->look_key == pj->look_key) continue;
                int32_t pad = (pi->obj_id == pj->obj_id && pi->tex_id >= 0) ? 76 : PAD;
                if ((int32_t)pj->bmax[0] + pad < (int32_t)pi->bmin[0] || (int32_t)pi->bmax[0] + pad < (int32_t)pj->bmin[0] ||
                    (int32_t)pj->bmax[1] + pad < (int32_t)pi->bmin[1] || (int32_t)pi->bmax[1] + pad < (int32_t)pj->bmin[1] ||
                    (int32_t)pj->bmax[2] + pad < (int32_t)pi->bmin[2] || (int32_t)pi->bmax[2] + pad < (int32_t)pj->bmin[2])
                    continue;
                float ndot = pi->n[0] * pj->n[0] + pi->n[1] * pj->n[1] + pi->n[2] * pj->n[2];
                if (pi->double_sided == 0 && pj->double_sided == 0) {
                    if (ndot < 0.94f) continue;
                } else {
                    if (fabsf(ndot) < 0.94f) continue;
                }
                int on_plane = 1;
                float smin = 1e30f, smax = -1e30f;
                for (int k = 0; k < pi->nv; k++) {
                    float sdist = pj->n[0] * (float)pi->v[k][0] + pj->n[1] * (float)pi->v[k][1] + pj->n[2] * (float)pi->v[k][2] - pj->d;
                    if (sdist < smin) smin = sdist;
                    if (sdist > smax) smax = sdist;
                    if (fabsf(sdist) > 6.0f) on_plane = 0;
                }
                int front_offset = (!on_plane && pi->obj_id == pj->obj_id && pi->tex_id >= 0 &&
                                    pi->double_sided == 0 && pj->double_sided == 0 && ndot > 0.98f &&
                                    smin > 0.0f && smax <= 72.0f && (smax - smin) <= 4.0f);
                if (!on_plane && !front_offset) continue;

                float b2[8][2];
                for (int k = 0; k < pj->nv; k++) {
                    b2[k][0] = (float)pj->v[k][ax0];
                    b2[k][1] = (float)pj->v[k][ax1];
                }
                float area_j = poly2d_area(b2, pj->nv);

                int matched = 0;
                uint8_t cand = 0;
                if (area_i < area_j * 0.95f && poly2d_contained_in(a2, pi->nv, b2, pj->nv, 8.0f)) {
                    matched = 1;
                    cand = (uint8_t)(pj->decal_layer + 1);
                }
                int overlap = 0;
                if (!matched && on_plane && ((area_i < area_j * 0.95f) || (pi->obj_id == pj->obj_id && j < i && area_i <= area_j * 1.05f))) {
                    overlap = polys2d_overlap(a2, pi->nv, b2, pj->nv, 1.5f);
                }
                if (!matched && overlap && area_i < area_j * 0.95f) {
                    for (int k = 0; k < pi->nv; k++) {
                        if (vert_covered & (1u << k)) continue;
                        float pt[1][2] = { { a2[k][0], a2[k][1] } };
                        if (poly2d_contained_in(pt, 1, b2, pj->nv, 8.0f)) {
                            vert_covered |= (uint8_t)(1u << k);
                            if (first_host < 0) first_host = (int16_t)j;
                            if (pj->decal_layer > union_max_layer) union_max_layer = pj->decal_layer;
                        }
                    }
                    if (!cen_covered && poly2d_contained_in(cen, 1, b2, pj->nv, 8.0f))
                        cen_covered = 1;
                    if (vert_covered == (uint8_t)((1u << pi->nv) - 1u) && cen_covered && first_host >= 0) {
                        matched = 1;
                        cand = (uint8_t)(union_max_layer + 1);
                    }
                }
                if (!matched && overlap && pi->obj_id == pj->obj_id && j < i && area_i <= area_j * 1.05f) {
                    if (!(area_j < area_i * 0.95f && poly2d_contained_in(b2, pj->nv, a2, pi->nv, 8.0f))) {
                        matched = 1;
                        cand = (uint8_t)(pj->decal_layer + 1);
                    }
                }
                if (matched) {
                    if (cand > 3) cand = 3;
                    if (cand > pi->decal_layer) {
                        pi->decal_layer = cand;
                        pi->is_front_offset = (uint8_t)(front_offset != 0);
                        int16_t h = (pj->decal_layer == 0) ? (int16_t)j : pj->host_idx;
                        if (h < 0) h = (first_host >= 0) ? first_host : (int16_t)j;
                        pi->host_idx = h;
                        best_host_j = (int32_t)j;
                        best_ndot = ndot;
                        if (meta) {
                            meta[i].best_j = best_host_j;
                            meta[i].best_ndot = best_ndot;
                        }
                        changed = 1;
                    }
                }
            }
            if (pi->decal_layer > 0) {
                int flipped = 0;
                if (pi->double_sided == 0) {
                    /* Single-sided normal is already verified outward by fx_face_bake_get_facing. */
                } else if (best_host_j >= 0 && polys[best_host_j].double_sided == 0) {
                    if (best_ndot < 0.0f) {
                        pi->n[0] = polys[best_host_j].n[0];
                        pi->n[1] = polys[best_host_j].n[1];
                        pi->n[2] = polys[best_host_j].n[2];
                        flipped = 1;
                    }
                } else if (fabsf(pi->n[1]) > 0.5f) {
                    if (pi->n[1] > 0.0f) {
                        pi->n[0] = -pi->n[0];
                        pi->n[1] = -pi->n[1];
                        pi->n[2] = -pi->n[2];
                        flipped = 1;
                    }
                } else if (best_host_j >= 0 && best_ndot < 0.0f) {
                    pi->n[0] = polys[best_host_j].n[0];
                    pi->n[1] = polys[best_host_j].n[1];
                    pi->n[2] = polys[best_host_j].n[2];
                    flipped = 1;
                }
                if (flipped) {
                    recompute_poly_d(pi);
                    if (meta)
                        meta[i].best_ndot = 1.0f;
                }
            }
        }
        if (!changed)
            break;
    }

    /* Resolve every decal's host_idx to its root layer-0 host polygon for chunk grouping. */
    for (uint32_t i = 0; i < count; i++) {
        if (polys[i].decal_layer == 0 || polys[i].host_idx < 0)
            continue;
        int16_t h = polys[i].host_idx;
        for (int step = 0; step < 4; step++) {
            if (h < 0 || (uint32_t)h >= count) break;
            if (polys[h].decal_layer == 0 || polys[h].host_idx < 0) break;
            h = polys[h].host_idx;
        }
        polys[i].host_idx = h;
    }
    /* Project strictly coplanar decals onto their root host plane so SOM_ZMODE_DECAL matches within <=1 Z-tick. */
    for (uint32_t i = 0; i < count; i++) {
        BakePoly *pi = &polys[i];
        if (pi->decal_layer == 0 || pi->is_front_offset || pi->host_idx < 0 || (uint32_t)pi->host_idx >= count)
            continue;
        const BakePoly *ph = &polys[pi->host_idx];
        int moved = 0;
        for (int k = 0; k < pi->nv; k++) {
            float sd = ph->n[0] * (float)pi->v[k][0] + ph->n[1] * (float)pi->v[k][1] + ph->n[2] * (float)pi->v[k][2] - ph->d;
            if (fabsf(sd) > 0.5f && fabsf(sd) <= 6.5f) {
                pi->v[k][0] = clamp_s16_bake((float)pi->v[k][0] - sd * ph->n[0]);
                pi->v[k][1] = clamp_s16_bake((float)pi->v[k][1] - sd * ph->n[1]);
                pi->v[k][2] = clamp_s16_bake((float)pi->v[k][2] - sd * ph->n[2]);
                moved = 1;
            }
        }
        if (moved) {
            int16_t mn[3] = { pi->v[0][0], pi->v[0][1], pi->v[0][2] };
            int16_t mx[3] = { pi->v[0][0], pi->v[0][1], pi->v[0][2] };
            for (int k = 1; k < pi->nv; k++) {
                for (int m = 0; m < 3; m++) {
                    if (pi->v[k][m] < mn[m]) mn[m] = pi->v[k][m];
                    if (pi->v[k][m] > mx[m]) mx[m] = pi->v[k][m];
                }
            }
            for (int m = 0; m < 3; m++) { pi->bmin[m] = mn[m]; pi->bmax[m] = mx[m]; }
            recompute_poly_d(pi);
        }
    }
    free(meta);
}

static void emit_batch_dpl_nosync(const T3DVertPacked *verts, uint32_t v_start, uint32_t v_count)
{
    uint32_t done = 0;
    while (done < v_count) {
        uint32_t batch = v_count - done;
        if (batch > BAKE_BATCH_VERTS) batch = BAKE_BATCH_VERTS;
        t3d_vert_load(&verts[(v_start + done) >> 1], 0, batch);
        t3d_tri_draw_unindexed(0, batch / 3u);
        done += batch;
    }
}

static void emit_batch_dpl(const T3DVertPacked *verts, uint32_t v_start, uint32_t v_count)
{
    emit_batch_dpl_nosync(verts, v_start, v_count);
    t3d_tri_sync();
}

#define BAKE_SUB_MAX_EDGE   4096.0f
#define BAKE_SUB_MAX_EDGE2  ((int64_t)4096 * 4096)
#define BAKE_SUB_MAX_DEPTH  2

static int64_t bake_edge_d2(const int32_t a[3], const int32_t b[3])
{
    int64_t dx = (int64_t)b[0] - (int64_t)a[0];
    int64_t dy = (int64_t)b[1] - (int64_t)a[1];
    int64_t dz = (int64_t)b[2] - (int64_t)a[2];
    return dx * dx + dy * dy + dz * dz;
}

/* Symmetric integer midpoint rounding so shared welded edges produce identical vertices. */
static void bake_canon_mid(const int32_t a[3], const int32_t b[3], int32_t om[3])
{
    for (int k = 0; k < 3; k++) {
        int32_t s = a[k] + b[k];
        om[k] = (s >= 0) ? (s >> 1) : -((-s) >> 1);
    }
}

static int bake_sub_split(const int32_t p[3][3], const float st[3][2],
                          int32_t out_p[4][3][3], float out_st[4][3][2])
{
    int sp[3];
    int cnt = 0;
    for (int e = 0; e < 3; e++) {
        sp[e] = (bake_edge_d2(p[e], p[(e + 1) % 3]) > BAKE_SUB_MAX_EDGE2) ? 1 : 0;
        cnt += sp[e];
    }
    if (cnt == 0)
        return 0;

    if (cnt == 1) {
        int u = sp[0] ? 0 : (sp[1] ? 1 : 2);
        int a = u, b = (u + 1) % 3, c = (u + 2) % 3;
        int32_t mab[3];
        bake_canon_mid(p[a], p[b], mab);
        for (int k = 0; k < 3; k++) {
            out_p[0][0][k] = p[a][k]; out_p[0][1][k] = mab[k]; out_p[0][2][k] = p[c][k];
            out_p[1][0][k] = mab[k];  out_p[1][1][k] = p[b][k]; out_p[1][2][k] = p[c][k];
        }
        if (st && out_st) {
            float muv[2] = { 0.5f * (st[a][0] + st[b][0]), 0.5f * (st[a][1] + st[b][1]) };
            for (int k = 0; k < 2; k++) {
                out_st[0][0][k] = st[a][k]; out_st[0][1][k] = muv[k]; out_st[0][2][k] = st[c][k];
                out_st[1][0][k] = muv[k];   out_st[1][1][k] = st[b][k]; out_st[1][2][k] = st[c][k];
            }
        }
        return 2;
    }

    if (cnt == 2) {
        int u = !sp[0] ? 0 : (!sp[1] ? 1 : 2);
        int a = u, b = (u + 1) % 3, c = (u + 2) % 3;
        int32_t mbc[3], mca[3];
        bake_canon_mid(p[b], p[c], mbc);
        bake_canon_mid(p[c], p[a], mca);
        int diag_a_mbc = (bake_edge_d2(p[a], mbc) <= bake_edge_d2(p[b], mca));
        for (int k = 0; k < 3; k++) {
            out_p[0][0][k] = mca[k]; out_p[0][1][k] = mbc[k]; out_p[0][2][k] = p[c][k];
            if (diag_a_mbc) {
                out_p[1][0][k] = p[a][k]; out_p[1][1][k] = p[b][k]; out_p[1][2][k] = mbc[k];
                out_p[2][0][k] = p[a][k]; out_p[2][1][k] = mbc[k];  out_p[2][2][k] = mca[k];
            } else {
                out_p[1][0][k] = p[a][k]; out_p[1][1][k] = p[b][k]; out_p[1][2][k] = mca[k];
                out_p[2][0][k] = p[b][k]; out_p[2][1][k] = mbc[k];  out_p[2][2][k] = mca[k];
            }
        }
        if (st && out_st) {
            float uv_bc[2] = { 0.5f * (st[b][0] + st[c][0]), 0.5f * (st[b][1] + st[c][1]) };
            float uv_ca[2] = { 0.5f * (st[c][0] + st[a][0]), 0.5f * (st[c][1] + st[a][1]) };
            for (int k = 0; k < 2; k++) {
                out_st[0][0][k] = uv_ca[k]; out_st[0][1][k] = uv_bc[k]; out_st[0][2][k] = st[c][k];
                if (diag_a_mbc) {
                    out_st[1][0][k] = st[a][k]; out_st[1][1][k] = st[b][k];  out_st[1][2][k] = uv_bc[k];
                    out_st[2][0][k] = st[a][k]; out_st[2][1][k] = uv_bc[k]; out_st[2][2][k] = uv_ca[k];
                } else {
                    out_st[1][0][k] = st[a][k]; out_st[1][1][k] = st[b][k];  out_st[1][2][k] = uv_ca[k];
                    out_st[2][0][k] = st[b][k]; out_st[2][1][k] = uv_bc[k]; out_st[2][2][k] = uv_ca[k];
                }
            }
        }
        return 3;
    }

    int32_t m01[3], m12[3], m20[3];
    bake_canon_mid(p[0], p[1], m01);
    bake_canon_mid(p[1], p[2], m12);
    bake_canon_mid(p[2], p[0], m20);
    for (int k = 0; k < 3; k++) {
        out_p[0][0][k] = p[0][k]; out_p[0][1][k] = m01[k]; out_p[0][2][k] = m20[k];
        out_p[1][0][k] = m01[k];  out_p[1][1][k] = p[1][k]; out_p[1][2][k] = m12[k];
        out_p[2][0][k] = m20[k];  out_p[2][1][k] = m12[k];  out_p[2][2][k] = p[2][k];
        out_p[3][0][k] = m01[k];  out_p[3][1][k] = m12[k];  out_p[3][2][k] = m20[k];
    }
    if (st && out_st) {
        float uv01[2] = { 0.5f * (st[0][0] + st[1][0]), 0.5f * (st[0][1] + st[1][1]) };
        float uv12[2] = { 0.5f * (st[1][0] + st[2][0]), 0.5f * (st[1][1] + st[2][1]) };
        float uv20[2] = { 0.5f * (st[2][0] + st[0][0]), 0.5f * (st[2][1] + st[0][1]) };
        for (int k = 0; k < 2; k++) {
            out_st[0][0][k] = st[0][k]; out_st[0][1][k] = uv01[k]; out_st[0][2][k] = uv20[k];
            out_st[1][0][k] = uv01[k];  out_st[1][1][k] = st[1][k]; out_st[1][2][k] = uv12[k];
            out_st[2][0][k] = uv20[k];  out_st[2][1][k] = uv12[k];  out_st[2][2][k] = st[2][k];
            out_st[3][0][k] = uv01[k];  out_st[3][1][k] = uv12[k];  out_st[3][2][k] = uv20[k];
        }
    }
    return 4;
}

static uint32_t bake_sub_count(const int32_t p[3][3], int depth)
{
    if (depth >= BAKE_SUB_MAX_DEPTH)
        return 1u;
    int32_t cp[4][3][3];
    int nc = bake_sub_split(p, NULL, cp, NULL);
    if (nc == 0)
        return 1u;
    uint32_t sum = 0;
    for (int i = 0; i < nc; i++)
        sum += bake_sub_count(cp[i], depth + 1);
    return sum;
}

static void bake_sub_emit(T3DVertPacked *verts, uint8_t *pal_idx_arr,
                          uint32_t *vcur_p, uint32_t alloc_verts,
                          uint32_t rgba, uint8_t pal_idx,
                          int32_t icx, int32_t icy, int32_t icz,
                          const int32_t p[3][3], const float st[3][2], int depth)
{
    if (depth < BAKE_SUB_MAX_DEPTH) {
        int32_t cp[4][3][3];
        float cst[4][3][2];
        int nc = bake_sub_split(p, st, cp, cst);
        if (nc > 0) {
            for (int i = 0; i < nc; i++)
                bake_sub_emit(verts, pal_idx_arr, vcur_p, alloc_verts, rgba, pal_idx, icx, icy, icz, cp[i], cst[i], depth + 1);
            return;
        }
    }
    uint32_t vc = *vcur_p;
    if (vc + 3u > alloc_verts)
        return;
    for (int k = 0; k < 3; k++) {
        int32_t dlx = p[k][0] - icx;
        int32_t dly = p[k][1] - icy;
        int32_t dlz = p[k][2] - icz;
        int16_t lx = (int16_t)(dlx < -32767 ? -32767 : (dlx > 32767 ? 32767 : dlx));
        int16_t ly = (int16_t)(dly < -32767 ? -32767 : (dly > 32767 ? 32767 : dly));
        int16_t lz = (int16_t)(dlz < -32767 ? -32767 : (dlz > 32767 ? 32767 : dlz));
        int16_t su = pal_idx ? 0 : (int16_t)roundf(st[k][0]);
        int16_t sv = pal_idx ? 0 : (int16_t)roundf(st[k][1]);
        T3DVertPacked *vp = &verts[vc >> 1];
        if ((vc & 1u) == 0) {
            vp->posA[0] = lx; vp->posA[1] = ly; vp->posA[2] = lz;
            vp->rgbaA = rgba;
            vp->stA[0] = su; vp->stA[1] = sv;
        } else {
            vp->posB[0] = lx; vp->posB[1] = ly; vp->posB[2] = lz;
            vp->rgbaB = rgba;
            vp->stB[0] = su; vp->stB[1] = sv;
        }
        pal_idx_arr[vc] = pal_idx;
        vc++;
    }
    *vcur_p = vc;
}

static int compile_mesh_dpls(const T3DVertPacked *verts, const ChunkRun *runs, uint32_t nruns,
                             rspq_block_t **out_shade_opaque, rspq_block_t **out_shade_decal,
                             ChunkRun **out_tex_runs, uint16_t *out_num_to, uint16_t *out_num_td)
{
    *out_shade_opaque = NULL;
    *out_shade_decal = NULL;
    *out_tex_runs = NULL;
    *out_num_to = 0;
    *out_num_td = 0;

    int has_so = 0, has_sd = 0;
    uint16_t cnt_to = 0, cnt_td = 0;
    for (uint32_t r = 0; r < nruns; r++) {
        int is_op = (runs[r].decal_layer == 0 || runs[r].is_front_offset);
        int is_tx = (runs[r].tex_id >= 0);
        if (is_op) {
            if (is_tx) cnt_to++; else has_so = 1;
        } else {
            if (is_tx) cnt_td++; else has_sd = 1;
        }
    }

    if (has_so) {
        rspq_block_begin();
        int16_t cur_off = 0;
        int cur_ds = -1;
        for (uint32_t r = 0; r < nruns; r++) {
            const ChunkRun *rn = &runs[r];
            if ((rn->decal_layer > 0 && !rn->is_front_offset) || rn->tex_id >= 0)
                continue;
            int16_t want_off = rn->is_front_offset ? -64 : 0;
            if (cur_off != want_off) {
                t3d_state_set_depth_offset(want_off);
                cur_off = want_off;
            }
            if (cur_ds != rn->double_sided) {
                enum T3DDrawFlags fl = T3D_FLAG_DEPTH | T3D_FLAG_SHADED;
                if (!rn->double_sided) fl |= T3D_FLAG_CULL_BACK;
                t3d_state_set_drawflags(fl);
                cur_ds = rn->double_sided;
            }
            emit_batch_dpl_nosync(verts, rn->v_start, rn->v_count);
        }
        t3d_tri_sync();
        if (cur_off != 0)
            t3d_state_set_depth_offset(0);
        *out_shade_opaque = rspq_block_end();
        if (!*out_shade_opaque)
            return 0;
    }

    if (has_sd) {
        rspq_block_begin();
        int cur_ds = -1;
        for (uint32_t r = 0; r < nruns; r++) {
            const ChunkRun *rn = &runs[r];
            if (rn->decal_layer == 0 || rn->is_front_offset || rn->tex_id >= 0)
                continue;
            if (cur_ds != rn->double_sided) {
                enum T3DDrawFlags fl = T3D_FLAG_DEPTH | T3D_FLAG_SHADED;
                if (!rn->double_sided) fl |= T3D_FLAG_CULL_BACK;
                t3d_state_set_drawflags(fl);
                cur_ds = rn->double_sided;
            }
            emit_batch_dpl_nosync(verts, rn->v_start, rn->v_count);
        }
        t3d_tri_sync();
        *out_shade_decal = rspq_block_end();
        if (!*out_shade_decal) {
            if (*out_shade_opaque) { rspq_block_free(*out_shade_opaque); *out_shade_opaque = NULL; }
            return 0;
        }
    }

    uint32_t total_tex = (uint32_t)cnt_to + (uint32_t)cnt_td;
    if (total_tex > 0) {
        ChunkRun *tr = malloc(total_tex * sizeof(ChunkRun));
        if (!tr) {
            if (*out_shade_opaque) { rspq_block_free(*out_shade_opaque); *out_shade_opaque = NULL; }
            if (*out_shade_decal)  { rspq_block_free(*out_shade_decal);  *out_shade_decal  = NULL; }
            return 0;
        }
        uint16_t wi = 0;
        for (uint32_t r = 0; r < nruns; r++) {
            const ChunkRun *rn = &runs[r];
            if ((rn->decal_layer == 0 || rn->is_front_offset) && rn->tex_id >= 0)
                tr[wi++] = *rn;
        }
        for (uint32_t r = 0; r < nruns; r++) {
            const ChunkRun *rn = &runs[r];
            if (rn->decal_layer > 0 && !rn->is_front_offset && rn->tex_id >= 0)
                tr[wi++] = *rn;
        }
        *out_tex_runs = tr;
        *out_num_to = cnt_to;
        *out_num_td = cnt_td;
    }
    return 1;
}

static int pack_polys_to_mesh(const BakePoly *polys, uint32_t poly_count, int chunk_filter,
                              ChunkRun *runs, uint32_t runs_cap, uint32_t rsp_guard_bytes,
                              T3DVertPacked **out_verts, uint8_t **out_pal_idx,
                              uint32_t *out_vcount, uint32_t *out_pcount,
                              uint32_t out_pal_mask[8],
                              rspq_block_t **out_shade_opaque, rspq_block_t **out_shade_decal,
                              ChunkRun **out_tex_runs, uint16_t *out_num_to, uint16_t *out_num_td)
{
    uint32_t tri_total = 0;
    uint32_t poly_in_mesh = 0;
    for (uint32_t i = 0; i < poly_count; i++) {
        if (chunk_filter >= 0 && polys[i].chunk_idx != (uint8_t)chunk_filter)
            continue;
        poly_in_mesh++;
        for (int t = 1; t + 1 < polys[i].nv; t++) {
            int idx3[3] = { 0, t, t + 1 };
            int32_t tp[3][3];
            for (int k = 0; k < 3; k++) {
                int vi = idx3[k];
                tp[k][0] = (int32_t)polys[i].v[vi][0];
                tp[k][1] = (int32_t)polys[i].v[vi][1];
                tp[k][2] = (int32_t)polys[i].v[vi][2];
            }
            tri_total += bake_sub_count(tp, 0);
        }
    }
    if (tri_total == 0)
        return 0;

    int own_runs = 0;
    if (!runs) {
        runs_cap = 5u * 2u * (g_num_tex + 1u);
        runs = malloc(runs_cap * sizeof(ChunkRun));
        if (!runs) return 0;
        own_runs = 1;
    }

    uint32_t max_runs = 10u + 10u * (g_num_tex + 1u);
    uint32_t pad_runs = poly_in_mesh < max_runs ? poly_in_mesh : max_runs;
    uint32_t alloc_verts = tri_total * 3u + pad_runs + 2u;
    uint32_t alloc_pairs = (alloc_verts + 1u) >> 1;

    T3DVertPacked *verts = memalign(16, alloc_pairs * sizeof(T3DVertPacked));
    uint8_t *pal_idx = malloc(alloc_pairs * 2u);
    if (!verts || !pal_idx) {
        free(verts); free(pal_idx);
        if (own_runs) free(runs);
        return 0;
    }
    memset(verts, 0, alloc_pairs * sizeof(T3DVertPacked));
    memset(pal_idx, 0, alloc_pairs * 2u);

    uint32_t nruns = 0;
    uint32_t vcur = 0;

    for (int bucket = 0; bucket <= 4; bucket++) {
        for (int tid = -1; tid < (int)g_num_tex; tid++) {
            for (int ds = 0; ds < 2; ds++) {
                if (vcur & 1u) vcur++;
                uint32_t vstart = vcur;
                for (uint32_t i = 0; i < poly_count; i++) {
                    const BakePoly *p = &polys[i];
                    if ((chunk_filter >= 0 && p->chunk_idx != (uint8_t)chunk_filter) ||
                        p->tex_id != tid || p->double_sided != ds)
                        continue;
                    int p_bkt = (p->decal_layer == 0) ? 0
                              : (p->is_front_offset ? 1 : (int)p->decal_layer + 1);
                    if (p_bkt != bucket)
                        continue;
                    uint32_t rgba = (tid < 0) ? nshvc_n64_pal_raw_rgba(p->pal_idx) : 0xFFFFFFFFu;
                    for (int t = 1; t + 1 < p->nv; t++) {
                        int idx3[3] = { 0, t, t + 1 };
                        int32_t tp[3][3];
                        float tst[3][2];
                        for (int k = 0; k < 3; k++) {
                            int vi = idx3[k];
                            tp[k][0] = (int32_t)p->v[vi][0];
                            tp[k][1] = (int32_t)p->v[vi][1];
                            tp[k][2] = (int32_t)p->v[vi][2];
                            tst[k][0] = (tid >= 0) ? (float)p->su[vi] : 0.0f;
                            tst[k][1] = (tid >= 0) ? (float)p->sv[vi] : 0.0f;
                        }
                        bake_sub_emit(verts, pal_idx, &vcur, alloc_verts, rgba,
                                      (tid < 0) ? p->pal_idx : 0, 0, 0, 0, tp, tst, 0);
                    }
                }
                if (vcur > vstart && nruns < runs_cap) {
                    runs[nruns].decal_layer = (uint8_t)(bucket <= 1 ? bucket : (bucket - 1));
                    runs[nruns].is_front_offset = (uint8_t)(bucket == 1);
                    runs[nruns].double_sided = (uint8_t)ds;
                    runs[nruns].tex_id = (int8_t)tid;
                    runs[nruns].v_start = vstart;
                    runs[nruns].v_count = vcur - vstart;
                    nruns++;
                }
            }
        }
    }

    uint32_t pcount = (vcur + 1u) >> 1;
    memset(out_pal_mask, 0, 8u * sizeof(uint32_t));
    for (uint32_t vi = 0; vi < vcur; vi++) {
        uint8_t pi = pal_idx[vi];
        if (pi) out_pal_mask[pi >> 5] |= (1u << (pi & 31));
    }
    data_cache_hit_writeback(verts, pcount * sizeof(T3DVertPacked));

    if (rsp_guard_bytes > 0u) {
        void *rsp_guard = malloc(rsp_guard_bytes);
        if (!rsp_guard) {
            free(verts);
            free(pal_idx);
            if (own_runs) free(runs);
            return 0;
        }
        free(rsp_guard);
    }

    if (!compile_mesh_dpls(verts, runs, nruns, out_shade_opaque, out_shade_decal,
                           out_tex_runs, out_num_to, out_num_td)) {
        free(verts);
        free(pal_idx);
        if (own_runs) free(runs);
        return 0;
    }
    if (own_runs) free(runs);

    *out_verts = verts;
    *out_pal_idx = pal_idx;
    *out_vcount = vcur;
    *out_pcount = pcount;
    return 1;
}

static void build_chunks_from_polys(BakePoly *polys, uint32_t poly_count)
{
    g_num_chunks = 0;
    if (poly_count == 0) return;

    for (uint32_t i = 0; i < poly_count; i++) {
        if (polys[i].decal_layer > 0 && polys[i].host_idx >= 0)
            continue;
        float mx = 0.5f * ((float)polys[i].bmin[0] + (float)polys[i].bmax[0]);
        float mz = 0.5f * ((float)polys[i].bmin[2] + (float)polys[i].bmax[2]);
        int32_t gx = (int32_t)floorf(mx / BAKE_CHUNK_SIZE);
        int32_t gz = (int32_t)floorf(mz / BAKE_CHUNK_SIZE);
        int found = -1;
        for (uint32_t c = 0; c < g_num_chunks; c++) {
            if (g_chunks[c].gx == gx && g_chunks[c].gz == gz) {
                found = (int)c;
                break;
            }
        }
        if (found < 0) {
            if (g_num_chunks < MAX_BAKE_CHUNKS) {
                found = (int)g_num_chunks++;
                memset(&g_chunks[found], 0, sizeof(BakeChunk));
                g_chunks[found].gx = gx;
                g_chunks[found].gz = gz;
            } else {
                found = (int)(g_num_chunks - 1);
            }
        }
        polys[i].chunk_idx = (uint8_t)found;
    }
    /* Keep every decal in the exact same chunk (and T3DMat4FP) as its opaque host
     * so the host always writes the Z-buffer first with bit-identical transforms. */
    for (uint32_t i = 0; i < poly_count; i++) {
        if (polys[i].decal_layer > 0 && polys[i].host_idx >= 0 && (uint32_t)polys[i].host_idx < poly_count) {
            polys[i].chunk_idx = polys[polys[i].host_idx].chunk_idx;
        }
    }

    uint32_t runs_cap = 5u * 2u * (g_num_tex + 1u);
    ChunkRun *runs = malloc(runs_cap * sizeof(ChunkRun));
    if (!runs) {
        memset(g_baked_slots, 0, sizeof g_baked_slots);
        g_baked_slot_count = 0;
        g_num_chunks = 0;
        return;
    }

    if (!g_baked_world_mat) {
        g_baked_world_mat = malloc_uncached(sizeof(T3DMat4FP));
        if (!g_baked_world_mat) {
            memset(g_baked_slots, 0, sizeof g_baked_slots);
            g_baked_slot_count = 0;
            g_num_chunks = 0;
            free(runs);
            return;
        }
    }
    T3DMat4 wm = {{
        { N64_RSP_WORLD_SCALE, 0.0f, 0.0f, 0.0f },
        { 0.0f, N64_RSP_WORLD_SCALE, 0.0f, 0.0f },
        { 0.0f, 0.0f, N64_RSP_WORLD_SCALE, 0.0f },
        { 0.0f, 0.0f, 0.0f, 1.0f }
    }};
    t3d_mat4_to_fixed(g_baked_world_mat, &wm);

    for (uint32_t ci = 0; ci < g_num_chunks; ci++) {
        BakeChunk *ch = &g_chunks[ci];
        float bmin[3] = {  1e30f,  1e30f,  1e30f };
        float bmax[3] = { -1e30f, -1e30f, -1e30f };
        uint32_t tri_total = 0;
        uint32_t poly_in_chunk = 0;
        for (uint32_t i = 0; i < poly_count; i++) {
            if (polys[i].chunk_idx != ci) continue;
            poly_in_chunk++;
            for (int t = 1; t + 1 < polys[i].nv; t++) {
                int idx3[3] = { 0, t, t + 1 };
                int32_t tp[3][3];
                for (int k = 0; k < 3; k++) {
                    int vi = idx3[k];
                    tp[k][0] = (int32_t)polys[i].v[vi][0];
                    tp[k][1] = (int32_t)polys[i].v[vi][1];
                    tp[k][2] = (int32_t)polys[i].v[vi][2];
                }
                tri_total += bake_sub_count(tp, 0);
            }
            for (int k = 0; k < 3; k++) {
                if ((float)polys[i].bmin[k] < bmin[k]) bmin[k] = (float)polys[i].bmin[k];
                if ((float)polys[i].bmax[k] > bmax[k]) bmax[k] = (float)polys[i].bmax[k];
            }
        }
        if (tri_total == 0) continue;

        /* Use shared world origin (0,0,0) for every chunk since BakePoly vertices already fit int16_t:
         * guarantees bit-identical RSP transforms across adjacent chunk boundaries (zero inter-chunk seams!). */
        ch->cx = 0.0f;
        ch->cy = 0.0f;
        ch->cz = 0.0f;
        ch->aabb_min = (T3DVec3){{ (bmin[0] - 256.0f) * N64_RSP_WORLD_SCALE, (bmin[1] - 256.0f) * N64_RSP_WORLD_SCALE, (bmin[2] - 256.0f) * N64_RSP_WORLD_SCALE }};
        ch->aabb_max = (T3DVec3){{ (bmax[0] + 256.0f) * N64_RSP_WORLD_SCALE, (bmax[1] + 256.0f) * N64_RSP_WORLD_SCALE, (bmax[2] + 256.0f) * N64_RSP_WORLD_SCALE }};

        (void)poly_in_chunk;
        int pack_ok = pack_polys_to_mesh(polys, poly_count, (int)ci, runs, runs_cap,
                                         n64_cfg_is_480i() ? 24576u : 16384u,
                                         &ch->verts, &ch->pal_idx, &ch->vert_count, &ch->pair_count,
                                         ch->pal_mask, &ch->dpl_shade_opaque, &ch->dpl_shade_decal,
                                         &ch->tex_runs, &ch->num_tex_opaque, &ch->num_tex_decal);
        if (!pack_ok) {
            /* Guarantee zero silent drops: un-bake every object that contributed to this chunk
             * so CPU draw_list.c renders it cleanly instead of vanishing! */
            for (uint32_t i = 0; i < poly_count; i++) {
                if (polys[i].chunk_idx == (uint8_t)ci && polys[i].obj_id < OBJECT_COUNT)
                    g_baked_slots[polys[i].obj_id] = 0;
            }
            memset(ch, 0, sizeof(*ch));
        }
    }
    free(runs);
    uint32_t kept_slots = 0;
    for (uint32_t si = 0; si < g_baked_slot_count; si++) {
        uint16_t sl = g_baked_slot_list[si];
        if (g_baked_slots[sl])
            g_baked_slot_list[kept_slots++] = sl;
    }
    g_baked_slot_count = kept_slots;
}

void fx_bake_free(void)
{
    int any_tree_var = 0;
    for (int i = 0; i < MAX_TREE_VARIANTS; i++) {
        if (g_tree_var[i].inited || g_tree_var[i].dpl[0] || g_tree_var[i].dpl[1] || g_tree_var[i].dpl[2]) {
            any_tree_var = 1;
            break;
        }
    }
    if (g_num_chunks > 0 || g_num_tex > 0 || g_num_inst_models > 0 || any_tree_var)
        rspq_wait();

    for (int i = 0; i < MAX_TREE_VARIANTS; i++) {
        for (int b = 0; b < 3; b++) {
            if (g_tree_var[i].dpl[b]) rspq_block_free(g_tree_var[i].dpl[b]);
            free(g_tree_var[i].verts[b]);
        }
    }
    memset(g_tree_var, 0, sizeof g_tree_var);
    memset(g_tree_geom, 0, sizeof g_tree_geom);
    g_num_trees = 0;

    for (uint32_t i = 0; i < g_num_chunks; i++) {
        if (g_chunks[i].dpl_shade_opaque) rspq_block_free(g_chunks[i].dpl_shade_opaque);
        if (g_chunks[i].dpl_shade_decal)  rspq_block_free(g_chunks[i].dpl_shade_decal);
        free(g_chunks[i].tex_runs);
        free(g_chunks[i].verts);
        free(g_chunks[i].pal_idx);
    }
    memset(g_chunks, 0, sizeof g_chunks);
    g_num_chunks = 0;
    g_num_lines = 0;
    if (g_baked_world_mat) {
        free_uncached(g_baked_world_mat);
        g_baked_world_mat = NULL;
    }

    for (uint32_t i = 0; i < g_num_inst_models; i++) {
        if (g_inst_models[i].dpl_shade_opaque) rspq_block_free(g_inst_models[i].dpl_shade_opaque);
        if (g_inst_models[i].dpl_shade_decal)  rspq_block_free(g_inst_models[i].dpl_shade_decal);
        free(g_inst_models[i].tex_runs);
        free(g_inst_models[i].verts);
        free(g_inst_models[i].pal_idx);
    }
    memset(g_inst_models, 0, sizeof g_inst_models);
    g_num_inst_models = 0;
    g_num_inst_draws = 0;
    g_inst_builds_this_frame = 0;

    for (uint32_t i = 0; i < g_num_tex; i++) {
        free(g_tex[i].pixels);
    }
    memset(g_tex, 0, sizeof g_tex);
    g_num_tex = 0;

    memset(g_baked_slots, 0, sizeof g_baked_slots);
    g_baked_slot_count = 0;
    g_baked_course = -1;
    g_baked_attempted_course = -1;
    g_baked_active = 0;
    memset(g_baked_used_pal_mask, 0, sizeof g_baked_used_pal_mask);
    g_num_frame_views = 0;
    g_water_active = 0;
    g_num_wheels = 0;
    g_num_fp_models = 0;
    g_bk_rfl = g_bk_rtn = g_bk_rfp = g_bk_rdy = g_bk_rov = 0;
}

int fx_bake_is_frame_pick_model(uint16_t shape)
{
    for (uint32_t i = 0; i < g_num_fp_models; i++) {
        if (g_fp_models[i] == shape)
            return 1;
    }
    return 0;
}

void fx_bake_course(int course, int has_water, float water_y)
{
    if (g_baked_attempted_course == course)
        return;

    fx_bake_free();
    {
        extern void nshvc_n64_release_transient_ram(void);
        extern void nshvc_rsp_release_mesh_bufs(void);
        nshvc_n64_release_transient_ram();
        nshvc_rsp_release_mesh_bufs();
    }
    g_baked_attempted_course = course;

    static const uint32_t k_init_caps[] = { 2560u, 2048u, 1536u, 1024u, 512u };
    uint32_t init_cap = 0;
    BakePoly *polys = NULL;
    for (size_t ci = 0; ci < sizeof(k_init_caps) / sizeof(k_init_caps[0]); ci++) {
        polys = malloc(k_init_caps[ci] * sizeof(BakePoly));
        if (polys) {
            init_cap = k_init_caps[ci];
            break;
        }
    }
    if (!polys)
        return;

    FxState saved_fxs = fxs;
    memcpy(s_inst_kept, fx_ram, 0x2500);

    fx_draw_hold(1);
    for (int i = 0; i < 6; i++)
        fx_ram[0x00DE + i] = 0;
    for (int i = 0; i < 9; i++) {
        uint16_t v = (i % 4 == 0) ? 0x7FFF : 0;
        fx_ram[0x00E4 + 2 * i] = (uint8_t)v;
        fx_ram[0x00E4 + 2 * i + 1] = (uint8_t)(v >> 8);
    }

    BakeGather bg;
    memset(&bg, 0, sizeof bg);
    bg.polys = polys;
    bg.cap = init_cap;
    bg.has_water = has_water;
    bg.water_y = water_y;

    fx_face_bake_set(bake_face_cb, &bg, BAKE_AHEAD);

    uint16_t stack_top = 0x0240;
    ObjRef ref = objects.used_head;
    unsigned guard = 0;
    while (ref && guard++ < OBJECT_COUNT) {
        Object *o = obj_at(ref);
        ref = o->next;
        unsigned slot = obj_slot(o);
        ObjectHandler h = object_handler_of(o->handler_bank, o->handler);

        if (!is_strictly_static_handler(h))
            continue;
        if (o->draw_flags & 0xEC) {
            g_bk_rfl++;
            continue;
        }
        if (o->model == model_word(MODEL_NONE) || !model_word_in_cartridge(o->model))
            continue;
        if (fx_ground_is_tunnel_shape(o->model)) {
            g_bk_rtn++;
            continue;
        }

        uint8_t rec[0x1E];
        memset(rec, 0, sizeof rec);
        put16_le(rec, 0x08, o->model);
        rec[0x04] = o->pitch;
        rec[0x05] = o->heading;
        rec[0x06] = o->roll;
        rec[0x07] = o->draw_flags;
        rec[0x19] = (uint8_t)(((o->shown_frame & 0x80) ? o->shown_frame : 0) & 0x7F);
        rec[0x1A] = (uint8_t)(((o->sprite_turn[0] & 0x80) ? o->sprite_turn[0] : 0) & 0x7F);
        rec[0x1B] = o->material;
        rec[0x1C] = o->size;
        rec[0x1D] = o->texture_v;
        put16_le(rec, 0x16, o->anim);
        ObjectRecordLook(o, rec, 1);

        uint8_t colour_static = 0;
        switch (h) {
        case H_COLOUR_2: colour_static = 2; break;
        case H_COLOUR_3: colour_static = 3; break;
        case H_COLOUR_4: colour_static = 4; break;
        case H_COLOUR_5: colour_static = 5; break;
        case H_COLOUR_6: colour_static = 6; break;
        case H_COLOUR_7: colour_static = 7; break;
        default: break;
        }
        if (colour_static)
            rec[0x1A] = colour_static;

        int frame_fixed = ((o->shown_frame & 0x80) != 0) || (h == H_FLAGS_RECORD_FRAME);
        int mat_fixed = ((o->sprite_turn[0] & 0x80) != 0) || (colour_static != 0);

        memcpy(&fx_ram[0x0AAA], rec, 0x1E);
        fx_ram[0x0AAA] = fx_ram[0x0AAB] = 0;
        fx_ram[0x0AAA + 0x12] = fx_ram[0x0AAA + 0x13] = 0;
        fx_ram[0x0AAA + 0x10] = fx_ram[0x0AAA + 0x11] = 0;
        fx_ram[0x0AAA + 0x14] = (uint8_t)((uint16_t)BAKE_AHEAD);
        fx_ram[0x0AAA + 0x15] = (uint8_t)((uint16_t)BAKE_AHEAD >> 8);
        fx_ram[GSU_DRAW_LIST] = 0xAA;
        fx_ram[GSU_DRAW_LIST + 1] = 0x0A;

        bg.cur_obj_id = (uint16_t)slot;
        bg.obj_at[0] = (float)(int16_t)o->x;
        bg.obj_at[1] = (float)(int16_t)o->y + (float)ObjectLookDy(o);
        bg.obj_at[2] = (float)(int16_t)o->z;
        bg.crossed_water = 0;
        bg.overflowed = 0;

        uint32_t prev_count = bg.count;
        uint32_t prev_lines = g_num_lines;
        fx_face_bake_clear_flags();
        stack_top = 0x0240;
        (void)FxObjectsDraw(0, &stack_top);

        int saw_fp = (!frame_fixed && fx_face_bake_saw_frame_pick()) ||
                     (!mat_fixed && fx_face_bake_saw_mat_pick());
        int saw_dyn = fx_face_bake_saw_dynamic();
        int reject = saw_dyn ||
                     saw_fp ||
                     bg.overflowed ||
                     (bg.count == prev_count && g_num_lines == prev_lines);
        if (reject) {
            if (saw_fp) g_bk_rfp++;
            else if (saw_dyn) g_bk_rdy++;
            else if (bg.overflowed) g_bk_rov++;
            if (saw_fp && o->model) {
                int seen = 0;
                for (uint32_t fi = 0; fi < g_num_fp_models; fi++) {
                    if (g_fp_models[fi] == o->model) { seen = 1; break; }
                }
                if (!seen && g_num_fp_models < 16u)
                    g_fp_models[g_num_fp_models++] = o->model;
            }
            bg.count = prev_count;
            g_num_lines = prev_lines;
            continue;
        }

        g_baked_slots[slot] = 1;
        g_baked_model[slot] = o->model;
        g_baked_pos[slot][0] = o->x;
        g_baked_pos[slot][1] = o->y;
        g_baked_pos[slot][2] = o->z;
        g_baked_slot_list[g_baked_slot_count++] = (uint16_t)slot;
    }

    fx_face_bake_set(NULL, NULL, BAKE_AHEAD);
    fx_draw_hold(0);
    memcpy(fx_ram, s_inst_kept, 0x2500);
    fxs = saved_fxs;

    if (bg.count > 0) {
        if (bg.count < bg.cap) {
            BakePoly *sh = realloc(bg.polys, bg.count * sizeof(BakePoly));
            if (sh) { bg.polys = sh; bg.cap = bg.count; }
        }
        weld_baked_vertices(bg.polys, bg.count);
        solve_coplanar_decals(bg.polys, bg.count);
        build_chunks_from_polys(bg.polys, bg.count);
    }
    free(bg.polys);

    uint32_t active_chunks = 0;
    for (uint32_t ci = 0; ci < g_num_chunks; ci++) {
        if (g_chunks[ci].dpl_shade_opaque || g_chunks[ci].dpl_shade_decal ||
            g_chunks[ci].num_tex_opaque > 0 || g_chunks[ci].num_tex_decal > 0)
            active_chunks++;
    }

    g_baked_course = course;
    g_baked_active = (active_chunks > 0);
    g_baked_pal_ver = nshvc_n64_pal_ver();
    memset(g_baked_used_pal_mask, 0, sizeof g_baked_used_pal_mask);
    for (int i = 0; i < 256; i++)
        g_baked_pal_rgba[i] = nshvc_n64_pal_raw_rgba((uint8_t)i);
    for (uint32_t ci = 0; ci < g_num_chunks; ci++) {
        const BakeChunk *ch = &g_chunks[ci];
        if (!ch->pal_idx) continue;
        for (uint32_t v = 0; v < ch->vert_count; v++) {
            uint8_t pi = ch->pal_idx[v];
            if (pi) g_baked_used_pal_mask[pi >> 5] |= (1u << (pi & 31));
        }
    }
    for (uint32_t li = 0; li < g_num_lines; li++) {
        uint8_t pi = g_lines[li].pal_idx;
        if (pi) g_baked_used_pal_mask[pi >> 5] |= (1u << (pi & 31));
    }
}

int fx_bake_is_baked(const Object *o)
{
    if (!g_baked_active || !o) return 0;
    unsigned slot = obj_slot(o);
    if (!g_baked_slots[slot]) return 0;
    if (o->model != g_baked_model[slot] ||
        o->x != g_baked_pos[slot][0] ||
        o->y != g_baked_pos[slot][1] ||
        o->z != g_baked_pos[slot][2])
        return 0;
    return 1;
}

int fx_bake_active_for_course(int course)
{
    return g_baked_active && g_baked_course == course;
}

int fx_bake_has_course(void)
{
    return g_baked_course >= 0;
}

void fx_bake_clear_frame_views(void)
{
    g_num_frame_views = 0;
}

void fx_bake_add_frame_view(const nshvc_view *v, int horizon_row,
                            int clip_x0, int clip_y0, int clip_x1, int clip_y1)
{
    if (!v || g_num_frame_views >= 2) return;
    BakeFrameView *fv = &g_frame_views[g_num_frame_views++];
    fv->view = *v;
    fv->horizon_row = horizon_row;
    fv->clip_x0 = clip_x0;
    fv->clip_y0 = clip_y0;
    fv->clip_x1 = clip_x1;
    fv->clip_y1 = clip_y1;
}

typedef struct {
    int num_frame_views;
    BakeFrameView frame_views[2];
    uint32_t num_wheels;
    float wheel_cx, wheel_cy, wheel_fx, wheel_fy;
    RspWheelInst wheels[MAX_RSP_WHEELS];
    uint32_t num_trees;
    float tree_view[3][3];
    float tree_cx, tree_cy, tree_fx, tree_fy;
    RspTreeInst trees[MAX_RSP_TREES];
} BakeFrameSnap;

_Static_assert(sizeof(BakeFrameSnap) <= 4800, "BakeFrameSnap exceeds TourHistFrame bake_snap buffer");

size_t fx_bake_snapshot_size(void)
{
    return sizeof(BakeFrameSnap);
}

void fx_bake_snapshot_get(void *out_buf)
{
    if (!out_buf) return;
    BakeFrameSnap *s = (BakeFrameSnap *)out_buf;
    s->num_frame_views = g_num_frame_views;
    if (g_num_frame_views > 0)
        memcpy(s->frame_views, g_frame_views, (size_t)g_num_frame_views * sizeof(s->frame_views[0]));
    s->num_wheels = g_num_wheels;
    s->wheel_cx = g_wheel_cx;
    s->wheel_cy = g_wheel_cy;
    s->wheel_fx = g_wheel_fx;
    s->wheel_fy = g_wheel_fy;
    if (g_num_wheels > 0)
        memcpy(s->wheels, g_wheels, (size_t)g_num_wheels * sizeof(s->wheels[0]));
    s->num_trees = g_num_trees;
    if (g_num_trees > 0) {
        memcpy(s->tree_view, g_tree_view, sizeof(s->tree_view));
        s->tree_cx = g_tree_cx;
        s->tree_cy = g_tree_cy;
        s->tree_fx = g_tree_fx;
        s->tree_fy = g_tree_fy;
        memcpy(s->trees, g_trees, (size_t)g_num_trees * sizeof(s->trees[0]));
    }
}

void fx_bake_snapshot_restore(const void *in_buf)
{
    if (!in_buf) return;
    const BakeFrameSnap *s = (const BakeFrameSnap *)in_buf;
    g_num_frame_views = s->num_frame_views;
    if (g_num_frame_views > 0)
        memcpy(g_frame_views, s->frame_views, (size_t)g_num_frame_views * sizeof(g_frame_views[0]));
    g_num_wheels = s->num_wheels;
    g_wheel_cx = s->wheel_cx;
    g_wheel_cy = s->wheel_cy;
    g_wheel_fx = s->wheel_fx;
    g_wheel_fy = s->wheel_fy;
    if (g_num_wheels > 0)
        memcpy(g_wheels, s->wheels, (size_t)g_num_wheels * sizeof(g_wheels[0]));
    g_num_trees = s->num_trees;
    if (g_num_trees > 0) {
        memcpy(g_tree_view, s->tree_view, sizeof(g_tree_view));
        g_tree_cx = s->tree_cx;
        g_tree_cy = s->tree_cy;
        g_tree_fx = s->tree_fx;
        g_tree_fy = s->tree_fy;
        memcpy(g_trees, s->trees, (size_t)g_num_trees * sizeof(g_trees[0]));
    }
}

void fx_bake_track_collision(const fx_real eye[3], const fx_real view_rows[3][3])
{
    if (!g_baked_active || g_baked_slot_count == 0)
        return;

    for (uint32_t i = 0; i < g_baked_slot_count; i++) {
        uint16_t slot = g_baked_slot_list[i];
        const Object *o = &objects.object[slot];
        if (!o->record || !fx_bake_is_baked(o) || !fx_track_record_touched(o->record))
            continue;

        fx_real rel[3] = {
            (fx_real)(int16_t)o->x - eye[0],
            (fx_real)(int16_t)o->y + (fx_real)ObjectLookDy(o) - eye[1],
            (fx_real)(int16_t)o->z - eye[2]
        };
        if (rel[0] > 8192.0 || rel[0] < -8192.0 || rel[2] > 8192.0 || rel[2] < -8192.0)
            continue;
        fx_real place[3];
        for (int j = 0; j < 3; j++)
            place[j] = rel[0] * view_rows[0][j] + rel[1] * view_rows[1][j] + rel[2] * view_rows[2][j];

        uint8_t heading = o->heading;
        ObjectHandler h = object_handler_of(o->handler_bank, o->handler);
        if (h == H_HEADING_90) heading = 0x40;
        else if (h == H_HEADING_315) heading = 0xE0;
        else if (h == H_HEADING_225) heading = 0xA0;
        else if (h == H_HEADING_45) heading = 0x20;

        fx_real om[3][3], turn[3][3];
        fx_face_rows_of_angles(o->pitch, heading, o->roll, om);
        for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++)
                turn[a][b] = om[0][a] * view_rows[0][b] + om[1][a] * view_rows[1][b] + om[2][a] * view_rows[2][b];

        fx_track_piece((uint16_t)(slot + 1), place, (const fx_real (*)[3])turn);
    }
}

static void refresh_mesh_palette_verts(T3DVertPacked *verts, const uint8_t *pal_idx,
                                       uint32_t vert_count, uint32_t pair_count,
                                       const uint32_t pal_mask[8], const uint32_t changed_mask[8],
                                       const uint32_t lut[256])
{
    if (!verts || !pal_idx || vert_count == 0)
        return;
    int overlap = 0;
    for (int w = 0; w < 8; w++) {
        if (pal_mask[w] & changed_mask[w]) { overlap = 1; break; }
    }
    if (!overlap)
        return;
    int dirty = 0;
    for (uint32_t v = 0; v < vert_count; v++) {
        uint8_t pi = pal_idx[v];
        if (!pi || !(changed_mask[pi >> 5] & (1u << (pi & 31)))) continue;
        uint32_t rgba = lut[pi];
        T3DVertPacked *vp = &verts[v >> 1];
        if ((v & 1u) == 0) {
            if (vp->rgbaA != rgba) { vp->rgbaA = rgba; dirty = 1; }
        } else {
            if (vp->rgbaB != rgba) { vp->rgbaB = rgba; dirty = 1; }
        }
    }
    if (dirty)
        data_cache_hit_writeback(verts, pair_count * sizeof(T3DVertPacked));
}

static void refresh_baked_palette_if_needed(void)
{
    uint32_t cur = nshvc_n64_pal_ver();
    if (cur == g_baked_pal_ver)
        return;
    g_baked_pal_ver = cur;

    int any_changed = 0;
    uint32_t lut[256];
    uint32_t changed_mask[8] = { 0 };
    for (int w = 0; w < 8; w++) {
        uint32_t m = g_baked_used_pal_mask[w];
        while (m) {
            int b = __builtin_ctz(m);
            m &= m - 1u;
            int idx = (w << 5) | b;
            uint32_t rgba = nshvc_n64_pal_raw_rgba((uint8_t)idx);
            lut[idx] = rgba;
            if (rgba != g_baked_pal_rgba[idx]) {
                g_baked_pal_rgba[idx] = rgba;
                changed_mask[w] |= (1u << b);
                any_changed = 1;
            }
        }
    }
    if (!any_changed)
        return;

    for (uint32_t ci = 0; ci < g_num_chunks; ci++) {
        BakeChunk *ch = &g_chunks[ci];
        refresh_mesh_palette_verts(ch->verts, ch->pal_idx, ch->vert_count, ch->pair_count,
                                   ch->pal_mask, changed_mask, lut);
    }
    for (uint32_t mi = 0; mi < g_num_inst_models; mi++) {
        RspInstModel *im = &g_inst_models[mi];
        if (im->state != 1)
            continue;
        refresh_mesh_palette_verts(im->verts, im->pal_idx, im->vert_count, im->pair_count,
                                   im->pal_mask, changed_mask, lut);
    }
}

void fx_bake_clear_water(void)
{
    g_water_active = 0;
}

void fx_bake_clear_wheels(void)
{
    g_num_wheels = 0;
}

void fx_bake_add_wheel(const float pos[3], const float view[3][3], float scale, uint8_t pal_hi,
                       float cx, float cy, float fx, float fy)
{
    if (g_num_wheels >= MAX_RSP_WHEELS) return;
    g_wheel_cx = cx; g_wheel_cy = cy; g_wheel_fx = fx; g_wheel_fy = fy;
    RspWheelInst *w = &g_wheels[g_num_wheels++];
    w->pos[0] = pos[0]; w->pos[1] = pos[1]; w->pos[2] = pos[2];
    memcpy(w->view, view, sizeof(w->view));
    w->scale = scale;
    w->pal_hi = pal_hi;
}

static void wheel_emit_tri(float x0, float y0, float z0,
                           float x1, float y1, float z1,
                           float x2, float y2, float z2, uint8_t nib)
{
    if (g_wheel_vcount + 3 > WHEEL_VERTS_CAP) return;
    const float q = 16.0f;
    float p[3][3] = { { x0, y0, z0 }, { x1, y1, z1 }, { x2, y2, z2 } };
    for (int k = 0; k < 3; k++) {
        uint32_t idx = g_wheel_vcount++;
        g_wheel_pos[idx][0] = clamp_s16_bake(p[k][0] * q);
        g_wheel_pos[idx][1] = clamp_s16_bake(p[k][1] * q);
        g_wheel_pos[idx][2] = clamp_s16_bake(p[k][2] * q);
        g_wheel_nib[idx] = nib;
    }
}

static void wheel_build_base_geom(void)
{
    if (g_wheel_vcount > 0) return;
    static const float ct8[8] = {
         1.000000f,  0.707107f,  0.000000f, -0.707107f,
        -1.000000f, -0.707107f,  0.000000f,  0.707107f
    };
    static const float st8[8] = {
         0.000000f,  0.707107f,  1.000000f,  0.707107f,
         0.000000f, -0.707107f, -1.000000f, -0.707107f
    };
    static const float ct4[4] = { 1.0f, 0.0f, -1.0f, 0.0f };
    static const float st4[4] = { 0.0f, 1.0f,  0.0f, -1.0f };
    static const struct { float a, r; uint8_t dark, mid, light; } rings[4] = {
        { -9.0f, 13.0f, 0x5, 0x6, 0xA },
        { -8.0f, 14.0f, 0x5, 0x6, 0xA },
        {  8.0f, 14.0f, 0x5, 0x6, 0xA },
        {  9.0f, 13.0f, 0x0, 0x5, 0x6 }
    };

    /* 3 beveled cylinder bands using only valid tire shade nibbles (0x0, 0x5, 0x6, 0xA) */
    for (int k = 0; k < 3; k++) {
        float a0 = rings[k].a, r0 = rings[k].r;
        float a1 = rings[k + 1].a, r1 = rings[k + 1].r;
        for (int i = 0; i < 8; i++) {
            int i1 = (i + 1) & 7;
            float cm = 0.5f * (ct8[i] + ct8[i1]);
            float sm = 0.5f * (st8[i] + st8[i1]);
            /* Top-front light (-Y up, +Z toward camera) matching fx_solid.c shade() */
            float lit = -0.75f * cm - 0.55f * sm;
            uint8_t nib = (lit > 0.25f) ? rings[k].light : (lit > -0.25f ? rings[k].mid : rings[k].dark);
            float y00 = r0 * ct8[i],  z00 = r0 * st8[i];
            float y01 = r0 * ct8[i1], z01 = r0 * st8[i1];
            float y10 = r1 * ct8[i],  z10 = r1 * st8[i];
            float y11 = r1 * ct8[i1], z11 = r1 * st8[i1];
            wheel_emit_tri(a0, y00, z00, a0, y01, z01, a1, y11, z11, nib);
            wheel_emit_tri(a0, y00, z00, a1, y11, z11, a1, y10, z10, nib);
        }
    }

    /* Non-overlapping front (+9) and back (-9) hubcap rings with outward winding (zero Z-fighting) */
    for (int side = 0; side < 2; side++) {
        float sign = side ? 1.0f : -1.0f;
        float a = sign * 9.0f;

        /* Outer rim r = 13.0 -> 6.0 (nib 0x9, 8-gon to 8-gon = 16 tris) */
        for (int i = 0; i < 8; i++) {
            int i1 = (i + 1) & 7;
            float ro = 13.0f, ri = 6.0f;
            if (side) {
                wheel_emit_tri(a, ro * ct8[i], ro * st8[i], a, ro * ct8[i1], ro * st8[i1], a, ri * ct8[i1], ri * st8[i1], 0x9);
                wheel_emit_tri(a, ro * ct8[i], ro * st8[i], a, ri * ct8[i1], ri * st8[i1], a, ri * ct8[i],  ri * st8[i],  0x9);
            } else {
                wheel_emit_tri(a, ro * ct8[i], ro * st8[i], a, ri * ct8[i1], ri * st8[i1], a, ro * ct8[i1], ro * st8[i1], 0x9);
                wheel_emit_tri(a, ro * ct8[i], ro * st8[i], a, ri * ct8[i],  ri * st8[i],  a, ri * ct8[i1], ri * st8[i1], 0x9);
            }
        }

        /* Inner shadow ring r = 6.0 -> 3.5 (nib 0x4, 8-gon to 4-gon = 12 tris) */
        for (int j = 0; j < 4; j++) {
            float ro = 6.0f, ri = 3.5f;
            int i0 = 2 * j, i1 = 2 * j + 1, i2 = (2 * j + 2) & 7;
            int j1 = (j + 1) & 3;
            if (side) {
                wheel_emit_tri(a, ro * ct8[i0], ro * st8[i0], a, ro * ct8[i1], ro * st8[i1], a, ri * ct4[j],  ri * st4[j],  0x4);
                wheel_emit_tri(a, ro * ct8[i1], ro * st8[i1], a, ro * ct8[i2], ro * st8[i2], a, ri * ct4[j1], ri * st4[j1], 0x4);
                wheel_emit_tri(a, ro * ct8[i1], ro * st8[i1], a, ri * ct4[j1], ri * st4[j1], a, ri * ct4[j],  ri * st4[j],  0x4);
            } else {
                wheel_emit_tri(a, ro * ct8[i0], ro * st8[i0], a, ri * ct4[j],  ri * st4[j],  a, ro * ct8[i1], ro * st8[i1], 0x4);
                wheel_emit_tri(a, ro * ct8[i1], ro * st8[i1], a, ri * ct4[j1], ri * st4[j1], a, ro * ct8[i2], ro * st8[i2], 0x4);
                wheel_emit_tri(a, ro * ct8[i1], ro * st8[i1], a, ri * ct4[j],  ri * st4[j],  a, ri * ct4[j1], ri * st4[j1], 0x4);
            }
        }

        /* Center hub r = 3.5 -> 0.0 (nib 0xB, 4-gon fan = 2 tris) */
        for (int i = 1; i + 1 < 4; i++) {
            float ro = 3.5f;
            if (side) {
                wheel_emit_tri(a, ro * ct4[0], ro * st4[0], a, ro * ct4[i],     ro * st4[i],     a, ro * ct4[i + 1], ro * st4[i + 1], 0xB);
            } else {
                wheel_emit_tri(a, ro * ct4[0], ro * st4[0], a, ro * ct4[i + 1], ro * st4[i + 1], a, ro * ct4[i],     ro * st4[i],     0xB);
            }
        }
    }
}

static RspWheelVariant *wheel_get_variant(uint8_t pal_hi)
{
    wheel_build_base_geom();
    uint32_t cur_ver = nshvc_n64_pal_ver();
    RspWheelVariant *slot = NULL;
    for (int i = 0; i < MAX_WHEEL_VARIANTS; i++) {
        if (g_wheel_var[i].inited && g_wheel_var[i].pal_hi == pal_hi) {
            slot = &g_wheel_var[i];
            break;
        }
        if (!g_wheel_var[i].inited && !slot)
            slot = &g_wheel_var[i];
    }
    if (!slot) slot = &g_wheel_var[0];
    if (!slot->inited || slot->pal_hi != pal_hi || slot->pal_ver != cur_ver) {
        uint32_t rgba_lut[16];
        int changed = (!slot->inited || slot->pal_hi != pal_hi);
        for (int n = 0; n < 16; n++) {
            rgba_lut[n] = nshvc_n64_pal_raw_rgba((uint8_t)((pal_hi & 0xF0u) | (uint8_t)n));
            if (!changed && rgba_lut[n] != slot->pal_rgba[n])
                changed = 1;
        }
        slot->pal_ver = cur_ver;
        if (!changed)
            return slot;
        uint8_t next = (slot->inited && slot->pal_hi == pal_hi)
                     ? (uint8_t)((slot->buf_idx + 1u) % 3u) : 0u;
        if (slot->inited && slot->pal_hi != pal_hi) {
            rspq_wait();
            next = 0u;
        }
        if (!slot->verts[next]) {
            slot->verts[next] = memalign(16, WHEEL_PAIRS_CAP * sizeof(T3DVertPacked));
            if (!slot->verts[next]) return NULL;
        }
        memcpy(slot->pal_rgba, rgba_lut, sizeof(rgba_lut));
        uint32_t npairs = (g_wheel_vcount + 1u) >> 1;
        memset(slot->verts[next], 0, npairs * sizeof(T3DVertPacked));
        for (uint32_t v = 0; v < g_wheel_vcount; v++) {
            T3DVertPacked *vp = &slot->verts[next][v >> 1];
            uint32_t rgba = rgba_lut[g_wheel_nib[v] & 15u];
            if ((v & 1u) == 0) {
                vp->posA[0] = g_wheel_pos[v][0]; vp->posA[1] = g_wheel_pos[v][1]; vp->posA[2] = g_wheel_pos[v][2];
                vp->rgbaA = rgba;
            } else {
                vp->posB[0] = g_wheel_pos[v][0]; vp->posB[1] = g_wheel_pos[v][1]; vp->posB[2] = g_wheel_pos[v][2];
                vp->rgbaB = rgba;
            }
        }
        data_cache_hit_writeback(slot->verts[next], npairs * sizeof(T3DVertPacked));
        if (!slot->dpl[next]) {
            void *g = malloc(32768u);
            if (!g) return NULL;
            free(g);
            rspq_block_begin();
            emit_batch_dpl(slot->verts[next], 0, g_wheel_vcount);
            slot->dpl[next] = rspq_block_end();
            if (!slot->dpl[next]) return NULL;
        }
        slot->buf_idx = next;
        slot->inited = 1;
        slot->pal_hi = pal_hi;
    }
    return slot;
}

static void render_wheels_rsp(float sx, float sy, float ox, float oy, int br)
{
    if (g_num_wheels == 0 || br <= 0) return;

    /* View-space projection matching fx_solid.c (identity camera, model matrix maps wheel -> T3D view) */
    nshvc_view v_ident;
    memset(&v_ident, 0, sizeof(v_ident));
    v_ident.rot[0] = (g_wheel_fy > 0.0f) ? (g_wheel_fx / g_wheel_fy) : 1.0f;
    v_ident.rot[4] = 1.0f;
    v_ident.rot[8] = 1.0f;
    v_ident.cx = g_wheel_cx;
    v_ident.cy = g_wheel_cy;
    v_ident.f  = g_wheel_fy;

    nshvc_rsp_setup_view(&v_ident, sx, sy, ox, oy, br,
                         0, 0, 12000.0f, 32000.0f,
                         0, 0, nshvc_rsp_out_w(), nshvc_rsp_out_h());

    rdpq_mode_begin();
        rdpq_set_mode_standard();
        rdpq_mode_antialias(n64_cfg_aa_enabled() ? AA_STANDARD : AA_NONE);
        rdpq_mode_zbuf(true, true);
        rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
    rdpq_mode_end();
    t3d_state_set_drawflags(T3D_FLAG_DEPTH | T3D_FLAG_SHADED | T3D_FLAG_CULL_BACK);

    t3d_matrix_push_pos(1);
    const float sc = N64_RSP_WORLD_SCALE;
    for (uint32_t i = 0; i < g_num_wheels; i++) {
        const RspWheelInst *w = &g_wheels[i];
        RspWheelVariant *var = wheel_get_variant(w->pal_hi);
        if (!var || !var->dpl[var->buf_idx]) continue;
        T3DMat4FP *mat = nshvc_rsp_mat_alloc();
        if (!mat) break;
        float sm = w->scale * sc * (1.0f / 16.0f);
        /* Map local wheel coords -> FX view space; nshvc_rsp_setup_view's matCam applies diag(+1,-1,-1). */
        T3DMat4 m = {{
            { sm * w->view[0][0], sm * w->view[0][1], sm * w->view[0][2], 0.0f },
            { sm * w->view[1][0], sm * w->view[1][1], sm * w->view[1][2], 0.0f },
            { sm * w->view[2][0], sm * w->view[2][1], sm * w->view[2][2], 0.0f },
            { sc * w->pos[0],     sc * w->pos[1],     sc * w->pos[2],     1.0f }
        }};
        t3d_mat4_to_fixed(mat, &m);
        t3d_matrix_set(mat, true);
        rspq_block_run(var->dpl[var->buf_idx]);
    }
    t3d_matrix_pop(1);
    nshvc_rsp_end_frame();
}

void fx_bake_clear_trees(void)
{
    g_num_trees = 0;
}

int fx_bake_has_tree_geom(int paint_idx, uint32_t paint_gen)
{
    if (paint_idx < 0 || paint_idx >= MAX_TREE_PAINTS || paint_gen == 0)
        return 0;
    return g_tree_geom[paint_idx].paint_gen == paint_gen && g_tree_geom[paint_idx].vcount >= 3;
}

void fx_bake_set_tree_geom(int paint_idx, uint32_t paint_gen,
                           const int16_t (*pos)[3], const float (*tri_nrm)[3], uint32_t vcount,
                           const float light[3], const float *from_th, const uint8_t *colours, int ncolours)
{
    if (paint_idx < 0 || paint_idx >= MAX_TREE_PAINTS || !pos || !tri_nrm || !from_th || !colours || ncolours <= 0)
        return;
    if (vcount < 3)
        return;
    if (vcount > TREE_VERTS_CAP)
        vcount = TREE_VERTS_CAP - (TREE_VERTS_CAP % 3u);
    RspTreeGeom *g = &g_tree_geom[paint_idx];
    g->vcount = vcount;
    memcpy(g->pos, pos, (size_t)vcount * sizeof(g->pos[0]));
    memcpy(g->tri_nrm, tri_nrm, (size_t)(vcount / 3u) * sizeof(g->tri_nrm[0]));
    memcpy(g->light, light, sizeof(g->light));
    int nc = (ncolours > 16) ? 16 : ncolours;
    memcpy(g->from_th, from_th, (size_t)nc * sizeof(float));
    memcpy(g->colours, colours, (size_t)nc * sizeof(uint8_t));
    g->ncolours = nc;
    g->paint_gen = paint_gen;
}

int fx_bake_add_tree(int paint_idx, uint32_t paint_gen, uint8_t pal_hi,
                     const float pos[3], const float view[3][3], float scale,
                     float cx, float cy, float fx, float fy)
{
    if (paint_idx < 0 || paint_idx >= MAX_TREE_PAINTS || !fx_bake_has_tree_geom(paint_idx, paint_gen))
        return 0;
    if (g_num_trees >= MAX_RSP_TREES)
        return 0;
    if (g_num_trees == 0) {
        memcpy(g_tree_view, view, sizeof(g_tree_view));
        g_tree_cx = cx; g_tree_cy = cy; g_tree_fx = fx; g_tree_fy = fy;
    }
    RspTreeInst *t = &g_trees[g_num_trees++];
    t->pos[0] = pos[0]; t->pos[1] = pos[1]; t->pos[2] = pos[2];
    t->scale = scale;
    t->paint_idx = (uint8_t)paint_idx;
    t->pal_hi = pal_hi;
    return 1;
}

static RspTreeVariant *tree_get_variant(uint8_t paint_idx, uint8_t pal_hi, uint32_t cur_pver)
{
    if (paint_idx >= MAX_TREE_PAINTS)
        return NULL;
    const RspTreeGeom *geom = &g_tree_geom[paint_idx];
    if (geom->paint_gen == 0 || geom->vcount < 3)
        return NULL;

    RspTreeVariant *slot = NULL;
    for (int i = 0; i < MAX_TREE_VARIANTS; i++) {
        if (g_tree_var[i].inited && g_tree_var[i].paint_idx == paint_idx && g_tree_var[i].pal_hi == pal_hi) {
            slot = &g_tree_var[i];
            break;
        }
        if (!g_tree_var[i].inited && !slot)
            slot = &g_tree_var[i];
    }
    if (!slot)
        slot = &g_tree_var[0];

    int need_geom = (!slot->inited || slot->paint_idx != paint_idx || slot->pal_hi != pal_hi ||
                     slot->paint_gen != geom->paint_gen || slot->vcount != geom->vcount);
    if (!need_geom && slot->pal_ver == cur_pver)
        return slot;

    uint32_t pal_rgba[16];
    int nc = geom->ncolours;
    int pal_changed = need_geom;
    for (int k = 0; k < nc; k++) {
        pal_rgba[k] = nshvc_n64_pal_raw_rgba((uint8_t)((pal_hi & 0xF0u) | (geom->colours[k] & 15u)));
        if (!pal_changed && pal_rgba[k] != slot->pal_rgba[k])
            pal_changed = 1;
    }
    if (!pal_changed) {
        slot->pal_ver = cur_pver;
        return slot;
    }

    uint8_t next;
    if (need_geom) {
        if (slot->inited)
            rspq_wait();
        for (int b = 0; b < 3; b++) {
            if (slot->dpl[b]) {
                rspq_block_free(slot->dpl[b]);
                slot->dpl[b] = NULL;
            }
        }
        next = 0u;
    } else {
        next = (uint8_t)((slot->buf_idx + 1u) % 3u);
    }

    if (!slot->verts[next]) {
        slot->verts[next] = memalign(16, TREE_PAIRS_CAP * sizeof(T3DVertPacked));
        if (!slot->verts[next])
            return NULL;
    }

    uint32_t vc = geom->vcount;
    uint32_t npairs = (vc + 1u) >> 1;
    T3DVertPacked *dst = slot->verts[next];
    memset(dst, 0, npairs * sizeof(T3DVertPacked));

    uint32_t ntris = vc / 3u;
    for (uint32_t ti = 0; ti < ntris; ti++) {
        const float *nm = geom->tri_nrm[ti];
        float lit = nm[0] * geom->light[0] + nm[1] * geom->light[1] + nm[2] * geom->light[2];
        int k;
        for (k = nc - 1; k > 0 && lit < geom->from_th[k]; k--)
            ;
        uint32_t rgba = pal_rgba[k];
        for (int c = 0; c < 3; c++) {
            uint32_t v = ti * 3u + (uint32_t)c;
            T3DVertPacked *vp = &dst[v >> 1];
            if ((v & 1u) == 0u) {
                vp->posA[0] = geom->pos[v][0]; vp->posA[1] = geom->pos[v][1]; vp->posA[2] = geom->pos[v][2];
                vp->rgbaA = rgba;
            } else {
                vp->posB[0] = geom->pos[v][0]; vp->posB[1] = geom->pos[v][1]; vp->posB[2] = geom->pos[v][2];
                vp->rgbaB = rgba;
            }
        }
    }
    data_cache_hit_writeback(dst, npairs * sizeof(T3DVertPacked));
    if (!slot->dpl[next]) {
        void *g = malloc(32768u);
        if (!g) return NULL;
        free(g);
        rspq_block_begin();
        emit_batch_dpl(dst, 0, vc);
        slot->dpl[next] = rspq_block_end();
        if (!slot->dpl[next]) return NULL;
    }
    memcpy(slot->pal_rgba, pal_rgba, (size_t)nc * sizeof(uint32_t));
    slot->buf_idx = next;
    slot->paint_idx = paint_idx;
    slot->pal_hi = pal_hi;
    slot->paint_gen = geom->paint_gen;
    slot->pal_ver = cur_pver;
    slot->vcount = vc;
    slot->inited = 1;
    return slot;
}

static void render_trees_rsp(float sx, float sy, float ox, float oy, int br)
{
    if (g_num_trees == 0 || br <= 0)
        return;

    nshvc_view v_ident;
    memset(&v_ident, 0, sizeof(v_ident));
    v_ident.rot[0] = (g_tree_fy > 0.0f) ? (g_tree_fx / g_tree_fy) : 1.0f;
    v_ident.rot[4] = 1.0f;
    v_ident.rot[8] = 1.0f;
    v_ident.cx = g_tree_cx;
    v_ident.cy = g_tree_cy;
    v_ident.f  = g_tree_fy;

    nshvc_rsp_setup_view(&v_ident, sx, sy, ox, oy, br,
                         0, 0, 12000.0f, 32000.0f,
                         0, 0, nshvc_rsp_out_w(), nshvc_rsp_out_h());

    rdpq_mode_begin();
        rdpq_set_mode_standard();
        rdpq_mode_antialias(n64_cfg_aa_enabled() ? AA_STANDARD : AA_NONE);
        rdpq_mode_zbuf(true, true);
        rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
    rdpq_mode_end();
    t3d_state_set_drawflags(T3D_FLAG_DEPTH | T3D_FLAG_SHADED | T3D_FLAG_CULL_BACK);

    uint32_t cur_pver = nshvc_n64_pal_ver();

    t3d_matrix_push_pos(1);
    const float sc = N64_RSP_WORLD_SCALE;
    for (uint32_t i = 0; i < g_num_trees; i++) {
        const RspTreeInst *t = &g_trees[i];
        RspTreeVariant *var = tree_get_variant(t->paint_idx, t->pal_hi, cur_pver);
        if (!var || !var->dpl[var->buf_idx])
            continue;
        T3DMat4FP *mat = nshvc_rsp_mat_alloc();
        if (!mat)
            break;
        float sm = t->scale * sc * (1.0f / 16.0f);
        T3DMat4 m = {{
            { sm * g_tree_view[0][0], sm * g_tree_view[0][1], sm * g_tree_view[0][2], 0.0f },
            { sm * g_tree_view[1][0], sm * g_tree_view[1][1], sm * g_tree_view[1][2], 0.0f },
            { sm * g_tree_view[2][0], sm * g_tree_view[2][1], sm * g_tree_view[2][2], 0.0f },
            { sc * t->pos[0],         sc * t->pos[1],         sc * t->pos[2],         1.0f }
        }};
        t3d_mat4_to_fixed(mat, &m);
        t3d_matrix_set(mat, true);
        rspq_block_run(var->dpl[var->buf_idx]);
    }
    t3d_matrix_pop(1);
    nshvc_rsp_end_frame();
}

static inline uint32_t argb_to_t3d_rgba(uint32_t argb, uint8_t alpha)
{
    return ((argb & 0x00FFFFFFu) << 8) | (uint32_t)alpha;
}

static void fill_plane_grid_verts(T3DVertPacked *verts, int grid_n, uint32_t col_a, uint32_t col_b)
{
    uint32_t vi = 0;
    const int half = grid_n / 2;
    const int16_t step = 1024;
    const uint32_t pairs = ((uint32_t)grid_n * (uint32_t)grid_n * 6u + 1u) >> 1;
    for (int gz = 0; gz < grid_n; gz++) {
        int16_t z0 = (int16_t)((gz - half) * step);
        int16_t z1 = (int16_t)((gz + 1 - half) * step);
        for (int gx = 0; gx < grid_n; gx++) {
            int16_t x0 = (int16_t)((gx - half) * step);
            int16_t x1 = (int16_t)((gx + 1 - half) * step);
            uint32_t rgba = ((gx + gz) & 1) ? col_b : col_a;
            const int16_t pts[6][3] = {
                { x0, 0, z0 }, { x1, 0, z0 }, { x1, 0, z1 },
                { x0, 0, z0 }, { x1, 0, z1 }, { x0, 0, z1 },
            };
            for (int k = 0; k < 6; k++) {
                T3DVertPacked *vp = &verts[vi >> 1];
                if ((vi & 1u) == 0) {
                    vp->posA[0] = pts[k][0]; vp->posA[1] = pts[k][1]; vp->posA[2] = pts[k][2];
                    vp->rgbaA = rgba;
                    vp->stA[0] = 0; vp->stA[1] = 0;
                } else {
                    vp->posB[0] = pts[k][0]; vp->posB[1] = pts[k][1]; vp->posB[2] = pts[k][2];
                    vp->rgbaB = rgba;
                    vp->stB[0] = 0; vp->stB[1] = 0;
                }
                vi++;
            }
        }
    }
    data_cache_hit_writeback(verts, (size_t)pairs * sizeof(T3DVertPacked));
}

static int ensure_plane_grid_ring(T3DVertPacked *verts[3], rspq_block_t *dpls[3], int grid_n)
{
    uint32_t vc = (uint32_t)grid_n * (uint32_t)grid_n * 6u;
    uint32_t pairs = (vc + 1u) >> 1;
    for (int b = 0; b < 3; b++) {
        if (!verts[b]) {
            verts[b] = memalign(16, (size_t)pairs * sizeof(T3DVertPacked));
            if (!verts[b]) return 0;
            memset(verts[b], 0, (size_t)pairs * sizeof(T3DVertPacked));
            data_cache_hit_writeback(verts[b], (size_t)pairs * sizeof(T3DVertPacked));
        }
        if (!dpls[b]) {
            void *g = malloc(32768u);
            if (!g) return 0;
            free(g);
            rspq_block_begin();
            emit_batch_dpl(verts[b], 0, vc);
            dpls[b] = rspq_block_end();
            if (!dpls[b]) return 0;
        }
    }
    return 1;
}

void fx_bake_set_water(float water_y, float bed_y, uint32_t water_argb_a, uint32_t water_argb_b,
                       uint32_t bed_argb, int under)
{
    uint8_t wa = under ? 78u : 112u;
    g_water_active = 1;
    g_water_under  = under;
    g_water_y      = water_y;
    g_bed_y        = bed_y;
    g_water_rgba_a = argb_to_t3d_rgba(water_argb_a, wa);
    g_water_rgba_b = argb_to_t3d_rgba(water_argb_b, wa);
    g_bed_rgba     = argb_to_t3d_rgba(bed_argb, 255u);
}

static void draw_plane_grid_rsp(const BakeFrameView *fv, rspq_block_t *dpl,
                                float cell_fx, float plane_y,
                                int translucent, int use_fog)
{
    T3DMat4FP *mat = nshvc_rsp_mat_alloc();
    if (!mat || !dpl) return;
    const float snap_period = cell_fx * 2.0f;
    float sx_w = floorf(fv->view.eye[0] / snap_period) * snap_period;
    float sz_w = floorf(fv->view.eye[2] / snap_period) * snap_period;
    float s = (cell_fx * N64_RSP_WORLD_SCALE) / 1024.0f;
    T3DMat4 m = {{
        { s,    0.0f, 0.0f, 0.0f },
        { 0.0f, 1.0f, 0.0f, 0.0f },
        { 0.0f, 0.0f, s,    0.0f },
        { sx_w * N64_RSP_WORLD_SCALE, plane_y * N64_RSP_WORLD_SCALE, sz_w * N64_RSP_WORLD_SCALE, 1.0f }
    }};
    t3d_mat4_to_fixed(mat, &m);

    rdpq_mode_begin();
        rdpq_set_mode_standard();
        rdpq_mode_antialias(n64_cfg_aa_enabled() ? AA_STANDARD : AA_NONE);
        rdpq_mode_zbuf(true, translucent ? false : true);
        rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
        if (translucent) {
            rdpq_mode_blender(RDPQ_BLENDER_MULTIPLY);
            rdpq_mode_fog(0);
        } else if (use_fog && !n64_cfg_fast_render()) {
            rdpq_mode_fog(RDPQ_FOG_STANDARD);
        }
    rdpq_mode_end();
    t3d_fog_set_enabled((!translucent && use_fog && !n64_cfg_fast_render()) ? true : false);
    t3d_state_set_drawflags(T3D_FLAG_DEPTH | T3D_FLAG_SHADED | T3D_FLAG_CULL_BACK);

    t3d_matrix_push(mat);
    rspq_block_run(dpl);
    t3d_matrix_pop(1);
    if (translucent)
        rdpq_mode_blender(0);
}

static void render_baked_lines_rdp(const BakeFrameView *fv,
                                   float sx, float sy, float ox, float oy,
                                   int br, uint32_t haze, float fog_near, float fog_far,
                                   int cx0, int cy0, int cx1, int cy1)
{
    if (g_num_lines == 0 || br <= 0)
        return;

    const int fast_render = n64_cfg_fast_render();
    const int is_aqua = (g_baked_course == 1);
    const float max_z = fast_render ? (is_aqua ? 18000.0f : 14000.0f) : (is_aqua ? 24000.0f : 18000.0f);
    const float *r = fv->view.rot;
    const float ex = fv->view.eye[0];
    const float ey = fv->view.eye[1];
    const float ez = fv->view.eye[2];
    const float hw = fmaxf(1.0f, 0.95f * sy);
    const float inv_32767 = 1.0f / 32767.0f;
    const float inv_fog_span = (!fast_render && fog_far > fog_near) ? (1.0f / (fog_far - fog_near)) : 0.0f;
    const float sc_cx = ox + sx * fv->view.cx;
    const float sc_cy = oy + sy * fv->view.cy;
    const float sc_fx = sx * fv->view.f;
    const float sc_fy = sy * fv->view.f;
    const uint32_t haze_r = (haze >> 24) & 0xFFu;
    const uint32_t haze_g = (haze >> 16) & 0xFFu;
    const uint32_t haze_b = (haze >>  8) & 0xFFu;
    const float minx = (float)cx0 - 4.0f;
    const float maxx = (float)cx1 + 4.0f;
    const float miny = (float)cy0 - 4.0f;
    const float maxy = (float)cy1 + 4.0f;
    const float max_r = max_z * 1.5f;

    int ortho_mode = 0; /* 0 = not started, 1 = RSP ortho active, -1 = fallback to rdpq_triangle */
    int rdp_ready = 0;
    uint32_t last_rgba = 0;
    int have_color = 0;
    for (uint32_t li = 0; li < g_num_lines; li++) {
        const BakeLine *ln = &g_lines[li];
        float d0x = (float)ln->p0[0] - ex, d0y = (float)ln->p0[1] - ey, d0z = (float)ln->p0[2] - ez;
        float d1x = (float)ln->p1[0] - ex, d1y = (float)ln->p1[1] - ey, d1z = (float)ln->p1[2] - ez;

        if ((d0x > max_r && d1x > max_r) || (d0x < -max_r && d1x < -max_r) ||
            (d0z > max_r && d1z > max_r) || (d0z < -max_r && d1z < -max_r))
            continue;

        float vz0 = r[6] * d0x + r[7] * d0y + r[8] * d0z;
        float vz1 = r[6] * d1x + r[7] * d1y + r[8] * d1z;

        const float Z_CLIP = 16.0f;
        if (vz0 < Z_CLIP && vz1 < Z_CLIP) continue;
        if (vz0 > max_z && vz1 > max_z) continue;

        float vx0 = r[0] * d0x + r[1] * d0y + r[2] * d0z;
        float vy0 = r[3] * d0x + r[4] * d0y + r[5] * d0z;

        float vx1 = r[0] * d1x + r[1] * d1y + r[2] * d1z;
        float vy1 = r[3] * d1x + r[4] * d1y + r[5] * d1z;

        if (vz0 < Z_CLIP) {
            float t = (Z_CLIP - vz0) / (vz1 - vz0);
            vx0 += (vx1 - vx0) * t;
            vy0 += (vy1 - vy0) * t;
            vz0 = Z_CLIP;
        } else if (vz1 < Z_CLIP) {
            float t = (Z_CLIP - vz1) / (vz0 - vz1);
            vx1 += (vx0 - vx1) * t;
            vy1 += (vy0 - vy1) * t;
            vz1 = Z_CLIP;
        }

        float inv_z0 = 1.0f / vz0, inv_z1 = 1.0f / vz1;
        float x0 = sc_cx + sc_fx * (vx0 * inv_z0);
        float y0 = sc_cy + sc_fy * (vy0 * inv_z0);
        float x1 = sc_cx + sc_fx * (vx1 * inv_z1);
        float y1 = sc_cy + sc_fy * (vy1 * inv_z1);

        float z0t = (N64_Z_BASE_SHARED - N64_Z_SLOPE_SHARED * inv_z0) - 8.0f;
        float z1t = (N64_Z_BASE_SHARED - N64_Z_SLOPE_SHARED * inv_z1) - 8.0f;

        float ddx = x1 - x0, ddy = y1 - y0;
        float t0 = 0.0f, t1 = 1.0f;
        const float lp[4] = { -ddx, ddx, -ddy, ddy };
        const float lq[4] = { x0 - minx, maxx - x0, y0 - miny, maxy - y0 };
        int vis = 1;
        for (int edge = 0; edge < 4; edge++) {
            if (fabsf(lp[edge]) < 1e-6f) {
                if (lq[edge] < 0.0f) { vis = 0; break; }
            } else {
                float tr = lq[edge] / lp[edge];
                if (lp[edge] < 0.0f) {
                    if (tr > t1) { vis = 0; break; }
                    if (tr > t0) t0 = tr;
                } else {
                    if (tr < t0) { vis = 0; break; }
                    if (tr < t1) t1 = tr;
                }
            }
        }
        if (!vis || t1 <= t0) continue;

        float cx_0 = x0 + ddx * t0, cy_0 = y0 + ddy * t0;
        float cx_1 = x0 + ddx * t1, cy_1 = y0 + ddy * t1;
        float cz_0 = z0t + (z1t - z0t) * t0;
        float cz_1 = z0t + (z1t - z0t) * t1;
        float inv_z_mid = inv_z0 + (inv_z1 - inv_z0) * (0.5f * (t0 + t1));
        float vz_mid = (inv_z_mid > 1e-6f) ? (1.0f / inv_z_mid) : max_z;

        float dx = cx_1 - cx_0, dy = cy_1 - cy_0;
        float slen = sqrtf(dx * dx + dy * dy);
        if (slen < 0.25f) continue;
        float nx = (-dy / slen) * hw;
        float ny = ( dx / slen) * hw;

        if (cz_0 < 16.0f) cz_0 = 16.0f; else if (cz_0 > 32720.0f) cz_0 = 32720.0f;
        if (cz_1 < 16.0f) cz_1 = 16.0f; else if (cz_1 > 32720.0f) cz_1 = 32720.0f;

        uint32_t raw = nshvc_n64_pal_raw_rgba(ln->pal_idx);
        uint32_t cr = (raw >> 24) & 0xFFu;
        uint32_t cg = (raw >> 16) & 0xFFu;
        uint32_t cb = (raw >>  8) & 0xFFu;
        if (br < 15) {
            cr = (cr * (uint32_t)br) / 15u;
            cg = (cg * (uint32_t)br) / 15u;
            cb = (cb * (uint32_t)br) / 15u;
        }
        if (inv_fog_span > 0.0f && vz_mid > fog_near) {
            float ft = (vz_mid - fog_near) * inv_fog_span;
            if (ft > 1.0f) ft = 1.0f;
            cr = (uint32_t)((float)cr + ((float)haze_r - (float)cr) * ft);
            cg = (uint32_t)((float)cg + ((float)haze_g - (float)cg) * ft);
            cb = (uint32_t)((float)cb + ((float)haze_b - (float)cb) * ft);
        }
        uint32_t rgba = (cr << 24) | (cg << 16) | (cb << 8) | 0xFFu;

        if (ortho_mode == 0) {
            if (nshvc_rsp_ortho_begin(1, 0, 0)) {
                rdpq_set_scissor(cx0, cy0, cx1, cy1);
                ortho_mode = 1;
            } else {
                ortho_mode = -1;
            }
        }

        if (ortho_mode == 1) {
            uint16_t zi0 = (uint16_t)cz_0;
            uint16_t zi1 = (uint16_t)cz_1;
            float px1[3] = { cx_0 - nx, cx_1 - nx, cx_1 + nx };
            float py1[3] = { cy_0 - ny, cy_1 - ny, cy_1 + ny };
            uint16_t pz1[3] = { zi0, zi1, zi1 };
            float px2[3] = { cx_0 - nx, cx_1 + nx, cx_0 + nx };
            float py2[3] = { cy_0 - ny, cy_1 + ny, cy_0 + ny };
            uint16_t pz2[3] = { zi0, zi1, zi0 };
            uint32_t col3[3] = { rgba, rgba, rgba };
            if (nshvc_rsp_ortho_push_tri(px1, py1, pz1, col3) &&
                nshvc_rsp_ortho_push_tri(px2, py2, pz2, col3))
                continue;
            nshvc_rsp_ortho_end();
            ortho_mode = -1;
        }

        if (!rdp_ready) {
            rdpq_set_scissor(cx0, cy0, cx1, cy1);
            rdpq_mode_begin();
                rdpq_set_mode_standard();
                rdpq_mode_antialias(AA_NONE);
                rdpq_mode_zbuf(true, false);
                rdpq_mode_combiner(RDPQ_COMBINER_FLAT);
            rdpq_mode_end();
            rdp_ready = 1;
        }

        float z0 = cz_0 * inv_32767;
        float z1 = cz_1 * inv_32767;
        if (!have_color || rgba != last_rgba) {
            rdpq_set_prim_color(color_from_packed32(rgba));
            last_rgba = rgba;
            have_color = 1;
        }

        float v0[3] = { cx_0 - nx, cy_0 - ny, z0 };
        float v1[3] = { cx_1 - nx, cy_1 - ny, z1 };
        float v2[3] = { cx_1 + nx, cy_1 + ny, z1 };
        float v3[3] = { cx_0 + nx, cy_0 + ny, z0 };
        rdpq_triangle(&TRIFMT_ZBUF, v0, v1, v2);
        rdpq_triangle(&TRIFMT_ZBUF, v0, v2, v3);
    }

    if (ortho_mode == 1) {
        nshvc_rsp_ortho_end();
    } else if (rdp_ready) {
        rdpq_set_scissor(0, 0, nshvc_rsp_out_w(), nshvc_rsp_out_h());
        rdpq_set_mode_standard();
    }
}

static inline uint16_t bake_peek_w(uint16_t a)
{
    return (uint16_t)(fx_ram[fx_ram_at(a)] | (fx_ram[fx_ram_at((uint16_t)(a ^ 1))] << 8));
}

void fx_bake_clear_inst_models(void)
{
    g_num_inst_draws = 0;
    g_inst_builds_this_frame = 0;
}

typedef struct {
    float x, y, z, u, v;
} CapClipV;

static void bake_poly_orig_edge(const BakePoly *p, int k, int16_t a[3], int16_t b[3])
{
    int k1 = (k + 1) % p->nv;
    int ia = p->flipped ? k1 : k;
    int ib = p->flipped ? k : k1;
    a[0] = p->v[ia][0]; a[1] = p->v[ia][1]; a[2] = p->v[ia][2];
    b[0] = p->v[ib][0]; b[1] = p->v[ib][1]; b[2] = p->v[ib][2];
}

static float cap_poly3d_area(const CapClipV *c, int n)
{
    float nx = 0.0f, ny = 0.0f, nz = 0.0f;
    for (int i = 0; i < n; i++) {
        const CapClipV *a = &c[i], *b = &c[(i + 1) % n];
        nx += (a->y - b->y) * (a->z + b->z);
        ny += (a->z - b->z) * (a->x + b->x);
        nz += (a->x - b->x) * (a->y + b->y);
    }
    return 0.5f * sqrtf(nx * nx + ny * ny + nz * nz);
}

static int cap_edge_plane(const BakePoly *pc, int k, float e[3], float *d, float *side_out)
{
    int k1 = (k + 1) % pc->nv;
    float ax = (float)pc->v[k][0],  ay = (float)pc->v[k][1],  az = (float)pc->v[k][2];
    float bx = (float)pc->v[k1][0], by = (float)pc->v[k1][1], bz = (float)pc->v[k1][2];
    float tx = bx - ax, ty = by - ay, tz = bz - az;
    e[0] = ty * pc->n[2] - tz * pc->n[1];
    e[1] = tz * pc->n[0] - tx * pc->n[2];
    e[2] = tx * pc->n[1] - ty * pc->n[0];
    if (e[0] * e[0] + e[1] * e[1] + e[2] * e[2] < 1e-8f)
        return 0;
    *d = e[0] * ax + e[1] * ay + e[2] * az;
    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    for (int i = 0; i < pc->nv; i++) {
        mx += (float)pc->v[i][0];
        my += (float)pc->v[i][1];
        mz += (float)pc->v[i][2];
    }
    float inv = 1.0f / (float)pc->nv;
    *side_out = (e[0] * (mx * inv) + e[1] * (my * inv) + e[2] * (mz * inv) - *d >= 0.0f) ? 1.0f : -1.0f;
    return 1;
}

static int cap_clip_plane(const CapClipV *in, int n, CapClipV *out, int max_out,
                          const float e[3], float d, float side)
{
    int m = 0;
    for (int i = 0; i < n && m < max_out; i++) {
        const CapClipV *a = &in[i], *b = &in[(i + 1) % n];
        float sa = (e[0] * a->x + e[1] * a->y + e[2] * a->z - d) * side;
        float sb = (e[0] * b->x + e[1] * b->y + e[2] * b->z - d) * side;
        if (sa >= 0.0f)
            out[m++] = *a;
        if ((sa >= 0.0f) != (sb >= 0.0f) && m < max_out) {
            float t = sa / (sa - sb);
            out[m].x = a->x + t * (b->x - a->x);
            out[m].y = a->y + t * (b->y - a->y);
            out[m].z = a->z + t * (b->z - a->z);
            out[m].u = a->u + t * (b->u - a->u);
            out[m].v = a->v + t * (b->v - a->v);
            m++;
        }
    }
    return m;
}

static void emit_clipped_poly(BakeGather *ig, const BakePoly *tmpl, const CapClipV *pts, int n)
{
    if (n < 3)
        return;
    int passes = (n <= 8) ? 1 : (n - 2);
    for (int p = 0; p < passes; p++) {
        if (ig->count >= ig->cap)
            return;
        BakePoly np = *tmpl;
        np.decal_layer = 0;
        np.is_front_offset = 0;
        np.host_idx = -1;
        int cnt = (n <= 8) ? n : 3;
        np.nv = (uint8_t)cnt;
        int16_t bmin[3] = {  32767,  32767,  32767 };
        int16_t bmax[3] = { -32767, -32767, -32767 };
        for (int k = 0; k < cnt; k++) {
            int si = (n <= 8) ? k : (k == 0 ? 0 : p + k);
            np.v[k][0] = clamp_s16_bake(pts[si].x);
            np.v[k][1] = clamp_s16_bake(pts[si].y);
            np.v[k][2] = clamp_s16_bake(pts[si].z);
            np.su[k]   = clamp_s16_bake(pts[si].u);
            np.sv[k]   = clamp_s16_bake(pts[si].v);
            for (int a = 0; a < 3; a++) {
                if (np.v[k][a] < bmin[a]) bmin[a] = np.v[k][a];
                if (np.v[k][a] > bmax[a]) bmax[a] = np.v[k][a];
            }
        }
        for (int a = 0; a < 3; a++) {
            np.bmin[a] = bmin[a];
            np.bmax[a] = bmax[a];
        }
        recompute_poly_d(&np);
        ig->polys[ig->count++] = np;
    }
}

static void bake_process_tunnel_caps(BakeGather *ig)
{
    static uint8_t s_cap[768], s_drop[768];
    uint32_t orig_count = ig->count;
    if (orig_count == 0 || orig_count > 768u)
        return;

    memset(s_cap, 0, orig_count);
    memset(s_drop, 0, orig_count);

    int any_cap = 0;
    for (uint32_t i = 0; i < orig_count; i++) {
        const BakePoly *pi = &ig->polys[i];
        if (pi->nv < 3 || fabsf(pi->n[1]) > 0.5f)
            continue;
        int edges = 0, met = 0;
        for (int k = 0; k < pi->nv; k++) {
            int16_t a[3], b[3];
            bake_poly_orig_edge(pi, k, a, b);
            if (a[0] == b[0] && a[1] == b[1] && a[2] == b[2])
                continue;
            edges++;
            int found = 0;
            for (uint32_t j = 0; j < orig_count && !found; j++) {
                if (j == i) continue;
                const BakePoly *pj = &ig->polys[j];
                if (pj->nv < 3) continue;
                float nd = pi->n[0] * pj->n[0] + pi->n[1] * pj->n[1] + pi->n[2] * pj->n[2];
                if (fabsf(nd) >= 0.99f) continue;
                for (int m = 0; m < pj->nv; m++) {
                    int16_t ja[3], jb[3];
                    bake_poly_orig_edge(pj, m, ja, jb);
                    if (a[0] == ja[0] && a[1] == ja[1] && a[2] == ja[2] &&
                        b[0] == jb[0] && b[1] == jb[1] && b[2] == jb[2]) {
                        found = 1;
                        break;
                    }
                }
            }
            if (!found)
                break;
            met++;
        }
        if (edges >= 3 && met == edges) {
            s_cap[i] = 1;
            any_cap = 1;
        }
    }
    if (!any_cap)
        return;

    for (uint32_t c = 0; c < orig_count; c++) {
        if (!s_cap[c])
            continue;
        BakePoly pc = ig->polys[c];
        float ce[8][3], cd[8], cside[8];
        uint8_t cvalid[8] = { 0 };
        for (int k = 0; k < pc.nv; k++)
            cvalid[k] = (uint8_t)cap_edge_plane(&pc, k, ce[k], &cd[k], &cside[k]);

        for (uint32_t i = 0; i < orig_count; i++) {
            if (s_cap[i] || s_drop[i])
                continue;
            BakePoly pi = ig->polys[i];
            if (pi.nv < 3)
                continue;
            float nd = pi.n[0] * pc.n[0] + pi.n[1] * pc.n[1] + pi.n[2] * pc.n[2];
            if (fabsf(nd) < 0.99f)
                continue;
            int coplanar = 1;
            CapClipV orig_v[32];
            for (int j = 0; j < pi.nv; j++) {
                float dx = (float)pi.v[j][0] - (float)pc.v[0][0];
                float dy = (float)pi.v[j][1] - (float)pc.v[0][1];
                float dz = (float)pi.v[j][2] - (float)pc.v[0][2];
                if (fabsf(pc.n[0] * dx + pc.n[1] * dy + pc.n[2] * dz) > 2.0f) {
                    coplanar = 0;
                    break;
                }
                orig_v[j].x = (float)pi.v[j][0];
                orig_v[j].y = (float)pi.v[j][1];
                orig_v[j].z = (float)pi.v[j][2];
                orig_v[j].u = (float)pi.su[j];
                orig_v[j].v = (float)pi.sv[j];
            }
            if (!coplanar)
                continue;

            float orig_area = cap_poly3d_area(orig_v, pi.nv);
            if (orig_area < 1e-4f)
                continue;

            CapClipV rest[32], next[32], part[32];
            int nrest = pi.nv;
            memcpy(rest, orig_v, (size_t)nrest * sizeof(CapClipV));
            for (int k = 0; k < pc.nv && nrest >= 3; k++) {
                if (!cvalid[k]) continue;
                nrest = cap_clip_plane(rest, nrest, next, 31, ce[k], cd[k], cside[k]);
                if (nrest > 0)
                    memcpy(rest, next, (size_t)nrest * sizeof(CapClipV));
            }
            float inside = (nrest >= 3) ? cap_poly3d_area(rest, nrest) : 0.0f;
            if (inside <= 1e-4f * orig_area || inside >= (1.0f - 1e-4f) * orig_area)
                continue;

            s_drop[i] = 1;
            nrest = pi.nv;
            memcpy(rest, orig_v, (size_t)nrest * sizeof(CapClipV));
            for (int k = 0; k < pc.nv && nrest >= 3; k++) {
                if (!cvalid[k]) continue;
                int npart = cap_clip_plane(rest, nrest, part, 31, ce[k], cd[k], -cside[k]);
                if (npart >= 3)
                    emit_clipped_poly(ig, &pi, part, npart);
                nrest = cap_clip_plane(rest, nrest, next, 31, ce[k], cd[k], cside[k]);
                if (nrest > 0)
                    memcpy(rest, next, (size_t)nrest * sizeof(CapClipV));
            }
        }
    }

    uint32_t out = 0;
    for (uint32_t i = 0; i < ig->count; i++) {
        if (i < orig_count && (s_cap[i] || s_drop[i]))
            continue;
        if (out != i)
            ig->polys[out] = ig->polys[i];
        out++;
    }
    ig->count = out;
}

static void bake_process_tunnel_backs(BakeGather *ig)
{
    for (uint32_t i = 0; i < ig->count; i++) {
        BakePoly *pi = &ig->polys[i];
        if (pi->decal_layer != 0 || pi->is_front_offset || pi->double_sided || pi->nv < 3)
            continue;
        int n = pi->nv;
        int has_twin = 0;
        for (uint32_t j = 0; j < ig->count && !has_twin; j++) {
            if (j == i) continue;
            const BakePoly *pj = &ig->polys[j];
            if (pj->nv != n) continue;
            if (pi->bmin[0] != pj->bmin[0] || pi->bmax[0] != pj->bmax[0] ||
                pi->bmin[1] != pj->bmin[1] || pi->bmax[1] != pj->bmax[1] ||
                pi->bmin[2] != pj->bmin[2] || pi->bmax[2] != pj->bmax[2])
                continue;
            int rev = (pi->flipped == pj->flipped);
            for (int r = 0; r < n; r++) {
                int k;
                for (k = 0; k < n; k++) {
                    int idx = rev ? ((r - k + n) % n) : ((r + k) % n);
                    if (pj->v[idx][0] != pi->v[k][0] ||
                        pj->v[idx][1] != pi->v[k][1] ||
                        pj->v[idx][2] != pi->v[k][2])
                        break;
                }
                if (k == n) {
                    has_twin = 1;
                    break;
                }
            }
        }
        if (!has_twin)
            pi->double_sided = 1;
    }
}

int fx_bake_try_instance_model(uint16_t model_flags)
{
    if (fx_face_baking() || fx_view_on() || !fx_draw_can_instance() || g.split_screen)
        return 0;
    if ((model_flags & 0x2000u) != 0)
        return 0;
    if (bake_peek_w(FX_TEX_U_OFF) != 0 || bake_peek_w(FX_TEX_V_OFF) != 0)
        return 0;
    if (g_num_inst_draws >= MAX_INST_QUEUE)
        return 0;

    float place[3];
    float turn[3][3];
    uint16_t shape = 0;
    int is_car = 0, is_tunnel = 0;
    if (!fx_face_exact_model(place, turn, &shape, &is_car, &is_tunnel))
        return 0;
    (void)shape;
    (void)is_tunnel;
    if (is_car)
        return 0;

    int is_cap = 0, want_back = 0;
    fx_face_tunnel_flags(&is_cap, &want_back);

    InstModelKey key;
    memset(&key, 0, sizeof key);
    key.geom_ptr     = bake_peek_w(0x0016);
    key.pts_ptr      = bake_peek_w(0x0018);
    key.bank         = bake_peek_w(0x001C);
    key.detail       = bake_peek_w(0x0032);
    key.obj_kind     = bake_peek_w(FX_OBJECT_KIND);
    key.mat_table    = bake_peek_w(0x004A);
    key.shade_base   = bake_peek_w(0x004E);
    key.rom_at       = bake_peek_w(0x0050);
    key.model_1b6    = bake_peek_w(FX_MODEL_1B6);
    key.model_flags  = model_flags;
    key.lod_mode     = (uint16_t)(bake_peek_w(0x108C) & 0xFFu);
    key.tunnel_flags = (uint16_t)((is_cap ? 1u : 0u) | (want_back ? 2u : 0u));
    if (key.geom_ptr == 0 || key.pts_ptr == 0)
        return 0;

    uint16_t raw_f44 = bake_peek_w(0x0044);
    uint16_t raw_mm  = bake_peek_w(FX_MATERIAL_MASK);

    int found = -1;
    for (uint32_t i = 0; i < g_num_inst_models; i++) {
        const RspInstModel *im = &g_inst_models[i];
        if (memcmp(&im->key, &key, sizeof key) != 0)
            continue;
        if (im->fp_mod && (((raw_f44 & 0x3Fu) % im->fp_mod) != im->fp_val))
            continue;
        if (im->mp_mask && ((raw_mm & im->mp_mask) != im->mp_val))
            continue;
        found = (int)i;
        break;
    }

    if (found >= 0) {
        const RspInstModel *m = &g_inst_models[found];
        if (m->state == 2)
            return 0;
        if (m->state == 1) {
            RspInstDraw *dr = &g_inst_draws[g_num_inst_draws++];
            dr->model_idx = (uint16_t)found;
            memcpy(dr->place, place, sizeof(place));
            memcpy(dr->turn, turn, sizeof(turn));
            return 1;
        }
    }

    if (g_num_inst_models >= MAX_INST_MODELS)
        return 0;
    if (g_inst_builds_this_frame >= 1u)
        return 0;
    g_inst_builds_this_frame++;

    uint32_t slot_idx = g_num_inst_models++;
    RspInstModel *m = &g_inst_models[slot_idx];
    memset(m, 0, sizeof *m);
    m->key = key;
    m->state = 2;

    uint32_t inst_cap = 256u;
    BakePoly *polys = malloc(inst_cap * sizeof(BakePoly));
    if (!polys) {
        if (slot_idx + 1u == g_num_inst_models) {
            memset(m, 0, sizeof *m);
            g_num_inst_models--;
        }
        return 0;
    }

    FxState saved_fxs = fxs;
    memcpy(s_inst_kept, fx_ram, 0x2500);
    fx_face_push_bake_snap();

    fxs.rambr = 0;
    fxs.ram_off = 0;
    fx_ram[0x0020] = fx_ram[0x0021] = 0;
    fx_ram[0x0022] = fx_ram[0x0023] = 0;
    fx_ram[0x0024] = fx_ram[0x0025] = 0;
    fx_ram[0x0026] = fx_ram[0x0027] = 0;
    fx_ram[0x0028] = fx_ram[0x0029] = 0;
    put16_le(fx_ram, 0x002A, (uint16_t)BAKE_AHEAD);
    for (int i = 0; i < 6; i++)
        fx_ram[0x00DE + i] = 0;
    for (int i = 0; i < 9; i++) {
        uint16_t v = (i % 4 == 0) ? 0x7FFF : 0;
        put16_le(fx_ram, (unsigned)(0x00E4 + 2 * i), v);
    }

    BakeGather ig;
    memset(&ig, 0, sizeof ig);
    ig.polys = polys;
    ig.cap = inst_cap;
    ig.cur_obj_id = 1u;
    ig.reject_lines = 1u;

    fx_face_bake_set(bake_face_cb, &ig, BAKE_AHEAD);
    fx_face_bake_set_unculled(1);
    fx_face_bake_clear_flags();
    fx_face_object(0);
    fx_draw_hold(1);

    uint16_t sp = 0x0240;
    (void)FxModelDrawWithFlags(model_flags, 0x08AA, &sp);

    fx_draw_hold(0);
    uint8_t fp_mod = fx_face_bake_fp_mod();
    uint8_t mp_mask = fx_face_bake_mp_mask();
    int reject = fx_face_bake_saw_dynamic() || ig.saw_line || ig.overflowed || ig.count == 0;

    fx_face_bake_set_unculled(0);
    fx_face_bake_set(NULL, NULL, BAKE_AHEAD);
    fx_face_pop_bake_snap();
    memcpy(fx_ram, s_inst_kept, 0x2500);
    fxs = saved_fxs;

    if (!reject) {
        if (is_cap)
            bake_process_tunnel_caps(&ig);
        if (ig.count > 0) {
            weld_baked_vertices(ig.polys, ig.count);
            solve_coplanar_decals(ig.polys, ig.count);
            if (want_back)
                bake_process_tunnel_backs(&ig);
            if (pack_polys_to_mesh(ig.polys, ig.count, -1, NULL, 0,
                                   65536u,
                                   &m->verts, &m->pal_idx, &m->vert_count, &m->pair_count,
                                   m->pal_mask, &m->dpl_shade_opaque, &m->dpl_shade_decal,
                                   &m->tex_runs, &m->num_tex_opaque, &m->num_tex_decal) &&
                (m->dpl_shade_opaque || m->dpl_shade_decal || m->num_tex_opaque || m->num_tex_decal)) {
            m->state = 1;
            m->fp_mod = fp_mod;
            m->fp_val = fp_mod ? (uint8_t)((raw_f44 & 0x3Fu) % fp_mod) : 0;
            m->mp_mask = mp_mask;
            m->mp_val = mp_mask ? (uint8_t)(raw_mm & mp_mask) : 0;
            for (int w = 0; w < 8; w++) {
                uint32_t added = m->pal_mask[w] & ~g_baked_used_pal_mask[w];
                g_baked_used_pal_mask[w] |= m->pal_mask[w];
                while (added) {
                    int b = __builtin_ctz(added);
                    added &= added - 1u;
                    int idx = (w << 5) | b;
                    g_baked_pal_rgba[idx] = nshvc_n64_pal_raw_rgba((uint8_t)idx);
                }
            }
        }
        }
    }
    free(ig.polys);

    if (m->state != 1) {
        if (!reject && ig.count > 0 && slot_idx + 1u == g_num_inst_models) {
            memset(m, 0, sizeof *m);
            g_num_inst_models--;
        }
        return 0;
    }

    RspInstDraw *dr = &g_inst_draws[g_num_inst_draws++];
    dr->model_idx = (uint16_t)slot_idx;
    memcpy(dr->place, place, sizeof(place));
    memcpy(dr->turn, turn, sizeof(turn));
    return 1;
}

static void emit_tex_runs_list(const T3DVertPacked *verts, const ChunkRun *runs, uint16_t count,
                               int allow_offset, int *cur_tex, int *cur_alpha, int *cur_ds,
                               int16_t *cur_off, int *emitted)
{
    for (uint16_t r = 0; r < count; r++) {
        const ChunkRun *rn = &runs[r];
        int rn_alpha = (int)g_tex[rn->tex_id].has_alpha;
        if ((*cur_alpha != rn_alpha || *cur_tex != rn->tex_id) && *emitted) {
            t3d_tri_sync();
            *emitted = 0;
        }
        if (*cur_alpha != rn_alpha) {
            rdpq_mode_alphacompare(rn_alpha ? 1 : 0);
            *cur_alpha = rn_alpha;
        }
        if (*cur_tex != rn->tex_id) {
            BakeTex *bt = &g_tex[rn->tex_id];
            if (bt->repeat) {
                rdpq_texparms_t tp = { .s.repeats = REPEAT_INFINITE, .t.repeats = REPEAT_INFINITE };
                rdpq_tex_upload(TILE0, &bt->surf, &tp);
            } else {
                rdpq_tex_upload(TILE0, &bt->surf, NULL);
            }
            *cur_tex = rn->tex_id;
        }
        if (allow_offset) {
            int16_t want_off = rn->is_front_offset ? -64 : 0;
            if (*cur_off != want_off) {
                t3d_state_set_depth_offset(want_off);
                *cur_off = want_off;
            }
        }
        if (*cur_ds != rn->double_sided) {
            enum T3DDrawFlags fl = T3D_FLAG_DEPTH | T3D_FLAG_SHADED | T3D_FLAG_TEXTURED;
            if (!rn->double_sided) fl |= T3D_FLAG_CULL_BACK;
            t3d_state_set_drawflags(fl);
            *cur_ds = rn->double_sided;
        }
        emit_batch_dpl_nosync(verts, rn->v_start, rn->v_count);
        *emitted = 1;
    }
}

static void render_inst_models_rsp(const BakeFrameView *fv,
                                   float sx, float sy, float ox, float oy,
                                   int br, int use_fog, uint32_t haze,
                                   float fog_near, float fog_far,
                                   int cx0, int cy0, int cx1, int cy1,
                                   int upload_tlut)
{
    if (g_num_inst_draws == 0 || br <= 0)
        return;

    nshvc_view v_ident;
    memset(&v_ident, 0, sizeof(v_ident));
    float ax = sqrtf(fv->view.rot[0] * fv->view.rot[0]
                   + fv->view.rot[1] * fv->view.rot[1]
                   + fv->view.rot[2] * fv->view.rot[2]);
    v_ident.rot[0] = (ax > 0.1f) ? ax : 1.0f;
    v_ident.rot[4] = 1.0f;
    v_ident.rot[8] = 1.0f;
    v_ident.cx = fv->view.cx;
    v_ident.cy = fv->view.cy;
    v_ident.f  = fv->view.f;

    (void)upload_tlut;
    nshvc_rsp_setup_view(&v_ident, sx, sy, ox, oy, br,
                         use_fog, haze, fog_near, fog_far,
                         cx0, cy0, cx1, cy1);

    t3d_matrix_push_pos(1);
    T3DMat4FP *mats[MAX_INST_QUEUE] = { 0 };
    const float sc = N64_RSP_WORLD_SCALE;
    const rdpq_antialias_t aa = n64_cfg_aa_enabled() ? AA_STANDARD : AA_NONE;
    int has_so = 0, has_to = 0, has_sd = 0, has_td = 0;

    for (uint32_t i = 0; i < g_num_inst_draws; i++) {
        const RspInstDraw *dr = &g_inst_draws[i];
        const RspInstModel *mdl = &g_inst_models[dr->model_idx];
        if (mdl->state != 1)
            continue;
        T3DMat4FP *mat = nshvc_rsp_mat_alloc();
        if (!mat)
            break;
        T3DMat4 m = {{
            { sc * dr->turn[0][0], sc * dr->turn[0][1], sc * dr->turn[0][2], 0.0f },
            { sc * dr->turn[1][0], sc * dr->turn[1][1], sc * dr->turn[1][2], 0.0f },
            { sc * dr->turn[2][0], sc * dr->turn[2][1], sc * dr->turn[2][2], 0.0f },
            { sc * dr->place[0],   sc * dr->place[1],   sc * dr->place[2],   1.0f }
        }};
        t3d_mat4_to_fixed(mat, &m);
        mats[i] = mat;
        if (mdl->dpl_shade_opaque) has_so = 1;
        if (mdl->num_tex_opaque > 0 && mdl->tex_runs) has_to = 1;
        if (mdl->dpl_shade_decal)  has_sd = 1;
        if (mdl->num_tex_decal > 0 && mdl->tex_runs)  has_td = 1;
    }

    if (has_so) {
        rdpq_mode_begin();
            rdpq_set_mode_standard();
            rdpq_mode_antialias(aa);
            rdpq_mode_persp(true);
            rdpq_mode_zbuf(true, true);
            if (use_fog)
                rdpq_mode_fog(RDPQ_FOG_STANDARD);
            rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
        rdpq_mode_end();
        t3d_fog_set_enabled(use_fog != 0);
        for (uint32_t i = 0; i < g_num_inst_draws; i++) {
            if (!mats[i]) continue;
            const RspInstModel *mdl = &g_inst_models[g_inst_draws[i].model_idx];
            if (!mdl->dpl_shade_opaque) continue;
            t3d_matrix_set(mats[i], true);
            rspq_block_run(mdl->dpl_shade_opaque);
        }
    }

    if (has_to) {
        rdpq_mode_begin();
            rdpq_set_mode_standard();
            rdpq_mode_antialias(aa);
            rdpq_mode_persp(true);
            rdpq_mode_zbuf(true, true);
            if (use_fog)
                rdpq_mode_fog(RDPQ_FOG_STANDARD);
            rdpq_mode_combiner(RDPQ_COMBINER_TEX);
            rdpq_mode_tlut(TLUT_RGBA16);
            rdpq_mode_filter(FILTER_POINT);
        rdpq_mode_end();
        t3d_fog_set_enabled(use_fog != 0);
        int cur_tex = -1, cur_alpha = -1, cur_ds = -1;
        int16_t cur_off = 0;
        int emitted = 0;
        for (uint32_t i = 0; i < g_num_inst_draws; i++) {
            if (!mats[i]) continue;
            const RspInstModel *mdl = &g_inst_models[g_inst_draws[i].model_idx];
            if (mdl->num_tex_opaque == 0 || !mdl->tex_runs) continue;
            t3d_matrix_set(mats[i], true);
            emit_tex_runs_list(mdl->verts, mdl->tex_runs, mdl->num_tex_opaque, 1,
                               &cur_tex, &cur_alpha, &cur_ds, &cur_off, &emitted);
        }
        if (emitted)
            t3d_tri_sync();
        if (cur_off != 0)
            t3d_state_set_depth_offset(0);
    }

    if (has_sd) {
        rdpq_mode_begin();
            rdpq_set_mode_standard();
            rdpq_mode_antialias(aa);
            rdpq_mode_persp(true);
            rdpq_mode_zbuf(true, false);
            __rdpq_mode_change_som(SOM_ZMODE_MASK, SOM_ZMODE_DECAL);
            if (use_fog)
                rdpq_mode_fog(RDPQ_FOG_STANDARD);
            rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
        rdpq_mode_end();
        t3d_fog_set_enabled(use_fog != 0);
        t3d_state_set_depth_offset(0);
        for (uint32_t i = 0; i < g_num_inst_draws; i++) {
            if (!mats[i]) continue;
            const RspInstModel *mdl = &g_inst_models[g_inst_draws[i].model_idx];
            if (!mdl->dpl_shade_decal) continue;
            t3d_matrix_set(mats[i], true);
            rspq_block_run(mdl->dpl_shade_decal);
        }
    }

    if (has_td) {
        rdpq_mode_begin();
            rdpq_set_mode_standard();
            rdpq_mode_antialias(aa);
            rdpq_mode_persp(true);
            rdpq_mode_zbuf(true, false);
            __rdpq_mode_change_som(SOM_ZMODE_MASK, SOM_ZMODE_DECAL);
            if (use_fog)
                rdpq_mode_fog(RDPQ_FOG_STANDARD);
            rdpq_mode_combiner(RDPQ_COMBINER_TEX);
            rdpq_mode_tlut(TLUT_RGBA16);
            rdpq_mode_filter(FILTER_POINT);
        rdpq_mode_end();
        t3d_fog_set_enabled(use_fog != 0);
        t3d_state_set_depth_offset(0);
        int cur_tex = -1, cur_alpha = -1, cur_ds = -1;
        int16_t cur_off = 0;
        int emitted = 0;
        for (uint32_t i = 0; i < g_num_inst_draws; i++) {
            if (!mats[i]) continue;
            const RspInstModel *mdl = &g_inst_models[g_inst_draws[i].model_idx];
            if (mdl->num_tex_decal == 0 || !mdl->tex_runs) continue;
            t3d_matrix_set(mats[i], true);
            emit_tex_runs_list(mdl->verts, mdl->tex_runs + mdl->num_tex_opaque, mdl->num_tex_decal, 0,
                               &cur_tex, &cur_alpha, &cur_ds, &cur_off, &emitted);
        }
        if (emitted)
            t3d_tri_sync();
    }

    t3d_matrix_pop(1);
    nshvc_rsp_end_frame();
}

static void emit_chunk_tex_runs(const uint8_t *vis, uint32_t n_vis, int is_decal)
{
    int cur_tex = -1, cur_alpha = -1, cur_ds = -1;
    int16_t cur_off = 0;
    int emitted = 0;
    for (uint32_t i = 0; i < n_vis; i++) {
        const BakeChunk *ch = &g_chunks[vis[i]];
        if (!ch->tex_runs) continue;
        uint16_t start = is_decal ? ch->num_tex_opaque : 0;
        uint16_t count = is_decal ? ch->num_tex_decal  : ch->num_tex_opaque;
        if (count == 0) continue;
        emit_tex_runs_list(ch->verts, ch->tex_runs + start, count, !is_decal,
                           &cur_tex, &cur_alpha, &cur_ds, &cur_off, &emitted);
    }
    if (emitted)
        t3d_tri_sync();
    if (cur_off != 0)
        t3d_state_set_depth_offset(0);
}

static uint16_t g_perf_chunks_drawn = 0;
static uint16_t g_perf_inst_drawn = 0;
static uint16_t g_perf_wheels_drawn = 0;
static uint16_t g_perf_trees_drawn = 0;

void fx_bake_get_perf(uint16_t *ch_drawn, uint16_t *ch_total,
                      uint16_t *inst_drawn, uint16_t *wheels_drawn,
                      uint16_t *trees_drawn)
{
    if (ch_drawn)     *ch_drawn     = g_perf_chunks_drawn;
    if (ch_total)     *ch_total     = (uint16_t)g_num_chunks;
    if (inst_drawn)   *inst_drawn   = g_perf_inst_drawn;
    if (wheels_drawn) *wheels_drawn = g_perf_wheels_drawn;
    if (trees_drawn)  *trees_drawn  = g_perf_trees_drawn;
}

static void sort_chunks_front_to_back(uint8_t *idxs, float *d2s, uint32_t count)
{
    for (uint32_t i = 1; i < count; i++) {
        uint8_t idx = idxs[i];
        float d2 = d2s[i];
        uint32_t j = i;
        while (j > 0 && d2s[j - 1] > d2) {
            idxs[j] = idxs[j - 1];
            d2s[j] = d2s[j - 1];
            j--;
        }
        idxs[j] = idx;
        d2s[j] = d2;
    }
}

static void fx_bake_render_rsp(float sx, float sy, float ox, float oy, int br)
{
    g_perf_chunks_drawn = 0;
    g_perf_inst_drawn   = (br > 0) ? (uint16_t)g_num_inst_draws : 0;
    g_perf_wheels_drawn = (br > 0) ? (uint16_t)g_num_wheels : 0;
    g_perf_trees_drawn  = (br > 0) ? (uint16_t)g_num_trees : 0;
    if (br <= 0)
        return;
    int have_chunks = (g_baked_active && (g_num_chunks > 0 || g_num_lines > 0) && g_num_frame_views > 0);
    int have_bed    = (g_water_active && g_num_frame_views > 0);
    int have_inst   = (g_num_inst_draws > 0 && g_num_frame_views > 0);

    if (have_chunks || have_bed || have_inst) {
        if ((have_chunks && g_num_chunks > 0) || have_inst)
            refresh_baked_palette_if_needed();

        if (have_bed) {
            if (ensure_plane_grid_ring(g_bed_verts, g_bed_dpl, BED_GRID_N) &&
                g_bed_mesh_rgba != g_bed_rgba) {
                g_bed_buf_idx = (g_bed_buf_idx + 1) % 3;
                fill_plane_grid_verts(g_bed_verts[g_bed_buf_idx], BED_GRID_N, g_bed_rgba, g_bed_rgba);
                g_bed_mesh_rgba = g_bed_rgba;
            }
        }

        const int fast_render = n64_cfg_fast_render();
        const int is_sky_ramp = (g_baked_course == 10);
        const int is_harbor   = (g_baked_course == 11);
        const int is_aqua     = (g_baked_course == 1);
        const float fog_near  = is_sky_ramp ? 9500.0f : 12000.0f;
        const float fog_far   = is_sky_ramp ? 17500.0f : 32000.0f;
        const float max_d_fx  = fast_render
            ? (is_sky_ramp ? 14500.0f : ((is_aqua || is_harbor) ? 22000.0f : 16000.0f))
            : (is_sky_ramp ? 18000.0f : ((is_aqua || is_harbor) ? 26000.0f : 20000.0f));
        const float max_d_t3d = max_d_fx * N64_RSP_WORLD_SCALE;
        const float max_d2_t3d = max_d_t3d * max_d_t3d;

        for (int vi = 0; vi < g_num_frame_views; vi++) {
            const BakeFrameView *fv = &g_frame_views[vi];
            uint32_t haze = nshvc_n64_haze_rgba(fv->horizon_row);

            int cx0 = (int)floorf((float)fv->clip_x0 * sx + ox);
            int cy0 = (int)floorf((float)fv->clip_y0 * sy + oy);
            int cx1 = (int)ceilf((float)fv->clip_x1 * sx + ox);
            int cy1 = (int)ceilf((float)fv->clip_y1 * sy + oy);
            if (!(fv->clip_x1 > fv->clip_x0 && fv->clip_y1 > fv->clip_y0)) {
                cx0 = 0; cy0 = 0; cx1 = nshvc_rsp_out_w(); cy1 = nshvc_rsp_out_h();
            }

            nshvc_rsp_setup_view(&fv->view, sx, sy, ox, oy, br,
                                 fast_render ? 0 : 1, haze, fog_near, fog_far,
                                 cx0, cy0, cx1, cy1);

            if (have_chunks && g_num_chunks > 0 && g_baked_world_mat) {
                const T3DFrustum *fr = &nshvc_rsp_viewport()->viewFrustum;
                const float ex = fv->view.eye[0] * N64_RSP_WORLD_SCALE;
                const float ey = fv->view.eye[1] * N64_RSP_WORLD_SCALE;
                const float ez = fv->view.eye[2] * N64_RSP_WORLD_SCALE;
                const float fwd_x = fv->view.rot[6];
                const float fwd_y = fv->view.rot[7];
                const float fwd_z = fv->view.rot[8];
                const float fog_near_cut = fog_near * N64_RSP_WORLD_SCALE * 0.98f;
                const rdpq_antialias_t aa = n64_cfg_aa_enabled() ? AA_STANDARD : AA_NONE;

                uint8_t vis_near[MAX_BAKE_CHUNKS], vis_far[MAX_BAKE_CHUNKS];
                float near_d2[MAX_BAKE_CHUNKS], far_d2[MAX_BAKE_CHUNKS];
                uint32_t n_near = 0, n_far = 0;
                int has_near_so = 0, has_far_so = 0;
                int has_near_to = 0, has_far_to = 0;
                int has_near_sd = 0, has_far_sd = 0;
                int has_near_td = 0, has_far_td = 0;

                for (uint32_t ci = 0; ci < g_num_chunks; ci++) {
                    const BakeChunk *ch = &g_chunks[ci];
                    if (!ch->dpl_shade_opaque && !ch->dpl_shade_decal &&
                        ch->num_tex_opaque == 0 && ch->num_tex_decal == 0) {
                        continue;
                    }
                    float d2;
                    {
                        float dx = (ex < ch->aabb_min.v[0]) ? (ch->aabb_min.v[0] - ex) : ((ex > ch->aabb_max.v[0]) ? (ex - ch->aabb_max.v[0]) : 0.0f);
                        float dy = (ey < ch->aabb_min.v[1]) ? (ch->aabb_min.v[1] - ey) : ((ey > ch->aabb_max.v[1]) ? (ey - ch->aabb_max.v[1]) : 0.0f);
                        float dz = (ez < ch->aabb_min.v[2]) ? (ch->aabb_min.v[2] - ez) : ((ez > ch->aabb_max.v[2]) ? (ez - ch->aabb_max.v[2]) : 0.0f);
                        d2 = dx * dx + dy * dy + dz * dz;
                        if (d2 > max_d2_t3d) {
                            continue;
                        }
                    }
                    if (!t3d_frustum_vs_aabb(fr, &ch->aabb_min, &ch->aabb_max)) {
                        continue;
                    }
                    g_perf_chunks_drawn++;

                    int is_far = 0;
                    if (!fast_render) {
                        float px = (fwd_x >= 0.0f) ? ch->aabb_max.v[0] : ch->aabb_min.v[0];
                        float py = (fwd_y >= 0.0f) ? ch->aabb_max.v[1] : ch->aabb_min.v[1];
                        float pz = (fwd_z >= 0.0f) ? ch->aabb_max.v[2] : ch->aabb_min.v[2];
                        float max_vz = fwd_x * (px - ex) + fwd_y * (py - ey) + fwd_z * (pz - ez);
                        if (max_vz > fog_near_cut)
                            is_far = 1;
                    }
                    if (is_far) {
                        far_d2[n_far] = d2;
                        vis_far[n_far++] = (uint8_t)ci;
                        if (ch->dpl_shade_opaque)   has_far_so = 1;
                        if (ch->num_tex_opaque > 0) has_far_to = 1;
                        if (ch->dpl_shade_decal)    has_far_sd = 1;
                        if (ch->num_tex_decal > 0)  has_far_td = 1;
                    } else {
                        near_d2[n_near] = d2;
                        vis_near[n_near++] = (uint8_t)ci;
                        if (ch->dpl_shade_opaque)   has_near_so = 1;
                        if (ch->num_tex_opaque > 0) has_near_to = 1;
                        if (ch->dpl_shade_decal)    has_near_sd = 1;
                        if (ch->num_tex_decal > 0)  has_near_td = 1;
                    }
                }
                if (n_near > 1)
                    sort_chunks_front_to_back(vis_near, near_d2, n_near);
                if (n_far > 1)
                    sort_chunks_front_to_back(vis_far, far_d2, n_far);

                if (n_near || n_far) {
                    t3d_matrix_push(g_baked_world_mat);

                    if (has_near_so) {
                        rdpq_mode_begin();
                            rdpq_set_mode_standard();
                            rdpq_mode_antialias(aa);
                            rdpq_mode_persp(true);
                            rdpq_mode_zbuf(true, true);
                            rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
                        rdpq_mode_end();
                        t3d_fog_set_enabled(false);
                        for (uint32_t i = 0; i < n_near; i++) {
                            rspq_block_t *blk = g_chunks[vis_near[i]].dpl_shade_opaque;
                            if (blk) rspq_block_run(blk);
                        }
                    }

                    if (has_far_so) {
                        rdpq_mode_begin();
                            rdpq_set_mode_standard();
                            rdpq_mode_antialias(aa);
                            rdpq_mode_persp(true);
                            rdpq_mode_zbuf(true, true);
                            rdpq_mode_fog(RDPQ_FOG_STANDARD);
                            rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
                        rdpq_mode_end();
                        t3d_fog_set_enabled(true);
                        for (uint32_t i = 0; i < n_far; i++) {
                            rspq_block_t *blk = g_chunks[vis_far[i]].dpl_shade_opaque;
                            if (blk) rspq_block_run(blk);
                        }
                    }

                    if (has_near_to) {
                        rdpq_mode_begin();
                            rdpq_set_mode_standard();
                            rdpq_mode_antialias(aa);
                            rdpq_mode_persp(true);
                            rdpq_mode_zbuf(true, true);
                            rdpq_mode_combiner(RDPQ_COMBINER_TEX);
                            rdpq_mode_tlut(TLUT_RGBA16);
                            rdpq_mode_filter(FILTER_POINT);
                        rdpq_mode_end();
                        t3d_fog_set_enabled(false);
                        emit_chunk_tex_runs(vis_near, n_near, 0);
                    }

                    if (has_far_to) {
                        rdpq_mode_begin();
                            rdpq_set_mode_standard();
                            rdpq_mode_antialias(aa);
                            rdpq_mode_persp(true);
                            rdpq_mode_zbuf(true, true);
                            rdpq_mode_fog(RDPQ_FOG_STANDARD);
                            rdpq_mode_combiner(RDPQ_COMBINER_TEX);
                            rdpq_mode_tlut(TLUT_RGBA16);
                            rdpq_mode_filter(FILTER_POINT);
                        rdpq_mode_end();
                        t3d_fog_set_enabled(true);
                        emit_chunk_tex_runs(vis_far, n_far, 0);
                    }

                    if (has_near_sd || has_far_sd || has_near_td || has_far_td) {
                        t3d_state_set_depth_offset(0);

                        if (has_near_sd) {
                            rdpq_mode_begin();
                                rdpq_set_mode_standard();
                                rdpq_mode_antialias(aa);
                                rdpq_mode_persp(true);
                                rdpq_mode_zbuf(true, false);
                                __rdpq_mode_change_som(SOM_ZMODE_MASK, SOM_ZMODE_DECAL);
                                rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
                            rdpq_mode_end();
                            t3d_fog_set_enabled(false);
                            for (uint32_t i = 0; i < n_near; i++) {
                                rspq_block_t *blk = g_chunks[vis_near[i]].dpl_shade_decal;
                                if (blk) rspq_block_run(blk);
                            }
                        }

                        if (has_far_sd) {
                            rdpq_mode_begin();
                                rdpq_set_mode_standard();
                                rdpq_mode_antialias(aa);
                                rdpq_mode_persp(true);
                                rdpq_mode_zbuf(true, false);
                                __rdpq_mode_change_som(SOM_ZMODE_MASK, SOM_ZMODE_DECAL);
                                rdpq_mode_fog(RDPQ_FOG_STANDARD);
                                rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
                            rdpq_mode_end();
                            t3d_fog_set_enabled(true);
                            for (uint32_t i = 0; i < n_far; i++) {
                                rspq_block_t *blk = g_chunks[vis_far[i]].dpl_shade_decal;
                                if (blk) rspq_block_run(blk);
                            }
                        }

                        if (has_near_td) {
                            rdpq_mode_begin();
                                rdpq_set_mode_standard();
                                rdpq_mode_antialias(aa);
                                rdpq_mode_persp(true);
                                rdpq_mode_zbuf(true, false);
                                __rdpq_mode_change_som(SOM_ZMODE_MASK, SOM_ZMODE_DECAL);
                                rdpq_mode_combiner(RDPQ_COMBINER_TEX);
                                rdpq_mode_tlut(TLUT_RGBA16);
                                rdpq_mode_filter(FILTER_POINT);
                            rdpq_mode_end();
                            t3d_fog_set_enabled(false);
                            emit_chunk_tex_runs(vis_near, n_near, 1);
                        }

                        if (has_far_td) {
                            rdpq_mode_begin();
                                rdpq_set_mode_standard();
                                rdpq_mode_antialias(aa);
                                rdpq_mode_persp(true);
                                rdpq_mode_zbuf(true, false);
                                __rdpq_mode_change_som(SOM_ZMODE_MASK, SOM_ZMODE_DECAL);
                                rdpq_mode_fog(RDPQ_FOG_STANDARD);
                                rdpq_mode_combiner(RDPQ_COMBINER_TEX);
                                rdpq_mode_tlut(TLUT_RGBA16);
                                rdpq_mode_filter(FILTER_POINT);
                            rdpq_mode_end();
                            t3d_fog_set_enabled(true);
                            emit_chunk_tex_runs(vis_far, n_far, 1);
                        }
                    }

                    t3d_matrix_pop(1);
                }
            }

            /* Draw opaque seabed/ground plane after opaque track chunks so occluded pixels
               reject in Z-compare instead of paying RDRAM color+Z overdraw. */
            if (have_bed && g_bed_dpl[g_bed_buf_idx])
                draw_plane_grid_rsp(fv, g_bed_dpl[g_bed_buf_idx], 15360.0f, g_bed_y, 0,
                                    (g_water_under || fast_render) ? 0 : 1);

            nshvc_rsp_end_frame();

            if (have_inst && vi == 0)
                render_inst_models_rsp(fv, sx, sy, ox, oy, br, fast_render ? 0 : 1,
                                       haze, fog_near, fog_far, cx0, cy0, cx1, cy1,
                                       !(have_chunks && g_num_chunks > 0 && g_baked_world_mat));

            if (g_baked_active && g_num_lines > 0)
                render_baked_lines_rdp(fv, sx, sy, ox, oy, br, haze, fog_near, fog_far, cx0, cy0, cx1, cy1);
        }
    }

    if (g_num_wheels > 0)
        render_wheels_rsp(sx, sy, ox, oy, br);
    if (g_num_trees > 0)
        render_trees_rsp(sx, sy, ox, oy, br);
}

static void fx_bake_render_water_rsp(float sx, float sy, float ox, float oy, int br)
{
    if (!g_water_active || g_num_frame_views == 0 || br <= 0)
        return;

    if (!ensure_plane_grid_ring(g_water_verts, g_water_dpl, WATER_GRID_N))
        return;
    if (g_water_mesh_rgba_a != g_water_rgba_a || g_water_mesh_rgba_b != g_water_rgba_b) {
        g_water_buf_idx = (g_water_buf_idx + 1) % 3;
        fill_plane_grid_verts(g_water_verts[g_water_buf_idx], WATER_GRID_N, g_water_rgba_a, g_water_rgba_b);
        g_water_mesh_rgba_a = g_water_rgba_a;
        g_water_mesh_rgba_b = g_water_rgba_b;
    }

    for (int vi = 0; vi < g_num_frame_views; vi++) {
        const BakeFrameView *fv = &g_frame_views[vi];
        int cx0 = (int)floorf((float)fv->clip_x0 * sx + ox);
        int cy0 = (int)floorf((float)fv->clip_y0 * sy + oy);
        int cx1 = (int)ceilf((float)fv->clip_x1 * sx + ox);
        int cy1 = (int)ceilf((float)fv->clip_y1 * sy + oy);
        if (!(fv->clip_x1 > fv->clip_x0 && fv->clip_y1 > fv->clip_y0)) {
            cx0 = 0; cy0 = 0; cx1 = nshvc_rsp_out_w(); cy1 = nshvc_rsp_out_h();
        }

        nshvc_rsp_setup_view(&fv->view, sx, sy, ox, oy, br,
                             0, 0, 12000.0f, 32000.0f,
                             cx0, cy0, cx1, cy1);
        if (g_water_dpl[g_water_buf_idx])
            draw_plane_grid_rsp(fv, g_water_dpl[g_water_buf_idx], 8192.0f, g_water_y, 1, 0);
        nshvc_rsp_end_frame();
    }
}

void fx_bake_init(void)
{
    nshvc_rsp_set_pre_3d(fx_bake_render_rsp);
    nshvc_rsp_set_post_3d(fx_bake_render_water_rsp);
}

void fx_bake_debug_str(char *buf, size_t sz)
{
    uint32_t tot_v = 0;
    for (uint32_t i = 0; i < g_num_chunks; i++) tot_v += g_chunks[i].vert_count;
    snprintf(buf, sz, "BK c=%d o=%lu ch=%lu t=%lu v=%lu i=%lu/%lu r=%u/%u/%u/%u/%u",
             g_baked_course,
             (unsigned long)g_baked_slot_count, (unsigned long)g_num_chunks,
             (unsigned long)g_num_tex, (unsigned long)tot_v,
             (unsigned long)g_num_inst_models, (unsigned long)g_num_inst_draws,
             g_bk_rfl, g_bk_rtn, g_bk_rfp, g_bk_rdy, g_bk_rov);
}

#endif /* N64 */
