/*
 * nshvc_rsp_n64.c: Tiny3D RSP hardware-accelerated 3D bridge and instanced meshes.
 */
#include <libdragon.h>
#include <t3d/t3d.h>
#include <t3d/t3dmath.h>
#include <malloc.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "nshvc_rsp_n64.h"
#include "n64_config.h"

static int g_rsp_out_w = 320;
static int g_rsp_out_h = 240;
#define RSP_OUT_W g_rsp_out_w
#define RSP_OUT_H g_rsp_out_h

int nshvc_rsp_out_w(void) { return g_rsp_out_w; }
int nshvc_rsp_out_h(void) { return g_rsp_out_h; }

void nshvc_rsp_set_resolution(int w, int h)
{
    g_rsp_out_w = (w > 0) ? w : 320;
    g_rsp_out_h = (h > 0) ? h : 240;
}

#define RSP_MAT_RING_FRAMES 3
#define RSP_MAT_RING_CAP    192
#define RSP_MAX_MESHES      64
#define RSP_BATCH_TRIS      22
#define RSP_BATCH_VERTS     (RSP_BATCH_TRIS * 3) /* 66: divisible by 2 (T3DVertPacked) and 3 (tris) */
#define RSP_ORTHO_MAX_VERTS 3600                 /* 1200 tris/frame across triple-buffered ring */
#define RSP_ORTHO_MAX_PAIRS (RSP_ORTHO_MAX_VERTS / 2)

typedef struct {
    uint32_t max_verts;
    uint32_t vert_count;
    uint32_t pair_count;
    float    v_scale;
    T3DVertPacked *verts;
    rspq_block_t  *dpl;
} N64RspMesh;

static int g_rsp_inited = 0;
static T3DViewport g_vp;
static T3DViewport g_vp_ortho;
static T3DMat4FP *g_mat_ring[RSP_MAT_RING_FRAMES];
static int g_mat_frame = 0;
static int g_mat_used = 0;

/* Triple-buffered screen-space ortho vertex ring for flat/shaded draw-list triangles */
static T3DVertPacked *g_ortho_ring[RSP_MAT_RING_FRAMES];
static T3DMat4FP     *g_ortho_ident_mat = NULL;
static uint32_t       g_ortho_used = 0;
static uint32_t       g_ortho_batch_start = 0;
static uint32_t       g_ortho_batch_cnt = 0;
static int            g_ortho_active = 0;
static int            g_ortho_z = -1;
static int            g_ortho_zw = -1;
static int            g_ortho_aa = -1;

static N64RspMesh g_meshes[RSP_MAX_MESHES];
static uint32_t g_num_meshes = 0;
static nshvc_rsp_pre_3d_fn g_pre_3d_cb = NULL;
static nshvc_rsp_pre_3d_fn g_post_3d_cb = NULL;

void nshvc_rsp_set_pre_3d(nshvc_rsp_pre_3d_fn fn)
{
    g_pre_3d_cb = fn;
}

void nshvc_rsp_run_pre_3d(float sx, float sy, float ox, float oy, int br)
{
    if (g_pre_3d_cb && g_rsp_inited)
        g_pre_3d_cb(sx, sy, ox, oy, br);
}

void nshvc_rsp_set_post_3d(nshvc_rsp_pre_3d_fn fn)
{
    g_post_3d_cb = fn;
}

void nshvc_rsp_run_post_3d(float sx, float sy, float ox, float oy, int br)
{
    if (g_post_3d_cb && g_rsp_inited)
        g_post_3d_cb(sx, sy, ox, oy, br);
}

int nshvc_rsp_has_post_3d(void)
{
    return (g_post_3d_cb != NULL && g_rsp_inited);
}

void nshvc_rsp_init(void)
{
    if (g_rsp_inited) return;
    t3d_init((T3DInitParams){ .matrixStackSize = 8 });
    /* Generous viewport ring buffers prevent real-N64 async RSP from reading overwritten
     * projection matrices when multiple perspective/ortho passes run within one frame. */
    g_vp = t3d_viewport_create_buffered(8);
    t3d_mat4_identity(&g_vp.matCamera);
    t3d_mat4_identity(&g_vp.matProj);
    t3d_viewport_set_area(&g_vp, 0, 0, RSP_OUT_W, RSP_OUT_H);
    g_vp.guardBandScale = 2;

    g_vp_ortho = t3d_viewport_create_buffered(16);
    t3d_mat4_identity(&g_vp_ortho.matCamera);
    t3d_mat4_identity(&g_vp_ortho.matProj);
    t3d_viewport_set_area(&g_vp_ortho, 0, 0, RSP_OUT_W, RSP_OUT_H);
    g_vp_ortho.guardBandScale = 2;

    for (int f = 0; f < RSP_MAT_RING_FRAMES; f++) {
        g_mat_ring[f] = malloc_uncached(sizeof(T3DMat4FP) * RSP_MAT_RING_CAP);
        g_ortho_ring[f] = memalign(16, sizeof(T3DVertPacked) * RSP_ORTHO_MAX_PAIRS);
    }
    g_ortho_ident_mat = malloc_uncached(sizeof(T3DMat4FP));
    if (g_ortho_ident_mat) {
        T3DMat4 id;
        t3d_mat4_identity(&id);
        t3d_mat4_to_fixed(g_ortho_ident_mat, &id);
    }
    g_rsp_inited = 1;
}

void nshvc_rsp_begin_frame_ring(void)
{
    if (!g_rsp_inited) return;
    g_mat_frame = (g_mat_frame + 1) % RSP_MAT_RING_FRAMES;
    g_mat_used = 0;
    g_ortho_used = 0;
    g_ortho_batch_start = 0;
    g_ortho_batch_cnt = 0;
    g_ortho_active = 0;
}

void nshvc_rsp_release_mesh_bufs(void)
{
    int any = 0;
    for (uint32_t i = 0; i < g_num_meshes; i++) {
        if (g_meshes[i].dpl || g_meshes[i].verts) { any = 1; break; }
    }
    if (!any) return;
    rspq_wait();
    for (uint32_t i = 0; i < g_num_meshes; i++) {
        N64RspMesh *rm = &g_meshes[i];
        if (rm->dpl) {
            rspq_block_free(rm->dpl);
            rm->dpl = NULL;
        }
        if (rm->verts) {
            free(rm->verts);
            rm->verts = NULL;
        }
        rm->vert_count = 0;
        rm->pair_count = 0;
    }
}

T3DMat4FP *nshvc_rsp_mat_alloc(void)
{
    if (!g_rsp_inited || !g_mat_ring[g_mat_frame] || g_mat_used >= RSP_MAT_RING_CAP)
        return NULL;
    return &g_mat_ring[g_mat_frame][g_mat_used++];
}

T3DViewport *nshvc_rsp_viewport(void)
{
    return &g_vp;
}

void nshvc_rsp_setup_view(const nshvc_view *v,
                          float sx, float sy, float ox, float oy,
                          int br, int use_fog, uint32_t fog_rgba,
                          float fog_near_fx, float fog_far_fx,
                          int clip_x0, int clip_y0, int clip_x1, int clip_y1)
{
    if (!g_rsp_inited || !v) return;

    /* Clamp scissor rectangle to framebuffer */
    if (clip_x0 < 0) clip_x0 = 0;
    if (clip_y0 < 0) clip_y0 = 0;
    if (clip_x1 > RSP_OUT_W) clip_x1 = RSP_OUT_W;
    if (clip_y1 > RSP_OUT_H) clip_y1 = RSP_OUT_H;
    if (clip_x1 <= clip_x0 || clip_y1 <= clip_y0) {
        clip_x0 = 0; clip_y0 = 0; clip_x1 = RSP_OUT_W; clip_y1 = RSP_OUT_H;
    }

    /* Keep viewport transform over full 320x240 so ox/oy/cx/cy map directly,
     * then apply exact scissor after t3d_viewport_attach if clipped. */
    t3d_viewport_set_area(&g_vp, 0, 0, RSP_OUT_W, RSP_OUT_H);
    g_vp.guardBandScale = 2;

    /* Camera matrix: world (in 1/16 FX units) -> OpenGL/T3D view (+X right, +Y up, -Z forward).
     * Applies diag(+1, -1, -1) to FX view space (+X right, +Y down, +Z forward). det = +1. */
    const float sc = N64_RSP_WORLD_SCALE;
    float ex = v->eye[0] * sc;
    float ey = v->eye[1] * sc;
    float ez = v->eye[2] * sc;
    const float *r = v->rot;

    T3DMat4 matCam = {{
        {  r[0], -r[3], -r[6], 0.0f },
        {  r[1], -r[4], -r[7], 0.0f },
        {  r[2], -r[5], -r[8], 0.0f },
        { -(r[0] * ex + r[1] * ey + r[2] * ez),
          +(r[3] * ex + r[4] * ey + r[5] * ez),
          +(r[6] * ex + r[7] * ey + r[8] * ez),
           1.0f }
    }};

    /* Projection matrix matching:
     *   px = ox + sx*cx + (sx*f)*(X/Z)
     *   py = oy + sy*cy + (sy*f)*(Y/Z)
     *   z16(Z_near_fx=16) = 0, z16(Z_far_fx=32768) = 32720 (leaves 32728..32764 for sky/mountains/ground)
     */
    const float W = (float)RSP_OUT_W;
    const float H = (float)RSP_OUT_H;
    float bx = (2.0f * (ox + sx * v->cx) / W) - 1.0f;
    float by = 1.0f - (2.0f * (oy + sy * v->cy) / H);
    float px_scale = (2.0f * sx * v->f) / W;
    float py_scale = (2.0f * sy * v->f) / H;

    const float zNear = N64_RSP_Z_NEAR_T3D;
    const float zFar  = N64_RSP_Z_FAR_T3D;
    const float zMaxNdc = (32720.0f / 16383.0f) - 1.0f;
    float za = (zMaxNdc * zFar + zNear) / (zFar - zNear);
    float zb = (1.0f + zMaxNdc) * zFar * zNear / (zFar - zNear);

    T3DMat4 matProj = {{
        { px_scale, 0.0f,     0.0f,  0.0f },
        { 0.0f,     py_scale, 0.0f,  0.0f },
        { -bx,      -by,      -za,  -1.0f },
        { 0.0f,     0.0f,     -zb,   0.0f }
    }};

    t3d_viewport_set_w_normalize(&g_vp, zNear, zFar);
    g_vp.matProj = matProj;
    t3d_viewport_set_view_matrix(&g_vp, &matCam);

    t3d_frame_start();
    t3d_viewport_attach(&g_vp);
    t3d_state_set_depth_offset(0);
    rdpq_mode_antialias(n64_cfg_aa_enabled() ? AA_STANDARD : AA_NONE);

    if (clip_x0 != 0 || clip_y0 != 0 || clip_x1 != RSP_OUT_W || clip_y1 != RSP_OUT_H)
        rdpq_set_scissor(clip_x0, clip_y0, clip_x1, clip_y1);

    /* 16-bit screen brightness fade (0..15) applied directly in RSP lighting */
    uint8_t amb_v = (uint8_t)((br >= 15) ? 255 : (br <= 0 ? 0 : (br * 255) / 15));
    uint8_t amb[4] = { amb_v, amb_v, amb_v, 255 };
    t3d_light_set_count(0);
    t3d_light_set_exposure(1.0f);
    t3d_light_set_ambient(amb);

    if (use_fog && fog_far_fx > fog_near_fx) {
        color_t fc = color_from_packed32(fog_rgba);
        rdpq_set_fog_color(fc);
        rdpq_mode_fog(RDPQ_FOG_STANDARD);
        t3d_fog_set_range(fog_near_fx * sc, fog_far_fx * sc);
        t3d_fog_set_enabled(true);
    } else {
        rdpq_mode_fog(0);
        t3d_fog_set_enabled(false);
    }
}

void nshvc_rsp_end_frame(void)
{
    if (!g_rsp_inited) return;
    t3d_fog_set_enabled(false);
    rdpq_set_scissor(0, 0, RSP_OUT_W, RSP_OUT_H);
    rdpq_set_mode_standard();
    rdpq_mode_fog(0);
}

/* ---- nshvc_mesh implementation on Tiny3D RSP --------------------------------- */

static inline uint32_t argb_to_rgba8(uint32_t c)
{
    uint32_t a = (c >> 24) & 0xFFu;
    if (a == 0 && (c & 0xFFFFFFu) != 0) a = 0xFFu;
    return ((c & 0x00FFFFFFu) << 8) | a;
}

static inline int16_t clamp_s16(float x)
{
    int32_t i = (int32_t)roundf(x);
    if (i < -32767) return -32767;
    if (i >  32767) return  32767;
    return (int16_t)i;
}

nshvc_mesh nshvc_mesh_create(uint32_t max_vertices)
{
    nshvc_mesh m = { 0 };
    if (g_num_meshes >= RSP_MAX_MESHES || max_vertices == 0)
        return m;
    uint32_t idx = g_num_meshes++;
    memset(&g_meshes[idx], 0, sizeof(N64RspMesh));
    g_meshes[idx].max_verts = max_vertices;
    m.id = idx + 1;
    return m;
}

void nshvc_mesh_write(nshvc_mesh m, const nshvc_mesh_vertex *v, uint32_t count)
{
    if (m.id == 0 || m.id > g_num_meshes || !v) return;
    N64RspMesh *rm = &g_meshes[m.id - 1];
    count = (count / 3u) * 3u;
    if (count > rm->max_verts) count = (rm->max_verts / 3u) * 3u;
    if (count == 0) {
        rm->vert_count = 0;
        return;
    }

    /* Wait for RSP before modifying existing display list / vertex buffer */
    if (rm->dpl) {
        rspq_wait();
        rspq_block_free(rm->dpl);
        rm->dpl = NULL;
    }

    uint32_t pairs = (count + 1u) >> 1;
    if (!rm->verts || pairs > rm->pair_count) {
        if (rm->verts) {
            rspq_wait();
            free(rm->verts);
        }
        rm->verts = memalign(16, pairs * sizeof(T3DVertPacked));
        if (!rm->verts) {
            rm->vert_count = 0;
            rm->pair_count = 0;
            return;
        }
        rm->pair_count = pairs;
    }

    float max_abs = 0.0f;
    for (uint32_t i = 0; i < count; i++) {
        float ax = fabsf(v[i].x), ay = fabsf(v[i].y), az = fabsf(v[i].z);
        if (ax > max_abs) max_abs = ax;
        if (ay > max_abs) max_abs = ay;
        if (az > max_abs) max_abs = az;
    }
    float v_scale = 1.0f;
    if (max_abs > 16384.0f || (max_abs > 1e-4f && max_abs < 128.0f))
        v_scale = 16384.0f / max_abs;
    rm->v_scale = v_scale;
    rm->vert_count = count;

    memset(rm->verts, 0, pairs * sizeof(T3DVertPacked));
    for (uint32_t i = 0; i < count; i++) {
        T3DVertPacked *p = &rm->verts[i >> 1];
        int16_t px = clamp_s16(v[i].x * v_scale);
        int16_t py = clamp_s16(v[i].y * v_scale);
        int16_t pz = clamp_s16(v[i].z * v_scale);
        uint32_t rgba = argb_to_rgba8(v[i].colour);
        if ((i & 1u) == 0) {
            p->posA[0] = px; p->posA[1] = py; p->posA[2] = pz;
            p->rgbaA = rgba;
        } else {
            p->posB[0] = px; p->posB[1] = py; p->posB[2] = pz;
            p->rgbaB = rgba;
        }
    }
    data_cache_hit_writeback(rm->verts, pairs * sizeof(T3DVertPacked));

    if (g_rsp_inited) {
        rspq_block_begin();
        uint32_t done = 0;
        while (done < count) {
            uint32_t batch = count - done;
            if (batch > RSP_BATCH_VERTS) batch = RSP_BATCH_VERTS;
            t3d_vert_load(&rm->verts[done >> 1], 0, batch);
            t3d_tri_draw_unindexed(0, batch / 3u);
            done += batch;
        }
        t3d_tri_sync();
        rm->dpl = rspq_block_end();
    }
}

void nshvc_rsp_draw_mesh_now(uint32_t mesh_id, const nshvc_view *v,
                             const nshvc_instance *inst, uint32_t count,
                             float sx, float sy, float ox, float oy,
                             int br, uint8_t cull, uint8_t front_ccw,
                             uint8_t depth_keep)
{
    if (!g_rsp_inited || mesh_id == 0 || mesh_id > g_num_meshes || !v || !inst || count == 0)
        return;
    N64RspMesh *rm = &g_meshes[mesh_id - 1];
    if (!rm->verts || rm->vert_count == 0 || !rm->dpl)
        return;

    /* Note: nshvc_draw_mesh is used for solid shaded landscape meshes (trees, buildings, clouds) */
    int use_fog = !n64_cfg_fast_render();
    uint32_t haze = use_fog ? nshvc_n64_haze_rgba(80) : 0;
    nshvc_rsp_setup_view(v, sx, sy, ox, oy, br, use_fog, haze, 10000.0f, 30000.0f, 0, 0, RSP_OUT_W, RSP_OUT_H);

    rdpq_mode_begin();
        rdpq_set_mode_standard();
        rdpq_mode_zbuf(true, depth_keep == 0);
        rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
        if (use_fog)
            rdpq_mode_fog(RDPQ_FOG_STANDARD);
    rdpq_mode_end();

    /* In nshvc: front_ccw==0 means CW is front; Tiny3D CULL_BACK keeps CCW and CULL_FRONT keeps CW. */
    enum T3DDrawFlags flags = T3D_FLAG_DEPTH | T3D_FLAG_SHADED;
    if (cull == NSHVC_CULL_BACK)
        flags |= front_ccw ? T3D_FLAG_CULL_BACK : T3D_FLAG_CULL_FRONT;
    else if (cull == NSHVC_CULL_FRONT)
        flags |= front_ccw ? T3D_FLAG_CULL_FRONT : T3D_FLAG_CULL_BACK;
    t3d_state_set_drawflags(flags);

    float inv_vscale = (rm->v_scale > 0.0f) ? (N64_RSP_WORLD_SCALE / rm->v_scale) : N64_RSP_WORLD_SCALE;
    int pushed = 0;
    for (uint32_t i = 0; i < count; i++) {
        T3DMat4FP *mfp = nshvc_rsp_mat_alloc();
        if (!mfp) break;
        float s = inst[i].size * inv_vscale;
        float tx = inst[i].x * N64_RSP_WORLD_SCALE;
        float ty = inst[i].y * N64_RSP_WORLD_SCALE;
        float tz = inst[i].z * N64_RSP_WORLD_SCALE;
        T3DMat4 m = {{
            { s,    0.0f, 0.0f, 0.0f },
            { 0.0f, s,    0.0f, 0.0f },
            { 0.0f, 0.0f, s,    0.0f },
            { tx,   ty,   tz,   1.0f }
        }};
        t3d_mat4_to_fixed(mfp, &m);
        if (!pushed) {
            t3d_matrix_push(mfp);
            pushed = 1;
        } else {
            t3d_matrix_set(mfp, true);
        }
        rspq_block_run(rm->dpl);
    }
    if (pushed)
        t3d_matrix_pop(1);

    nshvc_rsp_end_frame();
}

static void ortho_flush_batch(void)
{
    if (g_ortho_batch_cnt == 0) return;
    T3DVertPacked *ring = g_ortho_ring[g_mat_frame];
    uint32_t vstart = g_ortho_batch_start;
    uint32_t vcnt = g_ortho_batch_cnt;
    T3DVertPacked *base = &ring[vstart >> 1];
    uint32_t npairs = (vcnt + 1u) >> 1;
    data_cache_hit_writeback(base, npairs * sizeof(T3DVertPacked));

    uint32_t off = 0;
    while (off < vcnt) {
        uint32_t n = vcnt - off;
        if (n > RSP_BATCH_VERTS) n = RSP_BATCH_VERTS;
        t3d_vert_load(base + (off >> 1), 0, n);
        t3d_tri_draw_unindexed(0, n / 3u);
        off += n;
    }
    t3d_tri_sync();

    g_ortho_used = (g_ortho_used + 1u) & ~1u;
    g_ortho_batch_start = g_ortho_used;
    g_ortho_batch_cnt = 0;
}

int nshvc_rsp_ortho_begin(int want_z, int want_zw, int aa_enabled)
{
    if (!g_rsp_inited || !g_ortho_ring[g_mat_frame] || !g_ortho_ident_mat)
        return 0;
    if (g_ortho_used + 3u > RSP_ORTHO_MAX_VERTS)
        return 0;

    if (!g_ortho_active) {
        static int s_vp_ortho_w = 0, s_vp_ortho_h = 0;
        if (s_vp_ortho_w != RSP_OUT_W || s_vp_ortho_h != RSP_OUT_H) {
            const float W = (float)RSP_OUT_W;
            const float H = (float)RSP_OUT_H;
            T3DMat4 matIdent;
            t3d_mat4_identity(&matIdent);
            /* Homogeneous w=256 preserves exact S16.16 precision for x*16, y*16, and 1:1 z16 matching fx_bake.
             * Vertex pz is clamped to [16..32752] so z_clip stays strictly inside (-256..+256). */
            T3DMat4 matProj = {{
                {  32.0f / W,   0.0f,               0.0f,              0.0f },
                {  0.0f,       -32.0f / H,          0.0f,              0.0f },
                {  0.0f,        0.0f,               512.0f / 32767.0f, 0.0f },
                { -256.0f,      256.0f,            -256.0f,            256.0f }
            }};
            t3d_viewport_set_area(&g_vp_ortho, 0, 0, RSP_OUT_W, RSP_OUT_H);
            g_vp_ortho.guardBandScale = 2;
            t3d_viewport_set_w_normalize(&g_vp_ortho, 128.0f, 384.0f);
            g_vp_ortho.matProj = matProj;
            t3d_viewport_set_view_matrix(&g_vp_ortho, &matIdent);
            s_vp_ortho_w = RSP_OUT_W;
            s_vp_ortho_h = RSP_OUT_H;
        }

        t3d_frame_start();
        t3d_viewport_attach(&g_vp_ortho);
        t3d_state_set_depth_offset(0);
        uint8_t amb[4] = { 255, 255, 255, 255 };
        t3d_light_set_count(0);
        t3d_light_set_exposure(1.0f);
        t3d_light_set_ambient(amb);
        rdpq_mode_fog(0);
        t3d_fog_set_enabled(false);
        t3d_matrix_push(g_ortho_ident_mat);

        g_ortho_active = 1;
        g_ortho_z = -1;
        g_ortho_zw = -1;
        g_ortho_aa = -1;
        g_ortho_used = (g_ortho_used + 1u) & ~1u;
        g_ortho_batch_start = g_ortho_used;
        g_ortho_batch_cnt = 0;
    }

    if (g_ortho_z != want_z || g_ortho_zw != want_zw || g_ortho_aa != aa_enabled) {
        ortho_flush_batch();
        rdpq_mode_begin();
            rdpq_set_mode_standard();
            rdpq_mode_antialias(aa_enabled ? AA_STANDARD : AA_NONE);
            rdpq_mode_zbuf(want_z != 0, want_zw != 0);
            rdpq_mode_combiner(RDPQ_COMBINER_SHADE);
        rdpq_mode_end();
        enum T3DDrawFlags fl = T3D_FLAG_SHADED;
        if (want_z) fl |= T3D_FLAG_DEPTH;
        t3d_state_set_drawflags(fl);
        g_ortho_z = want_z;
        g_ortho_zw = want_zw;
        g_ortho_aa = aa_enabled;
    }
    return 1;
}

int nshvc_rsp_ortho_push_tri(const float x[3], const float y[3], const uint16_t z16[3], const uint32_t rgba[3])
{
    if (!g_ortho_active || g_ortho_used + 3u > RSP_ORTHO_MAX_VERTS) return 0;
    float x0 = x[0], x1 = x[1], x2 = x[2];
    float y0 = y[0], y1 = y[1], y2 = y[2];
    if (x0 < -2040.0f || x0 > 2040.0f || x1 < -2040.0f || x1 > 2040.0f || x2 < -2040.0f || x2 > 2040.0f ||
        y0 < -2040.0f || y0 > 2040.0f || y1 < -2040.0f || y1 > 2040.0f || y2 < -2040.0f || y2 > 2040.0f)
        return 0;
    T3DVertPacked *ring = g_ortho_ring[g_mat_frame];
    uint32_t vi = g_ortho_used;
    for (int k = 0; k < 3; k++) {
        int16_t px = (int16_t)(x[k] * 16.0f);
        int16_t py = (int16_t)(y[k] * 16.0f);
        uint16_t zc = z16[k];
        if (zc < 16u) zc = 16u;
        else if (zc > 32752u) zc = 32752u;
        int16_t pz = (int16_t)zc;
        T3DVertPacked *vp = &ring[vi >> 1];
        if ((vi & 1u) == 0) {
            vp->posA[0] = px; vp->posA[1] = py; vp->posA[2] = pz;
            vp->rgbaA = rgba[k];
            vp->stA[0] = 0; vp->stA[1] = 0;
        } else {
            vp->posB[0] = px; vp->posB[1] = py; vp->posB[2] = pz;
            vp->rgbaB = rgba[k];
            vp->stB[0] = 0; vp->stB[1] = 0;
        }
        vi++;
    }
    g_ortho_used = vi;
    g_ortho_batch_cnt += 3u;
    if (g_ortho_batch_cnt >= RSP_BATCH_VERTS)
        ortho_flush_batch();
    return 1;
}

void nshvc_rsp_ortho_end(void)
{
    if (!g_ortho_active) return;
    ortho_flush_batch();
    t3d_matrix_pop(1);
    nshvc_rsp_end_frame();
    g_ortho_active = 0;
}
