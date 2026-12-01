/*
 * nshvc_rsp_n64.h: Tiny3D RSP hardware-accelerated 3D bridge for N64.
 */
#ifndef NSHVC_RSP_N64_H
#define NSHVC_RSP_N64_H

#include <stdint.h>
#include <libdragon.h>
#include <t3d/t3d.h>
#include "nshvc/nshvc.h"

/* Unified world scale: 16 PolyStunt 64 units = 1.0 Tiny3D unit */
#define N64_RSP_WORLD_SCALE     (1.0f / 16.0f)
#define N64_RSP_Z_NEAR_FX       16.0f
#define N64_RSP_Z_FAR_FX        32768.0f
#define N64_RSP_Z_NEAR_T3D      (N64_RSP_Z_NEAR_FX * N64_RSP_WORLD_SCALE)
#define N64_RSP_Z_FAR_T3D       (N64_RSP_Z_FAR_FX  * N64_RSP_WORLD_SCALE)

/* Shared 16-bit Z mapping between Tiny3D RSP and CPU rdpq_triangle (z16 in [0..32720]) */
#define N64_Z_BASE_SHARED       32735.984f
#define N64_Z_SLOPE_SHARED      523775.75f

void nshvc_rsp_init(void);
void nshvc_rsp_set_resolution(int w, int h);
int  nshvc_rsp_out_w(void);
int  nshvc_rsp_out_h(void);
void nshvc_rsp_begin_frame_ring(void);
void nshvc_rsp_release_mesh_bufs(void);
T3DMat4FP *nshvc_rsp_mat_alloc(void);
T3DViewport *nshvc_rsp_viewport(void);

/* Configure Tiny3D viewport, camera, projection, ambient fade, and optional horizon fog.
 * clip rect is in 320x240 framebuffer pixels (pass 0,0,320,240 for full screen). */
void nshvc_rsp_setup_view(const nshvc_view *v,
                          float sx, float sy, float ox, float oy,
                          int br, int use_fog, uint32_t fog_rgba,
                          float fog_near_fx, float fog_far_fx,
                          int clip_x0, int clip_y0, int clip_x1, int clip_y1);

void nshvc_rsp_end_frame(void);

/* Optional pre-3D hook called right after Z-clear and before CPU draw list */
typedef void (*nshvc_rsp_pre_3d_fn)(float sx, float sy, float ox, float oy, int br);
void nshvc_rsp_set_pre_3d(nshvc_rsp_pre_3d_fn fn);
void nshvc_rsp_run_pre_3d(float sx, float sy, float ox, float oy, int br);
void nshvc_rsp_set_post_3d(nshvc_rsp_pre_3d_fn fn);
void nshvc_rsp_run_post_3d(float sx, float sy, float ox, float oy, int br);
int  nshvc_rsp_has_post_3d(void);

/* Execute a queued nshvc_mesh draw on the Tiny3D RSP */
void nshvc_rsp_draw_mesh_now(uint32_t mesh_id, const nshvc_view *v,
                             const nshvc_instance *inst, uint32_t count,
                             float sx, float sy, float ox, float oy,
                             int br, uint8_t cull, uint8_t front_ccw,
                             uint8_t depth_keep);

/* Screen-space orthographic Tiny3D RSP batcher for flat/shaded triangles (replaces slow CPU rdpq_triangle) */
int  nshvc_rsp_ortho_begin(int want_z, int want_zw, int aa_enabled);
int  nshvc_rsp_ortho_push_tri(const float x[3], const float y[3], const uint16_t z16[3], const uint32_t rgba[3]);
void nshvc_rsp_ortho_end(void);

/* Accessors exposed by nshvc_n64.c */
uint32_t nshvc_n64_pal_ver(void);
uint32_t nshvc_n64_pal_raw_rgba(uint8_t idx);
int nshvc_n64_get_image(uint32_t img_id, surface_t *out_surf);
uint16_t *nshvc_n64_tlut(void);
uint32_t nshvc_n64_haze_rgba(int horizon_row_base);

#endif
