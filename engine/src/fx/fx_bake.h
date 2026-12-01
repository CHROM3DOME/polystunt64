/*
 * fx_bake.h: Pre-baked static course geometry for Tiny3D RSP hardware acceleration.
 */
#ifndef PS64_FX_BAKE_H
#define PS64_FX_BAKE_H

#include <stdint.h>
#include "fx/fx_real.h"
#include "nshvc/nshvc.h"
#include "object/object.h"

#ifdef N64

void fx_bake_init(void);
void fx_bake_course(int course, int has_water, float water_y);
void fx_bake_free(void);

int  fx_bake_is_baked(const Object *o);
int  fx_bake_active_for_course(int course);
int  fx_bake_has_course(void);
int  fx_bake_is_frame_pick_model(uint16_t shape);

void fx_bake_clear_frame_views(void);
void fx_bake_add_frame_view(const nshvc_view *v, int horizon_row,
                            int clip_x0, int clip_y0, int clip_x1, int clip_y1);
void fx_bake_clear_water(void);
void fx_bake_set_water(float water_y, float bed_y, uint32_t water_argb_a, uint32_t water_argb_b,
                       uint32_t bed_argb, int under);
void fx_bake_clear_wheels(void);
void fx_bake_add_wheel(const float pos[3], const float view[3][3], float scale, uint8_t pal_hi,
                       float cx, float cy, float fx, float fy);
void fx_bake_clear_trees(void);
int  fx_bake_has_tree_geom(int paint_idx, uint32_t paint_gen);
void fx_bake_set_tree_geom(int paint_idx, uint32_t paint_gen,
                           const int16_t (*pos)[3], const float (*tri_nrm)[3], uint32_t vcount,
                           const float light[3], const float *from_th, const uint8_t *colours, int ncolours);
int  fx_bake_add_tree(int paint_idx, uint32_t paint_gen, uint8_t pal_hi,
                      const float pos[3], const float view[3][3], float scale,
                      float cx, float cy, float fx, float fy);
void fx_bake_clear_inst_models(void);
int  fx_bake_try_instance_model(uint16_t model_flags);

void fx_bake_get_perf(uint16_t *ch_drawn, uint16_t *ch_total,
                      uint16_t *inst_drawn, uint16_t *wheels_drawn,
                      uint16_t *trees_drawn);

/* Register collision planes for baked road pieces touching active car wheels */
void fx_bake_track_collision(const fx_real eye[3], const fx_real view_rows[3][3]);

#else

static inline void fx_bake_init(void) {}
static inline void fx_bake_course(int course, int has_water, float water_y) { (void)course; (void)has_water; (void)water_y; }
static inline void fx_bake_free(void) {}
static inline int  fx_bake_is_baked(const Object *o) { (void)o; return 0; }
static inline int  fx_bake_active_for_course(int course) { (void)course; return 0; }
static inline int  fx_bake_has_course(void) { return 0; }
static inline int  fx_bake_is_frame_pick_model(uint16_t shape) { (void)shape; return 0; }
static inline void fx_bake_clear_frame_views(void) {}
static inline void fx_bake_clear_water(void) {}
static inline void fx_bake_set_water(float wy, float by, uint32_t wa, uint32_t wb, uint32_t ba, int u)
{ (void)wy; (void)by; (void)wa; (void)wb; (void)ba; (void)u; }
static inline void fx_bake_clear_wheels(void) {}
static inline void fx_bake_add_wheel(const float pos[3], const float view[3][3], float scale, uint8_t pal_hi,
                                     float cx, float cy, float fx, float fy)
{ (void)pos; (void)view; (void)scale; (void)pal_hi; (void)cx; (void)cy; (void)fx; (void)fy; }
static inline void fx_bake_clear_trees(void) {}
static inline int  fx_bake_has_tree_geom(int paint_idx, uint32_t paint_gen) { (void)paint_idx; (void)paint_gen; return 0; }
static inline void fx_bake_set_tree_geom(int paint_idx, uint32_t paint_gen,
                                         const int16_t (*pos)[3], const float (*tri_nrm)[3], uint32_t vcount,
                                         const float light[3], const float *from_th, const uint8_t *colours, int ncolours)
{ (void)paint_idx; (void)paint_gen; (void)pos; (void)tri_nrm; (void)vcount; (void)light; (void)from_th; (void)colours; (void)ncolours; }
static inline int  fx_bake_add_tree(int paint_idx, uint32_t paint_gen, uint8_t pal_hi,
                                    const float pos[3], const float view[3][3], float scale,
                                    float cx, float cy, float fx, float fy)
{ (void)paint_idx; (void)paint_gen; (void)pal_hi; (void)pos; (void)view; (void)scale; (void)cx; (void)cy; (void)fx; (void)fy; return 0; }
static inline void fx_bake_add_frame_view(const nshvc_view *v, int horizon_row,
                                          int clip_x0, int clip_y0, int clip_x1, int clip_y1)
{ (void)v; (void)horizon_row; (void)clip_x0; (void)clip_y0; (void)clip_x1; (void)clip_y1; }
static inline void fx_bake_track_collision(const fx_real eye[3], const fx_real view_rows[3][3])
{ (void)eye; (void)view_rows; }
static inline void fx_bake_clear_inst_models(void) {}
static inline int  fx_bake_try_instance_model(uint16_t model_flags) { (void)model_flags; return 0; }
static inline void fx_bake_get_perf(uint16_t *ch_drawn, uint16_t *ch_total,
                                    uint16_t *inst_drawn, uint16_t *wheels_drawn,
                                    uint16_t *trees_drawn)
{
    if (ch_drawn)     *ch_drawn = 0;
    if (ch_total)     *ch_total = 0;
    if (inst_drawn)   *inst_drawn = 0;
    if (wheels_drawn) *wheels_drawn = 0;
    if (trees_drawn)  *trees_drawn = 0;
}

#endif

#endif
