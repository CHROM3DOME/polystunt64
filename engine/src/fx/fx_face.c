/*
 * fx_face.c: the race's shapes in floats (plan stage 10, "Stage 10's 3D").
 *
 * The frame program decides what is drawn: which objects, which level of
 * detail, which faces face the eye, their order and materials. Where it is
 * drawn is made here, from the view-space points, unrounded and unheld:
 *
 *   FxModelProject   each point's view-space sum (the model's point at
 *                    $0340 + 6i plus the object's place at $0026-$002A, in
 *                    16 bits as the chip adds them) is kept by its record
 *                    $04E4 + 6i (fx_face_point);
 *   FxModelFaces     each face that faces the eye: its points and texels
 *                    (fx_face_begin, fx_face_vertex), then its material
 *                    (fx_face_end), which makes its shape;
 *   FxDrawList       the shapes drawn in order (fx_draw.c).
 *
 * The chip's own clip, projection to whole pixels and queue are not used:
 * whether a face is seen is decided here, in floats.
 *
 * A shape is the face clipped against a near plane in view space,
 * projected x = cx + 128 X / Z, y = cy + 128 Y / Z, clipped against the
 * view's rectangle, and fanned. A textured face is cut by planes of equal
 * depth until each piece's far over near depth is at most 1.25, so each
 * piece's texture, laid on by the GPU across the screen, stays near its
 * place in space. Nothing here makes a pixel.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "data/cart.h"
#include "fx/fx.h"
#include "fx/fx_bake.h"
#include "fx/fx_draw.h"
#include "fx/fx_face.h"
#include "fx/fx_far.h"
#include "fx/fx_ground.h"
#include "fx/fx_track.h"
#ifdef N64
#include "n64_config.h"
#include "video/video.h"
#endif

#ifdef N64
static inline fx_real fast_ldexp(fx_real v, int s)
{
    static const fx_real pow2_tbl[33] = {
        1.0 / 65536.0, 1.0 / 32768.0, 1.0 / 16384.0, 1.0 / 8192.0,
        1.0 / 4096.0,  1.0 / 2048.0,  1.0 / 1024.0,  1.0 / 512.0,
        1.0 / 256.0,   1.0 / 128.0,   1.0 / 64.0,    1.0 / 32.0,
        1.0 / 16.0,    1.0 / 8.0,     1.0 / 4.0,     1.0 / 2.0,
        1.0,
        2.0, 4.0, 8.0, 16.0, 32.0, 64.0, 128.0, 256.0,
        512.0, 1024.0, 2048.0, 4096.0, 8192.0, 16384.0, 32768.0, 65536.0
    };
    if (s >= -16 && s <= 16)
        return v * pow2_tbl[s + 16];
    return fx_ldexp(v, s);
}
#define ldexp(v, s) fast_ldexp((v), (s))
#undef fx_ldexp
#define fx_ldexp(v, s) fast_ldexp((v), (s))
#else
#define fast_ldexp ldexp
#endif

enum {
    POINTS = 256,               /* a model's point records ($04E4 + 6i, i a byte) */
    MOST = 64,                  /* a face's points: the chip's are 2 to 8, a solid's cap up to 60 */
    WORK = MOST + 8,            /* each clip adds at most one */
#ifdef N64
    SHAPES = 384,
    CORNERS = 4096,
#else
    SHAPES = 512,
    CORNERS = 32768,
#endif
    TABLE = 0x04E4
};

#define FOCAL 128.0             /* FxRatioClamp: (R1 / 2) * 256 / R3; the far table the same */
#define NEAR_Z 1.0              /* the near plane: the chip's clip is at 0, its depth 0 taken as 1 */
#define CUT 1.25                /* a textured piece's far over near depth */
#define CHIP_FAR 17406.0        /* $43FE: the depth FxModelProject's far table stops at */
#define HOLE_LEAST 4096.0       /* a hole in the water: at least this much of the plane (64 x 64) */

/* A word of the chip's RAM, read without moving its last RAM address. */
static uint16_t word(uint16_t a)
{
    return (uint16_t)(fx_ram[fx_ram_at(a)] | fx_ram[fx_ram_at((uint16_t)(a ^ 1))] << 8);
}

/* ---- the points, as the frame program projected them ---- */

static struct {
    fx_real x, y, z;
    uint32_t made;
} point[POINTS];
static uint32_t projection;

static FxSurveyPoint survey_sink;
static FxSurveyFace survey_face;
static void *survey_context;

#ifdef N64
extern int fx_solid_hiding(void);
static fx_real sprite_depth_bias;
static int sprite_depth_keep;
static FxBakeFaceFn bake_fn;
static void *bake_ctx;
static float bake_ahead = 256.0f;
static int bake_unculled;
static int bake_saw_dynamic, bake_saw_frame_pick, bake_saw_mat_pick;
static uint8_t bake_fp_mod, bake_mp_mask;
static uint8_t bake_flag_idx;
static float bake_facing_n[256][3];
static uint16_t bake_facing_cnt;

void fx_face_bake_set(FxBakeFaceFn fn, void *ctx, float ahead)
{
    bake_fn = fn;
    bake_ctx = ctx;
    bake_ahead = ahead;
    if (!fn)
        bake_unculled = 0;
    bake_saw_dynamic = 0;
    bake_saw_frame_pick = 0;
    bake_saw_mat_pick = 0;
    bake_fp_mod = 0;
    bake_mp_mask = 0;
    bake_facing_cnt = 0;
}
void fx_face_bake_set_unculled(int on) { bake_unculled = (on != 0); }
int  fx_face_baking(void) { return bake_fn != NULL; }
int  fx_face_surveying(void) { return survey_face != NULL; }
void fx_face_bake_mark_dynamic(void) { bake_saw_dynamic = 1; }
void fx_face_bake_mark_frame_pick(void) { bake_saw_frame_pick = 1; }
void fx_face_bake_mark_mat_pick(void) { bake_saw_mat_pick = 1; }
void fx_face_bake_note_frame_pick(uint8_t count)
{
    bake_saw_frame_pick = 1;
    if (count > 0) {
        if (bake_fp_mod == 0) {
            bake_fp_mod = count;
        } else {
            uint16_t a = bake_fp_mod, b = count;
            while (b) { uint16_t t = a % b; a = b; b = t; }
            uint32_t lcm = ((uint32_t)bake_fp_mod / a) * (uint32_t)count;
            bake_fp_mod = (uint8_t)(lcm > 64u ? 64u : lcm);
        }
    }
}
void fx_face_bake_note_mat_pick(uint8_t mask)
{
    bake_saw_mat_pick = 1;
    bake_mp_mask |= mask;
}
uint8_t fx_face_bake_fp_mod(void) { return bake_fp_mod; }
uint8_t fx_face_bake_mp_mask(void) { return bake_mp_mask; }
int  fx_face_bake_saw_dynamic(void) { return bake_saw_dynamic; }
int  fx_face_bake_saw_frame_pick(void) { return bake_saw_frame_pick; }
int  fx_face_bake_saw_mat_pick(void) { return bake_saw_mat_pick; }
void fx_face_bake_clear_flags(void) { bake_saw_dynamic = 0; bake_saw_frame_pick = 0; bake_saw_mat_pick = 0; bake_fp_mod = 0; bake_mp_mask = 0; bake_facing_cnt = 0; }
void fx_face_bake_reset_facing(void) { bake_facing_cnt = 0; }
void fx_face_bake_set_flag_index(uint8_t idx) { bake_flag_idx = idx; }
int  fx_face_bake_get_facing(uint8_t idx, float out_n[3])
{
    if (idx >= bake_facing_cnt) return 0;
    out_n[0] = bake_facing_n[idx][0];
    out_n[1] = bake_facing_n[idx][1];
    out_n[2] = bake_facing_n[idx][2];
    return (out_n[0] != 0.0f || out_n[1] != 0.0f || out_n[2] != 0.0f);
}
#endif

void fx_face_survey(FxSurveyPoint point, FxSurveyFace face, void *context)
{
    survey_sink = point;
    survey_face = face;
    survey_context = context;
}

/* ---- the corners made exactly (docs/polystunt64/native/DEPTH.md, 1) ----

   The chip turns a model's points in fixed point (command $04's, below
   detail 3, by a matrix packed into bytes) and rounds each sum to a whole
   unit, and halves a far object's place and turn besides, so faces on one
   plane come out up to 3 apart. Each corner is made again here in double
   from what the chip made it from: the point as its point command read it
   (fx_face_source: its bytes times the model's scale, or its words), turned
   by the object's turn (its angles with their fractions, the rows the
   chip's FxMatrixFromAngles01 makes of them, transposed; flag $2000 takes
   the world's up out after it, as the chip flattens a shadow) and the
   view's (the same rows of the view's angles at $00DE), plus the object's
   place from the eye in the world's axes (its draw record's, whole:
   fx_far_exact_place) turned by the view. The view's turn is taken only
   while the chip's own at $00E4 is it, within VIEW_STEPS of its 32768ths:
   the ground's survey draws with its own (the identity, thousands off).
   The chip's own is the same view with its arithmetic's error
   (FxMatrixFromAngles01): each sine and cosine from a 256-step table
   interpolated in a straight line, at most 2.5 of its 32768ths short of
   the curve, and the table's rounding half more; an entry is two products
   of up to three of them, each product rounded, so up to 19 off. VIEW_STEPS
   was 8: a picture in 21 to 43 had an entry 8 to 10.8 off (the race in
   both views, 2026-11-13: logged 4,877 pictures), its objects then all
   drawn from the chip's rounded corners, the cars unseated and dropped a
   tyre's radius into the road for that picture. An object whose place is
   not known keeps the chip's corners. */

enum { VIEW_ANGLES = 0x00DE, VIEW_MATRIX = 0x00E4, POINTS_AT = 0x0340, VIEW_STEPS = 24 };

static struct {
    fx_real place[3];            /* the object's place in view space */
    int known;                  /* the object FxObjectsDraw took last has an exact place */
    fx_real view[3][3];          /* the view's turn: row k, world axis k in view space */
    fx_real chip_z;              /* its depth as the chip has it (its draw record's, whole): when not known */
    uint16_t object;            /* its object (fx_far_object), 0 none */
    uint8_t decal_lift;
} object_now;
static struct {
    int on;                     /* this model's corners are made exactly */
    uint32_t made;              /* the model's count, which its sources carry */
    fx_real turn[3][3];          /* row i, model axis i in view space */
} exact;
#ifdef N64
static int object_now_tunnel, object_now_cap, object_now_want_back;
static uint16_t object_now_shape;
static void reset_walked_state(void);
int fx_face_want_back(void) { return object_now_want_back; }
#else
int fx_face_want_back(void) { return 0; }
#endif
static struct {
    fx_real v[3];
    uint32_t made;
} source[POINTS];

/* the car being seated (docs/polystunt64/native/DEPTH.md, 5: below) */
static struct {
    uint16_t car;               /* the car the object being drawn belongs to (fx_far_car); 0 none */
    int tyre;
} seat_now;
static struct {
    uint16_t car;
    int n;                      /* its tyres seated so far */
    fx_real sum[3];              /* their moves' sum, in view space */
    fx_real radius;              /* their radius */
} seated;
static uint16_t lay_cached_car;
static int lay_cached_ok;
static fx_real lay_cached_up[3], lay_cached_n[3], lay_cached_d;
#ifdef N64
#define LAY_FALLBACK_SLOTS 8
static struct {
    uint16_t car;
    fx_real  last_h;
    uint8_t  stale;
} lay_fb[LAY_FALLBACK_SLOTS];

static void lay_fb_save(uint16_t car, fx_real h)
{
    if (h < (fx_real)0.0) h = (fx_real)0.0;
    else if (h > (fx_real)80.0) h = (fx_real)80.0;
    int empty = -1;
    for (int i = 0; i < LAY_FALLBACK_SLOTS; i++) {
        if (lay_fb[i].car == car) {
            lay_fb[i].last_h = h;
            lay_fb[i].stale = 0;
            return;
        }
        if (lay_fb[i].car == 0 && empty < 0)
            empty = i;
    }
    int idx = (empty >= 0) ? empty : 0;
    if (empty < 0) {
        for (int i = 1; i < LAY_FALLBACK_SLOTS; i++) {
            if (lay_fb[i].stale > lay_fb[idx].stale)
                idx = i;
        }
    }
    lay_fb[idx].car = car;
    lay_fb[idx].last_h = h;
    lay_fb[idx].stale = 0;
}

static int lay_fb_find(uint16_t car, fx_real *out_h)
{
    for (int i = 0; i < LAY_FALLBACK_SLOTS; i++) {
        if (lay_fb[i].car == car && lay_fb[i].stale <= 4u) {
            *out_h = lay_fb[i].last_h;
            return 1;
        }
    }
    return 0;
}
#endif


static fx_real turn_of(uint16_t word) { return (fx_real)word * (2.0 * M_PI / 65536.0); }

/* The scale the corners of what is drawn now are at: whole for an object
   made exactly, else the chip's, halved fx_far_shift() times (a far
   object's) */
static int corner_shift(void) { return object_now.known ? 0 : fx_far_shift(); }

#ifdef N64
static fx_real sin_tbl[257];
static int sin_tbl_ready = 0;

static void sin_tbl_init(void)
{
    for (int i = 0; i < 256; i++)
        sin_tbl[i] = fx_sin(i * (2.0 * M_PI / 256.0));
    sin_tbl[256] = 0.0;
    sin_tbl_ready = 1;
}

static inline void fast_sincos_u16(uint16_t w, fx_real *s, fx_real *c)
{
    if (!sin_tbl_ready)
        sin_tbl_init();
    unsigned idx = w >> 8;
    fx_real f = (fx_real)(w & 0xFFu) * (1.0 / 256.0);
    fx_real s0 = sin_tbl[idx], s1 = sin_tbl[idx + 1];
    unsigned cidx = (idx + 64u) & 255u;
    fx_real c0 = sin_tbl[cidx], c1 = sin_tbl[cidx + 1];
    *s = s0 + (s1 - s0) * f;
    *c = c0 + (c1 - c0) * f;
}

static void rows_of_u16(uint16_t wz, uint16_t wx, uint16_t wy, fx_real m[3][3])
{
    fx_real sz, cz, sx, cx, sy, cy;
    fast_sincos_u16(wz, &sz, &cz);
    fast_sincos_u16(wx, &sx, &cx);
    fast_sincos_u16(wy, &sy, &cy);

    m[0][0] = sx * sy * sz + cx * cy; m[0][1] = sx * cy * sz - cx * sy; m[0][2] = sx * cz;
    m[1][0] = sy * cz;                m[1][1] = cy * cz;                m[1][2] = -sz;
    m[2][0] = cx * sy * sz - sx * cy; m[2][1] = cx * cy * sz + sx * sy; m[2][2] = cx * cz;
}

void fx_face_rows_of_angles(uint8_t pitch, uint8_t heading, uint8_t roll, fx_real m[3][3])
{
    rows_of_u16((uint16_t)-(int)((uint16_t)pitch << 8),
                (uint16_t)-(int)((uint16_t)heading << 8),
                (uint16_t)-(int)((uint16_t)roll << 8), m);
}
#endif

/* FxMatrixFromAngles01's rows of the angles at $0020 (z), $0022 (x) and
   $0024 (y): row k is axis k's image */
static void rows_of(fx_real z, fx_real x, fx_real y, fx_real m[3][3])
{
    fx_real sz = fx_sin(z), cz = fx_cos(z), sx = fx_sin(x), cx = fx_cos(x), sy = fx_sin(y), cy = fx_cos(y);

    m[0][0] = sx * sy * sz + cx * cy; m[0][1] = sx * cy * sz - cx * sy; m[0][2] = sx * cz;
    m[1][0] = sy * cz;                m[1][1] = cy * cz;                m[1][2] = -sz;
    m[2][0] = cx * sy * sz - sx * cy; m[2][1] = cx * cy * sz + sx * sy; m[2][2] = cx * cz;
}

/* the view's turn from its angles, when the chip's own at $00E4 is it */
static int view_of(fx_real e[3][3])
{
    int i, j;

#ifdef N64
    static int cache_init = 0, cached_ok = 0;
    static uint16_t cached_a0 = 0, cached_a1 = 0, cached_a2 = 0;
    static uint8_t cached_vm[18];
    static fx_real cached_e[3][3];
    uint16_t a0 = word(VIEW_ANGLES);
    uint16_t a1 = word((uint16_t)(VIEW_ANGLES + 2));
    uint16_t a2 = word((uint16_t)(VIEW_ANGLES + 4));

    if (cache_init && a0 == cached_a0 && a1 == cached_a1 && a2 == cached_a2 &&
        memcmp(&fx_ram[VIEW_MATRIX], cached_vm, 18) == 0) {
        memcpy(e, cached_e, sizeof cached_e);
        return cached_ok;
    }
    rows_of_u16(a0, a1, a2, cached_e);
    cached_ok = 1;
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++)
            if (fx_fabs(cached_e[i][j] - (int16_t)word((uint16_t)(VIEW_MATRIX + 6 * i + 2 * j)) / 32768.0) > VIEW_STEPS / 32768.0)
                cached_ok = 0;
    cached_a0 = a0; cached_a1 = a1; cached_a2 = a2;
    memcpy(cached_vm, &fx_ram[VIEW_MATRIX], 18);
    cache_init = 1;
    memcpy(e, cached_e, sizeof cached_e);
    return cached_ok;
#else
    rows_of(turn_of(word(VIEW_ANGLES)), turn_of(word((uint16_t)(VIEW_ANGLES + 2))), turn_of(word((uint16_t)(VIEW_ANGLES + 4))), e);
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++)
            if (fx_fabs(e[i][j] - (int16_t)word((uint16_t)(VIEW_MATRIX + 6 * i + 2 * j)) / 32768.0) > VIEW_STEPS / 32768.0)
                return 0;
    return 1;
#endif
}

void fx_face_object(uint16_t record)
{
    fx_real rel[3];
    int in_view = 0, j, k;

    object_now.known = 0;
    object_now.decal_lift = 0;
#ifdef N64
    sprite_depth_bias = 0;
    sprite_depth_keep = 0;
    object_now_tunnel = 0;
    object_now_cap = 0;
    object_now_want_back = 0;
    object_now_shape = 0;
    reset_walked_state();
#endif
    object_now.chip_z = record ? fx_ldexp((int16_t)(fx_ram[(uint16_t)(record + 0x14)] | fx_ram[(uint16_t)(record + 0x15)] << 8),
                                      fx_far_shift()) : 0;     /* its view-space Z, as fx_ground.c reads a record's */
    seat_now.car = 0;
    seat_now.tyre = 0;
#ifdef N64
    if (bake_fn || survey_sink) {
        object_now.place[0] = 0;
        object_now.place[1] = 0;
        object_now.place[2] = bake_fn
            ? bake_ahead
            : (fx_real)(int16_t)(fx_ram[(uint16_t)(record + 0x14)] | (fx_ram[(uint16_t)(record + 0x15)] << 8));
        memset(object_now.view, 0, sizeof object_now.view);
        object_now.view[0][0] = object_now.view[1][1] = object_now.view[2][2] = 1.0f;
        object_now.known = 1;
        object_now.object = 0;
        return;
    }
    if (record) {
        uint16_t shape = (uint16_t)(fx_ram[(uint16_t)(record + 0x08)] | (fx_ram[(uint16_t)(record + 0x09)] << 8));
        object_now_shape = shape;
        if (shape && fx_bake_is_frame_pick_model(shape))
            object_now.decal_lift = 1;
        if (shape && fx_ground_is_tunnel_shape(shape))
            object_now_tunnel = 1;
        if (shape && fx_ground_is_cap_shape(shape))
            object_now_cap = 1;
        if (shape && fx_ground_want_back_shape(shape))
            object_now_want_back = 1;
    }
#endif
    {
        /* a piece that may be seen through about the player's car, known by
           its object (fx_draw.c); no car's */
        int tyre;
        uint16_t object = record ? fx_far_object(record) : 0;

        object_now.object = object;
        fx_draw_piece(object && !(record ? fx_far_car(record, &tyre) : 0) ? object : 0);
    }
    if (!fx_far_exact_place(record, rel, &in_view) || !view_of(object_now.view))
        return;
    for (j = 0; j < 3; j++) {
        object_now.place[j] = in_view ? rel[j] : 0;
        if (!in_view)
            for (k = 0; k < 3; k++)
                object_now.place[j] += rel[k] * object_now.view[k][j];
    }
    object_now.known = 1;
    seat_now.car = 0;
    seat_now.tyre = 0;
    seat_now.car = fx_far_car(record, &seat_now.tyre);
    if (seat_now.car && !seat_now.tyre) {
#ifdef N64
        int is_ftype = (object_now_shape == 0xA200 || object_now_shape == 0xA7E8);
#endif
        if (seated.car == seat_now.car && seated.n) {
#ifdef N64
            fx_real body_scale = is_ftype ? (fx_real)0.45 : (fx_real)1.0;
            for (j = 0; j < 3; j++)
                object_now.place[j] += body_scale * (seated.sum[j] / seated.n);
#else
            for (j = 0; j < 3; j++)
                object_now.place[j] += seated.sum[j] / seated.n;
#endif
        } else {
            fx_real up[3] = { -object_now.view[1][0], -object_now.view[1][1], -object_now.view[1][2] };
            fx_real gn[3], gd;
            if (fx_track_ground(seat_now.car, 0, object_now.place, up, gn, &gd)) {
                fx_real gh = gn[0] * object_now.place[0] + gn[1] * object_now.place[1] + gn[2] * object_now.place[2] - gd;
#ifdef N64
                fx_real target_h = is_ftype ? (fx_real)18.0 : (fx_real)40.0;
#else
                fx_real target_h = (fx_real)40.0;
#endif
                fx_real move = target_h - gh;
                if (move > (fx_real)0.0 && move < (fx_real)80.0) {
                    for (j = 0; j < 3; j++)
                        object_now.place[j] += move * gn[j];
                }
            }
        }
    }
}

/* ---- the cars seated on the road (docs/polystunt64/native/DEPTH.md, 5) ----

   The game places a car's tyres with their middles on the road and builds
   its body and shadow as low (measured 2026-11-12: tyre middles 7 under to
   9 over the road, a radius of 40.25; the body's lowest 1 to 17 under; the
   shadow 31 to 66 under), which the original hid by painting the cars after
   the road. With the depth test the cars are drawn after the course (the
   merged pass's order), so the track under them is known: the collision
   models of the pieces drawn, the ground the game drives them on
   (fx_track.c), never a face only drawn on or near it. Each tyre is moved
   along the normal of the ground under its middle to its radius over it
   (fx_face_seat_tyre); the car's other
   parts are moved by its tyres' mean move; and a face of the car whose
   corners then all lie no more than SHADOW_OVER of a tyre's radius over
   the ground under its middle (the shadow: its two faces measured 39 to 58
   under the tyres' middles, tilted with the car; the body's lowest 15 and
   its one level face, the roof, 130 over) is laid on that ground, each
   corner along the world's up, where the layers draw it over the road as
   the original drew it. */

#define SHADOW_OVER 0.3

/* the world's up in view space (world y is down: its row 1 negated) */
static void up_of(const fx_real e[3][3], fx_real up[3])
{
    int k;

    for (k = 0; k < 3; k++)
        up[k] = -e[1][k];
}

int fx_face_seat_tyre(float pos[3], fx_real radius)
{
    fx_real p[3] = { pos[0], pos[1], pos[2] }, up[3], n[3], d, h, move;
    int k;

    if (!object_now.known || !seat_now.car || !seat_now.tyre)
        return 0;
    if (seated.car != seat_now.car) {
        seated.car = seat_now.car;
        seated.n = 0;
        seated.sum[0] = seated.sum[1] = seated.sum[2] = 0;
    }
    up_of(object_now.view, up);
    if (!fx_track_ground(seat_now.car, object_now.object, p, up, n, &d))
        return 0;
    h = n[0] * p[0] + n[1] * p[1] + n[2] * p[2] - d;
    move = radius - h;
    if (fx_fabs(move) > (fx_real)80.0)
        return 0;
    seated.radius = radius;
    for (k = 0; k < 3; k++) {
        pos[k] = (float)(p[k] + move * n[k]);
        seated.sum[k] += move * n[k];
    }
    seated.n++;
    return 1;
}

void fx_face_picture(void)
{
    fx_track_picture();                 /* each picture's track its own, where its pieces are drawn */
    seated.car = 0;                     /* each picture's seat its own */
    seated.n = 0;
    seated.sum[0] = seated.sum[1] = seated.sum[2] = 0;
    lay_cached_car = 0;
    lay_cached_ok = 0;
#ifdef N64
    for (int i = 0; i < LAY_FALLBACK_SLOTS; i++) {
        if (lay_fb[i].car) {
            if (++lay_fb[i].stale > 4u)
                lay_fb[i].car = 0;
        }
    }
    sprite_depth_bias = 0;
    sprite_depth_keep = 0;
    object_now_tunnel = 0;
    object_now_cap = 0;
    object_now_want_back = 0;
    object_now_shape = 0;
    reset_walked_state();
#endif
}

fx_real fx_face_object_depth(void)
{
    fx_real d = object_now.known ? object_now.place[2] : object_now.chip_z;
#ifdef N64
    if (sprite_depth_bias > 0 && d > (fx_real)24.0) {
        fx_real max_pull = d - (fx_real)24.0;
        d -= (sprite_depth_bias < max_pull) ? sprite_depth_bias : max_pull;
    }
#endif
    return d;
}

#ifdef N64
int fx_face_sprite_depth_keep(void)
{
    return sprite_depth_keep;
}
#endif

int fx_face_exact_object(fx_real place[3], fx_real view[3][3])
{
    if (!object_now.known)
        return 0;
    memcpy(place, object_now.place, sizeof object_now.place);
    memcpy(view, object_now.view, sizeof object_now.view);
    return 1;
}

#ifdef N64
int fx_face_exact_model(float place[3], float turn[3][3], uint16_t *shape_out, int *is_car_out, int *is_tunnel_out)
{
    if (!object_now.known || !exact.on)
        return 0;
    for (int i = 0; i < 3; i++) {
        place[i] = (float)object_now.place[i];
        for (int j = 0; j < 3; j++)
            turn[i][j] = (float)exact.turn[i][j];
    }
    if (shape_out) *shape_out = object_now_shape;
    if (is_car_out) *is_car_out = (seat_now.car != 0);
    if (is_tunnel_out) *is_tunnel_out = (object_now_tunnel != 0);
    return 1;
}

void fx_face_tunnel_flags(int *is_cap_out, int *want_back_out)
{
    if (is_cap_out) *is_cap_out = (object_now_cap != 0);
    if (want_back_out) *want_back_out = (object_now_want_back != 0);
}
#endif

void fx_face_model(uint16_t flags)
{
    fx_real m[3][3], e[3][3];
    int i, j, k;

    exact.made++;
    exact.on = 0;
    if (!object_now.known)
        return;
    if (!view_of(e)) {                  /* not the view its place was made in: the chip's numbers throughout */
        object_now.known = 0;
        return;
    }
    /* each angle byte a word negated, its fraction between steps with it */
#ifdef N64
    if (bake_fn) {
        rows_of_u16((uint16_t)-(int)((word(0x0020) & 0xFF) << 8),
                    (uint16_t)-(int)((word(0x0022) & 0xFF) << 8),
                    (uint16_t)-(int)((word(0x0024) & 0xFF) << 8), m);
    } else {
        rows_of_u16((uint16_t)-(int)((word(0x0020) & 0xFF) << 8 | fx_angle_fraction(0)),
                    (uint16_t)-(int)((word(0x0022) & 0xFF) << 8 | fx_angle_fraction(1)),
                    (uint16_t)-(int)((word(0x0024) & 0xFF) << 8 | fx_angle_fraction(2)), m);
    }
#else
    rows_of(turn_of((uint16_t)-(int)((word(0x0020) & 0xFF) << 8 | fx_angle_fraction(0))),
            turn_of((uint16_t)-(int)((word(0x0022) & 0xFF) << 8 | fx_angle_fraction(1))),
            turn_of((uint16_t)-(int)((word(0x0024) & 0xFF) << 8 | fx_angle_fraction(2))), m);
#endif
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++)
            for (exact.turn[i][j] = 0, k = 0; k < 3; k++)
                if (k != 1 || !(flags & 0x2000))
                    exact.turn[i][j] += m[k][i] * e[k][j];
    exact.on = 1;
#ifdef N64
    if (bake_fn || survey_sink)
        return;
#endif
    if (!seat_now.car && !(flags & 0x2000)) {
#ifdef N64
        extern uint8_t g_n64_micro_prof;
        extern uint32_t g_p_trk_t;
        const int _prof_on =
#ifdef N64_MICRO_PROF
            1;
#else
            __builtin_expect(g_n64_micro_prof, 0);
#endif
        uint32_t _pt0 = 0, _pt1 = 0;
        if (_prof_on) __asm__ volatile("mfc0 %0, $9" : "=r"(_pt0));
#endif
        fx_track_piece(object_now.object, object_now.place, (const fx_real (*)[3])exact.turn);   /* the track under the cars (fx_track.c) */
#ifdef N64
        if (_prof_on) { __asm__ volatile("mfc0 %0, $9" : "=r"(_pt1)); g_p_trk_t += (_pt1 - _pt0); }
#endif
    }
}

void fx_face_source(uint16_t at, int32_t x, int32_t y, int32_t z)
{
    unsigned i = (uint16_t)(at - POINTS_AT) / 6u;

    if ((uint16_t)(at - POINTS_AT) % 6u || i >= POINTS)
        return;
    source[i].v[0] = x;
    source[i].v[1] = y;
    source[i].v[2] = z;
    source[i].made = exact.made;
}

void fx_face_point(uint16_t record, uint16_t x, uint16_t y, uint16_t z)
{
    unsigned i = (uint16_t)(record - TABLE) / 6u;

    if (survey_sink)
        survey_sink((int16_t)x, (int16_t)y, (int16_t)z, survey_context);

    if (i >= POINTS)
        return;
    if (i == 0)                         /* every projection starts at the first point */
        projection++;
    point[i].made = projection;
    if (exact.on && source[i].made == exact.made) {
        const fx_real *s = source[i].v;
        int j;

        for (j = 0; j < 3; j++) {
            fx_real v = object_now.place[j] + s[0] * exact.turn[0][j] + s[1] * exact.turn[1][j] + s[2] * exact.turn[2][j];

            if (j == 0)
                point[i].x = v;
            else if (j == 1)
                point[i].y = v;
            else
                point[i].z = v;
        }
        return;
    }
    /* a point no point command gave (none known): the chip's, at the
       corners' scale */
    point[i].x = fx_ldexp((int16_t)x, fx_far_shift() - corner_shift());
    point[i].y = fx_ldexp((int16_t)y, fx_far_shift() - corner_shift());
    point[i].z = fx_ldexp((int16_t)z, fx_far_shift() - corner_shift());
}

uint8_t fx_face_facing(uint16_t a, uint16_t b, uint16_t c, uint8_t chip)
{
    uint16_t at[3] = { a, b, c };
    unsigned i[3], k;
    fx_real det;

    for (k = 0; k < 3; k++) {
        if ((uint16_t)(at[k] - TABLE) % 6u) {
#ifdef N64
            if (bake_fn && bake_facing_cnt < 256) {
                bake_facing_n[bake_facing_cnt][0] = 0.0f;
                bake_facing_n[bake_facing_cnt][1] = 0.0f;
                bake_facing_n[bake_facing_cnt][2] = 0.0f;
                bake_facing_cnt++;
            }
#endif
            return chip;
        }
        i[k] = (uint16_t)(at[k] - TABLE) / 6u;
        if (i[k] >= POINTS || !projection || point[i[k]].made != projection) {
#ifdef N64
            if (bake_fn && bake_facing_cnt < 256) {
                bake_facing_n[bake_facing_cnt][0] = 0.0f;
                bake_facing_n[bake_facing_cnt][1] = 0.0f;
                bake_facing_n[bake_facing_cnt][2] = 0.0f;
                bake_facing_cnt++;
            }
#endif
            return chip;
        }
    }
    det = point[i[0]].x * (point[i[1]].y * point[i[2]].z - point[i[1]].z * point[i[2]].y)
        - point[i[0]].y * (point[i[1]].x * point[i[2]].z - point[i[1]].z * point[i[2]].x)
        + point[i[0]].z * (point[i[1]].x * point[i[2]].y - point[i[1]].y * point[i[2]].x);
#ifdef N64
    if (bake_fn && bake_facing_cnt < 256) {
        float ax = point[i[1]].x - point[i[0]].x, ay = point[i[1]].y - point[i[0]].y, az = point[i[1]].z - point[i[0]].z;
        float bx = point[i[2]].x - point[i[0]].x, by = point[i[2]].y - point[i[0]].y, bz = point[i[2]].z - point[i[0]].z;
        float nx = ay * bz - az * by;
        float ny = az * bx - ax * bz;
        float nz = ax * by - ay * bx;
        float len = sqrtf(nx * nx + ny * ny + nz * nz);
        if (len > 1e-6f) {
            bake_facing_n[bake_facing_cnt][0] = nx / len;
            bake_facing_n[bake_facing_cnt][1] = ny / len;
            bake_facing_n[bake_facing_cnt][2] = nz / len;
        } else {
            bake_facing_n[bake_facing_cnt][0] = 0.0f;
            bake_facing_n[bake_facing_cnt][1] = 0.0f;
            bake_facing_n[bake_facing_cnt][2] = 0.0f;
        }
        bake_facing_cnt++;
    }
#endif
    if (det == 0)
        return chip;
    return (uint8_t)((chip & 0x7F) | (det < 0 ? 0x80 : 0));
}

/* ---- the view: its centre and rectangle in the picture's pixels ---- */

typedef struct {
    fx_real cx, cy, left, right, top, bottom;
} View;

/* The words GsuParamsFromDp gives the chip: the centre, the edges (the
   right one its last column, the bottom one past its last row). */
static View view_now(void)
{
    View v;

    v.cx = (int16_t)word(0x0034);
    v.cy = (int16_t)word(0x0036);
    v.left = (int16_t)word(0x0038);
    v.right = (int16_t)word(0x003A) + 1;
    v.top = (int16_t)word(0x003C);
    v.bottom = (int16_t)word(0x003E);
    return v;
}

void fx_face_view_rect(float *left, float *right, float *top, float *bottom)
{
    View v = view_now();

    *left = (float)v.left;
    *right = (float)v.right;
    *top = (float)v.top;
    *bottom = (float)v.bottom;
}

/* A view-space point's place on the picture: x = cx + fx * X / Z,
   y = cy + fy * Y / Z, unrounded and unheld (Z in front of the near plane). */
fx_real fx_focal_x(void)
{
#ifdef N64
    if (g_n64_cfg.aspect_16_9 && (race_full_window() || race_two_full_window()))
        return (fx_real)100.0;
#endif
    return (fx_real)FOCAL;
}

fx_real fx_focal_y(void)
{
#ifdef N64
    if (g_n64_cfg.aspect_16_9 && (race_full_window() || race_two_full_window()))
        return (fx_real)116.5;
#endif
    return (fx_real)FOCAL;
}

static void place(const View *v, fx_real x, fx_real y, fx_real z, fx_real *sx, fx_real *sy)
{
    *sx = v->cx + fx_focal_x() * x / z;
    *sy = v->cy + fx_focal_y() * y / z;
}

/* The view's words for a rectangle of the screen: the edges as the chip
   has them (the right one its last column, the bottom one past its last
   row), the centre, and the frustum's planes as the original's are made
   (view.c): $92 = fx * 2^14 / the half-width, $94 = fy * 2^13 / the
   larger part above or below the centre (0x4EC4 and 0x4000 for the
   original's 208 x 128; 0x71C7 and 0x6666 for its 144 x 80). */
FxViewWords fx_view_words(int x, int y, int width, int height, int centre_y)
{
    FxViewWords w;
    int cx = x + width / 2, half_w = cx - x, half_h;
    long a, b;

    if (width - half_w > half_w)
        half_w = width - half_w;
    half_h = centre_y - y;
    if (y + height - centre_y > half_h)
        half_h = y + height - centre_y;
    if (half_w < 33)
        half_w = 33;
    if (half_h < 17)
        half_h = 17;
    a = (long)((double)fx_focal_x() * 16384.0) / half_w;
    b = (long)((double)fx_focal_y() * 8192.0) / half_h;
    w.left = (uint16_t)x;
    w.right = (uint16_t)(x + width - 1);
    w.top = (uint16_t)y;
    w.bottom = (uint16_t)(y + height);
    w.centre_x = (uint16_t)cx;
    w.centre_y = (uint16_t)centre_y;
    w.scale_32 = (uint16_t)(a > 0xFFFF ? 0xFFFF : a);
    w.scale_34 = (uint16_t)(b > 0xFFFF ? 0xFFFF : b);
    return w;
}

/* ---- the checks' count ---- */

static int checking;
static FxFaceCheck counted;

void fx_face_check_on(int o) { checking = o; }
FxFaceCheck fx_face_check(void) { return counted; }

/* A point the chip put wholly on the screen, against its own record: the
   chip floors (or for a near point ceils by sign), so within a pixel. */
static void check_point(unsigned i, const View *v)
{
    uint16_t at = (uint16_t)(TABLE + 6 * i);
    fx_real x, y, dx, dy;

    if (point[i].z <= 0 || point[i].z >= CHIP_FAR || (word((uint16_t)(at + 4)) & 0x00FF))
        return;
    place(v, point[i].x, point[i].y, point[i].z, &x, &y);
    dx = fx_fabs(x - (int16_t)word(at));
    dy = fx_fabs(y - (int16_t)word((uint16_t)(at + 2)));
    counted.vertices++;
    if (point[i].z < 256) {
        counted.near++;
        if (dx > 1.02 || dy > 1.02)
            counted.near_apart++;
    }
    /* the chip's own error: its floor, and a near point's halved pair
       (128 / z), or a far point's table entry, truncated and taken at the
       depth rounded down to even (|x| / 65536 + 128 |x| / z^2) */
    {
        fx_real z = point[i].z, bx, by;

        if (z < 256) {
            bx = by = 1.02 + FOCAL / z;
        } else {
            bx = 1.02 + fx_fabs(point[i].x) / 65536 + FOCAL * fx_fabs(point[i].x) / (z * z);
            by = 1.02 + fx_fabs(point[i].y) / 65536 + FOCAL * fx_fabs(point[i].y) / (z * z);
        }
        if (dx > bx || dy > by)
            counted.past_bound++;
    }
    if (dx > 1.02 || dy > 1.02) {
        counted.apart++;
        if (dx > counted.worst || dy > counted.worst) {
            counted.worst = dx > dy ? dx : dy;
            counted.worst_face = counted.faces;
        }
    }
}

/* ---- the face being queued ---- */

typedef struct {
    fx_real x, y, z, u, v;
} Corner3;

/* The colour FxModelMaterial chose last (fx_face_material), taken by the
   face queued next. */
typedef struct {
    int8_t kind;
    uint8_t tier;
    uint16_t index;
    float light;
    uint16_t row;               /* a lit face's shade row in its own tier's table, as the chip read it */
    int16_t sum;                /* and its light's sum before the chip's shifts */
} Tint;

static Tint chosen = { -1, 0, 0, 0, 0, 0 };

static struct {
    int open, textured, whole, n;
    View view;
    Tint tint;
    Corner3 c[MOST];
    int back;                   /* begun by fx_face_begin_back: it faces away */
} face;

static FxShape shapes[SHAPES];
static int nshapes;
static FxCorner corners[CORNERS];
static uint32_t ncorners;

static void commit(const FxMaterial *m);

/* The model's distance tier is the place of its colour table ($0052) past
   the tables' base ($004E), $88 bytes a tier (FxModelProject), or of its
   light table among the four of its set ($2C bytes each: $A1C5 near, $A275
   far). A lit face's row is kept as the nearest tier's, the haze added
   apart. */
void fx_face_material(int kind, uint16_t index, uint16_t table, uint16_t light)
{
    unsigned tier = (uint16_t)(word(0x0052) - word(0x004E)) / 0x88u;

    chosen.kind = (int8_t)kind;
    chosen.index = index;
    chosen.light = 0;
    if (kind == 1) {
        uint16_t set = table >= 0xA275 ? 0xA275 : 0xA1C5, at = (uint16_t)(set + 2 * index), own = (uint16_t)(table + 2 * index);

        tier = (uint16_t)(table - set) / 0x2Cu;
#ifdef N64
        chosen.index = (uint16_t)(cart8(3, at) | (cart8(3, (uint16_t)(at + 1)) << 8));
        chosen.light = (float)((int16_t)light * (1.0f / 1024.0f));
        chosen.row = (uint16_t)(cart8(3, own) | (cart8(3, (uint16_t)(own + 1)) << 8));
#else
        chosen.index = (uint16_t)(fx_rom_read(3, at) | fx_rom_read(3, (uint16_t)(at + 1)) << 8);
        chosen.light = (float)((int16_t)light / 1024.0);
        chosen.row = (uint16_t)(fx_rom_read(3, own) | fx_rom_read(3, (uint16_t)(own + 1)) << 8);
#endif
        chosen.sum = (int16_t)light;
    }
    chosen.tier = (uint8_t)(tier > 3 ? 3 : tier);
}

static struct {
    fx_real sx, sy, iz;
    uint32_t made;
} pt_proj[POINTS];
static uint8_t face_p_idx[MOST];
static int face_c_modified;
static View cached_m_view;
static uint32_t cached_m_view_proj = 0;
static int cached_m_shift = 0;
static fx_real cached_m_fx = (fx_real)FOCAL, cached_m_fy = (fx_real)FOCAL;

void fx_face_begin(int textured)
{
    face.back = 0;
    face.open = 1;
    face.textured = textured != 0;
    face.tint = chosen;
    chosen.kind = -1;
    face.whole = 1;
    face.n = 0;
    face_c_modified = 0;
    if (cached_m_view_proj != projection) {
        cached_m_view = view_now();
        cached_m_shift = corner_shift();
        cached_m_fx = fx_focal_x();
        cached_m_fy = fx_focal_y();
        cached_m_view_proj = projection;
    }
    face.view = cached_m_view;
    if (checking)
        counted.faces++;
}

int fx_face_is_back(void)
{
    return face.back;
}

static inline void proj_store_point(unsigned i, uint16_t record, uint16_t *out_oc)
{
    if (cached_m_view_proj != projection) {
        cached_m_view = view_now();
        cached_m_shift = corner_shift();
        cached_m_fx = fx_focal_x();
        cached_m_fy = fx_focal_y();
        cached_m_view_proj = projection;
    }
    fx_real pz = point[i].z;
    fx_real sx, sy;
    uint16_t bits = 0;
    if (pz >= NEAR_Z) {
        fx_real inv_z = 1.0f / pz;
        sx = cached_m_view.cx + cached_m_fx * point[i].x * inv_z;
        sy = cached_m_view.cy + cached_m_fy * point[i].y * inv_z;
        fx_real iz = cached_m_shift ? fast_ldexp(inv_z, -cached_m_shift) : inv_z;
        pt_proj[i].sx = sx;
        pt_proj[i].sy = sy;
        pt_proj[i].iz = iz;
        pt_proj[i].made = projection;
        if (!exact.on) {
            fx_stw(record, (uint16_t)(int16_t)sx);
            fx_stw((uint16_t)(record + 2), (uint16_t)(int16_t)sy);
        }
        if (sx < cached_m_view.left) bits |= 4;
        else if (sx >= cached_m_view.right) bits |= 8;
        if (sy < cached_m_view.top) bits |= 1;
        else if (sy >= cached_m_view.bottom) bits |= 2;
    } else {
        pt_proj[i].made = 0;
        if (!exact.on) {
            fx_stw(record, 0);
            fx_stw((uint16_t)(record + 2), 0);
        }
        bits = 16;
    }
    uint16_t oc = (uint16_t)(((0x1Fu ^ bits) << 8) | bits);
#ifdef N64
    if (bake_fn && bake_unculled)
        oc = 0x1F00;
#endif
    if (!exact.on)
        fx_stw((uint16_t)(record + 4), oc);
    *out_oc = oc;
}

void fx_face_get_screen(uint16_t record, uint16_t *bx, uint16_t *by)
{
    unsigned i = (uint16_t)(record - TABLE) / 6u;
    if (i < POINTS && pt_proj[i].made == projection) {
        *bx = (uint16_t)(int16_t)pt_proj[i].sx;
        *by = (uint16_t)(int16_t)pt_proj[i].sy;
    } else {
        *bx = fx_ldw(record);
        *by = fx_ldw((uint16_t)(record + 2));
    }
}

int fx_face_point_proj_fast(uint16_t record, uint16_t *out_oc)
{
    unsigned i = (uint16_t)(record - TABLE) / 6u;
    if ((uint16_t)(record - TABLE) % 6u || i >= POINTS) {
        *out_oc = 0x1F00;
        return 1;
    }
    if (!exact.on || source[i].made != exact.made)
        return 0;
    if (i == 0)
        projection++;
    const fx_real *s = source[i].v;
    point[i].x = object_now.place[0] + s[0] * exact.turn[0][0] + s[1] * exact.turn[1][0] + s[2] * exact.turn[2][0];
    point[i].y = object_now.place[1] + s[0] * exact.turn[0][1] + s[1] * exact.turn[1][1] + s[2] * exact.turn[2][1];
    point[i].z = object_now.place[2] + s[0] * exact.turn[0][2] + s[1] * exact.turn[1][2] + s[2] * exact.turn[2][2];
    if (survey_sink)
        survey_sink(point[i].x, point[i].y, point[i].z, survey_context);
    point[i].made = projection;
    proj_store_point(i, record, out_oc);
    return 1;
}

void fx_face_point_proj(uint16_t record, uint16_t x, uint16_t y, uint16_t z, uint16_t *out_oc)
{
    fx_face_point(record, x, y, z);
    unsigned i = (uint16_t)(record - TABLE) / 6u;
    if (i >= POINTS) {
        *out_oc = 0x1F00;
        return;
    }
    proj_store_point(i, record, out_oc);
}

void fx_face_vertex(uint8_t p, uint8_t u, uint8_t v)
{
    Corner3 *c;

    if (!face.open)
        return;
    if (face.n == MOST || point[p].made != projection || !projection) {
        face.whole = 0;
        return;
    }
    face_p_idx[face.n] = p;
    c = &face.c[face.n++];
    c->x = point[p].x;
    c->y = point[p].y;
    c->z = point[p].z;
    c->u = u;
    c->v = v;
    if (checking)
        check_point(p, &face.view);
}

/* ---- faces seen from behind (docs/polystunt64/native/DEPTH.md, 4) ----

   A face is known by its corners' places, exactly (a key of each corner's
   three doubles): two faces share an edge when their corners there are the
   same points, whatever the point's number in whichever projection of the
   model.

   A tunnel's mouth (Course 03's $E3A0 and $E3BC, logged 2026-11-17)
   closes its opening with one face, a door in the walls' colour on the
   tube's last corners, its rock face round it on the same plane: from
   outside it faced the eye, so the mouth was a solid face, and from inside
   it was drawn from behind, the tunnel's end a wall of that colour and rock
   where the outside should show (Jeff, 2026-11-17, GitHub issues 9 and 10:
   "not have black going into or out of the tunnel, but keep drawing like a
   natural tunnel look"). Such a face is a cap: every edge of it is gone
   along the same way by another face of its model not on its plane (the
   tube's floor, walls and roof, where faces closing a surface go their
   shared edges opposite ways). Of the course's shapes logged (22 shapes,
   55,000 drawn) only the two doors are caps, in every picture. An open
   model's caps are not drawn, facing the eye or not.

   The mouth's rock face is not cut round the opening: its triangles run
   across it on the door's plane, the door over them (logged 2026-11-17,
   the lines of sight out of the exit meeting $E3BC's rock from behind;
   Jeff: "it shows a rock wall. Not open at all"). So a face on a cap's
   plane that reaches outside it is drawn less the cap's polygon (the
   cap is convex: the face cut by each of its edges' planes in turn, the
   parts outside kept); one wholly inside it (the rim round the opening)
   is drawn whole. So the mouth is open. */

#ifdef N64
enum { WALKED = 112, WALKED_CORNERS = 8, HELD = 48 };
#else
enum { WALKED = 512, WALKED_CORNERS = 8, HELD = 192 };
#endif

static struct {
    int n, textured, back;
    uint32_t vhash;
    uint32_t key[WALKED_CORNERS];
    fx_real normal[3];                   /* its unit normal (Newell's), 0 for none */
    int shape;                          /* the shape it made in the queue (shapes[]); -1 none */
    unsigned age;                       /* the queue's age when it made it (queue_age) */
    Corner3 c[WALKED_CORNERS];          /* the face again, to draw it cut round a cap */
    View view;
    Tint tint;
    FxMaterial material;
} walked[WALKED];
static int nwalked, walked_lost;        /* the faces the model's walk reached; whether some did not fit */
static unsigned queue_age;              /* how many times the queue was drawn: a shape made before is gone */
static struct {
    int n, textured, walk;              /* walk: its place among the walked faces; -1 none */
    uint32_t vhash;
    View view;
    Tint tint;
    FxMaterial material;
    Corner3 c[WALKED_CORNERS];
    uint32_t key[WALKED_CORNERS];
} held[HELD];
static int nheld;
#ifdef N64
static void reset_walked_state(void)
{
    nheld = 0;
    nwalked = 0;
    walked_lost = 0;
}

typedef struct {
    __typeof__(object_now) object_now;
    __typeof__(seat_now)   seat_now;
    __typeof__(exact)      exact;
    uint32_t               projection;
    uint32_t               cached_m_view_proj;
    int                    cached_m_shift;
    int                    object_now_tunnel, object_now_cap, object_now_want_back;
    uint16_t               object_now_shape;
    fx_real                sprite_depth_bias;
    int                    sprite_depth_keep;
    int                    nshapes;
    uint32_t               ncorners;
    int                    nwalked, walked_lost, nheld;
    __typeof__(face)       face;
    Tint                   chosen;
    FxBakeFaceFn           bake_fn;
    void                  *bake_ctx;
    float                  bake_ahead;
    int                    bake_unculled;
    int                    bake_saw_dynamic, bake_saw_frame_pick, bake_saw_mat_pick;
    uint8_t                bake_fp_mod, bake_mp_mask;
    uint8_t                bake_flag_idx;
    uint16_t               bake_facing_cnt;
    float                  bake_facing_n[256][3];
} FxBakeSnap;

static FxBakeSnap s_bake_snap;
static int s_bake_snap_active;

void fx_face_push_bake_snap(void)
{
    if (s_bake_snap_active)
        return;
    s_bake_snap.object_now = object_now;
    s_bake_snap.seat_now = seat_now;
    s_bake_snap.exact = exact;
    s_bake_snap.projection = projection;
    s_bake_snap.cached_m_view_proj = cached_m_view_proj;
    s_bake_snap.cached_m_shift = cached_m_shift;
    s_bake_snap.object_now_tunnel = object_now_tunnel;
    s_bake_snap.object_now_cap = object_now_cap;
    s_bake_snap.object_now_want_back = object_now_want_back;
    s_bake_snap.object_now_shape = object_now_shape;
    s_bake_snap.sprite_depth_bias = sprite_depth_bias;
    s_bake_snap.sprite_depth_keep = sprite_depth_keep;
    s_bake_snap.nshapes = nshapes;
    s_bake_snap.ncorners = ncorners;
    s_bake_snap.nwalked = nwalked;
    s_bake_snap.walked_lost = walked_lost;
    s_bake_snap.nheld = nheld;
    s_bake_snap.face = face;
    s_bake_snap.chosen = chosen;
    s_bake_snap.bake_fn = bake_fn;
    s_bake_snap.bake_ctx = bake_ctx;
    s_bake_snap.bake_ahead = bake_ahead;
    s_bake_snap.bake_unculled = bake_unculled;
    s_bake_snap.bake_saw_dynamic = bake_saw_dynamic;
    s_bake_snap.bake_saw_frame_pick = bake_saw_frame_pick;
    s_bake_snap.bake_saw_mat_pick = bake_saw_mat_pick;
    s_bake_snap.bake_fp_mod = bake_fp_mod;
    s_bake_snap.bake_mp_mask = bake_mp_mask;
    s_bake_snap.bake_flag_idx = bake_flag_idx;
    s_bake_snap.bake_facing_cnt = bake_facing_cnt;
    if (bake_facing_cnt > 0)
        memcpy(s_bake_snap.bake_facing_n, bake_facing_n, (size_t)bake_facing_cnt * sizeof(bake_facing_n[0]));
    s_bake_snap_active = 1;

    nshapes = 0;
    ncorners = 0;
    nwalked = 0;
    walked_lost = 0;
    nheld = 0;
    memset(&face, 0, sizeof face);
    chosen.kind = -1;
}

void fx_face_pop_bake_snap(void)
{
    if (!s_bake_snap_active)
        return;
    uint32_t max_proj = (projection > s_bake_snap.projection) ? projection : s_bake_snap.projection;
    object_now = s_bake_snap.object_now;
    seat_now = s_bake_snap.seat_now;
    exact = s_bake_snap.exact;
    projection = max_proj + 1u;
    cached_m_view_proj = 0;
    cached_m_shift = s_bake_snap.cached_m_shift;
    object_now_tunnel = s_bake_snap.object_now_tunnel;
    object_now_cap = s_bake_snap.object_now_cap;
    object_now_want_back = s_bake_snap.object_now_want_back;
    object_now_shape = s_bake_snap.object_now_shape;
    sprite_depth_bias = s_bake_snap.sprite_depth_bias;
    sprite_depth_keep = s_bake_snap.sprite_depth_keep;
    nshapes = s_bake_snap.nshapes;
    ncorners = s_bake_snap.ncorners;
    nwalked = s_bake_snap.nwalked;
    walked_lost = s_bake_snap.walked_lost;
    nheld = s_bake_snap.nheld;
    face = s_bake_snap.face;
    chosen = s_bake_snap.chosen;
    bake_fn = s_bake_snap.bake_fn;
    bake_ctx = s_bake_snap.bake_ctx;
    bake_ahead = s_bake_snap.bake_ahead;
    bake_unculled = s_bake_snap.bake_unculled;
    bake_saw_dynamic = s_bake_snap.bake_saw_dynamic;
    bake_saw_frame_pick = s_bake_snap.bake_saw_frame_pick;
    bake_saw_mat_pick = s_bake_snap.bake_saw_mat_pick;
    bake_fp_mod = s_bake_snap.bake_fp_mod;
    bake_mp_mask = s_bake_snap.bake_mp_mask;
    bake_flag_idx = s_bake_snap.bake_flag_idx;
    bake_facing_cnt = s_bake_snap.bake_facing_cnt;
    if (bake_facing_cnt > 0)
        memcpy(bake_facing_n, s_bake_snap.bake_facing_n, (size_t)bake_facing_cnt * sizeof(bake_facing_n[0]));
    s_bake_snap_active = 0;
}
#endif

static uint32_t corner_key(const Corner3 *c)
{
    fx_real v[3] = { c->x + 0.0, c->y + 0.0, c->z + 0.0 };     /* -0 as 0 */
    const uint8_t *b = (const uint8_t *)v;
    uint32_t h = 2166136261u;
    size_t i;

    for (i = 0; i < sizeof v; i++)
        h = (h ^ b[i]) * 16777619u;
    return h;
}

void fx_face_begin_back(int textured)
{
    fx_face_begin(textured);
    face.back = 1;
}

/* the face just ended, noted for its model's closing: its place among
   the walked faces, -1 when not noted */
static int walked_note(const FxMaterial *material)
{
    fx_real nv[3] = { 0, 0, 0 }, len;
    int k;

    if (face.n < 3 || face.n > WALKED_CORNERS || !face.whole)
        return -1;
    if (nwalked == WALKED) {
        walked_lost = 1;
        return -1;
    }
    walked[nwalked].n = face.n;
    {
        uint32_t vh = 0;

        for (k = 0; k < face.n; k++) {
            const Corner3 *a = &face.c[k], *b = &face.c[(k + 1) % face.n];
            uint32_t ky = corner_key(a);

            walked[nwalked].key[k] = ky;
            vh ^= ky;
            walked[nwalked].c[k] = *a;
            nv[0] += (a->y - b->y) * (a->z + b->z);
            nv[1] += (a->z - b->z) * (a->x + b->x);
            nv[2] += (a->x - b->x) * (a->y + b->y);
        }
        walked[nwalked].vhash = vh;
    }
    len = fx_sqrt(nv[0] * nv[0] + nv[1] * nv[1] + nv[2] * nv[2]);
    for (k = 0; k < 3; k++)
        walked[nwalked].normal[k] = len > 0 ? nv[k] / len : 0;
    walked[nwalked].shape = -1;
    walked[nwalked].age = queue_age;
    walked[nwalked].textured = face.textured;
    walked[nwalked].back = face.back;
    walked[nwalked].view = face.view;
    walked[nwalked].tint = face.tint;
    walked[nwalked].material = *material;
    return nwalked++;
}

void fx_face_end(const FxMaterial *material)
{
    int w, made;

    if (!face.open)
        return;
    face.open = 0;
#ifdef N64
    if (bake_fn) {
        if (face.whole && face.n >= 2) {
            FxBakeCorner bc[MOST];
            for (int bi = 0; bi < face.n; bi++) {
                bc[bi].x = (float)face.c[bi].x;
                bc[bi].y = (float)face.c[bi].y;
                bc[bi].z = (float)(face.c[bi].z - bake_ahead);
                bc[bi].u = (float)face.c[bi].u;
                bc[bi].v = (float)face.c[bi].v;
            }
            bake_fn(bc, face.n, material, bake_flag_idx,
                    face.textured ? -1 : face.tint.kind,
                    face.tint.tier, face.tint.index, face.tint.light, bake_ctx);
        }
        return;
    }
    if (!object_now_want_back) {
        (void)w; (void)made;
        if (face.back) {
            if (survey_face && face.whole && face.n >= 3) {
                fx_real c[MOST][3];
                for (int i = 0; i < face.n; i++) {
                    c[i][0] = face.c[i].x;
                    c[i][1] = face.c[i].y;
                    c[i][2] = face.c[i].z;
                }
                survey_face((const fx_real (*)[3])c, face.n, material->colour, face.textured,
                            !face.textured && face.tint.kind == 1, face.tint.light, survey_context);
            }
            return;
        }
#ifdef N64
        {
            extern uint8_t g_n64_micro_prof;
            extern uint32_t g_p_fac_t, g_p_fac_n;
            const int _prof_on =
#ifdef N64_MICRO_PROF
                1;
#else
                __builtin_expect(g_n64_micro_prof, 0);
#endif
            uint32_t _pt0 = 0;
            if (_prof_on) __asm__ volatile("mfc0 %0, $9" : "=r"(_pt0));
            commit(material);
            if (_prof_on) {
                uint32_t _pt1;
                __asm__ volatile("mfc0 %0, $9" : "=r"(_pt1));
                g_p_fac_t += (_pt1 - _pt0);
                g_p_fac_n++;
            }
        }
#else
        commit(material);
#endif
        return;
    }
#endif
    w = walked_note(material);
    if (face.back) {                    /* held until its model's walk is done */
        int k;

        if (face.n < 3 || face.n > WALKED_CORNERS || !face.whole || nheld == HELD)
            return;
        held[nheld].n = face.n;
        held[nheld].walk = w;
        held[nheld].textured = face.textured;
        held[nheld].view = face.view;
        held[nheld].tint = face.tint;
        held[nheld].material = *material;
        {
            uint32_t vh = 0;

            for (k = 0; k < face.n; k++) {
                uint32_t ky = corner_key(&face.c[k]);

                held[nheld].c[k] = face.c[k];
                held[nheld].key[k] = ky;
                vh ^= ky;
            }
            held[nheld].vhash = vh;
        }
        nheld++;
        return;
    }
    made = nshapes;
    commit(material);
    if (w >= 0 && nshapes > made)
        walked[w].shape = made;
}

static int key_order(const void *a, const void *b)
{
    uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;

    return x < y ? -1 : x > y;
}

/* how many times edge e is in the sorted list */
static int edges_of(const uint64_t *list, int n, uint64_t e)
{
    int lo = 0, hi = n, count = 0;

    while (lo < hi) {
        int mid = (lo + hi) / 2;

        if (list[mid] < e)
            lo = mid + 1;
        else
            hi = mid;
    }
    while (lo + count < n && list[lo + count] == e)
        count++;
    return count;
}

/* whether the faces the walk reached close: every edge between two
   different points is there as often going one way as the other */
static int walked_closed(void)
{
    static uint64_t edge[WALKED * WALKED_CORNERS];
    int i, k, n = 0;

    if (walked_lost)
        return 0;
    for (i = 0; i < nwalked; i++)
        for (k = 0; k < walked[i].n; k++) {
            uint32_t a = walked[i].key[k], b = walked[i].key[(k + 1) % walked[i].n];

            if (a != b)
                edge[n++] = (uint64_t)a << 32 | b;
        }
    if (!n)
        return 0;
    qsort(edge, (size_t)n, sizeof edge[0], key_order);
    for (i = 0; i < n; i++)
        if (edges_of(edge, n, edge[i]) != edges_of(edge, n, (edge[i] << 32) | (edge[i] >> 32)))
            return 0;
    return 1;
}

/* the walked faces that are caps (above): cap[i] set for each */
static void walked_caps(uint8_t *cap)
{
    static struct {
        uint64_t edge;
        int face;
    } list[WALKED * WALKED_CORNERS];
    int i, k, n = 0;

    memset(cap, 0, WALKED);
    if (walked_lost)
        return;
    for (i = 0; i < nwalked; i++)
        for (k = 0; k < walked[i].n; k++) {
            uint32_t a = walked[i].key[k], b = walked[i].key[(k + 1) % walked[i].n];

            if (a != b) {
                list[n].edge = (uint64_t)a << 32 | b;
                list[n++].face = i;
            }
        }
    qsort(list, (size_t)n, sizeof list[0], key_order);  /* by edge, its first member */
    fx_real up[3];
    if (object_now.known)
        up_of(object_now.view, up);
    for (i = 0; i < nwalked; i++) {
        int edges = 0, met = 0;

        if (object_now.known &&
            fx_fabs(walked[i].normal[0] * up[0] + walked[i].normal[1] * up[1] + walked[i].normal[2] * up[2]) > (fx_real)0.5) {
            cap[i] = 0;
            continue;
        }
        for (k = 0; k < walked[i].n; k++) {
            uint32_t a = walked[i].key[k], b = walked[i].key[(k + 1) % walked[i].n];
            uint64_t e = (uint64_t)a << 32 | b;
            int lo = 0, hi = n, found = 0;

            if (a == b)
                continue;
            edges++;
            while (lo < hi) {
                int mid = (lo + hi) / 2;

                if (list[mid].edge < e)
                    lo = mid + 1;
                else
                    hi = mid;
            }
            for (; lo < n && list[lo].edge == e && !found; lo++) {
                const fx_real *p = walked[i].normal, *q = walked[list[lo].face].normal;

                found = list[lo].face != i && fx_fabs(p[0] * q[0] + p[1] * q[1] + p[2] * q[2]) < 0.99;
            }
            if (!found)
                break;
            met++;
        }
        cap[i] = edges >= 3 && met == edges;
    }
}

/* ---- a cap cut out of the faces on its plane ---- */

/* the part of polygon in (n corners) where e . (x, y, z) - d has the sign
   of `side` (e . p - d its value at p), the crossings interpolated in
   space (texels with them) */
static int clip_plane(const Corner3 *in, int n, Corner3 *out, const fx_real e[3], fx_real d, fx_real side)
{
    int i, m = 0;

    for (i = 0; i < n && m < MOST - 1; i++) {
        const Corner3 *a = &in[i], *b = &in[(i + 1) % n];
        fx_real sa = (e[0] * a->x + e[1] * a->y + e[2] * a->z - d) * side;
        fx_real sb = (e[0] * b->x + e[1] * b->y + e[2] * b->z - d) * side;

        if (sa >= 0)
            out[m++] = *a;
        if ((sa >= 0) != (sb >= 0)) {
            fx_real t = sa / (sa - sb);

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

/* cap c's edge k's plane (through the edge, across the cap's): e . p = d,
   and the side of it the cap is on (+1 or -1) */
static fx_real cap_edge(int c, int k, fx_real e[3], fx_real *d)
{
    const Corner3 *a = &walked[c].c[k], *b = &walked[c].c[(k + 1) % walked[c].n];
    const fx_real *n = walked[c].normal;
    fx_real t[3] = { b->x - a->x, b->y - a->y, b->z - a->z }, mid[3] = { 0, 0, 0 };
    int i;

    e[0] = t[1] * n[2] - t[2] * n[1];
    e[1] = t[2] * n[0] - t[0] * n[2];
    e[2] = t[0] * n[1] - t[1] * n[0];
    *d = e[0] * a->x + e[1] * a->y + e[2] * a->z;
    for (i = 0; i < walked[c].n; i++) {
        mid[0] += walked[c].c[i].x / walked[c].n;
        mid[1] += walked[c].c[i].y / walked[c].n;
        mid[2] += walked[c].c[i].z / walked[c].n;
    }
    return e[0] * mid[0] + e[1] * mid[1] + e[2] * mid[2] - *d >= 0 ? 1 : -1;
}

/* a polygon's area (Newell's) */
static fx_real corners_area(const Corner3 *c, int n)
{
    fx_real nv[3] = { 0, 0, 0 };
    int i;

    for (i = 0; i < n; i++) {
        const Corner3 *a = &c[i], *b = &c[(i + 1) % n];

        nv[0] += (a->y - b->y) * (a->z + b->z);
        nv[1] += (a->z - b->z) * (a->x + b->x);
        nv[2] += (a->x - b->x) * (a->y + b->y);
    }
    return 0.5 * fx_sqrt(nv[0] * nv[0] + nv[1] * nv[1] + nv[2] * nv[2]);
}

/* whether walked face i lies on cap c's plane (its corners within 1, and a
   ten-thousandth of their distance, of it) and the cap takes some of it
   but not all: the part of it inside every edge of the cap more than a
   millionth of it and less than all */
static int cap_crosses(int i, int c)
{
    static Corner3 rest[MOST], next[MOST];
    const fx_real *n = walked[c].normal, *q = walked[i].normal;
    const Corner3 *o = &walked[c].c[0];
    fx_real tol = 1.0 + 1e-4 * (fx_fabs(o->x) + fx_fabs(o->y) + fx_fabs(o->z)), area, inside;
    int k, j, nrest = walked[i].n;

    if (fx_fabs(n[0] * q[0] + n[1] * q[1] + n[2] * q[2]) < 0.99)
        return 0;
    for (j = 0; j < walked[i].n; j++) {
        const Corner3 *p = &walked[i].c[j];

        if (fx_fabs(n[0] * (p->x - o->x) + n[1] * (p->y - o->y) + n[2] * (p->z - o->z)) > tol)
            return 0;
        rest[j] = *p;
    }
    area = corners_area(rest, nrest);
    for (k = 0; k < walked[c].n && nrest >= 3; k++) {
        fx_real e[3], d, side = cap_edge(c, k, e, &d);

        nrest = clip_plane(rest, nrest, next, e, d, side);
        for (j = 0; j < nrest; j++)
            rest[j] = next[j];
    }
    inside = nrest >= 3 ? corners_area(rest, nrest) : 0;
    return inside > 1e-6 * area && inside < (1 - 1e-6) * area;
}

/* walked face i drawn less cap c: the parts outside each of its edges in
   turn, in the material m given */
static void commit_cut(int i, int c, const FxMaterial *m, const Tint *tint)
{
    static Corner3 rest[MOST], next[MOST], part[MOST];
    int k, j, nrest = walked[i].n, npart;

    for (j = 0; j < nrest; j++)
        rest[j] = walked[i].c[j];
    for (k = 0; k < walked[c].n && nrest >= 3; k++) {
        fx_real e[3], d, side = cap_edge(c, k, e, &d);

        npart = clip_plane(rest, nrest, part, e, d, -side);
        if (npart >= 3) {
            face.open = 0;
            face.back = walked[i].back;
            face.whole = 1;
            face.n = npart;
            face.textured = walked[i].textured;
            face.view = walked[i].view;
            face.tint = *tint;
            for (j = 0; j < npart; j++)
                face.c[j] = part[j];
            face_c_modified = 1;
            if (fx_face_full())
                fx_draw_queued();
            commit(m);
        }
        nrest = clip_plane(rest, nrest, next, e, d, side);
        for (j = 0; j < nrest; j++)
            rest[j] = next[j];
    }
}

/* whether held face h has a twin among the faces the walk reached: the
   same corners the other way round */
static int has_twin(int h)
{
    int i, r, k, n = held[h].n;
    uint32_t vh = held[h].vhash;

    for (i = 0; i < nwalked; i++) {
        if (walked[i].n != n || walked[i].vhash != vh)
            continue;
        for (r = 0; r < n; r++) {
            for (k = 0; k < n && walked[i].key[k] == held[h].key[(r - k + n) % n]; k++)
                ;
            if (k == n)
                return 1;
        }
    }
    return 0;
}

/* a lit face's colour turned to the eye: the chip's level for its light's
   sum the other sign (FxModelMaterial: the sum shifted right 2, its high
   byte, kept to 6-15), in its shade row */
static uint8_t colour_behind(Tint *t, uint8_t front)
{
    int16_t sum = (int16_t)-t->sum;
    int level = (int8_t)(uint8_t)((uint16_t)(int16_t)(sum >> 2) >> 8);

    if (t->kind != 1)
        return front;
    level = level < 6 ? 6 : level > 15 ? 15 : level;
    t->sum = sum;
    t->light = -t->light;
    return cart8(3, (uint16_t)(t->row + level - 6));
}

/* walked face k's shape, queued and not drawn yet, left empty: 1 when it was */
static int unqueue(int k)
{
    if (walked[k].shape < 0 || walked[k].age != queue_age || walked[k].shape >= nshapes)
        return 0;
    shapes[walked[k].shape].count = 0;
    shapes[walked[k].shape].ncorner3 = 0;
    return 1;
}

void fx_face_model_done(void)
{
#ifdef N64
    if (!nwalked && !nheld) {
        walked_lost = 0;
        return;
    }
    int open = (nheld || nwalked);
    int do_caps = open && object_now_cap;
#else
    int open = (nheld || nwalked) && !walked_closed();
    int do_caps = open;
#endif
    static uint8_t cap[WALKED];
    static int cut[WALKED], recut[WALKED];
    int h, k, c, ncut = 0;

    if (do_caps) {                         /* its caps not drawn: those queued left empty */
        walked_caps(cap);
        for (k = 0; k < nwalked; k++) {
            cut[k] = -1;
            if (cap[k])
                (void)unqueue(k);
        }
        for (c = 0; c < nwalked; c++)   /* the faces on a cap's plane reaching past it */
            if (cap[c])
                for (k = 0; k < nwalked; k++)
                    if (!cap[k] && cut[k] < 0 && cap_crosses(k, c))
                        cut[k] = c;
        for (k = 0; k < nwalked; k++)   /* those facing the eye queued whole: taken out, drawn cut below */
            if (cut[k] >= 0 && !walked[k].back && unqueue(k))
                recut[ncut++] = k;
        for (h = 0; h < ncut; h++)
            commit_cut(recut[h], cut[recut[h]], &walked[recut[h]].material, &walked[recut[h]].tint);
    }
    if (nheld && open)
        for (h = 0; h < nheld; h++) {
            FxMaterial m = held[h].material;

            if (has_twin(h) || (do_caps && held[h].walk >= 0 && cap[held[h].walk]))
                continue;
            if (do_caps && held[h].walk >= 0 && cut[held[h].walk] >= 0) {
                Tint t = held[h].tint;

                if (!held[h].textured)
                    m.colour = colour_behind(&t, m.colour);
                commit_cut(held[h].walk, cut[held[h].walk], &m, &t);
                continue;
            }
            face.open = 0;
            face.back = 1;
            face.whole = 1;
            face.n = held[h].n;
            face.textured = held[h].textured;
            face.view = held[h].view;
            face.tint = held[h].tint;
            for (k = 0; k < face.n; k++)
                face.c[k] = held[h].c[k];
            face_c_modified = 1;
            if (!face.textured)
                m.colour = colour_behind(&face.tint, m.colour);
            if (fx_face_full())
                fx_draw_queued();
            commit(&m);
        }
    nheld = 0;
    nwalked = 0;
    walked_lost = 0;
}

void fx_face_reset(void)
{
    face.open = 0;
    queue_age++;
    nshapes = 0;
    ncorners = 0;
}

uint32_t fx_face_count(void) { return (uint32_t)nshapes; }

const FxShape *fx_face_at(uint32_t i) { return &shapes[i]; }

int fx_face_full(void)
{
    /* a face's most: its clipped polygon fanned, twice over when the water
       cuts it */
    return nshapes >= SHAPES - 1 || ncorners + 2u * 3u * WORK > CORNERS;
}

const FxCorner *fx_face_corners(void) { return corners; }

/* ---- making the shape ---- */

/* The part of the polygon on one side of z = at: above (keep_far) or
   below; the crossing corners interpolated in space. */
static int clip_depth(const Corner3 *in, int n, Corner3 *out, fx_real at, int keep_far)
{
    int i, m = 0;

    for (i = 0; i < n; i++) {
        const Corner3 *a = &in[i], *b = &in[(i + 1) % n];
        int ain = keep_far ? a->z >= at : a->z <= at, bin = keep_far ? b->z >= at : b->z <= at;

        if (ain)
            out[m++] = *a;
        if (ain != bin) {
            fx_real t = (at - a->z) / (b->z - a->z);

            out[m].x = a->x + (b->x - a->x) * t;
            out[m].y = a->y + (b->y - a->y) * t;
            out[m].z = at;
            out[m].u = a->u + (b->u - a->u) * t;
            out[m].v = a->v + (b->v - a->v) * t;
            m++;
        }
    }
    return m;
}

typedef struct {
    fx_real x, y, u, v;
    fx_real iz;                  /* one over its depth, whole: linear across the screen */
} Corner2;

/* The part of the projected polygon on one side of a line x = at (axis 0)
   or y = at (axis 1): keep_high keeps the side above. */
static int clip_side(const Corner2 *in, int n, Corner2 *out, int axis, fx_real at, int keep_high)
{
    int i, m = 0;

    for (i = 0; i < n; i++) {
        const Corner2 *a = &in[i], *b = &in[(i + 1) % n];
        fx_real av = axis ? a->y : a->x, bv = axis ? b->y : b->x;
        int ain = keep_high ? av >= at : av <= at, bin = keep_high ? bv >= at : bv <= at;

        if (ain)
            out[m++] = *a;
        if (ain != bin) {
            fx_real t = (at - av) / (bv - av);

            out[m].x = a->x + (b->x - a->x) * t;
            out[m].y = a->y + (b->y - a->y) * t;
            out[m].u = a->u + (b->u - a->u) * t;
            out[m].v = a->v + (b->v - a->v) * t;
            out[m].iz = a->iz + (b->iz - a->iz) * t;
            if (axis)
                out[m].y = at;
            else
                out[m].x = at;
            m++;
        }
    }
    return m;
}

/* shift: the halvings the points have had (corner_shift for a model's,
   0 for the land's whole units), undone for each corner's true 1 / Z */
static void project(const Corner3 *in, int n, Corner2 *out, const View *v, int shift)
{
    int i;

    for (i = 0; i < n; i++) {
        place(v, in[i].x, in[i].y, in[i].z, &out[i].x, &out[i].y);
        out[i].u = in[i].u;
        out[i].v = in[i].v;
        out[i].iz = 1.0 / fast_ldexp(in[i].z, shift);
    }
}

/* The projected polygon kept to the view's rectangle and fanned into the
   shape's corners. Returns 0 when the corners are full. */
static int fan(const Corner3 *in, int n, const View *v, int textured)
{
    Corner2 a[WORK], b[WORK];
    fx_real minx, maxx, miny, maxy;
    int i;

#ifdef N64
    if (in == face.c && !face_c_modified) {
        int shift = corner_shift();
        for (i = 0; i < n; i++) {
            uint8_t p = face_p_idx[i];
            if (pt_proj[p].made == projection) {
                a[i].x = pt_proj[p].sx;
                a[i].y = pt_proj[p].sy;
                a[i].iz = pt_proj[p].iz;
            } else {
                place(v, in[i].x, in[i].y, in[i].z, &a[i].x, &a[i].y);
                a[i].iz = 1.0f / fast_ldexp(in[i].z, shift);
            }
            a[i].u = in[i].u;
            a[i].v = in[i].v;
        }
    } else {
        project(in, n, a, v, corner_shift());
    }
#else
    project(in, n, a, v, corner_shift());
#endif
    minx = maxx = a[0].x;
    miny = maxy = a[0].y;
    for (i = 1; i < n; i++) {
        if (a[i].x < minx) minx = a[i].x;
        if (a[i].x > maxx) maxx = a[i].x;
        if (a[i].y < miny) miny = a[i].y;
        if (a[i].y > maxy) maxy = a[i].y;
    }
    if (maxx < v->left || minx > v->right || maxy < v->top || miny > v->bottom)
        return 1;
    Corner2 *cur = a, *nxt = b;
#ifdef N64
    {
        int skip_clip = (!textured && v->left <= 0.5f && v->top <= 0.5f && v->right >= 255.5f && v->bottom >= 223.5f
                         && minx >= -128.0f && maxx <= 384.0f && miny >= -128.0f && maxy <= 352.0f);
        if (!skip_clip && (minx < v->left || maxx > v->right || miny < v->top || maxy > v->bottom)) {
#else
    if (minx < v->left || maxx > v->right || miny < v->top || maxy > v->bottom) {
#endif
        Corner2 *tmp;
        if (minx < v->left)   { n = clip_side(cur, n, nxt, 0, v->left, 1);   if (n < 3) return 1; tmp = cur; cur = nxt; nxt = tmp; }
        if (maxx > v->right)  { n = clip_side(cur, n, nxt, 0, v->right, 0);  if (n < 3) return 1; tmp = cur; cur = nxt; nxt = tmp; }
        if (miny < v->top)    { n = clip_side(cur, n, nxt, 1, v->top, 1);    if (n < 3) return 1; tmp = cur; cur = nxt; nxt = tmp; }
        if (maxy > v->bottom) { n = clip_side(cur, n, nxt, 1, v->bottom, 0); if (n < 3) return 1; tmp = cur; cur = nxt; nxt = tmp; }
    }
#ifdef N64
    }
#endif
    if (ncorners + (uint32_t)(n - 2) * 3 > CORNERS)
        return 0;
    for (i = 1; i + 1 < n; i++) {
        const Corner2 *t[3] = { &cur[0], &cur[i], &cur[i + 1] };
        int j;

        for (j = 0; j < 3; j++) {
            FxCorner *c = &corners[ncorners++];

            c->x = (float)t[j]->x;
            c->y = (float)t[j]->y;
            c->u = (float)t[j]->u;
            c->v = (float)t[j]->v;
            c->iz = (float)t[j]->iz;
        }
    }
    return 1;
}

/* A solid's face (fx_solid.c): n view-space points, clipped against the
   near plane, projected and kept to the view's rectangle, fanned into
   `out`. Returns the corners made (0: nothing seen, or no room). WORK
   bounds n. */
static uint32_t triangles_at(const fx_real (*p)[3], int n, FxCorner *out, uint32_t room, int shift);

uint32_t fx_face_triangles(const float (*p)[3], int n, FxCorner *out, uint32_t room)
{
#ifdef N64
    return triangles_at(p, n, out, room, corner_shift());
#else
    fx_real q[MOST][3];
    int i, j;

    if (n < 3 || n > MOST)
        return 0;
    for (i = 0; i < n; i++)
        for (j = 0; j < 3; j++)
            q[i][j] = p[i][j];
    return fx_face_triangles_d((const fx_real (*)[3])q, n, out, room);
#endif
}

uint32_t fx_face_triangles_d(const fx_real (*p)[3], int n, FxCorner *out, uint32_t room)
{
    return triangles_at(p, n, out, room, corner_shift());
}

uint32_t fx_face_triangles_whole(const fx_real (*p)[3], int n, FxCorner *out, uint32_t room)
{
    return triangles_at(p, n, out, room, 0);
}

static uint32_t triangles_at(const fx_real (*p)[3], int n, FxCorner *out, uint32_t room, int shift)
{
    Corner3 a[WORK], b[WORK];
    Corner2 c[WORK], d[WORK];
    View v = view_now();
    int i, m, need_near = 0;
    uint32_t k = 0;
    fx_real minx, maxx, miny, maxy;

    if (n < 3 || n > MOST)
        return 0;
    for (i = 0; i < n; i++) {
        a[i].x = p[i][0];
        a[i].y = p[i][1];
        a[i].z = p[i][2];
        a[i].u = a[i].v = 0;
        if (p[i][2] < NEAR_Z)
            need_near = 1;
    }
    if (need_near) {
        m = clip_depth(a, n, b, NEAR_Z, 1);
        if (m < 3)
            return 0;
        project(b, m, c, &v, shift);
    } else {
        m = n;
        project(a, m, c, &v, shift);
    }
    minx = maxx = c[0].x;
    miny = maxy = c[0].y;
    for (i = 1; i < m; i++) {
        if (c[i].x < minx) minx = c[i].x;
        if (c[i].x > maxx) maxx = c[i].x;
        if (c[i].y < miny) miny = c[i].y;
        if (c[i].y > maxy) maxy = c[i].y;
    }
    if (maxx < v.left || minx > v.right || maxy < v.top || miny > v.bottom)
        return 0;
    Corner2 *cur = c, *nxt = d;
#ifdef N64
    if (!(v.left <= 0.5f && v.top <= 0.5f && v.right >= 255.5f && v.bottom >= 223.5f
          && minx >= -1024.0f && maxx <= 1280.0f && miny >= -1024.0f && maxy <= 1280.0f)
        && (minx < v.left || maxx > v.right || miny < v.top || maxy > v.bottom)) {
#else
    if (minx < v.left || maxx > v.right || miny < v.top || maxy > v.bottom) {
#endif
        Corner2 *tmp;
        if (minx < v.left)   { m = clip_side(cur, m, nxt, 0, v.left, 1);   if (m < 3) return 0; tmp = cur; cur = nxt; nxt = tmp; }
        if (maxx > v.right)  { m = clip_side(cur, m, nxt, 0, v.right, 0);  if (m < 3) return 0; tmp = cur; cur = nxt; nxt = tmp; }
        if (miny < v.top)    { m = clip_side(cur, m, nxt, 1, v.top, 1);    if (m < 3) return 0; tmp = cur; cur = nxt; nxt = tmp; }
        if (maxy > v.bottom) { m = clip_side(cur, m, nxt, 1, v.bottom, 0); if (m < 3) return 0; tmp = cur; cur = nxt; nxt = tmp; }
    }
    if ((uint32_t)(m - 2) * 3 > room)
        return 0;
    for (i = 1; i + 1 < m; i++) {
        const Corner2 *t[3] = { &cur[0], &cur[i], &cur[i + 1] };
        int j;

        for (j = 0; j < 3; j++) {
            out[k].x = (float)t[j]->x;
            out[k].y = (float)t[j]->y;
            out[k].u = out[k].v = 0;
            out[k].iz = (float)t[j]->iz;
            k++;
        }
    }
    return k;
}

/* A line: its segment kept in front of the near plane and in the view's
   rectangle (each end clipped on the line's own parameter). */
static int line(const Corner3 *in, const View *v)
{
    Corner3 p[2] = { in[0], in[1] };
    fx_real x[2], y[2], iz[2], t0 = 0, t1 = 1, dx, dy;
    int i;

    for (i = 0; i < 2; i++)
        if (p[i].z < NEAR_Z) {
            const Corner3 *o = &p[!i];
            fx_real t;

            if (o->z < NEAR_Z)
                return 1;
            t = (NEAR_Z - p[i].z) / (o->z - p[i].z);
            p[i].x += (o->x - p[i].x) * t;
            p[i].y += (o->y - p[i].y) * t;
            p[i].z = NEAR_Z;
        }
    for (i = 0; i < 2; i++) {
        place(v, p[i].x, p[i].y, p[i].z, &x[i], &y[i]);
        iz[i] = 1.0 / fx_ldexp(p[i].z, corner_shift());
    }
    dx = x[1] - x[0];
    dy = y[1] - y[0];
    {
        /* Liang-Barsky against the four sides */
        fx_real pq[4][2] = { { -dx, x[0] - v->left }, { dx, v->right - x[0] }, { -dy, y[0] - v->top }, { dy, v->bottom - y[0] } };

        for (i = 0; i < 4; i++) {
            fx_real pp = pq[i][0], q = pq[i][1];

            if (pp == 0) {
                if (q < 0)
                    return 1;
            } else if (pp < 0) {
                if (q / pp > t1)
                    return 1;
                if (q / pp > t0)
                    t0 = q / pp;
            } else {
                if (q / pp < t0)
                    return 1;
                if (q / pp < t1)
                    t1 = q / pp;
            }
        }
    }
    if (ncorners + 2 > CORNERS)
        return 0;
    corners[ncorners].x = (float)(x[0] + dx * t0);
    corners[ncorners].y = (float)(y[0] + dy * t0);
    corners[ncorners].u = corners[ncorners].v = 0;
    corners[ncorners].iz = (float)(iz[0] + (iz[1] - iz[0]) * t0);
    ncorners++;
    corners[ncorners].x = (float)(x[0] + dx * t1);
    corners[ncorners].y = (float)(y[0] + dy * t1);
    corners[ncorners].u = corners[ncorners].v = 0;
    corners[ncorners].iz = (float)(iz[0] + (iz[1] - iz[0]) * t1);
    ncorners++;
    return 1;
}

/* ---- the water's holes (fx_ground.c: Course 04's, Course 12's) ----

   While a picture's water is on (fx_face_cut), its plane n . v = d in view
   space: where a model crosses the plane (a track piece going below the
   water), the region its faces' crossings enclose on the plane is a hole in
   the water, where the water is not drawn (fx_draw.c fx_draw_water).

   A far object (fx_far.c) is drawn with its view-space points halved
   fx_far_shift() times unless its corners are made exactly, whole
   (corner_shift): its points are tested against the plane at their scale
   (cut_d), and its crossings kept at full size for its hole. */

static struct {
    int on;
    fx_real n[3], d;
} cut;

enum { HOLES = 64, HOLE_POINTS = 256, HOLE_MOST = 32 };

static FxHole holes[HOLES];
static int nholes;
static fx_real hole_point[HOLE_POINTS][3];
static int nhole_points;
static uint32_t hole_model;             /* the projection the points are of */

int fx_face_has_exact(void) { return exact.on; }

void fx_face_cut(int on, const fx_real n[3], fx_real d)
{
    cut.on = on;
    if (on) {
        memcpy(cut.n, n, sizeof cut.n);
        cut.d = d;
    }
    nholes = 0;
    nhole_points = 0;
    lay_cached_car = 0;
    hole_model = 0;
}

/* the plane's distance from the eye at the scale of the points being drawn */
static fx_real cut_d(void)
{
    return fx_ldexp(cut.d, -corner_shift());
}

static fx_real side_of(const Corner3 *c)
{
    fx_real s = cut.n[0] * c->x + cut.n[1] * c->y + cut.n[2] * c->z - cut_d();

    return cut.d > 0 ? s : -s;          /* > 0: past the water */
}

/* The points where a face's edges cross the water, kept for its model's
   hole, at full size (a far object's scaled back). */
static void hole_points_of(const Corner3 *in, int n)
{
    int i, shift = corner_shift();

    for (i = 0; i < n && nhole_points < HOLE_POINTS; i++) {
        const Corner3 *a = &in[i], *b = &in[(i + 1) % n];
        fx_real sa = side_of(a), sb = side_of(b), t;

        if ((sa > 0) == (sb > 0) || sa == sb)
            continue;
        t = sa / (sa - sb);
        hole_point[nhole_points][0] = fx_ldexp(a->x + (b->x - a->x) * t, shift);
        hole_point[nhole_points][1] = fx_ldexp(a->y + (b->y - a->y) * t, shift);
        hole_point[nhole_points][2] = fx_ldexp(a->z + (b->z - a->z) * t, shift);
        nhole_points++;
    }
}

static int hull_turn(const fx_real *o, const fx_real *a, const fx_real *b)
{
    fx_real c = (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);

    return c > 0;
}

static int by_x(const void *pa, const void *pb)
{
    const fx_real *a = pa, *b = pb;

    return a[0] < b[0] ? -1 : a[0] > b[0] ? 1 : a[1] < b[1] ? -1 : a[1] > b[1];
}

/* The model's crossings made into a hole: their convex hull on the plane
   (in two directions across it), kept when it encloses more than a sliver
   (a road crossing the water makes a line, not a hole), clipped against the
   near plane and projected. */
static void hole_finish(void)
{
    fx_real e1[3], e2[3], q[HOLE_POINTS][5], hull[2 * HOLE_POINTS][5], area = 0;
    Corner3 h3[HOLE_MOST + 8], c3[HOLE_MOST + 8];
    View v = view_now();
    int n = nhole_points, i, k = 0, t, m;
    FxHole *hole;

    nhole_points = 0;
    if (n < 3 || nholes == HOLES)
        return;
    /* two directions across the plane: n x (an axis not along n) */
    {
        fx_real a[3] = { fx_fabs(cut.n[0]) < 0.9 ? 1 : 0, fx_fabs(cut.n[0]) < 0.9 ? 0 : 1, 0 }, l;

        e1[0] = cut.n[1] * a[2] - cut.n[2] * a[1];
        e1[1] = cut.n[2] * a[0] - cut.n[0] * a[2];
        e1[2] = cut.n[0] * a[1] - cut.n[1] * a[0];
        l = fx_sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
        for (i = 0; i < 3; i++)
            e1[i] /= l;
        e2[0] = cut.n[1] * e1[2] - cut.n[2] * e1[1];
        e2[1] = cut.n[2] * e1[0] - cut.n[0] * e1[2];
        e2[2] = cut.n[0] * e1[1] - cut.n[1] * e1[0];
    }
    for (i = 0; i < n; i++) {
        q[i][0] = hole_point[i][0] * e1[0] + hole_point[i][1] * e1[1] + hole_point[i][2] * e1[2];
        q[i][1] = hole_point[i][0] * e2[0] + hole_point[i][1] * e2[1] + hole_point[i][2] * e2[2];
        q[i][2] = hole_point[i][0];
        q[i][3] = hole_point[i][1];
        q[i][4] = hole_point[i][2];
    }
    qsort(q, (size_t)n, sizeof q[0], by_x);
    for (i = 0; i < n; i++) {           /* the lower hull, then the upper */
        while (k >= 2 && !hull_turn(hull[k - 2], hull[k - 1], q[i]))
            k--;
        memcpy(hull[k++], q[i], sizeof q[0]);
    }
    for (i = n - 2, t = k + 1; i >= 0; i--) {
        while (k >= t && !hull_turn(hull[k - 2], hull[k - 1], q[i]))
            k--;
        memcpy(hull[k++], q[i], sizeof q[0]);
    }
    k--;
    if (k < 3 || k > HOLE_MOST)
        return;
    for (i = 0; i < k; i++)
        area += hull[i][0] * hull[(i + 1) % k][1] - hull[(i + 1) % k][0] * hull[i][1];
    if (fx_fabs(area) / 2 < HOLE_LEAST)
        return;
    for (i = 0; i < k; i++) {
        h3[i].x = hull[i][2];
        h3[i].y = hull[i][3];
        h3[i].z = hull[i][4];
        h3[i].u = h3[i].v = 0;
    }
    m = clip_depth(h3, k, c3, NEAR_Z, 1);
    if (m < 3)
        return;
    hole = &holes[nholes];
    hole->n = 0;
    for (i = 0; i < m; i++) {
        fx_real x, y;
        float fx, fy;

        place(&v, c3[i].x, c3[i].y, c3[i].z, &x, &y);
        fx = (float)x;
        fy = (float)y;
        /* a corner that lands on the one before it (two hull points the near
           plane's clip or the float rounding make one) is left out: its
           zero-length edge has every point on both of its sides, so the
           water's cut (fx_draw.c hole_clip) would keep the whole of what is
           left, the hole's inside, as water */
        if (hole->n && hole->x[hole->n - 1] == fx && hole->y[hole->n - 1] == fy)
            continue;
        hole->x[hole->n] = fx;
        hole->y[hole->n] = fy;
        hole->n++;
    }
    while (hole->n > 1 && hole->x[hole->n - 1] == hole->x[0] && hole->y[hole->n - 1] == hole->y[0])
        hole->n--;                      /* the last on the first */
    if (hole->n >= 3)
        nholes++;
}

const FxHole *fx_face_holes(int *n)
{
    if (cut.on && nhole_points)
        hole_finish();
    *n = cut.on ? nholes : 0;
    return holes;
}

/* A polygon in view space made into the shape's corners (near-clipped, cut
   by depth when textured, fanned). Returns 0 when the corners are full. */
#ifdef N64
static int split_tex_fan(const Corner3 *in, int n, const View *v, int depth)
{
    fx_real zmin = in[0].z, zmax = in[0].z;
    for (int i = 1; i < n; i++) {
        if (in[i].z < zmin) zmin = in[i].z;
        if (in[i].z > zmax) zmax = in[i].z;
    }
    if (depth < 2 && ((zmax > zmin * (fx_real)16.0) || (zmax > zmin * (fx_real)8.0 && zmax > (fx_real)256.0))) {
        fx_real zmid = fx_sqrt(zmin * zmax);
        Corner3 b[WORK];
        int k = clip_depth(in, n, b, zmid, 1);
        int ok = 1;
        if (k >= 3)
            ok = split_tex_fan(b, k, v, depth + 1);
        if (ok) {
            k = clip_depth(in, n, b, zmid, 0);
            if (k >= 3)
                ok = split_tex_fan(b, k, v, depth + 1);
        }
        return ok;
    }
    return fan(in, n, v, 1);
}
#endif

static int polygon_corners(const Corner3 *in, int n0, int textured)
{
    Corner3 a[WORK];
    const Corner3 *ap = in;
    int n = n0, ok = 1, i, need_near = 0;

    for (i = 0; i < n0; i++) {
        if (in[i].z < NEAR_Z) {
            need_near = 1;
            break;
        }
    }
    if (need_near) {
        n = clip_depth(in, n0, a, NEAR_Z, 1);
        ap = a;
    }
    if (n >= 3 && textured) {
#ifdef N64
        ok = split_tex_fan(ap, n, &face.view, 0);
#else
        fx_real zmin = ap[0].z, zmax = ap[0].z;

        for (i = 1; i < n; i++) {
            if (ap[i].z < zmin)
                zmin = ap[i].z;
            if (ap[i].z > zmax)
                zmax = ap[i].z;
        }
        {
            fx_real r;
            int m = 1;

            if (zmax > zmin * CUT) {
                m = (int)fx_ceil(fx_log(zmax / zmin) / fx_log(CUT));
                if (m > 16)
                    m = 16;
            }
            r = fx_pow(zmax / zmin, 1.0 / m);
            for (i = 0; i < m && ok; i++) {
                Corner3 b[WORK], c[WORK];
                int k = n;

                memcpy(b, a, sizeof(Corner3) * (size_t)n);
                if (i > 0)
                    k = clip_depth(a, k, b, zmin * fx_pow(r, i), 1);
                if (i < m - 1) {
                    k = clip_depth(b, k, c, zmin * fx_pow(r, i + 1), 0);
                    memcpy(b, c, sizeof(Corner3) * (size_t)k);
                }
                if (k >= 3)
                    ok = fan(b, k, &face.view, 1);
            }
        }
#endif
    } else if (n >= 3) {
        ok = fan(ap, n, &face.view, 0);
    }
    return ok;
}

static int lay_on_ground(void)
{
    fx_real up[3], c[3] = { 0, 0, 0 }, n[3], d, nu;
    fx_real rad = (seated.car == seat_now.car && seated.n) ? seated.radius : (fx_real)40.0;
    int i, k;

    if (face.textured || face.n < 3)
        return 0;
    {
        fx_real e1[3] = { face.c[1].x - face.c[0].x, face.c[1].y - face.c[0].y, face.c[1].z - face.c[0].z };
        fx_real e2[3] = { face.c[2].x - face.c[0].x, face.c[2].y - face.c[0].y, face.c[2].z - face.c[0].z };
        fx_real fn[3] = { e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0] };
        fx_real fl2 = fn[0] * fn[0] + fn[1] * fn[1] + fn[2] * fn[2], dot;
        if (fl2 < (fx_real)1e-6)
            return 0;
        up_of(object_now.view, up);
        dot = fn[0] * up[0] + fn[1] * up[1] + fn[2] * up[2];
        if (dot * dot < (fx_real)0.5 * fl2)
            return 0;
    }
#ifdef N64
    if (lay_cached_car != seat_now.car) {
        lay_cached_car = seat_now.car;
        up_of(object_now.view, lay_cached_up);
        lay_cached_ok = fx_track_ground(seat_now.car, 0, object_now.place, lay_cached_up, lay_cached_n, &lay_cached_d);
        if (lay_cached_ok) {
            fx_real h = lay_cached_n[0] * object_now.place[0]
                      + lay_cached_n[1] * object_now.place[1]
                      + lay_cached_n[2] * object_now.place[2] - lay_cached_d;
            lay_fb_save(seat_now.car, h);
        } else {
            fx_real fb_h = 0;
            if (lay_fb_find(seat_now.car, &fb_h)) {
                lay_cached_n[0] = lay_cached_up[0];
                lay_cached_n[1] = lay_cached_up[1];
                lay_cached_n[2] = lay_cached_up[2];
                lay_cached_d = lay_cached_up[0] * object_now.place[0]
                             + lay_cached_up[1] * object_now.place[1]
                             + lay_cached_up[2] * object_now.place[2] - fb_h;
                lay_cached_ok = 1;
            }
        }
    }
    if (!lay_cached_ok)
        return 0;
    for (k = 0; k < 3; k++) {
        n[k] = lay_cached_n[k];
    }
    d = lay_cached_d;
    for (i = 0; i < face.n; i++)
        if (n[0] * face.c[i].x + n[1] * face.c[i].y + n[2] * face.c[i].z - d > (fx_real)0.55 * rad)
            return 0;                   /* a part of the body, over the ground */
    for (i = 0; i < face.n; i++)
        c[0] += face.c[i].x / face.n, c[1] += face.c[i].y / face.n, c[2] += face.c[i].z / face.n;
    nu = n[0] * up[0] + n[1] * up[1] + n[2] * up[2];
    if (fx_fabs(nu) < (fx_real)1e-4)
        return 0;
    {
        fx_real c_ground_h = n[0] * c[0] + n[1] * c[1] + n[2] * c[2] - d;
        int do_corner_q = (g_n64_cfg.fast_render == 0);
        for (i = 0; i < face.n; i++) {
            fx_real p[3] = { face.c[i].x, face.c[i].y, face.c[i].z };
            fx_real pn[3] = { n[0], n[1], n[2] };
            fx_real pd = d;
            fx_real cnu = nu;
            if (do_corner_q) {
                fx_real cn[3], cd;
                if (fx_track_ground(seat_now.car, 0, p, up, cn, &cd)) {
                    fx_real cdot = cn[0] * up[0] + cn[1] * up[1] + cn[2] * up[2];
                    if (cdot > (fx_real)0.5) {
                        fx_real corner_gh = cn[0] * p[0] + cn[1] * p[1] + cn[2] * p[2] - cd;
                        if (fx_fabs(corner_gh - c_ground_h) < (fx_real)48.0) {
                            pn[0] = cn[0]; pn[1] = cn[1]; pn[2] = cn[2];
                            pd = cd;
                            cnu = pn[0] * up[0] + pn[1] * up[1] + pn[2] * up[2];
                        }
                    }
                }
            }
            fx_real t = (pd + (fx_real)8.0 - (pn[0] * p[0] + pn[1] * p[1] + pn[2] * p[2])) / cnu;
            for (k = 0; k < 3; k++)
                p[k] += t * up[k];
            face.c[i].x = p[0], face.c[i].y = p[1], face.c[i].z = p[2];
        }
    }
    face_c_modified = 1;
    return 1;
#else
    if (seated.car != seat_now.car || !seated.n)
        return 0;
    for (i = 0; i < face.n; i++)
        c[0] += face.c[i].x / face.n, c[1] += face.c[i].y / face.n, c[2] += face.c[i].z / face.n;
    if (!fx_track_ground(seat_now.car, 0, c, up, n, &d))
        return 0;
    for (i = 0; i < face.n; i++)
        if (n[0] * face.c[i].x + n[1] * face.c[i].y + n[2] * face.c[i].z - d > SHADOW_OVER * rad)
            return 0;                   /* a part of the body, over the ground */
#endif
    nu = n[0] * up[0] + n[1] * up[1] + n[2] * up[2];
    if (fx_fabs(nu) < (fx_real)1e-4)
        return 0;
    for (i = 0; i < face.n; i++) {
        fx_real p[3] = { face.c[i].x, face.c[i].y, face.c[i].z };
        fx_real t = (d + (fx_real)5.0 - (n[0] * p[0] + n[1] * p[1] + n[2] * p[2])) / nu;

        for (k = 0; k < 3; k++)
            p[k] += t * up[k];
        face.c[i].x = p[0], face.c[i].y = p[1], face.c[i].z = p[2];
    }
    face_c_modified = 1;
    return 1;
}

static void commit(const FxMaterial *m)
{
    FxShape *s;
    uint32_t first = ncorners;
    int ok = 1, laid = 0;

    if (!face.whole || face.n < 2 || nshapes == SHAPES)
        return;
    if (survey_face && face.n >= 3) {
        fx_real c[MOST][3];
        int i;

        for (i = 0; i < face.n; i++) {
            c[i][0] = face.c[i].x;
            c[i][1] = face.c[i].y;
            c[i][2] = face.c[i].z;
        }
        survey_face((const fx_real (*)[3])c, face.n, m->colour, face.textured, !face.textured && face.tint.kind == 1,
                    face.tint.light, survey_context);
    }
    s = &shapes[nshapes];
    s->material = *m;
    s->line = face.n == 2;
    s->tint = face.textured ? -1 : face.tint.kind;
    s->tier = face.tint.tier;
    s->tint_index = face.tint.index;
    s->light = face.tint.light;
    if (seat_now.car && !seat_now.tyre && object_now.known && face.n >= 3
#ifdef N64
        && object_now_shape != 0xA200 && object_now_shape != 0xA7E8
#endif
    ) {
#ifdef N64
        extern uint8_t g_n64_micro_prof;
        extern uint32_t g_p_lay_t;
        const int _prof_on =
#ifdef N64_MICRO_PROF
            1;
#else
            __builtin_expect(g_n64_micro_prof, 0);
#endif
        uint32_t _pl0 = 0;
        if (_prof_on) __asm__ volatile("mfc0 %0, $9" : "=r"(_pl0));
#endif
        laid = lay_on_ground();
#ifdef N64
        if (_prof_on) { uint32_t _pl1; __asm__ volatile("mfc0 %0, $9" : "=r"(_pl1)); g_p_lay_t += (_pl1 - _pl0); }
#endif
    }
    s->back = laid ? 0 : (uint8_t)face.back;
    s->decal_lift = laid ? 2 : object_now.decal_lift;
    s->ncorner3 = 0;
    if (face.n <= 8) {                  /* its corners at full size, for its layer (fx_draw.c) */
        int k;
        fx_real sc = (fx_real)(1 << cached_m_shift);

        for (k = 0; k < face.n; k++) {
            s->corner3[k][0] = face.c[k].x * sc;
            s->corner3[k][1] = face.c[k].y * sc;
            s->corner3[k][2] = face.c[k].z * sc;
        }
        s->ncorner3 = (uint8_t)face.n;
    }
    s->plane[0] = s->plane[1] = s->plane[2] = s->plane[3] = 0;
    if (face.n >= 3) {                  /* its plane, from its first three corners */
        fx_real a[3] = { face.c[1].x - face.c[0].x, face.c[1].y - face.c[0].y, face.c[1].z - face.c[0].z };
        fx_real b[3] = { face.c[2].x - face.c[0].x, face.c[2].y - face.c[0].y, face.c[2].z - face.c[0].z };
        fx_real n[3] = { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };

        s->plane[0] = (float)n[0], s->plane[1] = (float)n[1], s->plane[2] = (float)n[2];
        s->plane[3] = (float)((n[0] * face.c[0].x + n[1] * face.c[0].y + n[2] * face.c[0].z) * (1 << corner_shift()));
    }
    if (s->line) {
        ok = line(face.c, &face.view);
    } else if (cut.on) {
        /* the water is put in place by depth (fx_draw.c fx_draw_water):
           the face whole, its crossings kept for the holes */
        if (hole_model != projection) {
            if (nhole_points)
                hole_finish();
            hole_model = projection;
        }
        hole_points_of(face.c, face.n);
        ok = polygon_corners(face.c, face.n, face.textured);
    } else {
        ok = polygon_corners(face.c, face.n, face.textured);
    }
    if (!ok) {
        ncorners = first;
        return;
    }
    s->first = first;
    s->count = ncorners - first;
    nshapes++;
}

/* ---- scaled sprites ---- */

static struct {
    int set, fixed;
    uint16_t left, top, bx, by;
    fx_real cx, cy, kx, ky;
} sprite;
static int mapped_fixed;                /* the sprite fx_sprite_map last gave is of fixed size */

/* FxObjectSprite's place: x, y and depth the object's view-space place,
   size the size it scaled by the depth (0 for a sprite of fixed size), the
   chip's centre and size in whole pixels after its cap. */
void fx_sprite_place(uint16_t x, uint16_t y, uint16_t depth, uint16_t size, uint16_t centre_x, uint16_t centre_y, uint16_t screen_size)
{
    View v = view_now();
    fx_real d = depth ? depth : 1, half = (screen_size >> 1) + (screen_size & 1), px = (int16_t)x, py = (int16_t)y, sz = size;

    /* the object's place made exactly, whole (fx_face_object): a far one's
       size, halved with its place by the chip, whole with it */
    if (object_now.known && object_now.place[2] > 0) {
        px = object_now.place[0];
        py = object_now.place[1];
        d = object_now.place[2];
        sz = (fx_real)size * (1 << fx_far_shift());
    }
#ifdef N64
    sprite_depth_bias = 0;
    sprite_depth_keep = 0;
    if (!fx_solid_hiding() && object_now.known && size > 0 && object_now.place[2] > 0) {
        if (seat_now.car && seat_now.tyre) {
            float pos[3] = { (float)px, (float)py, (float)d };
            fx_real tyre_r = (fx_real)(14.0 / 32.0) * sz;
            if (fx_face_seat_tyre(pos, tyre_r)) {
                px = object_now.place[0] = pos[0];
                py = object_now.place[1] = pos[1];
                d  = object_now.place[2] = pos[2];
            }
            sprite_depth_bias = (fx_real)0.75 * tyre_r;
        } else if (!seat_now.tyre && sz <= (fx_real)224.0 &&
                   object_now_shape != 0xA0CC && object_now_shape != 0xA0E8 &&
                   object_now_shape != 0xA104 && object_now_shape != 0xA120 &&
                   object_now_shape != 0xA190) {
            fx_real b = sz * (fx_real)2.4;
            sprite_depth_bias = (b > (fx_real)160.0) ? (fx_real)160.0 : b;
            sprite_depth_keep = 1;
        }
    }
#endif
    fx_real flx = fx_focal_x(), fly = fx_focal_y();
    sprite.set = screen_size != 0;
    sprite.fixed = size == 0;
    sprite.cx = v.cx + flx * px / d;
    sprite.cy = v.cy + fly * py / d;
    sprite.kx = size ? (flx * sz / d) / screen_size : (flx / fly);
    sprite.ky = size ? (fly * sz / d) / screen_size : (fx_real)1.0;
    sprite.bx = centre_x;
    sprite.by = centre_y;
    sprite.left = (uint16_t)(centre_x - half);
    sprite.top = (uint16_t)(centre_y - half);
}

int fx_sprite_fixed(void) { return mapped_fixed; }

int fx_sprite_map(uint16_t left, uint16_t top, float *cx, float *cy, float *bx, float *by, float *kx, float *ky)
{
    if (!sprite.set || left != sprite.left || top != sprite.top)
        return 0;
    sprite.set = 0;
    mapped_fixed = sprite.fixed;
    *cx = (float)sprite.cx;
    *cy = (float)sprite.cy;
    *bx = (int16_t)sprite.bx;
    *by = (int16_t)sprite.by;
    *kx = (float)sprite.kx;
    *ky = (float)sprite.ky;
    return 1;
}
