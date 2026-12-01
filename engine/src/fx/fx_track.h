/*
 * fx_track.h: the track a car's tyres stand on in the depth-tested 3D
 * (docs/polystunt64/native/DEPTH.md, 5): the course's collision models,
 * the ground the game's own simulation drives the cars on, placed where
 * each piece is drawn in the picture.
 */
#ifndef PS64_FX_TRACK_H
#define PS64_FX_TRACK_H

#include <stdint.h>
#include "fx/fx_real.h"

/* A picture begun: no pieces yet. */
void fx_track_picture(void);
/* Non-zero when object record has a valid collision model overlapping any
   active wheel's bounding volume on N64. */
int fx_track_record_touched(uint16_t record);
/* The object `object` (its slot + 1, draw_record_object) drawn with its
   model's axes `turn` (row i: model axis i in view space) at `place` in
   view space: its collision model, when its record has one, kept for the
   cars seated after it. Once a picture an object. */
void fx_track_piece(uint16_t object, const fx_real place[3], const fx_real turn[3][3]);
/* The ground under point p of car `car` (its slot + 1, draw_record_car),
   up the world's up in view space: the topmost surface of the collision
   models of the pieces a wheel of it touches whose cell holds the point
   straight over or under p, no more than 100 over p and no more than 100
   under it; its plane n . x = d, n facing up. 0 when none. The wheel is
   `wheel` (a tyre's object, its slot + 1) when not 0, else any of the
   car's. */
int fx_track_ground(uint16_t car, uint16_t wheel, const fx_real p[3], const fx_real up[3], fx_real n[3], fx_real *d);

#endif
