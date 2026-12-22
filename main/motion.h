/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "die3d.h"

#define MOTION_W 378          /* the area the dice live in, px, y down */
#define MOTION_H 300
#define MOTION_SETTLE_MS 350

typedef struct {
    uint8_t type, count;
    bool settling;
    bool tumbling;            /* private from here to pose */
    bool idling;
    float impact;             /* hardest closing speed not yet reported, px/s */
    float settle_ms;
    float grid_r, r_from;     /* radius at rest; radius when the last kick or settle began */
    float shrink_ms;
    struct {
        float vx, vy;         /* px/s */
        float spin[3];        /* rad/s about the view axes: random part when tumbling, idle turn */
        float x0, y0, x1, y1; /* settling: from and to */
        quat_t q0, q1;
    } die[DICE_MAX];
    die_pose_t pose[DICE_MAX];
} motion_t;

/* Call die3d_init first. count is 1..DICE_MAX; values are the faces shown, one per die. */
void motion_reset(motion_t *m, uint8_t type, uint8_t count, const uint8_t *values); /* at rest in the grid */
void motion_kick(motion_t *m, uint32_t (*rnd)(void));   /* start tumbling with random velocity and spin */
void motion_push(motion_t *m, float ax_g, float ay_g);  /* shaking, gravity removed; screen axes (y down) */
void motion_settle(motion_t *m, const uint8_t *values); /* begin the glide to the grid */
bool motion_step(motion_t *m, uint32_t dt_ms);          /* true once at rest */
void motion_idle(motion_t *m);                          /* resting dice turn slowly; motion_step returns false */
float motion_impact(motion_t *m);                       /* hardest hit since the last call, px/s; 0 if none */
