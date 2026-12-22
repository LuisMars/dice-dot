/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "redraw.h"
#include <math.h>
#include <string.h>

/* What a die and its shadow reach from its centre, in radii: the shadow falls
 * down and right and is soft. Checked against die3d in the PC test. */
#define REACH_BEFORE 1.1f
#define REACH_AFTER  1.35f
#define REACH_PX     4
/* Above this share of the canvas in quarters, one full redraw is as cheap. */
#define FULL_QUARTERS 3

static int clampi(float v, int hi) { return v < 0 ? 0 : v > hi ? hi : (int)v; }

static bool empty(box_t b) { return b.x1 <= b.x0 || b.y1 <= b.y0; }

static box_t die_box(const die_pose_t *p)
{
    float before = REACH_BEFORE * p->r + REACH_PX, after = REACH_AFTER * p->r + REACH_PX;
    return (box_t){
        clampi(floorf(p->x - before), MOTION_W), clampi(floorf(p->y - before), MOTION_H),
        clampi(ceilf(p->x + after), MOTION_W), clampi(ceilf(p->y + after), MOTION_H),
    };
}

static box_t join(box_t a, box_t b)
{
    if (empty(a)) {
        return b;
    }
    if (empty(b)) {
        return a;
    }
    return (box_t){ a.x0 < b.x0 ? a.x0 : b.x0, a.y0 < b.y0 ? a.y0 : b.y0,
                    a.x1 > b.x1 ? a.x1 : b.x1, a.y1 > b.y1 ? a.y1 : b.y1 };
}

static bool overlap(box_t a, box_t b)
{
    return a.x0 < b.x1 && b.x0 < a.x1 && a.y0 < b.y1 && b.y0 < a.y1;
}

/* Join boxes until none overlap: a shadow drawn twice would be too dark. */
static void merge(redraw_t *plan)
{
    for (int i = 0; i < plan->n; i++) {
        for (int j = i + 1; j < plan->n; j++) {
            if (overlap(plan->box[i], plan->box[j])) {
                plan->box[i] = join(plan->box[i], plan->box[j]);
                plan->dice[i] |= plan->dice[j];
                plan->box[j] = plan->box[--plan->n];
                plan->dice[j] = plan->dice[plan->n];
                i = -1;             /* the bigger box may meet any other: start again */
                break;
            }
        }
    }
}

void redraw_plan(redraw_t *plan, box_t last[DICE_MAX], const die_pose_t *pose, int count, bool full)
{
    plan->n = 0;
    for (int i = 0; i < DICE_MAX; i++) {
        box_t now = i < count ? die_box(&pose[i]) : (box_t){ 0 };
        box_t both = join(now, last[i]);
        last[i] = now;
        if (!empty(both)) {
            plan->box[plan->n] = both;
            plan->dice[plan->n++] = i < count ? 1u << i : 0;
        }
    }
    merge(plan);

    int32_t area = 0;
    for (int i = 0; i < plan->n; i++) {
        area += (int32_t)(plan->box[i].x1 - plan->box[i].x0) * (plan->box[i].y1 - plan->box[i].y0);
    }
    if (full || area > MOTION_W * MOTION_H / 4 * FULL_QUARTERS) {
        plan->n = 1;
        plan->box[0] = (box_t){ 0, 0, MOTION_W, MOTION_H };
        plan->dice[0] = (1u << count) - 1;
    }
}

void redraw_band(const redraw_t *plan, uint16_t *fb, const uint16_t *tray, uint8_t type,
                 const die_pose_t *pose, int b0, int b1, void (*between)(void *), void *arg)
{
    for (int k = 0; k < plan->n; k++) {
        box_t b = plan->box[k];
        int y0 = b.y0 > b0 ? b.y0 : b0, y1 = b.y1 < b1 ? b.y1 : b1;
        if (y1 <= y0) {
            continue;
        }
        size_t bytes = (size_t)(b.x1 - b.x0) * sizeof *fb;
        for (int y = y0; y < y1; y++) {
            size_t at = (size_t)y * MOTION_W + b.x0;
            if (tray) {
                memcpy(fb + at, tray + at, bytes);
            } else {
                memset(fb + at, 0, bytes);
            }
        }
        /* Full-width rows: the box's dice never reach beyond it sideways. */
        uint16_t *band = fb + (size_t)y0 * MOTION_W;
        for (int body = 0; body < 2; body++) {          /* all shadows, then all dice */
            for (int i = 0; i < DICE_MAX; i++) {
                if (!(plan->dice[k] >> i & 1)) {
                    continue;
                }
                die_pose_t p = pose[i];
                p.y -= y0;
                (body ? die3d_draw : die3d_shadow)(band, MOTION_W, y1 - y0, type, &p);
                if (between) {
                    between(arg);
                }
            }
        }
    }
}
