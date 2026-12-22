/* SPDX-License-Identifier: GPL-3.0-or-later */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "motion.h"
#include "redraw.h"

#define PIXELS (MOTION_W * MOTION_H)

static uint32_t rnd(void) { return ((uint32_t)rand() << 16) ^ (uint32_t)rand(); }

static uint16_t tray[PIXELS], kept[PIXELS], fresh[PIXELS];

static void full_frame(const motion_t *m)
{
    memcpy(fresh, tray, sizeof tray);
    for (int i = 0; i < m->count; i++) {
        die3d_shadow(fresh, MOTION_W, MOTION_H, m->type, &m->pose[i]);
    }
    for (int i = 0; i < m->count; i++) {
        die3d_draw(fresh, MOTION_W, MOTION_H, m->type, &m->pose[i]);
    }
}

/* Redrawing only the boxes, in two bands, gives the same picture as drawing it all. */
static void test_same_picture(int type, int count)
{
    uint8_t v[DICE_MAX] = { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1 };
    motion_t m;
    motion_reset(&m, type, count, v);
    motion_idle(&m);
    box_t last[DICE_MAX] = { 0 };
    redraw_t plan;
    int part = 0, frames = 0;
    for (int f = 0; f < 90; f++, frames++) {
        if (f == 10) {
            motion_kick(&m, rnd);
        }
        if (f > 10 && f < 60 && f % 3 == 0) {
            motion_push(&m, (int)(rnd() % 9) - 4, (int)(rnd() % 9) - 4);
        }
        if (f == 60) {
            motion_settle(&m, v);
        }
        motion_step(&m, 33);
        redraw_plan(&plan, last, m.pose, m.count, f == 0);
        redraw_band(&plan, kept, tray, m.type, m.pose, 0, MOTION_H / 2, NULL, NULL);
        redraw_band(&plan, kept, tray, m.type, m.pose, MOTION_H / 2, MOTION_H, NULL, NULL);
        full_frame(&m);
        assert(memcmp(kept, fresh, sizeof kept) == 0);
        part += !(plan.n == 1 && plan.box[0].x1 - plan.box[0].x0 == MOTION_W
                  && plan.box[0].y1 - plan.box[0].y0 == MOTION_H);
        for (int i = 0; i < plan.n; i++) {
            for (int j = 0; j < i; j++) {
                box_t a = plan.box[i], b = plan.box[j];
                assert(a.x1 <= b.x0 || b.x1 <= a.x0 || a.y1 <= b.y0 || b.y1 <= a.y0);
            }
        }
    }
    if (count == 1) {
        assert(part > frames * 9 / 10);      /* one die is nearly never a full redraw */
    }
}

/* Every pixel a die or its shadow changes, lies in its box. */
static void test_reach(void)
{
    static const float R[] = { 20, 28, 43, 70, 110 };
    for (int n = 0; n < 3000; n++) {
        quat_t q = { (int)(rnd() % 2001) - 1000, (int)(rnd() % 2001) - 1000,
                     (int)(rnd() % 2001) - 1000, (int)(rnd() % 2001) - 1000 };
        float len = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        q = (quat_t){ q.w / len, q.x / len, q.y / len, q.z / len };
        die_pose_t p = { 120 + rnd() % 100 + 0.37f, 120 + rnd() % 60 + 0.71f, R[n % 5], q };
        box_t last[DICE_MAX] = { 0 };
        redraw_t plan;
        redraw_plan(&plan, last, &p, 1, false);
        for (int i = 0; i < PIXELS; i++) {
            fresh[i] = 0x7bef;
        }
        die3d_shadow(fresh, MOTION_W, MOTION_H, n % 6, &p);
        die3d_draw(fresh, MOTION_W, MOTION_H, n % 6, &p);
        box_t b = last[0];
        for (int y = 0; y < MOTION_H; y++) {
            for (int x = 0; x < MOTION_W; x++) {
                assert(fresh[y * MOTION_W + x] == 0x7bef || (x >= b.x0 && x < b.x1 && y >= b.y0 && y < b.y1));
            }
        }
    }
}

int main(void)
{
    die3d_init();
    die3d_table(tray, MOTION_W, MOTION_H);
    test_reach();
    for (int count = 1; count <= DICE_MAX; count++) {
        test_same_picture(count % 6, count);
    }
    for (int type = 0; type < 6; type++) {
        test_same_picture(type, 1);
        test_same_picture(type, 2);
    }
    puts("redraw ok");
    return 0;
}
