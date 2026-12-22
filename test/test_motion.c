/* SPDX-License-Identifier: GPL-3.0-or-later */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../main/motion.h"

static uint32_t rnd(void) { return (uint32_t)rand() << 16 ^ (uint32_t)rand(); }
static float frand(void) { return (float)rand() / (float)RAND_MAX * 2.0f - 1.0f; }

static void values_for(uint8_t type, uint8_t *values)
{
    for (int i = 0; i < DICE_MAX; i++) {
        values[i] = 1 + (i * 7 + 2) % DICE_SIDES[type];
    }
}

static void check_sane(const motion_t *m)
{
    for (int i = 0; i < m->count; i++) {
        const die_pose_t *p = &m->pose[i];
        quat_t q = p->q;
        assert(isfinite(p->x) && isfinite(p->y) && isfinite(p->r));
        assert(p->x >= p->r - 0.01f && p->x <= MOTION_W - p->r + 0.01f);
        assert(p->y >= p->r - 0.01f && p->y <= MOTION_H - p->r + 0.01f);
        assert(fabsf(sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z) - 1) < 1e-3f);
    }
}

static void test_grid(void)
{
    uint8_t v[DICE_MAX];
    for (int type = 0; type < 6; type++) {
        values_for(type, v);
        for (int count = 1; count <= DICE_MAX; count++) {
            motion_t m;
            motion_reset(&m, type, count, v);
            assert(m.type == type && m.count == count && !m.settling);
            check_sane(&m);
            for (int i = 0; i < count; i++) {
                assert(die3d_front(type, m.pose[i].q) == v[i]);
                for (int j = 0; j < i; j++) {
                    assert(hypotf(m.pose[i].x - m.pose[j].x, m.pose[i].y - m.pose[j].y)
                           >= m.pose[i].r + m.pose[j].r);
                }
            }
            motion_t before = m;
            motion_push(&m, 2, 2);
            assert(motion_step(&m, 33));
            for (int i = 0; i < count; i++) {
                assert(m.pose[i].x == before.pose[i].x && m.pose[i].y == before.pose[i].y);
            }
        }
    }
    /* Seven d6: rows of 4 and 3, the short one centred; one die is capped at 110. */
    motion_t m;
    values_for(1, v);
    motion_reset(&m, 1, 7, v);
    assert(m.pose[0].y == 75 && m.pose[4].y == 225 && m.pose[0].x == 47.25f && m.pose[4].x == 94.5f);
    assert(fabsf(m.pose[0].r - 0.46f * 94.5f) < 1e-3f);
    motion_reset(&m, 1, 1, v);
    assert(m.pose[0].x == 189 && m.pose[0].y == 150 && m.pose[0].r == 110);
}

static void test_tumble_and_settle(void)
{
    uint8_t v[DICE_MAX];
    for (int type = 0; type < 6; type++) {
        values_for(type, v);
        for (int count = 1; count <= DICE_MAX; count++) {
            motion_t m, grid;
            motion_reset(&grid, type, count, v);
            m = grid;
            motion_kick(&m, rnd);
            float travel[DICE_MAX] = { 0 }, turn[DICE_MAX] = { 0 };
            for (int t = 0; t < 5000; t += 33) {
                motion_t before = m;
                motion_push(&m, 3 * frand(), 3 * frand());
                assert(!motion_step(&m, 33));
                check_sane(&m);
                for (int i = 0; i < count; i++) {
                    quat_t a = before.pose[i].q, b = m.pose[i].q;
                    travel[i] += hypotf(m.pose[i].x - before.pose[i].x, m.pose[i].y - before.pose[i].y);
                    turn[i] += 1 - fabsf(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z);
                }
            }
            for (int i = 0; i < count; i++) {
                assert(travel[i] > 100 && turn[i] > 0.1f);
            }

            motion_t before = m;
            motion_settle(&m, v);
            assert(m.settling);
            assert(!motion_step(&m, 1)); /* no jump on the first frame */
            for (int i = 0; i < count; i++) {
                quat_t a = before.pose[i].q, b = m.pose[i].q;
                assert(hypotf(m.pose[i].x - before.pose[i].x, m.pose[i].y - before.pose[i].y) < 4);
                assert(fabsf(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z) > 0.999f);
            }
            int ms = 1;
            bool rest = false;
            while (!rest) {
                rest = motion_step(&m, 33);
                ms += 33;
                check_sane(&m);
                assert(ms <= MOTION_SETTLE_MS + 50);
            }
            assert(!m.settling && ms >= MOTION_SETTLE_MS);
            for (int i = 0; i < count; i++) {
                assert(die3d_front(type, m.pose[i].q) == v[i]);
                assert(fabsf(m.pose[i].x - grid.pose[i].x) < 1e-3f);
                assert(fabsf(m.pose[i].y - grid.pose[i].y) < 1e-3f);
            }
            assert(motion_step(&m, 33));
        }
    }
}

static void test_long_step(void)
{
    uint8_t v[DICE_MAX];
    values_for(5, v);
    motion_t a, b;
    motion_reset(&a, 5, 10, v);
    motion_kick(&a, rnd);
    b = a;
    motion_step(&a, 5000);
    motion_step(&b, 50);
    check_sane(&a);
    for (int i = 0; i < 10; i++) {
        assert(a.pose[i].x == b.pose[i].x && a.pose[i].y == b.pose[i].y && a.pose[i].q.w == b.pose[i].q.w);
    }
    motion_settle(&a, v);
    for (int i = 0; i < 7; i++) {
        assert(!motion_step(&a, 5000) || i == 6); /* 350 ms takes seven 50 ms steps */
    }
    assert(!a.settling);
    check_sane(&a);
}

static void test_radius(void)
{
    uint8_t v[DICE_MAX];
    values_for(1, v);
    for (int count = 1; count <= DICE_MAX; count++) {
        motion_t m;
        motion_reset(&m, 1, count, v);
        float grid = m.pose[0].r;

        /* Shrinks over 120 ms of simulated time, however the frames fall. */
        motion_kick(&m, rnd);
        assert(m.pose[0].r == grid);
        motion_t coarse = m;
        for (int i = 0; i < 40; i++) {
            motion_step(&m, 1);
        }
        motion_step(&coarse, 40);
        assert(m.pose[0].r < grid && m.pose[0].r > 0.65f * grid);
        assert(fabsf(m.pose[0].r - coarse.pose[0].r) < 1e-3f);

        /* Settling before the shrink has finished: no jump, then back to the grid. */
        float r = m.pose[0].r;
        motion_settle(&m, v);
        motion_step(&m, 1);
        assert(fabsf(m.pose[0].r - r) < 0.01f);
        while (!motion_step(&m, 33)) {
            for (int i = 0; i < count; i++) {
                assert(m.pose[i].r >= r - 1e-3f && m.pose[i].r <= grid);
            }
            r = m.pose[0].r;
        }
        for (int i = 0; i < count; i++) {
            assert(m.pose[i].r == grid);
        }

        motion_kick(&m, rnd);
        for (int i = 0; i < 4; i++) {
            motion_step(&m, 50);
        }
        for (int i = 0; i < count; i++) {
            assert(fabsf(m.pose[i].r - 0.65f * grid) < 1e-3f);
        }
        motion_kick(&m, rnd); /* again: no further shrinking */
        for (int t = 0; t < 200; t += 10) {
            motion_step(&m, 10);
            for (int i = 0; i < count; i++) {
                assert(fabsf(m.pose[i].r - 0.65f * grid) < 1e-3f);
            }
        }
        motion_settle(&m, v);
        while (!motion_step(&m, 33)) {}
        for (int i = 0; i < count; i++) {
            assert(m.pose[i].r == grid);
        }
    }
}

/* Every die gets at least a grid cell away from where it started. */
static void test_room(void)
{
    static const struct { int count, cols; } CASES[] = { { 6, 3 }, { 10, 4 } };
    uint8_t v[DICE_MAX];
    values_for(1, v);
    for (int c = 0; c < 2; c++) {
        motion_t m, start;
        motion_reset(&m, 1, CASES[c].count, v);
        start = m;
        motion_kick(&m, rnd);
        float far[DICE_MAX] = { 0 };
        for (int t = 0; t < 3000; t += 33) {
            motion_push(&m, 3 * frand(), 3 * frand());
            motion_step(&m, 33);
            for (int i = 0; i < m.count; i++) {
                float d = hypotf(m.pose[i].x - start.pose[i].x, m.pose[i].y - start.pose[i].y);
                far[i] = fmaxf(far[i], d);
            }
        }
        for (int i = 0; i < m.count; i++) {
            assert(far[i] >= (float)MOTION_W / CASES[c].cols);
        }
    }
}

/* Where the model axis that faced the viewer at q0 points at q1. */
static void moved_front(quat_t q0, quat_t q1, float *x, float *y)
{
    /* The rotation from q0 to q1 is q1 * conj(q0); apply it to +z. */
    float w = q1.w * q0.w + q1.x * q0.x + q1.y * q0.y + q1.z * q0.z;
    float i = -q1.w * q0.x + q1.x * q0.w - q1.y * q0.z + q1.z * q0.y;
    float j = -q1.w * q0.y + q1.x * q0.z + q1.y * q0.w - q1.z * q0.x;
    float k = -q1.w * q0.z - q1.x * q0.y + q1.y * q0.x + q1.z * q0.w;
    *x = 2 * (i * k + w * j);
    *y = 2 * (j * k - w * i);
}

static void test_physics(void)
{
    uint8_t v[DICE_MAX];
    values_for(1, v);
    motion_t m;

    /* Moving right rolls right; moving up the screen rolls up. */
    for (int up = 0; up < 2; up++) {
        motion_reset(&m, 1, 1, v);
        motion_kick(&m, rnd);
        m.die[0].vx = up ? 0 : 300;
        m.die[0].vy = up ? -300 : 0;
        m.die[0].spin[0] = m.die[0].spin[1] = m.die[0].spin[2] = 0;
        quat_t q = m.pose[0].q;
        motion_step(&m, 30);
        float x, y;
        moved_front(q, m.pose[0].q, &x, &y);
        assert(up ? y > 0.02f && fabsf(x) < 1e-3f : x > 0.02f && fabsf(y) < 1e-3f);
    }

    /* Head on: equal masses swap velocities, less the 0.8 restitution. */
    motion_reset(&m, 1, 2, v);
    motion_kick(&m, rnd);
    m.die[0].vx = m.die[0].vy = m.die[1].vx = m.die[1].vy = 0;
    for (int i = 0; i < 3; i++) {
        motion_step(&m, 50); /* shrink first */
    }
    m.pose[0].x = MOTION_W / 2.0f - m.pose[0].r - 5;
    m.pose[1].x = MOTION_W / 2.0f + m.pose[1].r + 5;
    m.die[0].vx = 500;
    m.die[1].vx = -500;
    m.die[0].vy = m.die[1].vy = 0;
    for (int i = 0; i < 3; i++) {
        motion_step(&m, 10);
    }
    assert(m.die[0].vx < -350 && m.die[0].vx > -410 && m.die[1].vx > 350 && m.die[1].vx < 410);
    assert(m.pose[1].x - m.pose[0].x >= 2 * m.pose[0].r - 0.01f);

    /* A violent push is capped at 1500 px/s. */
    motion_push(&m, 1000, -1000);
    for (int i = 0; i < 2; i++) {
        assert(hypotf(m.die[i].vx, m.die[i].vy) <= 1500.1f);
    }
    assert(m.die[0].vx > 0 && m.die[0].vy < 0);
}

/* The rotation that takes a to b: b * conj(a). */
static quat_t change(quat_t a, quat_t b)
{
    return (quat_t){
        b.w * a.w + b.x * a.x + b.y * a.y + b.z * a.z,
        -b.w * a.x + b.x * a.w - b.y * a.z + b.z * a.y,
        -b.w * a.y + b.x * a.z + b.y * a.w - b.z * a.x,
        -b.w * a.z - b.x * a.y + b.y * a.x + b.z * a.w,
    };
}

static void test_idle(void)
{
    uint8_t v[DICE_MAX];
    for (int type = 0; type < 6; type++) {
        values_for(type, v);
        motion_t m, grid;
        motion_reset(&grid, type, 7, v);
        m = grid;
        motion_idle(&m);
        float turn[DICE_MAX] = { 0 };
        for (int t = 0; t < 3000; t += 33) {
            motion_t before = m;
            motion_push(&m, 3, 3); /* shaking does nothing until a kick */
            assert(!motion_step(&m, 33));
            check_sane(&m);
            for (int i = 0; i < m.count; i++) {
                quat_t a = before.pose[i].q, b = m.pose[i].q;
                float d = fabsf(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z);
                turn[i] += 2 * acosf(fminf(d, 1));
                assert(m.pose[i].x == grid.pose[i].x && m.pose[i].y == grid.pose[i].y);
                assert(m.pose[i].r == grid.pose[i].r);
            }
        }
        for (int i = 0; i < m.count; i++) {
            assert(turn[i] > 1.5f && turn[i] < 2.1f); /* about 0.6 rad/s for 3 s */
            for (int j = 0; j < i; j++) {             /* each about its own axis */
                quat_t a = change(grid.pose[i].q, m.pose[i].q), b = change(grid.pose[j].q, m.pose[j].q);
                assert(fabsf(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z) < 0.999f);
            }
        }
        assert(motion_impact(&m) == 0);

        motion_t kicked = m;
        motion_kick(&kicked, rnd);
        assert(!motion_step(&kicked, 33));
        assert(kicked.pose[0].x != grid.pose[0].x);

        motion_settle(&m, v);
        while (!motion_step(&m, 33)) {}
        motion_t still = m;
        assert(motion_step(&m, 33));
        for (int i = 0; i < m.count; i++) {
            assert(die3d_front(type, m.pose[i].q) == v[i]);
            assert(m.pose[i].q.w == still.pose[i].q.w);
        }

        motion_idle(&m);
        motion_reset(&m, type, 7, v);
        assert(motion_step(&m, 33)); /* reset ends it too */
    }
}

static void test_impact(void)
{
    uint8_t v[DICE_MAX];
    values_for(1, v);
    motion_t m;
    motion_reset(&m, 1, 2, v);
    assert(motion_impact(&m) == 0);
    motion_step(&m, 33);
    assert(motion_impact(&m) == 0);

    motion_kick(&m, rnd);
    m.die[0].vx = m.die[0].vy = m.die[1].vx = m.die[1].vy = 0;
    for (int i = 0; i < 3; i++) {
        motion_step(&m, 50); /* shrink first */
    }
    assert(motion_impact(&m) == 0);
    m.pose[0].x = MOTION_W / 2.0f - m.pose[0].r - 2;
    m.pose[1].x = MOTION_W / 2.0f + m.pose[1].r + 2;
    m.die[0].vx = 300;
    m.die[1].vx = -300;
    for (int i = 0; i < 3; i++) {
        motion_step(&m, 10);
    }
    float hit = motion_impact(&m);
    assert(hit > 580 && hit <= 600);
    assert(motion_impact(&m) == 0);

    /* A wall: the speed into it, the harder of two hits. */
    m.pose[0].x = m.pose[0].r + 1;
    m.pose[1].x = MOTION_W - m.pose[1].r - 1;
    m.die[0].vx = -200;
    m.die[1].vx = 700;
    motion_step(&m, 10);
    hit = motion_impact(&m);
    assert(hit > 680 && hit <= 700);
    assert(motion_impact(&m) == 0);

    /* A hit nobody read does not carry into the next roll. */
    m.pose[0].x = m.pose[0].r + 1;
    m.die[0].vx = -500;
    motion_step(&m, 10);
    motion_kick(&m, rnd);
    assert(motion_impact(&m) == 0);
}

int main(void)
{
    die3d_init();
    test_grid();
    test_tumble_and_settle();
    test_long_step();
    test_radius();
    test_room();
    test_physics();
    test_idle();
    test_impact();
    puts("motion ok");
    return 0;
}
