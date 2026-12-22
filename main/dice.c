/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "dice.h"
#include <math.h>
#include <string.h>

const uint8_t DICE_SIDES[6] = { 4, 6, 8, 10, 12, 20 };

void dice_sel_init(dice_sel_t *s)
{
    *s = (dice_sel_t){ .type = 1, .count = 1 };
}

void dice_count_step(dice_sel_t *s, int d)
{
    int n = s->count + d;
    s->count = n < 1 ? 1 : n > DICE_MAX ? DICE_MAX : n;
}

void dice_type_step(dice_sel_t *s, int d)
{
    s->type = ((s->type + d) % 6 + 6) % 6;
}

uint8_t dice_roll_one(uint8_t sides, uint32_t (*rnd)(void))
{
    /* Values at or above the last whole multiple of `sides` would bias low faces. */
    uint32_t limit = UINT32_MAX - UINT32_MAX % sides;
    uint32_t r;
    do {
        r = rnd();
    } while (r >= limit);
    return r % sides + 1;
}

/* first_ms and last_ms hold the two previous peaks, enough for a sliding window of 3. */
_Static_assert(SHAKE_PEAKS == 3, "shake_t keeps two earlier peaks");

void shake_init(shake_t *s)
{
    *s = (shake_t){ .armed = true };
}

static float length(float x, float y, float z)
{
    return sqrtf(x * x + y * y + z * z);
}

bool shake_feed(shake_t *s, const int32_t a_mg[3], uint32_t now_ms)
{
    /* Gravity is learnt only from samples of about 1 g, so shaking does not smear it. */
    float still = fabsf(length(a_mg[0], a_mg[1], a_mg[2]) - 1000.0f);
    if (still < 150.0f) {
        float share = s->level ? 0.1f : 1.0f;
        for (int i = 0; i < 3; i++) {
            s->g[i] += share * (a_mg[i] - s->g[i]);
        }
        s->level = true;
    }
    float d[3] = { a_mg[0] - s->g[0], a_mg[1] - s->g[1], a_mg[2] - s->g[2] };
    bool above = s->level && length(d[0], d[1], d[2]) > SHAKE_DEV_MG;
    /* A peak is a push that starts, or that turns straight back on itself. */
    bool rise = above && (!s->above || d[0] * s->push[0] + d[1] * s->push[1] + d[2] * s->push[2] < 0);
    if (rise) {
        memcpy(s->push, d, sizeof d);
    }
    s->above = above;

    if (!s->armed) {
        /* While disarmed, last_ms is the latest sample above the threshold. */
        if (now_ms - s->last_ms >= SHAKE_QUIET_MS) {
            s->armed = true;
            s->spent = false;
            s->peaks = 0;
        } else {
            if (above) {
                s->last_ms = now_ms;
            }
            return false;
        }
    }
    if (!rise || (s->peaks > 0 && now_ms - s->last_ms < SHAKE_GAP_MS)) {
        return false;
    }
    if (s->peaks == SHAKE_PEAKS - 1 && now_ms - s->first_ms <= SHAKE_WINDOW_MS) {
        s->armed = false;
        s->last_ms = now_ms;
        return true;
    }
    s->first_ms = s->last_ms;
    s->last_ms = now_ms;
    if (s->peaks < SHAKE_PEAKS - 1) {
        s->peaks++;
    }
    return false;
}

bool shake_active(const shake_t *s)
{
    return !s->armed && !s->spent;
}

void shake_spend(shake_t *s, uint32_t now_ms)
{
    s->armed = false;
    s->spent = true;
    s->last_ms = now_ms;
}

#define ENERGY_FULL_MG 6000.0f
#define ENERGY_UP      0.6f     /* share of the way there, each sample */
#define ENERGY_DOWN    0.08f

float shake_energy(const shake_t *s, float energy, const int32_t a_mg[3])
{
    float dev = s->level ? length(a_mg[0] - s->g[0], a_mg[1] - s->g[1], a_mg[2] - s->g[2]) : 0.0f;
    float now = (dev - SHAKE_DEV_MG) / (ENERGY_FULL_MG - SHAKE_DEV_MG);
    /* The root lifts easy shakes well up, and still leaves room above them. */
    now = now < 0.0f ? 0.0f : now > 1.0f ? 1.0f : sqrtf(now);
    return energy + (now > energy ? ENERGY_UP : ENERGY_DOWN) * (now - energy);
}

uint32_t knock_rate(uint8_t dice)
{
    return dice < 2 ? 10 : 12u + dice;       /* 1: 10, 2: 14, 10: 22 */
}

bool knock_allow(knock_gate_t *g, uint8_t dice, uint32_t now_ms)
{
    uint32_t period = (999u + knock_rate(dice)) / knock_rate(dice);
    uint32_t gap = dice < 2 ? 60u : 35u - (dice - 2u) * 10u / 8u;   /* 1: 60, 2: 35, 10: 25 */
    uint32_t slack = period - gap;           /* how early a knock may come */
    uint32_t ahead = g->due_ms - now_ms;     /* a due time in the past wraps to a huge one */

    if (now_ms - g->last_ms < gap || (ahead > slack && ahead <= slack + period)) {
        return false;
    }
    g->due_ms = (ahead <= slack ? g->due_ms : now_ms) + period;
    g->last_ms = now_ms;
    return true;
}

bool red_short(red_t *r, uint8_t id, bool is_red, bool pressed, uint32_t t_ms, bool spoil)
{
    if (!is_red) {
        r->held = pressed ? r->held | 1u << id : r->held & ~(1u << id);
        r->spoilt |= pressed;
        return false;
    }
    if (pressed) {
        r->down = true;
        r->spoilt = spoil || r->held;
        r->t_ms = t_ms;
        return false;
    }
    bool alone = r->down && !r->spoilt && t_ms - r->t_ms < LOCK_HOLD_MS;
    r->down = false;
    return alone;
}

float roll_build(uint32_t ms)
{
    return ms < BUILD_FULL_MS ? (float)ms / BUILD_FULL_MS : 1.0f;
}
