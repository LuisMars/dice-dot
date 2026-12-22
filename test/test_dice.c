/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <math.h>
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "dice.h"

static uint32_t rnd(void)
{
    return ((uint32_t)rand() << 16) ^ (uint32_t)rand();
}

static int stub_calls;
static uint32_t stub(void)
{
    return stub_calls++ == 0 ? UINT32_MAX : 0;
}

/* Feed `ms` of samples every 20 ms, alternating `hi` and `lo` mg each 60 ms. */
static int shake_run(shake_t *s, uint32_t *now, int ms, int32_t hi, int32_t lo)
{
    int rolls = 0;
    for (int t = 0; t < ms; t += 20, *now += 20) {
        int32_t a[3] = { (t / 60) % 2 ? lo : hi, 0, 0 };
        rolls += shake_feed(s, a, *now);
    }
    return rolls;
}

static void test_selection(void)
{
    dice_sel_t s;
    dice_sel_init(&s);
    assert(s.count == 1 && DICE_SIDES[s.type] == 6);
    dice_count_step(&s, +20);
    assert(s.count == 10);
    dice_count_step(&s, -20);
    assert(s.count == 1);
    s.type = 0;
    dice_type_step(&s, -1);
    assert(s.type == 5);
    dice_type_step(&s, +1);
    assert(s.type == 0);
}

static void test_roll(void)
{
    srand(1);
    for (int d = 0; d < 6; d++) {
        int sides = DICE_SIDES[d];
        int seen[21] = { 0 };
        for (int i = 0; i < 60000; i++) {
            int r = dice_roll_one(sides, rnd);
            assert(r >= 1 && r <= sides);
            seen[r]++;
        }
        int want = 60000 / sides;
        for (int f = 1; f <= sides; f++) {
            assert(abs(seen[f] - want) <= want * 15 / 100);
        }
    }
    assert(dice_roll_one(6, stub) == 1);
    assert(stub_calls == 2);
}

static void test_rest(void)
{
    for (int axis = 0; axis < 3; axis++) {
        for (int sign = -1; sign <= 1; sign += 2) {
            shake_t s;
            shake_init(&s);
            int32_t a[3] = { 0 };
            a[axis] = sign * 1000;
            for (uint32_t now = 0; now < 2000; now += 20) {
                assert(!shake_feed(&s, a, now));
            }
        }
    }
}

static void test_knock(void)
{
    shake_t s;
    shake_init(&s);
    uint32_t now = 0;
    assert(shake_run(&s, &now, 40, 3000, 3000) == 0);
    assert(shake_run(&s, &now, 2000, 1000, 1000) == 0);
}

static void test_shake(uint32_t now)
{
    shake_t s;
    shake_init(&s);
    assert(shake_run(&s, &now, 3000, 2500, 1000) == 1);
    assert(shake_run(&s, &now, 300, 1000, 1000) == 0);
    assert(shake_run(&s, &now, 3000, 2500, 1000) == 1);
}

/* A stale first peak must not hide three later ones inside one window. */
static void test_sliding_window(void)
{
    shake_t s;
    shake_init(&s);
    int rolls = 0;
    for (uint32_t now = 0; now <= 800; now += 20) {
        bool hit = now == 0 || now == 500 || now == 700 || now == 800;
        int32_t a[3] = { 0, 0, hit ? 2500 : 1000 };
        bool rolled = shake_feed(&s, a, now);
        assert(!rolled || now == 800);
        rolls += rolled;
    }
    assert(rolls == 1);
}

static void test_active(void)
{
    shake_t s;
    shake_init(&s);
    int32_t still[3] = { 1000, 0, 0 };
    int32_t strong[3] = { 2500, 0, 0 };
    assert(!shake_active(&s));
    assert(!shake_feed(&s, still, 0));
    assert(!shake_active(&s));

    bool rolled = false;
    uint32_t now = 20, last = 0;
    for (; now <= 2000; now += 20) {
        bool hi = (now / 60) % 2;
        rolled |= shake_feed(&s, hi ? strong : still, now);
        assert(shake_active(&s) == rolled);
        if (hi) {
            last = now;
        }
    }
    assert(rolled);
    shake_feed(&s, still, last + SHAKE_QUIET_MS - 20);
    assert(shake_active(&s));
    shake_feed(&s, still, last + SHAKE_QUIET_MS);
    assert(!shake_active(&s));
}

/* A moderate shake across gravity: the total force hardly changes, the direction does. */
static void test_sideways(void)
{
    shake_t s;
    int rolls = 0;
    shake_init(&s);
    for (uint32_t t = 0; t < 1500; t += 20) {
        int32_t side = t < 300 ? 0 : (t / 100) % 2 ? 900 : -900;
        rolls += shake_feed(&s, (int32_t[3]){ side, 0, 1000 }, t);
    }
    assert(rolls == 1);
}

/* Picking the device up and turning it over slowly is not a shake. */
static void test_turn_over(void)
{
    shake_t s;
    shake_init(&s);
    for (uint32_t t = 0; t < 2000; t += 20) {
        float a = t < 500 ? 0 : t > 1500 ? 3.14159f : (t - 500) * 3.14159f / 1000;
        assert(!shake_feed(&s, (int32_t[3]){ (int32_t)(1000 * sinf(a)), 0, (int32_t)(1000 * cosf(a)) }, t));
    }
}

/* A knock that makes the case ring is still one knock. */
static void test_ringing_knock(void)
{
    static const int32_t RING[6] = { 4000, -3000, 2500, -2000, 1500, -900 };
    shake_t s;
    shake_init(&s);
    for (uint32_t t = 0; t < 1000; t += 20) {
        int32_t side = t >= 300 && t < 420 ? RING[(t - 300) / 20] : 0;
        assert(!shake_feed(&s, (int32_t[3]){ side, 0, 1000 }, t));
    }
}

/* A shake that was spent starts nothing until it has paused. */
static void test_spent(void)
{
    shake_t s;
    uint32_t now = 1000;
    shake_init(&s);
    shake_run(&s, &now, 500, 1000, 1000);
    shake_run(&s, &now, 1000, 2500, 0);
    assert(shake_active(&s));
    shake_spend(&s, now);
    assert(!shake_active(&s));
    assert(shake_run(&s, &now, 2000, 2500, 0) == 0 && !shake_active(&s));
    shake_run(&s, &now, 500, 1000, 1000);
    assert(shake_run(&s, &now, 1000, 2500, 0) == 1 && shake_active(&s));
}

static void test_build(void)
{
    assert(roll_build(0) == 0 && roll_build(BUILD_FULL_MS) == 1 && roll_build(UINT32_MAX) == 1);
    assert(fabsf(roll_build(BUILD_FULL_MS / 2) - 0.5f) < 1e-6f);
}

static void test_energy(void)
{
    shake_t s;
    shake_init(&s);
    int32_t still[3] = { 0, 0, 1000 }, edge[3] = { SHAKE_DEV_MG, 0, 1000 }, hard[3] = { 6000, 0, 1000 };
    assert(shake_energy(&s, 0, hard) == 0);      /* gravity not learnt yet */
    shake_feed(&s, still, 0);
    assert(shake_energy(&s, 0, still) == 0 && shake_energy(&s, 0, edge) == 0);
    float e = 0;
    for (int i = 0; i < 3; i++) {
        e = shake_energy(&s, e, hard);
    }
    assert(e > 0.9f && e <= 1.0f);
    float down = shake_energy(&s, e, still);
    assert(down < e && down > 0.8f * e);
    /* Easy, firm and hard shakes are clearly apart, and an easy one is not faint. */
    float level[3];
    for (int k = 0; k < 3; k++) {
        static const int32_t PUSH_MG[3] = { 1000, 2500, 6000 };
        level[k] = 0;
        for (int i = 0; i < 20; i++) {
            level[k] = shake_energy(&s, level[k], (int32_t[3]){ PUSH_MG[k], 0, 1000 });
        }
    }
    assert(level[0] > 0.25f && level[1] > level[0] + 0.2f && level[2] > level[1] + 0.2f && level[2] > 0.99f);
}

/* The most knocks a second, asking every `step` ms. */
static void test_knock_gate(uint8_t dice, uint32_t gap, uint32_t step, uint32_t start)
{
    knock_gate_t g = { 0 };
    uint32_t last = 0, n = 0;
    for (uint32_t t = 0; t < 10000; t += step) {
        if (knock_allow(&g, dice, start + t)) {
            assert(!n || t - last >= gap);
            last = t;
            n++;
        }
    }
    assert(n <= 10 * knock_rate(dice) + 2);
    assert(n >= 7 * knock_rate(dice));
}

static bool red(red_t *r, bool pressed, uint32_t t, bool spoil)
{
    return red_short(r, 5, true, pressed, t, spoil);
}

static void other(red_t *r, bool pressed, uint32_t t)
{
    assert(!red_short(r, 2, false, pressed, t, false));
}

static void test_red(void)
{
    red_t r = { 0 };
    assert(!red(&r, true, 100, false));
    assert(red(&r, false, 699, false));
    assert(!red(&r, false, 700, false));        /* no press */
    red(&r, true, 1000, false);
    assert(!red(&r, false, 1600, false));       /* a hold */
    red(&r, true, 2000, false);                 /* then left */
    other(&r, true, 2100);
    other(&r, false, 2150);
    assert(!red(&r, false, 2200, false));
    red(&r, true, 3000, true);                  /* cannot count from the start */
    assert(!red(&r, false, 3100, false));
    other(&r, true, 4000);                      /* left first, up before red is */
    red(&r, true, 4050, false);
    other(&r, false, 4070);
    assert(!red(&r, false, 4100, false));
    red(&r, true, 5000, false);                 /* and all up again */
    assert(red(&r, false, 5100, false));
}

/* An easy shake: 1.3 Hz, 0.8 g from side to side. */
static void test_relaxed(uint32_t phase)
{
    shake_t s;
    shake_init(&s);
    int rolls = 0;
    for (uint32_t t = 0; t < 500; t += 20) {
        assert(!shake_feed(&s, (int32_t[3]){ 0, 0, 1000 }, t));
    }
    for (uint32_t t = 500; t < 3000; t += 20) {
        float side = 800.0f * sinf(6.2831853f * 1.3f * (t - 500 + phase) / 1000.0f);
        rolls += shake_feed(&s, (int32_t[3]){ (int32_t)side, 0, 1000 }, t);
        assert(t < 500 + 1500 || shake_active(&s));      /* and it goes on */
    }
    assert(rolls == 1);
}

int main(void)
{
    test_spent();
    test_energy();
    test_build();
    for (uint32_t step = 1; step <= 20; step += 19) {
        test_knock_gate(1, 60, step, 5000);
        test_knock_gate(2, 35, step, 5000);
        test_knock_gate(10, 25, step, UINT32_MAX - 3000);
    }
    test_red();
    for (uint32_t phase = 0; phase < 770; phase += 7) {
        test_relaxed(phase);
    }
    test_ringing_knock();
    test_sideways();
    test_turn_over();
    test_active();
    test_selection();
    test_roll();
    test_rest();
    test_knock();
    test_sliding_window();
    test_shake(0);
    test_shake(UINT32_MAX - 100);
    puts("OK");
    return 0;
}
