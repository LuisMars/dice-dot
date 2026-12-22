/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "rattle.h"
#include <math.h>
#include <string.h>

#define MS          (RATTLE_RATE_HZ / 1000)
#define TAU         6.2831853f
#define ATTACK      MS            /* every voice fades in over 1 ms ... */
#define RELEASE     (4 * MS)      /* ... and out over its last 4 ms */
#define GLIDE       (6 * MS)      /* the pitch starts high and settles */
#define SOFT        0.24f         /* up to here a knock is the gentle one, harder only adds a little */
#define PITCH_RISE  0.5f
#define CROWD       16000.0f      /* how soon new knocks give way to ringing ones */
#define CROWDED     9000.0f       /* ringing beyond this also cuts new knocks short */
#define KNEE        25000.0f      /* soft limiter: linear below, */
#define CEILING     29900.0f      /* never reaching this */

static uint32_t next_random(rattle_t *r)
{
    uint32_t x = r->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return r->rng = x;
}

/* 0..1 */
static float uni(rattle_t *r)
{
    return (next_random(r) >> 8) * (1.0f / 16777216.0f);
}

/* 1 +- spread */
static float vary(rattle_t *r, float spread)
{
    return 1.0f + spread * (2.0f * uni(r) - 1.0f);
}

static float unit(float v)
{
    return v > 1.0f ? 1.0f : v > 0.0f ? v : 0.0f;
}

void rattle_init(rattle_t *r, uint32_t seed)
{
    memset(r, 0, sizeof *r);
    r->rng = seed ? seed : 1;
}

/* A free voice, else the quietest one that has started, else the quietest one still
 * to come; what it was playing fades out in the tail. */
static rattle_voice_t *take_voice(rattle_t *r)
{
    rattle_voice_t *q = &r->voice[0];
    for (int i = 0; i < RATTLE_VOICES; i++) {
        rattle_voice_t *v = &r->voice[i];
        if (!v->len) {
            return v;
        }
        bool started = v->age >= 0;
        if (started != (q->age >= 0) ? started : v->env < q->env) {
            q = v;
        }
    }
    r->tail += q->last;
    return q;
}

/* A sine starting at zero that falls by 60 dB in `fall` samples, gliding down to hz. */
static void start_tone(rattle_tone_t *t, float amp, float hz, float glide, float fall)
{
    float w = TAU * hz / RATTLE_RATE_HZ;
    t->x = amp;
    t->y = 0.0f;
    t->c = cosf(w * glide);
    t->s = sinf(w * glide);
    t->dc = (cosf(w) - t->c) / GLIDE;
    t->ds = (sinf(w) - t->s) / GLIDE;
    t->d = expf(-6.9f / fall);
}

/* One knock of body pitch hz; bright (0..1) adds overtones, noisy (0..1) the attack. */
static void start_voice(rattle_t *r, int delay, float amp, float hz, float noisy, float bright, int len)
{
    rattle_voice_t *v = take_voice(r);
    float over1 = 0.08f + 0.75f * bright;
    float over2 = 0.55f * bright * bright;
    float body = amp / (1.0f + 0.5f * (over1 + over2));
    float glide = 1.08f + 0.06f * uni(r);

    start_tone(&v->tone[0], body, hz, glide, 0.7f * len);
    start_tone(&v->tone[1], body * over1 * vary(r, 0.25f), hz * 2.31f * vary(r, 0.06f), glide, 0.35f * len);
    start_tone(&v->tone[2], body * over2 * vary(r, 0.25f), hz * 3.87f * vary(r, 0.06f), glide, 0.2f * len);
    v->age = -delay;
    v->len = len;
    v->noise_len = 2 * MS + (int)(2 * MS * noisy);
    v->noise = body * (0.25f + 1.4f * noisy);
    v->noise_a = 0.08f + 0.27f * noisy;
    v->lp = v->slow = v->last = 0.0f;
    v->env = amp;
}

void rattle_knock(rattle_t *r, float strength, float energy, uint8_t sides)
{
    strength = unit(strength);
    energy = unit(energy);
    float loud = 0.65f * strength + 0.35f * energy;
    float hard = 0.6f * strength + 0.4f * energy;
    /* A harder hit is the same knock: louder and brighter, but no noisier or longer. */
    float noisy = hard < SOFT ? hard : SOFT;
    float bright = noisy + 0.5f * (hard - noisy);
    float level = 2500.0f + 22000.0f * (loud < SOFT ? loud : SOFT);
    level += loud > SOFT ? 19000.0f * (loud - SOFT) : 0.0f;

    /* d20 lowest, d4 highest. Hard shaking lifts the pitch by up to PITCH_RISE;
     * squared, so that easy shaking stays low. */
    int small = sides < 20 ? 20 - sides : 0;
    float hz = (500.0f + 8.0f * small) * (1.0f + PITCH_RISE * energy * energy) * vary(r, 0.15f);
    float amp = level * vary(r, 0.15f);
    int len = (int)((30.0f + 55.0f * noisy) * vary(r, 0.1f) * MS);
    len = len < 30 * MS ? 30 * MS : len;

    /* Knocks on top of others are softer and shorter, so a heap of them does not buzz. */
    float ringing = 0.0f;
    for (int i = 0; i < RATTLE_VOICES; i++) {
        const rattle_voice_t *v = &r->voice[i];
        ringing += v->len && v->age >= 0 ? v->env : 0.0f;
    }
    amp *= CROWD / (CROWD + ringing);
    if (ringing > CROWDED) {
        len = (int)(len * (CROWDED / ringing));
        len = len < 20 * MS ? 20 * MS : len;
    }

    start_voice(r, 0, amp, hz, noisy, bright, len);
}

void rattle_land(rattle_t *r, uint8_t dice)
{
    /* A die rocking to a stop: gentle knocks, further and further apart ... */
    static const uint8_t at_ms[3][4] = { { 0, 70 }, { 0, 45, 100 }, { 0, 28, 65, 115 } };
    int set = dice < 4 ? 0 : dice < 8 ? 1 : 2;
    for (int i = 0; i < set + 2; i++) {
        int at = at_ms[set][i] * MS + (i ? (int)(uni(r) * 4 * MS) : 0);
        start_voice(r, at, 6500.0f * vary(r, 0.05f), 612.0f * vary(r, 0.08f), 0.2f, 0.2f, 40 * MS);
    }
    /* ... then the last one, a little lower and firmer. */
    start_voice(r, 180 * MS, 11500.0f, 545.0f * vary(r, 0.03f), 0.2f, 0.2f, 43 * MS);
}

static float play_tone(rattle_tone_t *t, int age)
{
    float y = t->y;
    t->y = t->d * (t->c * y + t->s * t->x);
    t->x = t->d * (t->c * t->x - t->s * y);
    if (age < GLIDE) {
        t->c += t->dc;
        t->s += t->ds;
    }
    return y;
}

static float play_voice(rattle_t *r, rattle_voice_t *v)
{
    int age = v->age++;
    if (age < 0) {
        return 0.0f;
    }
    float out = 0.0f;
    for (int i = 0; i < 3; i++) {
        out += play_tone(&v->tone[i], age);
    }
    if (age < v->noise_len) {
        float white = 2.0f * uni(r) - 1.0f;
        float left = 1.0f - (float)age / v->noise_len;
        v->lp += v->noise_a * (white - v->lp);
        v->slow += 0.08f * (v->lp - v->slow);      /* takes out the rumble below ~600 Hz */
        out += v->noise * left * left * (v->lp - v->slow);
    }
    if (age < ATTACK) {
        out *= (float)age / ATTACK;
    }
    if (v->len - age < RELEASE) {
        out *= (float)(v->len - age) / RELEASE;
    }
    v->env *= v->tone[0].d;
    v->last = out;
    if (v->age >= v->len) {
        v->len = 0;
    }
    return out;
}

static float soft_limit(float v)
{
    float over = fabsf(v) - KNEE;
    if (over <= 0.0f) {
        return v;
    }
    float room = CEILING - KNEE;
    return copysignf(KNEE + room * over / (room + over), v);
}

void rattle_render(rattle_t *r, int16_t *out, int frames)
{
    for (int i = 0; i < frames; i++) {
        r->tail *= 0.97f;
        if (fabsf(r->tail) < 1.0f) {
            r->tail = 0.0f;             /* also keeps denormals away */
        }
        float mix = r->tail;
        for (int j = 0; j < RATTLE_VOICES; j++) {
            if (r->voice[j].len) {
                mix += play_voice(r, &r->voice[j]);
            }
        }
        out[i] = (int16_t)soft_limit(mix);
    }
}

bool rattle_silent(const rattle_t *r)
{
    for (int i = 0; i < RATTLE_VOICES; i++) {
        if (r->voice[i].len) {
            return false;
        }
    }
    return r->tail == 0.0f;
}
