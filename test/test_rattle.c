/* SPDX-License-Identifier: GPL-3.0-or-later */
/* test_rattle [gentle.wav hard2.wav hard10.wav build_land.wav] */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rattle.h"

#define MS(t) ((t) * RATTLE_RATE_HZ / 1000)

static int peak(const int16_t *a, int n)
{
    int p = 0;
    for (int i = 0; i < n; i++) {
        if (abs(a[i]) > p) {
            p = abs(a[i]);
        }
    }
    return p;
}

static int max_jump(const int16_t *a, int n)
{
    int p = abs(a[0]);
    for (int i = 1; i < n; i++) {
        if (abs(a[i] - a[i - 1]) > p) {
            p = abs(a[i] - a[i - 1]);
        }
    }
    return p;
}

static double energy_of(const int16_t *a, int n)
{
    double e = 0;
    for (int i = 0; i < n; i++) {
        e += (double)a[i] * a[i];
    }
    return e;
}

/* |X_k|^2 of a DFT of length n (Goertzel). */
static double bin_power(const int16_t *a, int n, int k)
{
    double w = 2 * cos(6.283185307179586 * k / n), s1 = 0, s2 = 0;
    for (int i = 0; i < n; i++) {
        double s0 = a[i] + w * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    return s1 * s1 + s2 * s2 - w * s1 * s2;
}

static void one_knock(int16_t *out, int n, uint32_t seed, float strength, float energy, uint8_t sides)
{
    rattle_t r;
    rattle_init(&r, seed);
    rattle_knock(&r, strength, energy, sides);
    rattle_render(&r, out, n);
}

/* Mean spectral centroid (Hz), RMS and peak of single knocks over several seeds. */
static void measure(float strength, float energy, uint8_t sides, double *centroid, double *rms, double *pk)
{
    static int16_t a[MS(100)];
    *centroid = *rms = *pk = 0;
    for (int seed = 1; seed <= 12; seed++) {
        one_knock(a, MS(100), seed, strength, energy, sides);
        double sum = 0, weighted = 0;
        for (int k = 1; k < 1000; k++) {        /* 10 Hz bins up to 10 kHz */
            double p = bin_power(a, MS(100), k);
            sum += p;
            weighted += p * k * 10;
        }
        *centroid += weighted / sum / 12;
        *rms += sqrt(energy_of(a, MS(100)) / MS(100)) / 12;
        *pk += peak(a, MS(100)) / 12.0;
    }
}

static void test_silence_and_onset(void)
{
    static int16_t a[MS(500)];
    rattle_t r;
    rattle_init(&r, 0);
    assert(rattle_silent(&r));
    memset(a, 0x55, sizeof a);
    rattle_render(&r, a, MS(500));
    assert(peak(a, MS(500)) == 0);

    for (int seed = 1; seed <= 50; seed++) {
        rattle_init(&r, seed);
        rattle_knock(&r, 0.0f, 0.0f, 6);
        assert(!rattle_silent(&r));
        rattle_render(&r, a, MS(2));
        assert(a[0] == 0 && peak(a, MS(2)) > 300);
        rattle_knock(&r, 1.0f, 1.0f, 4);
        rattle_render(&r, a, MS(400));
        assert(rattle_silent(&r));
        assert(peak(a + MS(100), MS(300)) == 0);
    }
}

static void scene(int16_t *out, int chunk_seed)
{
    rattle_t r;
    rattle_init(&r, 7);
    srand(chunk_seed);
    for (int at = 0, i = 0; i < 40; i++) {      /* 40 knocks 5 ms apart, one landing: voices get replaced */
        if (i == 30) {
            rattle_land(&r, 6);
        }
        rattle_knock(&r, (i % 5) / 4.0f, (i % 3) / 2.0f, 6);
        for (int left = MS(5); left > 0;) {
            int n = chunk_seed ? 1 + rand() % 97 : left;
            n = n > left ? left : n;
            rattle_render(&r, out + at, n);
            at += n;
            left -= n;
        }
    }
}

static void test_block_split(void)
{
    static int16_t a[MS(200)], b[MS(200)];
    scene(a, 0);
    scene(b, 3);
    assert(memcmp(a, b, sizeof a) == 0);
}

/* Samples until the sound has fallen 40 dB below its peak for good. */
static int ring(float strength, float energy)
{
    static int16_t a[MS(100)];
    int longest = 0;
    for (int seed = 1; seed <= 12; seed++) {
        one_knock(a, MS(100), seed, strength, energy, 6);
        int n = MS(100), floor = peak(a, n) / 100;
        while (n && abs(a[n - 1]) <= floor) {
            n--;
        }
        longest = n > longest ? n : longest;
    }
    return longest;
}

/* A hard knock is the gentle one played louder: 8 to 11 dB, clearly brighter, no longer. */
static void test_dynamics(void)
{
    double c0, r0, p0, c1, r1, p1;
    measure(0.2f, 0.2f, 6, &c0, &r0, &p0);
    measure(0.9f, 0.9f, 6, &c1, &r1, &p1);
    printf("gentle/hard knock: centroid %.0f/%.0f Hz, rms %.0f/%.0f, peak %+.1f dB\n",
           c0, c1, r0, r1, 20 * log10(p1 / p0));
    assert(p1 >= 2.5 * p0 && p1 <= 3.5 * p0);
    assert(c1 > c0 && c1 >= 1.08 * c0 && c1 <= 1.4 * c0);
    assert(ring(0.9f, 0.9f) <= ring(0.26f, 0.2f) + MS(1));
    measure(0.2f, 0.5f, 6, &c0, &r0, &p0);
    measure(0.9f, 0.5f, 6, &c1, &r1, &p1);
    assert(r1 > r0 && p1 > p0 && c1 >= c0);
    measure(0.5f, 0.1f, 6, &c0, &r0, &p0);
    measure(0.5f, 0.9f, 6, &c1, &r1, &p1);
    assert(r1 > r0 && p1 > p0 && c1 >= c0);
    measure(0.3f, 0.3f, 20, &c0, &r0, &p0);
    measure(0.3f, 0.3f, 4, &c1, &r1, &p1);
    printf("d20/d4: centroid %.0f/%.0f Hz\n", c0, c1);
    assert(c1 > c0);
}

static void test_soft_knock_is_low(void)
{
    static int16_t a[MS(100)];
    static const uint8_t sides[] = { 4, 6, 20 };
    for (int seed = 1; seed <= 12; seed++) {
        one_knock(a, MS(100), seed, 0.2f, 0.2f, sides[seed % 3]);
        double band = 0;
        for (int k = 40; k <= 120; k++) {       /* 400..1200 Hz */
            band += 2 * bin_power(a, MS(100), k) / MS(100);
        }
        assert(band >= 0.5 * energy_of(a, MS(100)));
    }
}

static void test_varies(void)
{
    static int16_t a[MS(100)], b[MS(100)];
    rattle_t r;
    rattle_init(&r, 1);
    rattle_knock(&r, 0.5f, 0.5f, 6);
    rattle_render(&r, a, MS(100));
    rattle_knock(&r, 0.5f, 0.5f, 6);
    rattle_render(&r, b, MS(100));
    assert(memcmp(a, b, sizeof a) != 0);
}

static void test_pile_up(void)
{
    static int16_t a[MS(500)];
    int single = 0;
    for (int seed = 1; seed <= 20; seed++) {
        one_knock(a, MS(100), seed, 1.0f, 1.0f, 6);
        single = max_jump(a, MS(100)) > single ? max_jump(a, MS(100)) : single;    /* the jumpiest one */
    }
    for (int seed = 1; seed <= 20; seed++) {
        rattle_t r;
        rattle_init(&r, seed);
        for (int i = 0; i < 30; i++) {
            rattle_knock(&r, 1.0f, 1.0f, 6);
            rattle_render(&r, a + i * MS(100) / 30, MS(100) / 30);
        }
        rattle_render(&r, a + MS(100), MS(400));
        assert(peak(a, MS(500)) <= 30000);
        assert(max_jump(a, MS(500)) <= 3 * single / 2);     /* slopes of a few ringing knocks add */
        assert(rattle_silent(&r));
    }
}

/* Replacing a ringing voice must not step the output. */
static void test_replace_without_click(void)
{
    for (int seed = 1; seed <= 50; seed++) {
        rattle_t r, kept;
        int16_t before[MS(7)], a, b;
        rattle_init(&r, seed);
        for (int i = 0; i < RATTLE_VOICES; i++) {
            rattle_knock(&r, 1.0f, 1.0f, 6);
        }
        rattle_render(&r, before, MS(7));
        kept = r;
        rattle_knock(&r, 1.0f, 1.0f, 6);
        rattle_render(&r, &a, 1);       /* the new voice starts at zero */
        rattle_render(&kept, &b, 1);
        /* Off by no more than the signal was already moving per sample. */
        assert(abs(a - b) <= max_jump(before + MS(5), MS(2)) / 2);
    }
}

static void test_land(void)
{
    static int16_t a[MS(500)];
    double ratio = 0;
    for (int seed = 1; seed <= 50; seed++) {
        for (int dice = 1; dice <= 10; dice++) {
            rattle_t r;
            rattle_init(&r, seed);
            rattle_land(&r, dice);

            /* 2 to 4 knocks further and further apart, then the last at 180 ms. */
            int n = 0, at[RATTLE_VOICES];
            for (int i = 0; i < RATTLE_VOICES; i++) {
                if (r.voice[i].len) {
                    at[n++] = -r.voice[i].age;
                }
            }
            assert(n >= 3 && n <= 5 && at[n - 1] == MS(180));
            for (int i = 2; i < n; i++) {
                assert(at[i] - at[i - 1] > at[i - 1] - at[i - 2]);
            }

            rattle_render(&r, a, MS(500));
            int settle = peak(a, MS(180)), last = peak(a + MS(180), MS(20));
            assert(settle > 3000 && last > 1.35 * settle && last < 2.3 * settle);
            ratio += (double)last / settle / 500;
            assert(peak(a + MS(200), MS(300)) <= last);
            assert(peak(a + MS(200), MS(20)) > 0 && peak(a + MS(250), MS(250)) == 0);
            assert(rattle_silent(&r));
        }
    }
    printf("landing: last knock %+.1f dB over the others\n", 20 * log10(ratio));
    assert(ratio > 1.58 && ratio < 2.0);
}

static int scheduled(const rattle_t *r)
{
    int n = 0;
    for (int i = 0; i < RATTLE_VOICES; i++) {
        n += r->voice[i].len && r->voice[i].age < 0;
    }
    return n;
}

/* Knocks during a landing neither take its pending voices nor give way to them. */
static void test_knocks_during_landing(void)
{
    static int16_t a[MS(10)];
    rattle_t r, fresh;
    rattle_init(&r, 3);
    rattle_land(&r, 10);
    rattle_render(&r, a, MS(10));
    int pending = scheduled(&r);
    assert(pending == 4);
    for (int i = 0; i < 20; i++) {
        rattle_knock(&r, 1.0f, 1.0f, 6);
        rattle_render(&r, a, 1);
        assert(scheduled(&r) == pending);
    }

    rattle_init(&r, 3);
    rattle_land(&r, 1);
    for (int i = 0; i < RATTLE_VOICES; i++) {
        r.voice[i].age -= MS(10);
    }
    rattle_init(&fresh, r.rng);
    rattle_knock(&r, 1.0f, 1.0f, 6);
    rattle_knock(&fresh, 1.0f, 1.0f, 6);
    assert(r.voice[3].env == fresh.voice[0].env);
}

/* Far more than the mix can hold: many landings at once. */
static void test_limiter(void)
{
    static int16_t a[MS(400)];
    for (int seed = 1; seed <= 20; seed++) {
        rattle_t r;
        rattle_init(&r, seed);
        for (int i = 0; i < RATTLE_VOICES; i++) {
            rattle_land(&r, 1);
        }
        rattle_render(&r, a, MS(400));
        assert(peak(a, MS(400)) > 27000 && peak(a, MS(400)) <= 30000);
        assert(rattle_silent(&r));
    }
}

/* ---- WAV files for listening ---- */

static float uni(void)
{
    return rand() / (float)RAND_MAX;
}

static void put_le(FILE *f, uint32_t v, int bytes)
{
    while (bytes--) {
        fputc(v & 0xff, f);
        v >>= 8;
    }
}

static void write_wav(const char *path, const int16_t *a, int n)
{
    FILE *f = fopen(path, "wb");
    assert(f);
    fputs("RIFF", f);
    put_le(f, 36 + 2 * n, 4);
    fputs("WAVEfmt ", f);
    put_le(f, 16, 4);
    put_le(f, 1, 2);                    /* PCM */
    put_le(f, 1, 2);                    /* mono */
    put_le(f, RATTLE_RATE_HZ, 4);
    put_le(f, 2 * RATTLE_RATE_HZ, 4);
    put_le(f, 2, 2);
    put_le(f, 16, 2);
    fputs("data", f);
    put_le(f, 2 * n, 4);
    for (int i = 0; i < n; i++) {
        put_le(f, (uint16_t)a[i], 2);
    }
    assert(fclose(f) == 0);
}

/* A shake: clusters of knocks at each change of direction, 4 to 6 a second.
 * The energy goes from e0 to e1; land != 0 ends with the landing. */
static void shake(const char *path, int dice, float e0, float e1, int land)
{
    static int16_t a[MS(3200)];
    static char hit[MS(3200)];
    static float hard[MS(3200)];
    int total = MS(3200), stop = MS(land ? 2700 : 2900);
    memset(hit, 0, sizeof hit);
    srand(dice * 100 + (int)(e1 * 10) + land);
    for (int turn = MS(50); turn < stop; turn += MS(170) + (int)(uni() * MS(80))) {
        float e = e0 + (e1 - e0) * turn / stop;
        if (e <= 0.3f) {
            int n = 1 + (int)(e * (1.5f + 0.6f * dice) + uni());
            for (int i = 0; i < n; i++) {
                /* Bunched near the turn, with a tail. */
                int at = turn + (int)(uni() * uni() * MS(110));
                hit[at] = 1;
                hard[at] = fminf(1.0f, e * (0.5f + 0.8f * uni()));
            }
            continue;
        }
        /* Harder: more knocks a turn, but never closer than the dice can manage. */
        int n = 1 + (int)(e * (dice < 2 ? 1 : dice < 6 ? 2 : 4) + uni() * 0.5f);
        int gap = MS(dice < 2 ? 60 : dice < 6 ? 35 : 25);
        for (int i = 0, at = turn; i < n; i++, at += gap + (int)(uni() * uni() * MS(15))) {
            if (at < total) {
                hit[at] = 1;
                hard[at] = fminf(1.0f, e * (0.5f + 0.8f * uni()));
            }
        }
    }
    rattle_t r;
    rattle_init(&r, 12345);
    for (int i = 0; i < total; i++) {
        float e = e0 + (e1 - e0) * fminf(1.0f, (float)i / stop);
        if (hit[i] && i < stop) {
            rattle_knock(&r, hard[i], e, 6);
        }
        if (land && i == stop) {
            rattle_land(&r, dice);
        }
        rattle_render(&r, a + i, 1);
    }
    int knocks = 0;
    for (int i = 0; i < stop; i++) {
        knocks += hit[i];
    }
    printf("%d dice, energy %.1f..%.1f: %.1f knocks/s, peak %d\n",
           dice, e0, e1, knocks * (float)RATTLE_RATE_HZ / (stop - MS(50)), peak(a, total));
    assert(peak(a, total) <= 26000);    /* shaking alone stays out of the limiter */
    write_wav(path, a, total);
}

int main(int argc, char **argv)
{
    test_silence_and_onset();
    test_block_split();
    test_dynamics();
    test_soft_knock_is_low();
    test_varies();
    test_pile_up();
    test_replace_without_click();
    test_land();
    test_knocks_during_landing();
    test_limiter();
    if (argc > 4) {
        shake(argv[1], 2, 0.2f, 0.2f, 0);
        shake(argv[2], 2, 0.9f, 0.9f, 0);
        shake(argv[3], 10, 0.9f, 0.9f, 0);
        shake(argv[4], 5, 0.1f, 1.0f, 1);
    }
    puts("OK");
    return 0;
}
