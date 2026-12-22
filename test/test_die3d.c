/* SPDX-License-Identifier: GPL-3.0-or-later */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../main/die3d.c" /* included so the meshes can be checked */

static float frand(void) { return (float)rand() / (float)RAND_MAX * 2.0f - 1.0f; }

static quat_t qrand(void)
{
    quat_t q = { frand(), frand(), frand(), frand() };
    float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return (quat_t){ q.w / n, q.x / n, q.y / n, q.z / n };
}

static void test_meshes(void)
{
    static const int faces[6] = { 4, 6, 8, 10, 12, 20 }, corners[6] = { 3, 4, 3, 4, 5, 3 };
    for (int t = 0; t < 6; t++) {
        const mesh_t *m = &meshes[t];
        int seen[21] = { 0 };
        assert(m->nf == faces[t] && DICE_SIDES[t] == faces[t]);
        for (int i = 0; i < m->nf; i++) {
            const face_t *f = &m->f[i];
            assert(f->nv == corners[t]);
            for (int k = 0; k < f->nv; k++) {
                v3 p = m->v[f->v[k]];
                assert(fabsf(dot(p, p) - 1.0f) < 1e-4f);
                assert(fabsf(dot(f->n, sub(p, m->v[f->v[0]]))) < 1e-4f);
            }
            assert(f->value >= 1 && f->value <= faces[t] && !seen[f->value]++);
            int opposite = 0;
            for (int j = 0; t > 0 && j < m->nf; j++) {
                if (dot(f->n, m->f[j].n) < -0.999f) {
                    assert(f->value + m->f[j].value == faces[t] + 1);
                    opposite++;
                }
            }
            assert(t == 0 || opposite == 1);
        }
    }
}

static void test_rest(void)
{
    for (int t = 0; t < 6; t++) {
        for (int v = 1; v <= DICE_SIDES[t]; v++) {
            quat_t q = die3d_rest(t, v);
            assert(die3d_front(t, q) == v);

            const mesh_t *m = &meshes[t];
            const face_t *f = NULL;
            for (int i = 0; i < m->nf; i++) {
                if (m->f[i].value == v) {
                    f = &m->f[i];
                }
            }
            mat_t rot = matrix(q);
            v3 up = rotate(&rot, f->up);
            assert(fabsf(up.x) < 1e-3f && up.y > 0);
            v3 n = rotate(&rot, f->n); /* face up: no tilt */
            assert(fabsf(n.x) < 1e-3f && fabsf(n.y) < 1e-3f && fabsf(n.z - 1) < 1e-3f);
        }
    }
}

/* Draws into an exactly sized buffer (ASan guards it) and returns the pixels changed. */
static int draw_check(int w, int h, uint8_t type, die_pose_t p)
{
    uint16_t *fb = calloc((size_t)w * h, sizeof *fb);
    int changed = 0;
    die3d_draw(fb, w, h, type, &p);
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            if (fb[y * w + x]) {
                assert(hypotf(x + 0.5f - p.x, y + 0.5f - p.y) <= p.r + 2.0f);
                changed++;
            }
        }
    }
    free(fb);
    return changed;
}

static void test_draw(void)
{
    for (int i = 0; i < 600; i++) {
        die_pose_t p = { 80 + 100 * frand(), 60 + 80 * frand(), 10 + 50 * (frand() + 1), qrand() };
        draw_check(160, 120, i % 6, p);
    }
    for (int t = 0; t < 6; t++) {
        assert(draw_check(160, 120, t, (die_pose_t){ 80, 60, 46, die3d_rest(t, 1) }) > 1000);
        assert(draw_check(160, 120, t, (die_pose_t){ -200, 60, 46, qrand() }) == 0);
        assert(draw_check(160, 120, t, (die_pose_t){ 80, 900, 46, qrand() }) == 0);
        for (float far = -1e30f; far <= 1e30f; far += 2e30f) {
            quat_t q = die3d_rest(t, 1);
            assert(draw_check(160, 120, t, (die_pose_t){ far, 60, 46, q }) == 0);
            assert(draw_check(160, 120, t, (die_pose_t){ 80, far, 46, q }) == 0);
        }
    }
    float area = draw_check(130, 130, 1, (die_pose_t){ 65, 65, 60, die3d_rest(1, 6) })
                 / (3.14159265f * 60 * 60);
    assert(area > 0.35f && area < 0.5f); /* face up: a square */
}

#define SW 960
#define SH 390

/* Two bands, split anywhere, give the same picture as one pass: tray, shadows and dice. */
static void test_bands(void)
{
    enum { W = 200, H = 160 };
    static uint16_t whole[W * H], banded[W * H];
    for (int i = 0; i < 300; i++) {
        die_pose_t p = { 100 + 90 * frand(), 80 + 70 * frand(), 20 + 25 * (frand() + 1), qrand() };
        uint8_t type = i % 6;
        if (i % 3 == 0) {
            p.q = die3d_rest(type, 1);
        }
        int split = 1 + rand() % (H - 1);
        die3d_table(whole, W, H);
        memcpy(banded, whole, sizeof whole);
        die3d_shadow(whole, W, H, type, &p);
        die3d_draw(whole, W, H, type, &p);
        for (int b = 0; b < 2; b++) {
            int y0 = b ? split : 0, h = b ? H - split : split;
            die_pose_t q = p;
            q.y -= y0;
            die3d_shadow(banded + y0 * W, W, h, type, &q);
            die3d_draw(banded + y0 * W, W, h, type, &q);
        }
        assert(!memcmp(whole, banded, sizeof whole));
    }
}

static void test_table(void)
{
    enum { W = 378, H = 300 };
    uint16_t *fb = malloc(W * H * sizeof *fb);
    die3d_table(fb, W, H);
    assert(!fb[0] && !fb[W - 1] && !fb[W * (H - 1)] && !fb[W * H - 1]);  /* rounded corners */
    assert(fb[W / 2] && fb[W * (H / 2)]);                                /* straight sides */
    uint16_t flat = fb[W * (H - 20) + W - 60];
    assert((flat >> 11) * 255 / 31 >= 16 && (flat >> 11) * 255 / 31 <= 33); /* #191919, dithered */
    free(fb);
}

/* Every pixel a shadow changes gets darker, stays near the die, down and right. */
static void test_shadow(void)
{
    enum { W = 160, H = 120 };
    for (int i = 0; i < 600; i++) {
        die_pose_t p = { 80 + 100 * frand(), 60 + 80 * frand(), 10 + 50 * (frand() + 1), qrand() };
        uint16_t *fb = malloc(W * H * sizeof *fb);      /* exactly sized: ASan guards it */
        for (int k = 0; k < W * H; k++) {
            fb[k] = k % W < 10 ? 0 : 0xFFFF;            /* black stays black */
        }
        die3d_shadow(fb, W, H, i % 6, &p);
        for (int y = 0; y < H; y++) {
            for (int x = 0; x < W; x++) {
                uint16_t c = fb[y * W + x];
                if (x < 10) {
                    assert(c == 0);
                } else if (c != 0xFFFF) {
                    float dx = x + 0.5f - p.x - 0.12f * p.r, dy = y + 0.5f - p.y - 0.12f * p.r;
                    assert(hypotf(dx, dy) <= 1.2f * p.r + 2.0f);
                }
            }
        }
        free(fb);
    }
    uint16_t *fb = calloc(W * H, sizeof *fb);
    memset(fb, 0xFF, W * H * sizeof *fb);
    die3d_shadow(fb, W, H, 1, &(die_pose_t){ 70, 55, 40, die3d_rest(1, 1) });
    assert(fb[(55 + 26) * W + 70 + 8] != 0xFFFF);       /* below the die */
    assert(fb[(55 - 30) * W + 70 - 30] == 0xFFFF);      /* not above and left of it */
    die3d_shadow(fb, W, H, 1, &(die_pose_t){ 1e30f, -1e30f, 40, die3d_rest(1, 1) });
    free(fb);
}

static void write_sheet(const char *path)
{
    static uint16_t fb[SW * SH];
    for (int t = 0; t < 6; t++) {
        die3d_draw(fb, SW, SH, t, &(die_pose_t){ 80 + 160 * t, 72, 60, die3d_rest(t, DICE_SIDES[t]) });
        die3d_draw(fb, SW, SH, t, &(die_pose_t){ 80 + 160 * t, 212, 60, qrand() });
    }
    for (int i = 0; i < 10; i++) {
        die3d_draw(fb, SW, SH, 5, &(die_pose_t){ 48 + 96 * i, 335, 46, die3d_rest(5, 11 + i) });
    }
    FILE *f = fopen(path, "wb");
    assert(f);
    fprintf(f, "P6\n%d %d\n255\n", SW, SH);
    for (int i = 0; i < SW * SH; i++) {
        uint16_t c = fb[i];
        fputc((c >> 11) * 255 / 31, f);
        fputc(((c >> 5) & 63) * 255 / 63, f);
        fputc((c & 31) * 255 / 31, f);
    }
    assert(fclose(f) == 0);
}

int main(int argc, char **argv)
{
    die3d_init();
    test_meshes();
    test_rest();
    test_draw();
    test_bands();
    test_table();
    test_shadow();
    if (argc > 1) {
        write_sheet(argv[1]);
    }
    puts("die3d ok");
    return 0;
}
