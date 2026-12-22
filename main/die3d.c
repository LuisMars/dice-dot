/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Software 3D dice: orthographic, chunky bevelled solids, labels drawn in face coordinates.
 * Model and view axes are x right, y up, z to the viewer. */
#include "die3d.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#define PI_F 3.14159265f
#define MAX_SEGS 24          /* strokes in a label */
#define FIELD 24             /* a label's distance field, samples each way */
#define BEVEL 0.085f         /* rounded edges, share of the radius */
#define BEVEL_FLAT 0.115f    /* d4 and d6 show no sides when they rest: more edge to show they are solid */
#define CORNER 0.17f         /* rounded outer corners, share of the radius */
#define SHADOW_OFF 0.12f     /* down and right, share of the radius */
#define SHADOW_SOFT 0.18f    /* width of the soft edge */
#define SHADOW_ROUND 0.28f   /* its corner radius */
#define SHADOW_DARK 19       /* 32nds taken from the tray under a die */
#define ORIGIN 256           /* die centres sit here in local pixels, so these stay positive */

typedef struct { float x, y, z; } v3;
typedef struct { float x, y, dx, dy, inv; } seg_t;  /* stroke from x,y to x+dx,y+dy in face units */
typedef struct { uint8_t nseg; seg_t seg[MAX_SEGS]; } strokes_t;  /* only while building */
typedef struct {
    v3 n, right, up, c;         /* c: label centre on the face; right and up: label axes */
    uint8_t nv, v[5], adj[5], value;        /* adj[k]: the face across edge v[k], v[k+1] */
    float mid[5];               /* 1 / |n + adjacent n| */
    float hw;                   /* stroke half width, or pip radius */
    float lo[2], hi[2];         /* label bounds, stroke included */
    float cell[2];              /* field samples per face unit */
    uint8_t field[FIELD][FIELD]; /* [t][s]: distance to the nearest stroke, 85 = hw */
} face_t;
typedef struct { uint8_t nv, nf; v3 v[20]; face_t *f; } mesh_t;

static mesh_t meshes[6];
static face_t faces[60];    /* 4 + 6 + 8 + 10 + 12 + 20, shared out in die3d_init */
#define TONES 64
static uint16_t ramps[6][TONES][4];     /* each die's colour at every tone, in a 2 x 2 dither */

static v3 add(v3 a, v3 b) { return (v3){ a.x + b.x, a.y + b.y, a.z + b.z }; }
static v3 sub(v3 a, v3 b) { return (v3){ a.x - b.x, a.y - b.y, a.z - b.z }; }
static v3 mul(v3 a, float s) { return (v3){ a.x * s, a.y * s, a.z * s }; }
static float dot(v3 a, v3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static v3 cross(v3 a, v3 b) { return (v3){ a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
static v3 unit(v3 a) { return mul(a, 1.0f / sqrtf(dot(a, a))); }
/* Not fminf/fmaxf: those are library calls on some targets. */
static inline float minf(float a, float b) { return a < b ? a : b; }
static inline float maxf(float a, float b) { return a > b ? a : b; }
static inline float clamp01(float a) { return a < 0 ? 0 : a > 1 ? 1 : a; }

/* ---- labels ---- */

/* Digits as polylines, 0.6 wide and 1 high, y up. A negative x ends a line. */
static const float GLYPH[10][36] = {
    { .3f,1, .1f,.92f, 0,.7f, 0,.3f, .1f,.08f, .3f,0, .5f,.08f, .6f,.3f, .6f,.7f, .5f,.92f, .3f,1, -1 },
    { .08f,.78f, .36f,1, .36f,0, -1 },
    { 0,.76f, .08f,.92f, .28f,1, .48f,.94f, .58f,.8f, .56f,.63f, .44f,.48f, 0,0, .6f,0, -1 },
    { .03f,.9f, .25f,1, .48f,.95f, .56f,.78f, .47f,.6f, .22f,.53f, .5f,.46f, .6f,.27f, .5f,.07f, .27f,0, .02f,.09f, -1 },
    { .46f,0, .46f,1, 0,.3f, .6f,.3f, -1 },
    { .54f,1, .08f,1, .04f,.55f, .3f,.64f, .52f,.55f, .6f,.33f, .52f,.1f, .28f,0, .03f,.08f, -1 },
    { .5f,.98f, .24f,.85f, .07f,.6f, 0,.3f, .08f,.09f, .3f,0, .52f,.08f, .6f,.28f, .52f,.48f, .3f,.57f, .1f,.49f, .01f,.3f, -1 },
    { 0,1, .6f,1, .2f,0, -1 },
    { .3f,1, .09f,.92f, .05f,.76f, .12f,.62f, .3f,.54f, .5f,.45f, .6f,.27f, .51f,.08f, .3f,0, .09f,.08f, 0,.27f,
      .1f,.45f, .3f,.54f, .48f,.62f, .55f,.76f, .51f,.92f, .3f,1, -1 },
    { .1f,.02f, .36f,.15f, .53f,.4f, .6f,.7f, .52f,.91f, .3f,1, .08f,.92f, 0,.72f, .08f,.52f, .3f,.43f, .5f,.51f, .59f,.7f, -1 },
};

static void add_seg(strokes_t *f, float x0, float y0, float x1, float y1)
{
    float dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy;
    f->seg[f->nseg++] = (seg_t){ x0, y0, dx, dy, len2 > 0 ? 1.0f / len2 : 0 };
}

/* Number f->value, cap height `h`, centred on (0, y). */
static void number_label(face_t *f, strokes_t *to, float h, float y, bool underline)
{
    int digits[2] = { f->value / 10, f->value % 10 };
    int first = digits[0] ? 0 : 1;
    float sx = first ? h : 0.82f * h;       /* two digits are a little narrower */
    float left[2], width = 0;
    for (int d = first; d < 2; d++) {       /* lay out by the ink, so a "1" is not padded */
        float lo = 1, hi = 0;
        for (const float *p = GLYPH[digits[d]]; *p >= 0; p += 2) {
            lo = minf(lo, p[0]);
            hi = maxf(hi, p[0]);
        }
        width += d > first ? 0.3f : 0;
        left[d] = width - lo;
        width += hi - lo;
    }
    float base = y - (underline ? 0.38f : 0.5f) * h;
    float x0 = -0.5f * width * sx;
    for (int d = first; d < 2; d++) {
        for (const float *p = GLYPH[digits[d]]; p[2] >= 0; p += 2) {
            add_seg(to, x0 + (left[d] + p[0]) * sx, base + p[1] * h, x0 + (left[d] + p[2]) * sx, base + p[3] * h);
        }
    }
    if (underline) {
        add_seg(to, x0, base - 0.25f * h, -x0, base - 0.25f * h);
    }
    f->hw = 0.085f * h;
}

static void pip_label(face_t *f, strokes_t *to, float a)
{
    static const int8_t PIPS[6][6][2] = {
        { { 0, 0 } },
        { { -1, -1 }, { 1, 1 } },
        { { -1, -1 }, { 0, 0 }, { 1, 1 } },
        { { -1, -1 }, { -1, 1 }, { 1, -1 }, { 1, 1 } },
        { { -1, -1 }, { -1, 1 }, { 0, 0 }, { 1, -1 }, { 1, 1 } },
        { { -1, -1 }, { -1, 0 }, { -1, 1 }, { 1, -1 }, { 1, 0 }, { 1, 1 } },
    };
    for (int i = 0; i < f->value; i++) {
        float x = a * PIPS[f->value - 1][i][0], y = a * PIPS[f->value - 1][i][1];
        add_seg(to, x, y, x, y);
    }
    f->hw = 0.42f * a;
}

static float seg_distance2(const seg_t *g, float s, float t)
{
    float dx = s - g->x, dy = t - g->y;
    float k = clamp01((dx * g->dx + dy * g->dy) * g->inv);
    dx -= k * g->dx;
    dy -= k * g->dy;
    return dx * dx + dy * dy;
}

/* Label bounds, and the distance from each point of a grid over them to the strokes. */
static void field_label(face_t *f, const strokes_t *from)
{
    float room = 1.4f * f->hw;      /* the stroke and its antialiasing */
    f->lo[0] = f->lo[1] = 10;
    f->hi[0] = f->hi[1] = -10;
    for (int i = 0; i < from->nseg; i++) {
        const seg_t *s = &from->seg[i];
        f->lo[0] = minf(f->lo[0], minf(s->x, s->x + s->dx) - room);
        f->lo[1] = minf(f->lo[1], minf(s->y, s->y + s->dy) - room);
        f->hi[0] = maxf(f->hi[0], maxf(s->x, s->x + s->dx) + room);
        f->hi[1] = maxf(f->hi[1], maxf(s->y, s->y + s->dy) + room);
    }
    float w = (f->hi[0] - f->lo[0]) / (FIELD - 1), h = (f->hi[1] - f->lo[1]) / (FIELD - 1);
    f->cell[0] = 1 / w;
    f->cell[1] = 1 / h;
    for (int y = 0; y < FIELD; y++) {
        for (int x = 0; x < FIELD; x++) {
            float best = 9 * f->hw * f->hw;
            for (int i = 0; i < from->nseg; i++) {
                best = minf(best, seg_distance2(&from->seg[i], f->lo[0] + x * w, f->lo[1] + y * h));
            }
            f->field[y][x] = (uint8_t)(sqrtf(best) / f->hw * 85 + 0.5f);
        }
    }
}

/* ---- colours ---- */

typedef struct { float r, g, b; } rgb_t;    /* 0..255 */

static const uint8_t BODY[6][3] = {
    { 201, 48, 61 }, { 222, 215, 205 }, { 49, 196, 90 }, { 255, 111, 163 }, { 255, 172, 0 }, { 2, 138, 194 },
};
static const rgb_t DARK_INK = { 25, 25, 25 }, LIGHT_INK = { 222, 215, 205 }, GLEAM = { 255, 250, 238 };
static const v3 LIGHT = { -0.48f, 0.62f, 0.62f };      /* upper left */
static const v3 HALF = { -0.267f, 0.345f, 0.900f };    /* between the light and the viewer */

/* Tones: how lit a surface is. A face seen straight on has LIGHT.z and shows the body colour. */
#define TONE_LO (-0.35f)
#define TONE_HI 1.25f

static void ramp(uint16_t lut[TONES][4], const uint8_t body[3])
{
    static const float DITHER[4] = { 0.125f, 0.625f, 0.875f, 0.375f };
    for (int i = 0; i < TONES; i++) {
        float d = TONE_LO + (TONE_HI - TONE_LO) / (TONES - 1) * i - LIGHT.z;
        rgb_t c = { body[0], body[1], body[2] };
        if (d < 0) {        /* into shadow, keeping some warmth */
            float k = maxf(1 + 0.68f * d, 0.3f);
            c = (rgb_t){ c.r * (k + 0.12f * (1 - k)), c.g * k, c.b * (k + 0.04f * (1 - k)) };
        } else {            /* towards the light */
            float k = minf(1.15f * d, 0.85f);
            c = (rgb_t){ c.r + (GLEAM.r - c.r) * k, c.g + (GLEAM.g - c.g) * k, c.b + (GLEAM.b - c.b) * k };
        }
        for (int j = 0; j < 4; j++) {
            float r = c.r * (31.0f / 255) + DITHER[j], g = c.g * (63.0f / 255) + DITHER[j];
            float b = c.b * (31.0f / 255) + DITHER[j];
            lut[i][j] = (uint16_t)((int)minf(r, 31) << 11 | (int)minf(g, 63) << 5 | (int)minf(b, 31));
        }
    }
}

/* ---- meshes ---- */

/* Distance from p (on the face) to its nearest edge. */
static float edge_distance(const mesh_t *m, const face_t *f, v3 p)
{
    float best = 10;
    for (int k = 0; k < f->nv; k++) {
        v3 a = m->v[f->v[k]], b = m->v[f->v[(k + 1) % f->nv]];
        best = minf(best, dot(cross(f->n, unit(sub(b, a))), sub(p, a)));
    }
    return best;
}

/* The face is the vertices furthest along its normal, counter-clockwise seen from outside. */
static void build_face(mesh_t *m, face_t *f, v3 normal)
{
    float far = -2, angle[5];
    v3 mid = { 0, 0, 0 };
    f->n = unit(normal);
    for (int i = 0; i < m->nv; i++) {
        far = maxf(far, dot(f->n, m->v[i]));
    }
    for (int i = 0; i < m->nv; i++) {
        if (dot(f->n, m->v[i]) > far - 1e-3f) {
            f->v[f->nv++] = i;
            mid = add(mid, m->v[i]);
        }
    }
    mid = mul(mid, 1.0f / f->nv);
    v3 e1 = unit(sub(m->v[f->v[0]], mid)), e2 = cross(f->n, e1);
    for (int i = 0; i < f->nv; i++) {       /* insertion sort by angle */
        uint8_t v = f->v[i];
        v3 d = sub(m->v[v], mid);
        float a = atan2f(dot(d, e2), dot(d, e1));
        int k = i;
        for (; k > 0 && angle[k - 1] > a; k--) {
            angle[k] = angle[k - 1];
            f->v[k] = f->v[k - 1];
        }
        angle[k] = a;
        f->v[k] = v;
    }
}

static void join_face(const mesh_t *m, face_t *f)
{
    for (int k = 0; k < f->nv; k++) {
        uint8_t a = f->v[k], b = f->v[(k + 1) % f->nv];
        for (int j = 0; j < m->nf; j++) {
            const face_t *g = &m->f[j];
            for (int i = 0; i < g->nv; i++) {
                if (g->v[i] == b && g->v[(i + 1) % g->nv] == a) {
                    v3 both = add(f->n, g->n);
                    f->adj[k] = j;
                    f->mid[k] = 1 / sqrtf(dot(both, both));
                }
            }
        }
    }
}

/* Label axes and centre. Up is a corner, except an edge on the d6 and the apex on the d10. */
static void frame_face(const mesh_t *m, face_t *f, uint8_t sides)
{
    v3 mid = { 0, 0, 0 };
    for (int k = 0; k < f->nv; k++) {
        mid = add(mid, mul(m->v[f->v[k]], 1.0f / f->nv));
    }
    v3 top = m->v[f->v[0]];
    if (sides == 6) {
        top = mul(add(top, m->v[f->v[1]]), 0.5f);
    }
    for (int k = 0; sides == 10 && k < f->nv; k++) {
        if (fabsf(m->v[f->v[k]].z) > 0.9f) {
            top = m->v[f->v[k]];
        }
    }
    f->up = unit(sub(top, mid));
    f->right = cross(f->up, f->n);
    /* Centre of the largest circle on the up axis; only the kite's is not the middle. */
    f->c = mid;
    for (int i = -40; sides == 10 && i <= 40; i++) {
        v3 p = add(mid, mul(f->up, i * 0.01f));
        if (edge_distance(m, f, p) > edge_distance(m, f, f->c)) {
            f->c = p;
        }
    }
}

static void label_face(const mesh_t *m, face_t *f, uint8_t sides)
{
    float rho = edge_distance(m, f, f->c);
    strokes_t strokes = { 0 };
    if (sides == 6) {
        pip_label(f, &strokes, 0.52f * rho);
    } else {
        bool under = sides >= 10 && (f->value == 6 || f->value == 9);
        bool triangle = f->nv == 3;
        float h = (sides == 4 ? 1.0f : sides == 10 ? 1.05f : sides == 12 ? 1.1f : 1.15f) * rho;
        number_label(f, &strokes, h, triangle ? -0.08f * rho : 0, under);
    }
    field_label(f, &strokes);
}

/* Every sign combination of v, then of its two cyclic shifts if asked. */
static int signs(v3 *out, int n, v3 v, bool cyclic)
{
    for (int c = 0; c < (cyclic ? 3 : 1); c++, v = (v3){ v.z, v.x, v.y }) {
        for (int s = 0; s < 8; s++) {
            if ((s & 1 && v.x == 0) || (s & 2 && v.y == 0) || (s & 4 && v.z == 0)) {
                continue;
            }
            out[n++] = (v3){ s & 1 ? -v.x : v.x, s & 2 ? -v.y : v.y, s & 4 ? -v.z : v.z };
        }
    }
    return n;
}

void die3d_init(void)
{
    static bool done;
    if (done) {
        return;
    }
    done = true;

    const float phi = 1.618034f;
    v3 tetra[4] = { { 1, 1, 1 }, { 1, -1, -1 }, { -1, 1, -1 }, { -1, -1, 1 } };
    v3 octa[6], cube[8], ico[12], dodeca[20], ring[10], kite[10], anti[4];
    signs(octa, 0, (v3){ 1, 0, 0 }, true);
    signs(cube, 0, (v3){ 1, 1, 1 }, false);
    signs(ico, 0, (v3){ 0, 1, phi }, true);
    signs(dodeca, signs(dodeca, 0, (v3){ 1, 1, 1 }, false), (v3){ 0, phi, 1 / phi }, true);
    for (int i = 0; i < 4; i++) {
        anti[i] = mul(tetra[i], -1);
    }

    /* d10: the ring height that makes each kite flat, and the slope of its plane. */
    const float h = 0.105573f, ring_r = sqrtf(1 - h * h), slope = (1 + h) / ring_r;
    v3 trap[12] = { { 0, 0, 1 }, { 0, 0, -1 } };
    for (int i = 0; i < 10; i++) {
        float a = i * PI_F / 5;
        ring[i] = (v3){ ring_r * cosf(a), ring_r * sinf(a), i % 2 ? -h : h };
        kite[i] = (v3){ slope * cosf(a), slope * sinf(a), i % 2 ? 1 : -1 };
        trap[2 + i] = ring[i];
    }

    const struct { const v3 *v, *n; uint8_t nv; } shape[6] = {
        { tetra, anti, 4 }, { cube, octa, 8 }, { octa, cube, 6 },
        { trap, kite, 12 }, { dodeca, ico, 20 }, { ico, dodeca, 12 },
    };
    face_t *next_face = faces;
    for (int t = 0; t < 6; t++) {
        ramp(ramps[t], BODY[t]);
        mesh_t *m = &meshes[t];
        uint8_t sides = DICE_SIDES[t];
        m->nv = shape[t].nv;
        m->nf = sides;
        m->f = next_face;
        next_face += sides;
        for (int i = 0; i < m->nv; i++) {
            m->v[i] = unit(shape[t].v[i]);
        }
        for (int i = 0; i < sides; i++) {
            build_face(m, &m->f[i], shape[t].n[i]);
        }
        /* Number the faces so that opposite ones add up to sides + 1. */
        for (int i = 0, next = 1; i < sides; i++) {
            if (m->f[i].value) {
                continue;
            }
            m->f[i].value = next;
            for (int j = i + 1; j < sides; j++) {
                if (dot(m->f[i].n, m->f[j].n) < -0.999f) {
                    m->f[j].value = sides + 1 - next;
                }
            }
            next++;
        }
        for (int i = 0; i < sides; i++) {
            join_face(m, &m->f[i]);
            frame_face(m, &m->f[i], sides);
            label_face(m, &m->f[i], sides);
        }
    }
}

/* ---- orientation ---- */

typedef struct { v3 x, y, z; } mat_t;       /* rows: view = (x.p, y.p, z.p) */

static mat_t matrix(quat_t q)
{
    float w = q.w, x = q.x, y = q.y, z = q.z;
    return (mat_t){
        { 1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y) },
        { 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x) },
        { 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y) },
    };
}

static v3 rotate(const mat_t *m, v3 p) { return (v3){ dot(m->x, p), dot(m->y, p), dot(m->z, p) }; }

/* The rotation whose matrix has these rows. */
static quat_t from_rows(v3 x, v3 y, v3 z)
{
    float t = x.x + y.y + z.z;
    if (t > 0) {
        float s = 2 * sqrtf(1 + t);
        return (quat_t){ s / 4, (z.y - y.z) / s, (x.z - z.x) / s, (y.x - x.y) / s };
    }
    if (x.x >= y.y && x.x >= z.z) {
        float s = 2 * sqrtf(1 + x.x - y.y - z.z);
        return (quat_t){ (z.y - y.z) / s, s / 4, (x.y + y.x) / s, (x.z + z.x) / s };
    }
    if (y.y >= z.z) {
        float s = 2 * sqrtf(1 + y.y - x.x - z.z);
        return (quat_t){ (x.z - z.x) / s, (x.y + y.x) / s, s / 4, (y.z + z.y) / s };
    }
    float s = 2 * sqrtf(1 + z.z - x.x - y.y);
    return (quat_t){ (y.x - x.y) / s, (x.z + z.x) / s, (y.z + z.y) / s, s / 4 };
}

quat_t die3d_rest(uint8_t type, uint8_t value)
{
    const mesh_t *m = &meshes[type];
    const face_t *f = m->f;
    for (int i = 0; i < m->nf; i++) {
        if (m->f[i].value == value) {
            f = &m->f[i];
        }
    }
    return from_rows(f->right, f->up, f->n);
}

uint8_t die3d_front(uint8_t type, quat_t q)
{
    const mesh_t *m = &meshes[type];
    v3 z = matrix(q).z;
    int best = 0;
    for (int i = 1; i < m->nf; i++) {
        if (dot(z, m->f[i].n) > dot(z, m->f[best].n)) {
            best = i;
        }
    }
    return m->f[best].value;
}

/* ---- drawing ----
 * Pixels are worked out in local coordinates, whole pixels away from the screen's, so that a die
 * drawn band by band comes out the same as drawn at once. Nothing here writes static data. */

static uint16_t pack(rgb_t c)
{
    return (uint16_t)(((int)c.r >> 3) << 11 | ((int)c.g >> 2) << 5 | (int)c.b >> 3);
}

/* a*x + b*y + c is the distance in px from a line, positive inside. */
typedef struct { float a, b, c; } line_t;
typedef struct { line_t l; float tone, len; uint8_t v0, v1; } rim_t;
typedef struct { float x, y, ux, uy, vx, vy, tx, ty; } corner_t; /* arc centre; along both edges; tip */

typedef struct {
    int ix, iy;                 /* screen pixel of local pixel 0, 0 */
    float cx, cy, corner;       /* die centre; corner radius */
    mat_t rot;
    float sx[20], sy[20];
    uint32_t front;             /* faces turned to the viewer */
    uint32_t round;             /* vertices at a rounded corner */
    int nrim, ncorner;
    rim_t rim[20];              /* the silhouette, clockwise on screen */
    corner_t corners[20];
    uint8_t at[20];             /* by vertex: its corner */
} outline_t;

/* False if the die is nowhere near the w x h buffer. */
static bool outline(outline_t *o, int w, int h, const mesh_t *m, const die_pose_t *p)
{
    float reach = 1.5f * p->r + 3;
    if (!(p->r > 0 && p->r < 200 && p->x > -reach && p->x < w + reach && p->y > -reach && p->y < h + reach)) {
        return false;
    }
    /* Snapped to 1/64 px, so that the rounding in a band's y - y0 cannot show. */
    float px = floorf(p->x * 64 + 0.5f) / 64, py = floorf(p->y * 64 + 0.5f) / 64;
    float fx = floorf(px), fy = floorf(py);
    o->ix = (int)fx - ORIGIN;
    o->iy = (int)fy - ORIGIN;
    o->cx = px - fx + ORIGIN;
    o->cy = py - fy + ORIGIN;
    o->corner = CORNER * p->r;
    o->rot = matrix(p->q);
    for (int i = 0; i < m->nv; i++) {
        v3 v = rotate(&o->rot, m->v[i]);
        o->sx[i] = o->cx + p->r * v.x;
        o->sy[i] = o->cy - p->r * v.y;
    }
    o->front = 0;
    for (int i = 0; i < m->nf; i++) {
        /* Every face in sight however thin, or the outline is not convex. */
        o->front |= (uint32_t)(dot(o->rot.z, m->f[i].n) > 0.002f) << i;
    }

    uint8_t out[20];            /* the silhouette edge starting at each vertex */
    uint32_t has_out = 0;
    o->nrim = 0;
    for (int i = 0; i < m->nf; i++) {
        const face_t *f = &m->f[i];
        for (int k = 0; (o->front >> i & 1) && k < f->nv && o->nrim < 20; k++) {
            if (o->front >> f->adj[k] & 1) {
                continue;
            }
            uint8_t v0 = f->v[k], v1 = f->v[(k + 1) % f->nv];
            float dx = o->sx[v1] - o->sx[v0], dy = o->sy[v1] - o->sy[v0];
            float len = sqrtf(dx * dx + dy * dy);
            if (len < 0.05f) {
                continue;
            }
            float a = dy / len, b = -dx / len;
            /* A rounded edge leans out, away from the die: (-a, b) in view axes. */
            float tone = 0.85f * (-a * LIGHT.x + b * LIGHT.y) + 0.53f * LIGHT.z;
            out[v0] = o->nrim;
            has_out |= 1u << v0;
            o->rim[o->nrim++] = (rim_t){ { a, b, -(a * o->sx[v0] + b * o->sy[v0]) }, tone, len, v0, v1 };
        }
    }

    /* Round each corner between two long edges. Edges shorter than the radius are part of the corner. */
    o->round = 0;
    o->ncorner = 0;
    for (int i = 0; i < o->nrim; i++) {
        if (o->rim[i].len < o->corner) {
            continue;
        }
        uint32_t run = 0;
        int j = i;
        for (int steps = 0; steps < o->nrim; steps++) {
            run |= 1u << o->rim[j].v1;
            if (!(has_out >> o->rim[j].v1 & 1)) {
                break;
            }
            j = out[o->rim[j].v1];
            if (o->rim[j].len >= o->corner) {
                break;
            }
        }
        line_t p1 = o->rim[i].l, p2 = o->rim[j].l;
        float det = p1.a * p2.b - p2.a * p1.b;
        if (j == i || fabsf(det) < 0.1f) {      /* nearly straight: nothing to round */
            continue;
        }
        float e1 = o->corner - p1.c, e2 = o->corner - p2.c;
        o->corners[o->ncorner] = (corner_t){
            (e1 * p2.b - e2 * p1.b) / det, (p1.a * e2 - p2.a * e1) / det,
            -p1.b, p1.a, p2.b, -p2.a,
            (p2.c * p1.b - p1.c * p2.b) / det, (p2.a * p1.c - p1.a * p2.c) / det,
        };
        for (int v = 0; v < m->nv; v++) {
            if (run >> v & 1) {
                o->at[v] = o->ncorner;
            }
        }
        o->round |= run;
        o->ncorner++;
    }
    return true;
}

/* Where rows cross a line: column x = p + q * fy, worked out once so that rows need no division. */
typedef struct { float p, q; bool right; } cross_t;     /* right: the line bounds a row's right end */

/* The line's inverse slope. A level line is tilted by a hair, so that it bounds every column or
 * none, as it should. */
static inline cross_t slope(line_t l)
{
    float a = fabsf(l.a) < 1e-5f ? 1e-5f : l.a, inv = -1 / a;
    return (cross_t){ inv, l.b * inv, a < 0 };
}

/* The first (or last) column whose centre is within slack outside the line, given slope(l). */
static inline cross_t crossing(cross_t s, float c, float slack)
{
    return (cross_t){ (c + slack) * s.p + (s.right ? 0.5f : -0.5f), s.q, s.right };
}

static inline void narrow(cross_t c, float fy, float *from, float *to)
{
    float x = c.p + c.q * fy;
    if (c.right) {
        *to = minf(*to, x);
    } else {
        *from = maxf(*from, x);
    }
}

/* One channel of each pixel, spread apart so that all three can be scaled at once. */
#define SPREAD 0x07E0F81Fu
static inline uint32_t spread(uint16_t p) { return (p | (uint32_t)p << 16) & SPREAD; }
static inline uint16_t join(uint32_t v) { v &= SPREAD; return (uint16_t)(v | v >> 16); }

/* k of 32 parts fg over bg. */
static inline uint16_t blend(uint16_t bg, uint16_t fg, uint32_t k)
{
    return join((spread(bg) * (32 - k) + spread(fg) * k) >> 5);
}

typedef struct {
    float ox, oy, ds_dx, ds_dy, dt_dx, dt_dy;       /* screen to face coordinates */
    int32_t full, fall, inked;                      /* coverage = (full - field * fall) >> 16, at most inked */
    uint16_t ink;
} label_map_t;

#define MAX_LINES 17    /* 5 shared edges and 12 of the silhouette */

/* The lines bounding a face's rows, those on the left apart from those on the right. */
typedef struct {
    int n[2];
    cross_t at[2][MAX_LINES];
    cross_t calm[2][MAX_LINES];     /* the same, further in */
} sides_t;

static inline void add_side(sides_t *s, line_t l, float slack, float margin)
{
    cross_t k = slope(l);
    s->at[k.right][s->n[k.right]] = crossing(k, l.c, slack);
    s->calm[k.right][s->n[k.right]++] = crossing(k, l.c, -margin);
}

/* What one face needs along its rows. Everything here is in local pixels and depends on the row
 * only through fy, never on the rows before, so bands come out alike. */
typedef struct {
    const face_t *f;
    const uint16_t (*lut)[4];
    float tone;
    float gx, gy, gk, gleam;                /* highlight centre, 1 / radius^2, strength */
    float bevel, per_bevel, corner;
    int nin, nline, ntip;                   /* shared edges first, then silhouette edges */
    line_t line[MAX_LINES];
    float line_tone[MAX_LINES];
    const corner_t *tip[5];
} paint_t;

static inline float lit(const paint_t *t, float fx, float fy)
{
    float dx = fx - t->gx, dy = fy - t->gy;
    float k = 1 - (dx * dx + dy * dy) * t->gk;
    return k > 0 ? t->tone + t->gleam * k * k : t->tone;
}

/* A tone as a ramp index in 16.16. */
static inline int32_t ramp_at(float tone)
{
    float i = (tone - TONE_LO) * ((TONES - 1) / (TONE_HI - TONE_LO));
    return (int32_t)((i < 0 ? 0 : i > TONES - 1 ? TONES - 1 : i) * 65536);
}

typedef uint32_t __attribute__((may_alias)) pair_t;

/* n pixels of one tone: two dither colours, written two at a time. */
static inline void flat(uint16_t *row, int x, int end, const uint16_t c[4], int odd)
{
    if (x < end && ((uintptr_t)(row + x) & 2)) {
        row[x] = c[odd | (x & 1)];
        x++;
    }
    pair_t pair = c[odd | (x & 1)] | (uint32_t)c[odd | (~x & 1)] << 16;
    for (; x + 1 < end; x += 2) {
        *(pair_t *)__builtin_assume_aligned(row + x, 4) = pair;
    }
    if (x < end) {
        row[x] = c[odd | (x & 1)];
    }
}

/* The tone at a pixel with the shared edges' bevels. Where two bevels meet their tones are mixed,
 * not switched, so that there is no seam for the sampling in edges() to stair-step. */
static inline float bevelled(const paint_t *t, float tone, float fx, const float *at_row)
{
    float most = 0, sum = 0, mix = 0, only = 0;
    int near = 0;
    for (int k = 0; k < t->nin; k++) {
        float u = 1 - (t->line[k].a * fx + at_row[k]) * t->per_bevel;
        if (u > 0) {
            float weight = u * u;
            sum += weight;
            only = t->line_tone[k];
            mix += weight * only;
            most = maxf(most, u);
            near++;
        }
    }
    if (!near) {
        return tone;
    }
    return tone + ((near > 1 ? mix / sum : only) - tone) * minf(most, 1);
}

/* The slow way, pixel by pixel: the antialiased silhouette and the rounded corners. */
static void exact(const paint_t *t, uint16_t *row, int x, int end, float fy, const float *at_row, int odd)
{
    float bevel = t->bevel, corner = t->corner;
    for (; x < end; x++) {
        float fx = x + 0.5f, near_rim = 1e9f, edge = 0;
        for (int k = t->nin; k < t->nline; k++) {
            float d = t->line[k].a * fx + at_row[k];
            if (d < near_rim) {
                near_rim = d;
                edge = t->line_tone[k];
            }
        }
        for (int k = 0; near_rim < corner && k < t->ntip; k++) {
            const corner_t *q = t->tip[k];
            float ex = fx - q->x, ey = fy - q->y;
            if (ex * q->ux + ey * q->uy <= 0 || ex * q->vx + ey * q->vy <= 0) {
                continue;
            }
            float d2 = ex * ex + ey * ey, inner = maxf(corner - bevel, 0);
            if (d2 > inner * inner) {
                float dist = sqrtf(d2);
                if (corner - dist < near_rim) {
                    near_rim = corner - dist;
                    edge = 0.85f * (ex * LIGHT.x - ey * LIGHT.y) / dist + 0.53f * LIGHT.z;
                }
            }
        }
        if (near_rim <= -0.5f) {
            continue;
        }
        float tone = bevelled(t, lit(t, fx, fy), fx, at_row);
        if (near_rim < bevel) {
            tone += (edge - tone) * clamp01(1 - near_rim * t->per_bevel);
        }
        uint16_t col = t->lut[ramp_at(tone) >> 16][odd | (x & 1)];
        row[x] = near_rim < 0.5f ? blend(row[x], col, (uint32_t)((near_rim + 0.5f) * 32)) : col;
    }
}

/* The ramp index at one pixel near an edge; false if that pixel needs exact(). */
static inline bool sample(const paint_t *t, float fx, float fy, const float *at_row, int32_t *out)
{
    float near_rim = 1e9f;
    int rim = -1;
    for (int k = t->nin; k < t->nline; k++) {
        float d = t->line[k].a * fx + at_row[k];
        if (d < near_rim) {
            near_rim = d;
            rim = k;
        }
    }
    if (near_rim < 0.5f) {
        return false;
    }
    for (int k = 0; near_rim < t->corner && k < t->ntip; k++) {
        const corner_t *q = t->tip[k];
        float ex = fx - q->x, ey = fy - q->y;
        if (ex * q->ux + ey * q->uy > 0 && ex * q->vx + ey * q->vy > 0) {
            return false;
        }
    }
    float tone = bevelled(t, lit(t, fx, fy), fx, at_row);
    if (near_rim < t->bevel) {
        tone += (t->line_tone[rim] - tone) * (1 - near_rim * t->per_bevel);
    }
    *out = ramp_at(tone);
    return true;
}

/* n pixels with the ramp index running from i in equal steps. */
static inline int32_t run(const paint_t *t, uint16_t *row, int x, int end, int32_t i, int32_t step, int odd)
{
    for (; x < end; x++, i += step) {
        row[x] = t->lut[i >> 16][odd | (x & 1)];
    }
    return i;
}

/* A stretch of a row near edges: exact every few pixels, straight in between. */
static void edges(const paint_t *t, uint16_t *row, int x, int end, float fy, const float *at_row, int odd)
{
    if (x >= end) {
        return;
    }
    int32_t i0 = 0, i1 = 0;
    bool ok0 = sample(t, x + 0.5f, fy, at_row, &i0);
    while (x < end) {
        int last = x + 4 < end ? x + 4 : end - 1, stop = x + 4 < end ? x + 4 : end;
        bool ok1 = sample(t, last + 0.5f, fy, at_row, &i1);
        if (ok0 && ok1) {
            int32_t step = last - x == 4 ? (i1 - i0) / 4 : last > x ? (i1 - i0) / (last - x) : 0;
            run(t, row, x, stop, i0, step, odd);
        } else {
            exact(t, row, x, stop, fy, at_row, odd);
        }
        x = stop;
        i0 = i1;
        ok0 = ok1;
    }
}

/* A stretch clear of every edge: one tone, or the highlight's curve in short straight pieces. */
static void calm(const paint_t *t, uint16_t *row, int x, int end, float fy, int g0, int g1, int odd)
{
    int32_t plain = ramp_at(t->tone);
    g0 = g0 < x ? x : g0;
    g1 = g1 > end ? end : g1;
    if (g0 >= g1) {
        flat(row, x, end, t->lut[plain >> 16], odd);
        return;
    }
    flat(row, x, g0, t->lut[plain >> 16], odd);
    int32_t i0 = ramp_at(lit(t, g0 + 0.5f, fy));
    for (x = g0; x < g1;) {
        int stop = x + 8 < g1 ? x + 8 : g1;
        int32_t i1 = ramp_at(lit(t, stop + 0.5f, fy));
        int32_t step = stop - x == 8 ? (i1 - i0) / 8 : (i1 - i0) / (stop - x);
        run(t, row, x, stop, i0, step, odd);
        x = stop;
        i0 = i1;
    }
    flat(row, g1, end, t->lut[plain >> 16], odd);
}

/* One label on one row: a walk across the face's distance field, all in integers. */
static void draw_label(const paint_t *t, uint16_t *row, int x, int end, float fy, int odd,
                       const label_map_t *map)
{
    const face_t *f = t->f;
    float s = (x + 0.5f - map->ox) * map->ds_dx + (fy - map->oy) * map->ds_dy;
    float u = (x + 0.5f - map->ox) * map->dt_dx + (fy - map->oy) * map->dt_dy;
    /* Field samples in 16.16. */
    int32_t cs = (int32_t)((s - f->lo[0]) * f->cell[0] * 65536), cs_dx = (int32_t)(map->ds_dx * f->cell[0] * 65536);
    int32_t cu = (int32_t)((u - f->lo[1]) * f->cell[1] * 65536), cu_dx = (int32_t)(map->dt_dx * f->cell[1] * 65536);
    for (; x < end; x++, cs += cs_dx, cu += cu_dx) {
        uint32_t i = (uint32_t)(cs >> 16), j = (uint32_t)(cu >> 16);
        if (i >= FIELD - 1 || j >= FIELD - 1) {
            continue;
        }
        const uint8_t *a = &f->field[j][i], *b = a + FIELD;
        int fs = (cs >> 8) & 255, fu = (cu >> 8) & 255;
        int top = (a[0] << 8) + (a[1] - a[0]) * fs, low = (b[0] << 8) + (b[1] - b[0]) * fs;
        int dist = top + (((low - top) * fu) >> 8);         /* 8.8 */
        int32_t k = (map->full - dist * map->fall) >> 16;   /* coverage, in 32nds */
        if (k <= 0) {
            continue;
        }
        if (k >= map->inked) {
            k = map->inked;
        }
        if (k >= 32) {
            row[x] = map->ink;
        } else {
            /* The face underneath, worked out again rather than read back. */
            row[x] = blend(t->lut[ramp_at(lit(t, x + 0.5f, fy)) >> 16][odd | (x & 1)], map->ink, (uint32_t)k);
        }
    }
}

static void draw_face(uint16_t *fb, int w, int h, const mesh_t *m, int index, const outline_t *o,
                      const uint16_t (*lut)[4], rgb_t ink, float r, float edge_width)
{
    const face_t *f = &m->f[index];
    v3 n = rotate(&o->rot, f->n);

    float min_x = 1e9f, max_x = -1e9f, min_y = 1e9f, max_y = -1e9f;
    for (int k = 0; k < f->nv; k++) {
        min_x = minf(min_x, o->sx[f->v[k]]);
        max_x = maxf(max_x, o->sx[f->v[k]]);
        min_y = minf(min_y, o->sy[f->v[k]]);
        max_y = maxf(max_y, o->sy[f->v[k]]);
    }
    /* Local bounds, clipped to the buffer. All are positive, so (int) rounds down. */
    int x0 = (int)maxf(min_x - 0.5f, -o->ix), x1 = (int)minf(max_x + 1.5f, w - o->ix);
    int y0 = (int)maxf(min_y - 0.5f, -o->iy), y1 = (int)minf(max_y + 1.5f, h - o->iy);
    if (x0 >= x1 || y0 >= y1) {
        return;
    }

    paint_t t;
    t.f = f;
    t.lut = lut;
    t.tone = dot(n, LIGHT);
    t.bevel = maxf(edge_width * r, 1.8f);
    t.per_bevel = 1 / t.bevel;
    t.corner = o->corner;
    float margin = maxf(t.bevel, t.corner);     /* further in than this, no rim and no corner */

    /* Edges shared with another face in sight blend towards it; the rest of the lines are silhouette. */
    uint32_t mine = 0;
    t.nin = 0;
    for (int k = 0; k < f->nv; k++) {
        mine |= 1u << f->v[k];
        if (!(o->front >> f->adj[k] & 1)) {
            continue;
        }
        int v0 = f->v[k], v1 = f->v[(k + 1) % f->nv];
        float dx = o->sx[v1] - o->sx[v0], dy = o->sy[v1] - o->sy[v0];
        float len = sqrtf(dx * dx + dy * dy);
        float inv = len > 1e-6f ? 1 / len : 0, a = dy * inv, b = -dx * inv;
        t.line[t.nin] = (line_t){ a, b, -(a * o->sx[v0] + b * o->sy[v0]) };
        float across = dot(rotate(&o->rot, m->f[f->adj[k]].n), LIGHT);
        t.line_tone[t.nin++] = (t.tone + across) * f->mid[k] + 0.14f;    /* the edge catches the light */
    }
    t.nline = t.nin;
    for (int k = 0; k < o->nrim && t.nline < MAX_LINES; k++) {
        if (mine & (1u << o->rim[k].v0 | 1u << o->rim[k].v1)) {
            t.line[t.nline] = o->rim[k].l;
            t.line_tone[t.nline++] = o->rim[k].tone;
        }
    }
    t.ntip = 0;
    for (int k = 0; k < f->nv; k++) {
        if (o->round >> f->v[k] & 1) {
            t.tip[t.ntip++] = &o->corners[o->at[f->v[k]]];
        }
    }

    /* A broad matte highlight, where a slightly domed face would mirror the light. */
    float gleam = maxf(dot(n, HALF), 0);
    gleam *= gleam;
    t.gleam = 0.26f * gleam * gleam;
    t.gx = o->cx + (HALF.x - n.x) * r;
    t.gy = o->cy - (HALF.y - n.y) * r;
    float reach = 0.7f * r;
    t.gk = 1 / (reach * reach);

    /* Screen back to face coordinates: the inverse of the affine projection. */
    v3 c = rotate(&o->rot, f->c), u = rotate(&o->rot, f->right), v = rotate(&o->rot, f->up);
    float inv = 1 / (r * (u.x * v.y - u.y * v.x));
    float lit_ink = ink.r > 128 ? minf(maxf(0.62f + 0.62f * t.tone, 0.5f), 1) : 1;
    label_map_t map = {
        .ox = o->cx + r * c.x, .oy = o->cy - r * c.y,
        .ds_dx = v.y * inv, .ds_dy = v.x * inv, .dt_dx = -u.y * inv, .dt_dy = -u.x * inv,
        .ink = pack((rgb_t){ ink.r * lit_ink, ink.g * lit_ink, ink.b * lit_ink }),
    };
    /* cover = (hw - distance) * px + 0.5, where px is pixels per face unit. */
    float px = r * 0.5f * (1 + n.z);
    /* Side numbers sit back, and are gone before the face is edge on (n.z 0.1). */
    float ink_full = 32 * clamp01(0.2f + 1.3f * n.z) * clamp01((n.z - 0.1f) * 5);
    map.inked = (int32_t)(ink_full + 0.5f);
    map.full = (int32_t)((f->hw * px + 0.5f) * ink_full * 65536);
    map.fall = (int32_t)(f->hw * px * ink_full * (65536 / (85 * 256.0f)));
    float by0 = 1e9f, by1 = -1e9f;
    for (int i = 0; i < 4; i++) {
        float ls = i & 1 ? f->hi[0] : f->lo[0], lt = i & 2 ? f->hi[1] : f->lo[1];
        float y = map.oy - r * (ls * u.y + lt * v.y);
        by0 = minf(by0, y);
        by1 = maxf(by1, y);
    }
    int ly0 = (int)maxf(by0 - 0.5f, 0), ly1 = (int)maxf(by1 + 1.5f, 0);
    if (n.z < 0.1f) {
        ly1 = ly0;      /* a sliver: no label */
    }
    /* s and t are linear along a row, so the label's box bounds it like four more lines. */
    sides_t box = { .n = { 0, 0 } };
    float s_at = -map.ox * map.ds_dx - map.oy * map.ds_dy, t_at = -map.ox * map.dt_dx - map.oy * map.dt_dy;
    add_side(&box, (line_t){ map.ds_dx, map.ds_dy, s_at - f->lo[0] }, 0, 0);
    add_side(&box, (line_t){ -map.ds_dx, -map.ds_dy, f->hi[0] - s_at }, 0, 0);
    add_side(&box, (line_t){ map.dt_dx, map.dt_dy, t_at - f->lo[1] }, 0, 0);
    add_side(&box, (line_t){ -map.dt_dx, -map.dt_dy, f->hi[1] - t_at }, 0, 0);

    sides_t sides = { .n = { 0, 0 } };
    for (int k = 0; k < t.nline; k++) {
        bool silhouette = k >= t.nin;
        add_side(&sides, t.line[k], silhouette ? 0.5f : 0.01f, silhouette ? margin : t.bevel);
    }

    for (int y = y0; y < y1; y++) {
        float fy = y + 0.5f;
        /* [from, to): the face on this row. [calm0, calm1): clear of bevels, rim and corners. */
        float from = x0, to = x1, calm0 = x0, calm1 = x1;
        for (int k = 0; k < sides.n[0]; k++) {
            from = maxf(from, sides.at[0][k].p + sides.at[0][k].q * fy);
            calm0 = maxf(calm0, sides.calm[0][k].p + sides.calm[0][k].q * fy);
        }
        for (int k = 0; k < sides.n[1]; k++) {
            to = minf(to, sides.at[1][k].p + sides.at[1][k].q * fy);
            calm1 = minf(calm1, sides.calm[1][k].p + sides.calm[1][k].q * fy);
        }
        if (!(from < to)) {
            continue;
        }
        int start = (int)from, end = (int)to;
        start += start < from;
        end += end < to;
        if (end > x1) {
            end = x1;
        }
        if (start >= end) {
            continue;
        }

        /* The highlight's disc on this row. */
        float dy = fy - t.gy, half2 = reach * reach - dy * dy;
        int g0 = 0, g1 = 0;
        if (t.gleam > 0.01f && half2 > 0) {
            float half = sqrtf(half2);
            g0 = (int)maxf(t.gx - half, 0);
            g1 = (int)maxf(t.gx + half + 1, 0);
        }
        int c0 = end, c1 = end;
        if (calm0 < calm1) {
            c0 = (int)calm0;
            c0 += c0 < calm0;
            c1 = (int)calm1;
            c0 = c0 < start ? start : c0 > end ? end : c0;
            c1 = c1 < c0 ? c0 : c1 > end ? end : c1;
        }

        float at_row[MAX_LINES];
        for (int k = 0; k < t.nline; k++) {
            at_row[k] = t.line[k].b * fy + t.line[k].c;
        }
        uint16_t *row = fb + (size_t)(y + o->iy) * w + o->ix;
        int odd = (y & 1) * 2;
        edges(&t, row, start, c0, fy, at_row, odd);
        calm(&t, row, c0, c1, fy, g0, g1, odd);
        edges(&t, row, c1, end, fy, at_row, odd);

        if (y >= ly0 && y < ly1) {
            float left = start, right = end;
            for (int k = 0; k < box.n[0]; k++) {
                left = maxf(left, box.at[0][k].p + box.at[0][k].q * fy);
            }
            for (int k = 0; k < box.n[1]; k++) {
                right = minf(right, box.at[1][k].p + box.at[1][k].q * fy);
            }
            if (left < right) {
                draw_label(&t, row, (int)left, right < end - 1 ? (int)right + 1 : end, fy, odd, &map);
            }
        }
    }
}

void die3d_draw(uint16_t *fb, int w, int h, uint8_t type, const die_pose_t *p)
{
    const mesh_t *m = &meshes[type];
    outline_t o;
    if (!outline(&o, w, h, m, p)) {
        return;
    }
    rgb_t ink = type == 0 || type == 5 ? LIGHT_INK : DARK_INK;
    /* A convex die: the faces turned to the viewer never overlap, so no sorting. */
    for (int i = 0; i < m->nf; i++) {
        if (o.front >> i & 1) {
            draw_face(fb, w, h, m, i, &o, ramps[type], ink, p->r, type < 2 ? BEVEL_FLAT : BEVEL);
        }
    }
}

void die3d_colour(uint8_t type, uint8_t rgb[3])
{
    rgb[0] = BODY[type][0];
    rgb[1] = BODY[type][1];
    rgb[2] = BODY[type][2];
}

/* ---- tray and shadows ---- */

#define TRAY_CORNER 44.0f

static const uint8_t BAYER[4][4] = { { 0, 8, 2, 10 }, { 12, 4, 14, 6 }, { 3, 11, 1, 9 }, { 15, 7, 13, 5 } };

void die3d_table(uint16_t *fb, int w, int h)
{
    float lx = 0.28f * w, ly = 0.22f * h, reach = 0.85f * w, per_reach2 = 1 / (reach * reach);
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            float fx = x + 0.5f, fy = y + 0.5f;
            float cover = 1;
            float dx = maxf(TRAY_CORNER - minf(fx, w - fx), 0), dy = maxf(TRAY_CORNER - minf(fy, h - fy), 0);
            if (dx > 0 && dy > 0) {
                cover = clamp01(TRAY_CORNER + 0.5f - sqrtf(dx * dx + dy * dy));
            }
            float k = maxf(1 - ((fx - lx) * (fx - lx) + (fy - ly) * (fy - ly)) * per_reach2, 0);
            float v = (25 + 13 * k * k) * cover, d = (BAYER[y & 3][x & 3] + 0.5f) / 16;
            int rb = (int)(v * (31.0f / 255) + d), g = (int)(v * (63.0f / 255) + d);
            fb[y * w + x] = (uint16_t)(rb << 11 | g << 5 | rb);
        }
    }
}

/* Keeps (32 - take) / 32 of a pixel; the dither stops dark grounds banding, and black stays black. */
static inline uint16_t darken(uint16_t p, uint32_t take, uint32_t dither)
{
    return join((spread(p) * (32 - take) + dither) >> 5);
}

/* How dark the soft edge is at x, in 32nds, 16.16. */
static inline int32_t soft_take(const line_t *line, const float *row, int n, float x, float half, float per_soft)
{
    float d = 1e9f;
    for (int i = 0; i < n; i++) {
        d = minf(d, line[i].a * x + row[i]);
    }
    float k = clamp01((d + half) * per_soft);
    return (int32_t)(k * k * (3 - 2 * k) * (SHADOW_DARK * 65536.0f)) + 32768;
}

void die3d_shadow(uint16_t *fb, int w, int h, uint8_t type, const die_pose_t *p)
{
    const mesh_t *m = &meshes[type];
    outline_t o;
    if (!outline(&o, w, h, m, p)) {
        return;
    }
    float off = SHADOW_OFF * p->r, soft = maxf(SHADOW_SOFT * p->r, 2), half = 0.5f * soft, per_soft = 1 / soft;
    /* The outline, plus a line across each corner to round it off without square roots. */
    line_t line[40];
    int n = 0;
    float min_y = 1e9f, max_y = -1e9f;
    for (int i = 0; i < o.nrim; i++) {
        line[n++] = o.rim[i].l;
        min_y = minf(min_y, o.sy[o.rim[i].v0]);
        max_y = maxf(max_y, o.sy[o.rim[i].v0]);
    }
    for (int i = 0; i < o.ncorner; i++) {
        /* From the tip back to where the corner arc would be: along the bisector. */
        const corner_t *q = &o.corners[i];
        float tx = q->tx - q->x, ty = q->ty - q->y;
        float len = sqrtf(tx * tx + ty * ty);
        if (len > 1.25f * o.corner) {      /* blunter corners are soft enough as they are */
            float a = -tx / len, b = -ty / len, cut = (len - o.corner) * (SHADOW_ROUND / CORNER);
            line[n++] = (line_t){ a, b, -(a * q->tx + b * q->ty) - minf(cut, 0.3f * p->r) };
        }
    }
    int y0 = (int)maxf(min_y + off - soft, -o.iy), y1 = (int)minf(max_y + off + soft, h - o.iy);
    int x0 = -o.ix > 0 ? -o.ix : 0, x1 = w - o.ix;

    /* What the die will cover needs no shadow: a pixel inside its outline, corners cut off. */
    cross_t hide[40];
    int nhide = 0;
    for (int i = 0; i < o.nrim; i++) {
        line_t l = o.rim[i].l;
        hide[nhide++] = crossing(slope(l), l.c, -1);
    }
    for (int i = 0; i < o.ncorner; i++) {
        const corner_t *q = &o.corners[i];
        float tx = q->tx - q->x, ty = q->ty - q->y;
        float len = sqrtf(tx * tx + ty * ty);
        float a = -tx / len, b = -ty / len;
        line_t l = { a, b, -(a * q->tx + b * q->ty) };   /* through the tip, across the corner */
        hide[nhide++] = crossing(slope(l), l.c, -(len - o.corner * o.corner / len) - 1);
    }

    /* The soft edge and the dark middle of the shadow, shifted down and right. */
    cross_t outer[40], inner[40];
    for (int i = 0; i < n; i++) {
        cross_t k = slope(line[i]);
        line[i].c -= (line[i].a + line[i].b) * off;
        outer[i] = crossing(k, line[i].c, half);
        inner[i] = crossing(k, line[i].c, -half);
    }

    for (int y = y0; y < y1; y++) {
        float fy = y + 0.5f, row[40];
        float from = x0, to = x1, dark0 = x0, dark1 = x1, hid0 = x0, hid1 = x1;
        for (int i = 0; i < n; i++) {
            row[i] = line[i].b * fy + line[i].c;
            narrow(outer[i], fy, &from, &to);
            narrow(inner[i], fy, &dark0, &dark1);
        }
        for (int i = 0; i < nhide; i++) {
            narrow(hide[i], fy, &hid0, &hid1);
        }
        if (!(from < to)) {
            continue;
        }
        uint16_t *dst = fb + (size_t)(y + o.iy) * w + o.ix;
        uint32_t dither[4];
        for (int i = 0; i < 4; i++) {
            dither[i] = (2u * BAYER[y & 3][i] + 1) * 0x00200801u;
        }
        int start = (int)from, end = (int)to + 1, skip0 = end, skip1 = end;
        end = end > x1 ? x1 : end;
        if (hid0 < hid1) {
            skip0 = (int)hid0 + 1;
            skip1 = (int)hid1;
        }
        int core0 = end, core1 = end;
        if (dark0 < dark1) {
            core0 = (int)(dark0 + 0.5f);
            core1 = (int)(dark1 + 0.5f);
        }
        int sampled = -1;           /* the column `take` was last worked out for */
        int32_t take = 0;
        for (int x = start; x < end;) {
            if (x >= skip0 && x < skip1) {
                x = skip1;
                continue;
            }
            int stop = x < skip0 && skip0 < end ? skip0 : end;
            if (x >= core0 && x < core1) {
                for (stop = stop < core1 ? stop : core1; x < stop; x++) {
                    dst[x] = darken(dst[x], SHADOW_DARK, dither[x & 3]);
                }
                continue;
            }
            stop = x < core0 && core0 < stop ? core0 : stop;
            stop = stop > x + 4 ? x + 4 : stop;
            int32_t at = sampled == x ? take : soft_take(line, row, n, x + 0.5f, half, per_soft);
            take = soft_take(line, row, n, stop + 0.5f, half, per_soft);
            sampled = stop;
            int32_t step = (take - at) / (stop - x);
            for (; x < stop; x++, at += step) {
                dst[x] = darken(dst[x], (uint32_t)at >> 16, dither[x & 3]);
            }
        }
    }
}
