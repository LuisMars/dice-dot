/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Dice as equal-mass circles tumbling in a box, then gliding to a grid. */
#include "motion.h"
#include <math.h>

#define BOUNCE     0.8f      /* restitution, walls and dice */
#define MAX_SPEED  1500.0f   /* px/s */
#define DRAG       0.8f      /* share of the speed lost per second */
#define PUSH       150.0f    /* px/s gained per g, per motion_push */
#define ROLL       0.6f      /* share of true rolling spin; all of it blurs at full speed */
#define SMALL      0.65f     /* tumbling radius, share of the grid radius: room to travel */
#define SHRINK_MS  120
#define MAX_DT_MS  50
#define STEP_MS    10        /* longest physics step, so fast dice cannot pass through each other */
#define IDLE_SPIN  0.6f      /* rad/s of a waiting die */

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

static quat_t qmul(quat_t a, quat_t b)
{
    return (quat_t){
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

static quat_t qunit(quat_t q)
{
    float n = 1 / sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return (quat_t){ q.w * n, q.x * n, q.y * n, q.z * n };
}

/* a and b must be in the same hemisphere (dot >= 0). */
static quat_t slerp(quat_t a, quat_t b, float t)
{
    float d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    float wa = 1 - t, wb = t;
    if (d < 0.9995f) {
        float angle = acosf(d), s = 1 / sinf(angle);
        wa = sinf(wa * angle) * s;
        wb = sinf(wb * angle) * s;
    }
    return qunit((quat_t){ wa * a.w + wb * b.w, wa * a.x + wb * b.x, wa * a.y + wb * b.y, wa * a.z + wb * b.z });
}

/* Where die i rests: rows fill the height, a short last row is centred. */
static die_pose_t grid_pose(uint8_t type, int count, int i, uint8_t value)
{
    static const uint8_t COLS[DICE_MAX] = { 1, 2, 3, 2, 3, 3, 4, 4, 4, 4 };
    int cols = COLS[count - 1], rows = (count + cols - 1) / cols, row = i / cols;
    int in_row = row < rows - 1 ? cols : count - row * cols;
    float w = (float)MOTION_W / cols, h = (float)MOTION_H / rows;
    float r = 0.46f * (w < h ? w : h);
    return (die_pose_t){
        .x = (MOTION_W - in_row * w) / 2 + (i % cols + 0.5f) * w,
        .y = (row + 0.5f) * h,
        .r = r < 110 ? r : 110,
        .q = die3d_rest(type, value),
    };
}

void motion_reset(motion_t *m, uint8_t type, uint8_t count, const uint8_t *values)
{
    *m = (motion_t){ .type = type, .count = count };
    for (int i = 0; i < count; i++) {
        m->pose[i] = grid_pose(type, count, i, values[i]);
    }
    m->grid_r = m->pose[0].r;
}

/* 0..1 */
static float unit_random(uint32_t (*rnd)(void)) { return (float)rnd() * (1.0f / 4294967296.0f); }

void motion_kick(motion_t *m, uint32_t (*rnd)(void))
{
    m->tumbling = true;
    m->idling = false;
    m->settling = false;
    m->impact = 0;                 /* an unread hit is the last roll's */
    m->r_from = m->pose[0].r;      /* all dice share one radius */
    m->shrink_ms = 0;
    for (int i = 0; i < m->count; i++) {
        float heading = unit_random(rnd) * 6.2831853f, speed = 500 + 700 * unit_random(rnd);
        m->die[i].vx = speed * cosf(heading);
        m->die[i].vy = speed * sinf(heading);
        for (int k = 0; k < 3; k++) {
            float s = unit_random(rnd) * 12 - 6;
            m->die[i].spin[k] = s < 0 ? s - 3 : s + 3;  /* 3..9 rad/s either way */
        }
    }
}

static void cap_speed(motion_t *m, int i)
{
    float vx = m->die[i].vx, vy = m->die[i].vy, speed = sqrtf(vx * vx + vy * vy);
    if (speed > MAX_SPEED) {
        m->die[i].vx = vx * (MAX_SPEED / speed);
        m->die[i].vy = vy * (MAX_SPEED / speed);
    }
}

void motion_push(motion_t *m, float ax_g, float ay_g)
{
    if (!m->tumbling) {
        return;
    }
    for (int i = 0; i < m->count; i++) {
        m->die[i].vx += PUSH * ax_g;
        m->die[i].vy += PUSH * ay_g;
        cap_speed(m, i);
    }
}

void motion_settle(motion_t *m, const uint8_t *values)
{
    for (int i = 0; i < m->count; i++) {
        die_pose_t to = grid_pose(m->type, m->count, i, values[i]), *p = &m->pose[i];
        quat_t a = p->q, b = to.q;
        if (a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z < 0) {    /* the short way */
            b = (quat_t){ -b.w, -b.x, -b.y, -b.z };
        }
        m->die[i].x0 = p->x;
        m->die[i].y0 = p->y;
        m->die[i].x1 = to.x;
        m->die[i].y1 = to.y;
        m->die[i].q0 = a;
        m->die[i].q1 = b;
    }
    m->r_from = m->pose[0].r;
    m->tumbling = false;
    m->idling = false;
    m->settling = true;
    m->settle_ms = 0;
}

static void hit(motion_t *m, float closing)
{
    if (closing > m->impact) {
        m->impact = closing;
    }
}

/* Push two overlapping dice apart and, if they are closing, bounce them. */
static void collide(motion_t *m, int i, int j)
{
    die_pose_t *a = &m->pose[i], *b = &m->pose[j];
    float dx = b->x - a->x, dy = b->y - a->y;
    float dist = sqrtf(dx * dx + dy * dy), overlap = a->r + b->r - dist;
    if (overlap <= 0) {
        return;
    }
    float nx = dist > 1e-6f ? dx / dist : 1, ny = dist > 1e-6f ? dy / dist : 0;
    a->x -= nx * overlap / 2;
    a->y -= ny * overlap / 2;
    b->x += nx * overlap / 2;
    b->y += ny * overlap / 2;
    float closing = (m->die[i].vx - m->die[j].vx) * nx + (m->die[i].vy - m->die[j].vy) * ny;
    if (closing <= 0) {
        return;
    }
    hit(m, closing);
    float kick = (1 + BOUNCE) / 2 * closing;
    m->die[i].vx -= kick * nx;
    m->die[i].vy -= kick * ny;
    m->die[j].vx += kick * nx;
    m->die[j].vy += kick * ny;
    cap_speed(m, i);
    cap_speed(m, j);
}

static void bounce_wall(motion_t *m, float *pos, float *v, float r, float size)
{
    if (*pos < r) {
        *pos = r;
        hit(m, -*v);
        *v = fabsf(*v) * BOUNCE;
    } else if (*pos > size - r) {
        *pos = size - r;
        hit(m, *v);
        *v = -fabsf(*v) * BOUNCE;
    }
}

/* Turn by the random spin plus rolling over the surface behind the die. */
static void turn(motion_t *m, int i, float dt)
{
    die_pose_t *p = &m->pose[i];
    /* In view axes (y up) the velocity is (vx, -vy), and rolling spin is z cross velocity / r. */
    float wx = m->die[i].spin[0] + ROLL * m->die[i].vy / p->r;
    float wy = m->die[i].spin[1] + ROLL * m->die[i].vx / p->r;
    float wz = m->die[i].spin[2];
    float w = sqrtf(wx * wx + wy * wy + wz * wz);
    if (w < 1e-6f) {
        return;
    }
    float half = 0.5f * w * dt, s = sinf(half) / w;
    p->q = qunit(qmul((quat_t){ cosf(half), wx * s, wy * s, wz * s }, p->q));
}

/* 0..1 to 0..1, still at both ends. */
static float smooth(float u) { return u * u * (3 - 2 * u); }

static void set_radius(motion_t *m, float r)
{
    for (int i = 0; i < m->count; i++) {
        m->pose[i].r = r;
    }
}

static void tumble(motion_t *m, float dt)
{
    for (int i = 0; i < m->count; i++) {
        turn(m, i, dt);
        m->die[i].vx *= 1 - DRAG * dt;
        m->die[i].vy *= 1 - DRAG * dt;
        m->pose[i].x += m->die[i].vx * dt;
        m->pose[i].y += m->die[i].vy * dt;
    }
    for (int i = 0; i < m->count; i++) {
        for (int j = i + 1; j < m->count; j++) {
            collide(m, i, j);
        }
    }
    /* Walls last: they are never crossed, though a crowd may still overlap a little. */
    for (int i = 0; i < m->count; i++) {
        bounce_wall(m, &m->pose[i].x, &m->die[i].vx, m->pose[i].r, MOTION_W);
        bounce_wall(m, &m->pose[i].y, &m->die[i].vy, m->pose[i].r, MOTION_H);
    }
}

/* Position follows a cubic that starts at the die's velocity and ends still; the turn eases out. */
static void glide(motion_t *m, float u)
{
    float u2 = u * u, u3 = u2 * u, T = MOTION_SETTLE_MS / 1000.0f;
    float from = 2 * u3 - 3 * u2 + 1, speed = (u3 - 2 * u2 + u) * T, to = smooth(u);
    set_radius(m, (1 - to) * m->r_from + to * m->grid_r);
    for (int i = 0; i < m->count; i++) {
        die_pose_t *p = &m->pose[i];
        float x = from * m->die[i].x0 + speed * m->die[i].vx + to * m->die[i].x1;
        float y = from * m->die[i].y0 + speed * m->die[i].vy + to * m->die[i].y1;
        p->x = clampf(x, p->r, MOTION_W - p->r);
        p->y = clampf(y, p->r, MOTION_H - p->r);
        p->q = slerp(m->die[i].q0, m->die[i].q1, u * (2 - u));
    }
}

bool motion_step(motion_t *m, uint32_t dt_ms)
{
    if (dt_ms > MAX_DT_MS) {
        dt_ms = MAX_DT_MS;
    }
    if (m->tumbling) {
        for (uint32_t ms; dt_ms > 0; dt_ms -= ms) {
            ms = dt_ms < STEP_MS ? dt_ms : STEP_MS;
            m->shrink_ms = clampf(m->shrink_ms + ms, 0, SHRINK_MS);
            set_radius(m, m->r_from + (SMALL * m->grid_r - m->r_from) * smooth(m->shrink_ms / SHRINK_MS));
            tumble(m, ms / 1000.0f);
        }
        return false;
    }
    if (m->idling) {
        for (int i = 0; i < m->count; i++) {
            turn(m, i, dt_ms / 1000.0f); /* no velocity, so no rolling */
        }
        return false;
    }
    if (!m->settling) {
        return true;
    }
    m->settle_ms += dt_ms;
    if (m->settle_ms < MOTION_SETTLE_MS) {
        glide(m, m->settle_ms / MOTION_SETTLE_MS);
        return false;
    }
    glide(m, 1);
    for (int i = 0; i < m->count; i++) {
        m->die[i].vx = m->die[i].vy = 0;     /* a later settle starts from rest */
    }
    m->settling = false;
    return true;
}

void motion_idle(motion_t *m)
{
    m->tumbling = m->settling = false;
    m->idling = true;
    for (int i = 0; i < m->count; i++) {
        die_pose_t to = grid_pose(m->type, m->count, i, 1);
        m->pose[i].x = to.x;
        m->pose[i].y = to.y;
        m->pose[i].r = to.r;
        m->die[i].vx = m->die[i].vy = 0;
        /* Mostly vertical, leaning a different way for each die. */
        float lean = 2.4f * i, x = 0.35f * cosf(lean), z = 0.35f * sinf(lean);
        float k = IDLE_SPIN / sqrtf(x * x + 1 + z * z);
        m->die[i].spin[0] = x * k;
        m->die[i].spin[1] = k;
        m->die[i].spin[2] = z * k;
    }
}

float motion_impact(motion_t *m)
{
    float hardest = m->impact;
    m->impact = 0;
    return hardest;
}
