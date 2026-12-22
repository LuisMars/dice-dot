/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define DICE_MAX 10
typedef struct { uint8_t type; uint8_t count; } dice_sel_t;  /* type: index into DICE_SIDES */
extern const uint8_t DICE_SIDES[6];                          /* 4 6 8 10 12 20 */
void     dice_sel_init(dice_sel_t *s);                       /* 1 d6 */
void     dice_count_step(dice_sel_t *s, int d);              /* clamps to 1..DICE_MAX */
void     dice_type_step(dice_sel_t *s, int d);               /* wraps round */
uint8_t  dice_roll_one(uint8_t sides, uint32_t (*rnd)(void)); /* 1..sides, rejection sampled */

#define SHAKE_DEV_MG    500   /* movement in any direction, gravity removed; tune on the device */
#define SHAKE_PEAKS     3
#define SHAKE_GAP_MS    60    /* peaks closer than this are one knock ringing */
#define SHAKE_WINDOW_MS 800   /* three pushes of a relaxed 1.3 Hz shake */
#define SHAKE_QUIET_MS  300
typedef struct { float g[3], push[3]; bool level; bool above; bool armed; bool spent; uint8_t peaks; uint32_t first_ms; uint32_t last_ms; } shake_t;
void shake_init(shake_t *s);                                 /* armed */
bool shake_feed(shake_t *s, const int32_t a_mg[3], uint32_t now_ms);
bool shake_active(const shake_t *s);                         /* true from the roll until SHAKE_QUIET_MS of quiet */
/* What is moving now starts no roll: shake_active stays false until it has paused. */
void shake_spend(shake_t *s, uint32_t now_ms);

/* How hard the device is shaken, 0 at the shake threshold to 1 at about 4 g,
 * following `energy` fast up and slow down. Call after shake_feed, once a sample. */
float shake_energy(const shake_t *s, float energy, const int32_t a_mg[3]);

/* How far the tension has built `ms` into a roll: 0..1, full after BUILD_FULL_MS. */
#define BUILD_FULL_MS   4000
float roll_build(uint32_t ms);

/* The fastest the dice may knock, a second. */
uint32_t knock_rate(uint8_t dice);
typedef struct { uint32_t last_ms, due_ms; } knock_gate_t;   /* zero to start */
/* May a knock sound now? Holds knocks apart, and to knock_rate over time. */
bool knock_allow(knock_gate_t *g, uint8_t dice, uint32_t now_ms);

/* A short press of the red button, which locks and unlocks. */
#define LOCK_HOLD_MS 600     /* held this long it is KodeOS's */
typedef struct {             /* zero to start */
    uint8_t held;            /* the other buttons down, a bit each, by their events */
    bool down, spoilt;
    uint32_t t_ms;
} red_t;
/* Feed every button edge, in order. `spoil`: a press of red at this one cannot
 * count. True on the release of red if it was short and alone. */
bool red_short(red_t *r, uint8_t id, bool is_red, bool pressed, uint32_t t_ms, bool spoil);
