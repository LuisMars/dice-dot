/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "motion.h"

/* Which parts of the MOTION_W x MOTION_H canvas a frame changes. */
typedef struct { int16_t x0, y0, x1, y1; } box_t;   /* x1, y1 not included; empty: x1 <= x0 */

typedef struct {
    int n;
    box_t box[DICE_MAX];        /* apart from each other */
    uint16_t dice[DICE_MAX];    /* the dice in each box, a bit each */
} redraw_t;

/* last: where each die and its shadow were drawn; zero to start, kept up to date.
 * full: the whole canvas, whatever moved. */
void redraw_plan(redraw_t *plan, box_t last[DICE_MAX], const die_pose_t *pose, int count, bool full);

/* Draw rows b0 to b1 of the plan: the tray (NULL: black), shadows, dice. Writes
 * only the plan's boxes in those rows. between, if not NULL, is called after
 * each die. */
void redraw_band(const redraw_t *plan, uint16_t *fb, const uint16_t *tray, uint8_t type,
                 const die_pose_t *pose, int b0, int b1, void (*between)(void *), void *arg);
