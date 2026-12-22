/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdint.h>
#include "dice.h"

typedef struct { float w, x, y, z; } quat_t;
typedef struct { float x, y, r; quat_t q; } die_pose_t;   /* centre and circumradius in px; z points at the viewer */

void   die3d_init(void);                                  /* builds the six meshes once */
quat_t die3d_rest(uint8_t type, uint8_t value);           /* value's face flat to the viewer, label upright */
uint8_t die3d_front(uint8_t type, quat_t q);              /* value of the face with the largest z normal */
void   die3d_draw(uint16_t *fb, int w, int h, uint8_t type, const die_pose_t *p); /* RGB565, clipped to fb */
void die3d_colour(uint8_t type, uint8_t rgb[3]);                                  /* body colour */
void die3d_table(uint16_t *fb, int w, int h);                                     /* the empty tray */
void die3d_shadow(uint16_t *fb, int w, int h, uint8_t type, const die_pose_t *p); /* before all dice */
