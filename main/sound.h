/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "kode_sys.h"

/* The dice's live sound through the SDK's audio stream. Call it all from the
 * one Active Object that owns the stream. */
typedef struct {
    bool rolling;           /* shaken or held: keep the stream up and rattle */
    bool parked;            /* the screen sleeps: close the stream */
    float energy;           /* 0..1 */
    uint8_t dice, sides;
} sound_in_t;

void sound_init(uint32_t seed);
/* Open, feed or close the stream; at least every 20 ms while there is sound. */
void sound_pump(QActive *me, const sound_in_t *in);
void sound_hit(const sound_in_t *in, float strength);   /* a collision */
void sound_land(uint8_t dice);                          /* the dice come to rest */
void sound_opened(kode_status_t rc);                    /* the open's answer */
void sound_closed(void);                                /* the close's answer */
/* The longest the open stream went without a pump since the last call. */
uint32_t sound_gap_ms(void);
