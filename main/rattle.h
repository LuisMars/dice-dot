/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Dice knocks synthesised live: mono 16-bit at RATTLE_RATE_HZ. Not thread safe. */
#define RATTLE_RATE_HZ 48000
#define RATTLE_VOICES  8

typedef struct {
    float x, y;     /* damped phasor; y is the output */
    float c, s;     /* rotation per sample */
    float dc, ds;   /* change of the rotation while the pitch glides down */
    float d;        /* decay per sample */
} rattle_tone_t;

typedef struct {
    rattle_tone_t tone[3];
    int32_t age, len;           /* samples; age < 0 = not started yet, len 0 = free */
    int32_t noise_len;
    float noise, noise_a;       /* level and low-pass coefficient of the attack */
    float lp, slow;             /* attack filter state */
    float env;                  /* rough level now, to find the quietest voice */
    float last;                 /* last sample, to hide a replacement */
} rattle_voice_t;

typedef struct {
    rattle_voice_t voice[RATTLE_VOICES];
    float tail;                 /* dies away from where replaced voices stopped */
    uint32_t rng;
} rattle_t;

void rattle_init(rattle_t *r, uint32_t seed);
/* strength: how hard this hit was; energy: how hard the device is being shaken (0..1). */
void rattle_knock(rattle_t *r, float strength, float energy, uint8_t sides);
void rattle_land(rattle_t *r, uint8_t dice);                    /* a die rocking to a stop, about 250 ms */
void rattle_render(rattle_t *r, int16_t *out, int frames);      /* mixes and advances; any length */
bool rattle_silent(const rattle_t *r);                          /* nothing left to hear */
