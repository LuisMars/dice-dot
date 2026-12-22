/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Feeds rattle into the audio stream. A knock is heard after what is queued in
 * the stream's ring plus the 30 ms the codec's DMA holds (kdrv_es8311.c), so
 * the ring is kept short. */
#include "sound.h"

#include "esp_random.h"
#include "esp_timer.h"

#include "dice.h"
#include "rattle.h"

#define PER_MS      (RATTLE_RATE_HZ / 1000)
#define AHEAD       (27 * PER_MS)
/* The stream's job may first settle a freshly opened codec for 32 ms; what is
 * written meanwhile would stay queued for good. */
#define HOLD_US     35000
#define BLOCK       (10 * PER_MS)
#define SKIP_MAX    (300 * PER_MS)   /* longer than any sound */
#define RETRY_MS    500U             /* after a refused or lost stream */

_Static_assert(RATTLE_RATE_HZ == KODE_SYS_AUDIO_RATE_HZ, "rattle is synthesised at the codec's rate");

/* OPENING and CLOSING wait for their one answer. */
static enum { SOUND_OFF, SOUND_OPENING, SOUND_ON, SOUND_CLOSING } l_state;
static rattle_t     l_rattle;
static int16_t      l_block[BLOCK];  /* too big for the stack */
static int          l_pos, l_len;    /* of l_block, still to be written */
static int          l_queued;        /* frames ahead of the speaker, by the clock */
static int64_t      l_clock;         /* frames since boot, at the last pump */
static int64_t      l_hold_us;       /* no writes before this */
static bool         l_started;       /* the stream has had its first block */
static int64_t      l_gap;           /* the longest between two pumps of an open stream, frames */
static uint32_t     l_retry_ms;
static uint32_t     l_last_ms;       /* the last knock */
static uint32_t     l_next_ms;       /* the next light knock */
static knock_gate_t l_gate;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* 0..1 */
static float chance(void)
{
    return (esp_random() >> 8) * (1.0f / 16777216.0f);
}

void sound_init(uint32_t seed)
{
    rattle_init(&l_rattle, seed);
}

/* Knocks sound only on an open stream: none wait to be heard late. */
void sound_hit(const sound_in_t *in, float strength)
{
    /* An easy shake gives a few knocks, a hard one as many as the dice can make. */
    float const rate = knock_rate(in->dice) * (0.15f + 0.85f * in->energy);
    uint32_t const now = now_ms();

    if (l_state != SOUND_ON || !in->rolling || in->parked || now - l_last_ms < (uint32_t)(600.0f / rate)
        || !knock_allow(&l_gate, in->dice, now)) {
        return;
    }
    rattle_knock(&l_rattle, strength, in->energy, in->sides);
    l_last_ms = now;
    l_next_ms = now + (uint32_t)(1000.0f / rate * (0.6f + 0.8f * chance()));
}

void sound_land(uint8_t dice)
{
    rattle_land(&l_rattle, dice);
}

static void feed(QActive *me)
{
    while (l_queued < AHEAD) {
        if (l_pos == l_len) {
            /* Between knocks nothing is written: the job plays silence by
             * itself, and anything that had piled up in the ring drains. The
             * first block goes anyway, to unmute the codec ahead of a knock. */
            if (l_started && rattle_silent(&l_rattle)) {
                return;
            }
            l_len = AHEAD - l_queued < BLOCK ? AHEAD - l_queued : BLOCK;
            l_pos = 0;
            rattle_render(&l_rattle, l_block, l_len);
        }
        size_t taken = 0;
        kode_status_t rc = kode_sys_audio_stream_write(me, l_block + l_pos, (size_t)(l_len - l_pos),
                                                       KODE_SYS_AUDIO_CHANNELS_MONO, &taken);
        l_pos += (int)taken;
        l_queued += (int)taken;
        l_started |= taken > 0;
        if (rc == KODE_TIMEOUT) {
            return;                  /* the ring is full: the rest goes next time */
        }
        if (rc != KODE_OK) {         /* no longer ours: AO_Audio ended it */
            l_state = SOUND_OFF;
            l_retry_ms = now_ms() + RETRY_MS;
            return;
        }
    }
}

void sound_pump(QActive *me, const sound_in_t *in)
{
    int64_t const clock = esp_timer_get_time() * PER_MS / 1000;
    int64_t const gone = clock - l_clock;
    uint32_t const now = now_ms();

    l_clock = clock;
    if (l_state == SOUND_ON && in->rolling && gone > l_gap) {
        l_gap = gone;
    }
    l_queued = gone < l_queued ? l_queued - (int)gone : 0;

    /* Light knocks where the collisions leave quiet, so that even one die
     * rattles. Refused by the gate, it asks again at the next pump. */
    if (in->rolling && (int32_t)(now - l_next_ms) >= 0) {
        sound_hit(in, 0.05f + 0.2f * chance());
    }

    bool const wanted = !in->parked && (in->rolling || !rattle_silent(&l_rattle) || l_pos < l_len);

    if (l_state == SOUND_OFF && wanted && (int32_t)(now - l_retry_ms) >= 0) {
        if (kode_sys_audio_stream_open(me) == KODE_OK) {
            l_state = SOUND_OPENING;
        } else {
            l_retry_ms = now + RETRY_MS;
        }
    } else if (l_state == SOUND_ON && wanted) {
        if (esp_timer_get_time() >= l_hold_us) {
            feed(me);
        }
    } else if (l_state == SOUND_ON && kode_sys_audio_stream_close(me) == KODE_OK) {
        l_state = SOUND_CLOSING;     /* what is queued is still heard */
    }

    if (l_state != SOUND_ON || esp_timer_get_time() < l_hold_us) {
        /* Sound that cannot be heard now passes by, rather than come late. */
        l_pos = l_len = 0;
        for (int64_t left = gone < SKIP_MAX ? gone : SKIP_MAX; left > 0 && !rattle_silent(&l_rattle);
             left -= BLOCK) {
            rattle_render(&l_rattle, l_block, left < BLOCK ? (int)left : BLOCK);
        }
    }
}

uint32_t sound_gap_ms(void)
{
    uint32_t const ms = (uint32_t)(l_gap / PER_MS);

    l_gap = 0;
    return ms;
}

void sound_opened(kode_status_t rc)
{
    if (rc == KODE_OK) {
        l_state = SOUND_ON;
        l_queued = 0;
        l_started = false;
        l_hold_us = esp_timer_get_time() + HOLD_US;
    } else {
        l_state = SOUND_OFF;
        l_retry_ms = now_ms() + RETRY_MS;
    }
}

/* A refused close means there is no stream of ours left either way. */
void sound_closed(void)
{
    l_state = SOUND_OFF;
}
