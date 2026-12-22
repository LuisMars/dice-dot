/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The app's Active Object: screen, input, shaking, sound, haptics and the LED. */
#include "dice_ao.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "kode_sys.h"
#include "kscreen.h"
#include "kui.h"
#include "kui_glyphs.h"
#include "kui_tokens.h"

#include "dice.h"
#include "motion.h"
#include "redraw.h"
#include "sound.h"

#define TAG "dice"

#define IMU_PERIOD_MS    20U
#define IMU_SILENT_MS    500U  /* a shake with no sample for this long is over */
#define IMU_ERRORS_MAX   5U    /* failed reads in a row before the IMU counts as missing */
#define FRAME_MS         33U
#define FRAME_GAP_MS     12U   /* least wait after a slow frame: kscreen's tick (10 ms) gets in */
#define HOLD_MIN_MS      300U  /* the least a button roll tumbles */
#define PUSH_PERIOD_MS   150U  /* a held roll is pushed this often ... */
#define PUSH_HELD_G      1.0f  /* ... this hard, in a random direction */
#define ENERGY_HELD      0.5f  /* the least energy of a held roll */
#define ENERGY_MOVING    0.05f /* above this the device is still being shaken */

#define SCREEN_W         410
#define SCREEN_H         502
/* Touch targets are at least 7 mm on this 315 ppi glass, about 88 px. */
#define ROUND_SIZE       88
#define ROUND_X          84    /* from either side of the glass */
#define TITLE_Y          44    /* centres of the title row and the bottom row */
#define BOTTOM_Y         434
#define LOCK_PRESSED     0xE59B00U /* a darker Bold Yellow */
#define TIP_Y            481   /* the small line under the total */
#define CANVAS_TOP       80
#define GLASS_RADIUS     114

#define IDLE_FRAME_MS    50U    /* the slow turn while waiting */
#define IDLE_FOR_MS      60000U /* without input; then the device may rest */
#define WORKER_WAIT_MS   200U   /* a whole frame is 53 ms on one core */
#define WORKER_POLL_MS   5U     /* between sound top-ups while waiting for it */
#ifndef REDRAW_ALL
#define REDRAW_ALL       0      /* 1: every frame draws the whole canvas, to compare */
#endif
/* die3d_draw takes 3.7 KB. The AO can reach it from an LVGL touch callback;
 * the drawing task only from its own loop, and 8 KB does for it. */
#define STACK_BYTES      12288U
#define STACK_LOG_ROLLS  3U     /* then their high-water marks are logged, once */

/* A knock and a tick per hit, stronger for harder hits. Dice pressed on a wall
 * report about 150 to 450 px/s every frame, so those count for nothing. */
#define HIT_MIN_PXS      500.0f
#define HIT_FULL_PXS     2000.0f /* and above: the strongest */
/* Even a gentle shake throws the dice hard, so the shake's energy sets how much
 * of a hit's speed is heard: this share at none, all of it at full. */
#define HIT_SOFT_SHARE   0.3f
/* At full gain the motor alone reads 0.5 g, as much as a shake: the IMU is not
 * listened to while it runs and rings out. */
#define BUZZ_TAIL_MS     25U

/* Vibration grows with how hard the dice hit and with how long the roll lasts.
 */
#define TICK_GAIN_MIN    20
#define TICK_GAIN_HIT    20      /* more for the hardest hit */
#define TICK_GAIN_BUILD  40      /* more once the tension is full */
#define TICK_GAIN_LOCK   60
#define PULSE_SLOW_MS    600.0f  /* a pulse without a hit, early in a roll ... */
#define PULSE_FAST_MS    110.0f  /* ... and at full tension */
#define THUMP_GAIN_MIN   50
#define THUMP_GAIN_BUILD 30
#define THUMP_MS_MIN     60
#define THUMP_MS_BUILD   60
/* At most 256 samples at 12 kHz (21 ms) go to the chip whole at GO, so no
 * later feed can find its FIFO dry. */
#define TICK_MS          20U
#define TICK_GAP_MS      110U    /* over half of it without the motor, to feel the hand */

/* The LED: levels out of 255 of the colour. */
#define LED_MS           1000U /* the flash for a best or worst roll */

/* The IMU axis along the screen's x (right) and y (down), and its sign, so
 * that the dice move the way the device is shaken. Check on the device. */
#define PUSH_X_AXIS      0
#define PUSH_X_SIGN      1.0f
#define PUSH_Y_AXIS      1
#define PUSH_Y_SIGN      (-1.0f)

enum DiceSignals {
    DICE_SCREEN_SIG = MAX_SIG, /* kscreen's render pass */
    DICE_IMU_SIG,              /* next IMU request, and sound top-up */
    DICE_FRAME_SIG             /* next animation frame, only while dice move */
};

typedef enum { ROLL_REST, ROLL_SHAKE, ROLL_BUTTON, ROLL_SETTLE } roll_t;

/* The result on show; NONE before a roll, during one and after a change. */
typedef enum { RESULT_NONE, RESULT_PLAIN, RESULT_BEST, RESULT_WORST } result_t;

/* What both cores draw from: the AO writes it only while the worker is idle. */
typedef struct {
    uint16_t  *fb;
    uint8_t    type;
    die_pose_t pose[DICE_MAX];
    redraw_t   plan;
} scene_t;

typedef struct {
    QActive        super;
    kscreen_t      screen;
    QTimeEvt       imu;
    QTimeEvt       frame;

    kscreen_pic_t *pic;      /* the canvas pixels, in PSRAM; NULL: no dice drawn */
    lv_obj_t      *canvas;
    lv_obj_t      *title;
    lv_obj_t      *total;
    lv_obj_t      *hint;
    lv_obj_t      *minus;    /* the signs, dimmed at the limits */
    lv_obj_t      *plus;
    lv_obj_t      *prev;     /* the chevrons' touch areas */
    lv_obj_t      *next;
    lv_obj_t      *tip;      /* what the red button does */
    lv_obj_t      *padlock;  /* in the + circle while locked */
    lv_obj_t      *ring;     /* round the glass, for the best and worst roll */

    TaskHandle_t   worker;      /* draws the top half; NULL: the AO draws it all */
    bool           worker_busy; /* told to draw, and not yet heard from */
    bool           redraw_full; /* the next frame draws the whole canvas */
    box_t          drawn[DICE_MAX]; /* where each die is on it */
    uint32_t       rolls;       /* finished since the start */

    dice_sel_t     sel;
    roll_t         roll;
    uint8_t        values[DICE_MAX];
    uint32_t       roll_ms;  /* when the roll began */
    uint32_t       began_ms; /* the same, but kept when the button takes over a shake */
    uint32_t       buzz_end; /* until then the motor may be felt */
    float          build;    /* the tension, 0..1; the landing uses what it reached */
    result_t       result;
    uint32_t       result_ms;
    uint32_t       input_ms; /* the last button or touch */
    uint32_t       tick_ms;  /* the last vibration tick */
    uint32_t       led;      /* 0xRRGGBB, as last sent */

    shake_t        shake;
    bool           imu_pending;
    bool           imu_absent;
    uint8_t        imu_errors; /* KODE_IO_ERROR answers in a row */
    uint32_t       sample_ms;  /* the last good IMU sample */

    float          energy;     /* of the shake, 0..1 */
    bool           by_touch;   /* a finger on the dice holds the roll, not the blue button */
    bool           blue_up;    /* whichever it is has been let go */
    uint32_t       push_ms;    /* its last random push */
    red_t          red;
    bool           locked;     /* nothing changes the result */

    int64_t        frame_us;   /* the previous frame, or the start of the roll */
    uint32_t       frames;
    uint32_t       draw_sum_us, draw_max_us, gap_sum_us, gap_max_us;
} DiceAO;

/* Room for the touch samples that queue behind a slow frame. */
static QEvtPtr     l_queue[2U * KQP_AO_QUEUE_LEN];
static StackType_t l_stack[STACK_BYTES / sizeof(StackType_t)];
static DiceAO      l_ao;
static motion_t    l_motion; /* too big for the stack */

static scene_t           l_scene;
static uint16_t         *l_tray;  /* the empty tray, in PSRAM; NULL: black */
static SemaphoreHandle_t l_drawn; /* the worker's half is done */
static StaticSemaphore_t l_drawn_buf;

static QState DiceAO_initial(DiceAO * const me, void const * const par);
static QState DiceAO_waiting(DiceAO * const me, QEvt const * const e);
static QState DiceAO_drawing(DiceAO * const me, QEvt const * const e);

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ---- Drawing, on two cores ------------------------------------------------ */

static void sound_update(DiceAO * const me);

/* Rows y0 to y1 of what the frame changes. Both cores run this at once on
 * different rows; it writes nothing but those rows. */
static void band_draw(int y0, int y1, void (*between)(void *), void *arg)
{
    redraw_band(&l_scene.plan, l_scene.fb, l_tray, l_scene.type, l_scene.pose, y0, y1, between, arg);
}

/* Between the AO's dice: a long draw must not starve the stream. */
static void draw_between(void *arg)
{
    sound_update(arg);
}

/* The other core's task: the top half each time it is told to. No LVGL, no kode_sys. */
static void draw_worker(void *arg)
{
    (void)arg;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        band_draw(0, MOTION_H / 2, NULL, NULL);
        (void)xSemaphoreGive(l_drawn);
    }
}

/* Call from the AO's own task, after it has done float arithmetic. */
static void draw_init(DiceAO * const me)
{
    l_tray = heap_caps_malloc(MOTION_W * MOTION_H * sizeof *l_tray, MALLOC_CAP_SPIRAM);
    if (l_tray != NULL) {
        die3d_table(l_tray, MOTION_W, MOTION_H);
    }
    l_drawn = xSemaphoreCreateBinaryStatic(&l_drawn_buf);

    /* The AO's task is created unpinned, but ESP-IDF pins a task to its core
     * at its first use of the FPU (die3d_init), so the other core stays the
     * other one. */
    BaseType_t const core = xPortGetCoreID();

    if (xTaskCreatePinnedToCore(draw_worker, "dice_draw", KQP_AO_STACK_BYTES, NULL,
                                uxTaskPriorityGet(NULL), &me->worker, 1 - core) != pdPASS) {
        me->worker = NULL;
        KLOG_E(TAG, "no drawing task; one core draws it all");
        return;
    }
    KLOG_N(TAG, "drawing on cores %d (pinned %d) and %d",
           (int)core, (int)xTaskGetCoreID(NULL), (int)(1 - core));
}

static void buzz(DiceAO * const me, uint16_t ms, uint8_t gain)
{
    if (kode_sys_haptic_play_buzz(ms, gain) == KODE_OK) {
        me->buzz_end = now_ms() + ms + BUZZ_TAIL_MS;
    }
}

/* ---- What is on the glass ------------------------------------------------ */

/* Invalidate what the plan drew, and no more. */
static void dice_invalidate(DiceAO * const me)
{
    lv_area_t at;

    lv_obj_get_coords(me->canvas, &at);
    for (int i = 0; i < l_scene.plan.n; i++) {
        box_t const b = l_scene.plan.box[i];
        lv_area_t const area = { at.x1 + b.x0, at.y1 + b.y0, at.x1 + b.x1 - 1, at.y1 + b.y1 - 1 };

        if ((b.x1 - b.x0 == MOTION_W) && (b.y1 - b.y0 == MOTION_H)) {
            lv_obj_invalidate(me->canvas); /* also right before the first layout */
        } else {
            lv_obj_invalidate_area(me->canvas, &area);
        }
    }
}

static void dice_draw(DiceAO * const me)
{
    if ((me->canvas == NULL) || me->screen.parked) {
        return; /* parked: DISPLAY_REPAINT_SIG draws what was missed */
    }
    if (me->worker_busy) { /* it overran the last wait and still has its rows */
        if (xSemaphoreTake(l_drawn, 0) != pdTRUE) {
            return; /* the IMU tick tries again */
        }
        me->worker_busy = false;
    }
    l_scene.fb = (uint16_t *)me->pic->buf.data; /* kscreen's rows have no padding */
    l_scene.type = l_motion.type;
    memcpy(l_scene.pose, l_motion.pose, sizeof l_scene.pose);
    redraw_plan(&l_scene.plan, me->drawn, l_scene.pose, l_motion.count, me->redraw_full || REDRAW_ALL);
    me->redraw_full = false;

    if (me->worker == NULL) {
        band_draw(0, MOTION_H, draw_between, me);
    } else {
        me->worker_busy = true;
        (void)xTaskNotifyGive(me->worker);
        band_draw(MOTION_H / 2, MOTION_H, draw_between, me);

        uint32_t waited = 0U;

        while (xSemaphoreTake(l_drawn, pdMS_TO_TICKS(WORKER_POLL_MS)) != pdTRUE) {
            waited += WORKER_POLL_MS;
            if (waited >= WORKER_WAIT_MS) {
                KLOG_W(TAG, "the drawing task is late; frame dropped");
                me->redraw_full = true; /* nothing of this one was shown */
                return;
            }
            sound_update(me);
        }
        me->worker_busy = false;
    }
    dice_invalidate(me);
}

/* Before a roll or after a change, with someone about: the dice turn and the LED breathes. */
static bool waiting(DiceAO const * const me)
{
    return (me->roll == ROLL_REST) && (me->result == RESULT_NONE) && !me->screen.parked
           && (now_ms() - me->input_ms < IDLE_FOR_MS);
}

static void hint_show(DiceAO * const me)
{
    char const *text = "";

    if ((me->roll == ROLL_REST) && (me->result == RESULT_NONE)) {
        text = me->imu_absent ? "Tap or\npress #028AC2 blue#" : "Shake, tap\nor press #028AC2 blue#";
    }
    lv_label_set_text(me->hint, text);

    char const *tip = "";

    if ((me->roll == ROLL_REST) && (me->result != RESULT_NONE)) {
        tip = me->locked ? "#C9303D Red# to unlock" : "#C9303D Red# to lock";
    }
    lv_label_set_text(me->tip, tip);
}

static void result_clear(DiceAO * const me)
{
    me->result = RESULT_NONE;
    lv_label_set_text(me->total, "");
    lv_obj_set_hidden(me->ring, true);
}

/* At its limit a + or - is dimmed and no longer lights up when pressed. */
static void step_enable(lv_obj_t * sign, bool on)
{
    lv_obj_set_style_opa_layered(sign, on ? LV_OPA_COVER : KUI_OPA_MUTED, 0); /* as one, or the strokes show where they cross */
    lv_obj_set_style_bg_color(lv_obj_get_parent(sign), on ? KUI_COLOR_REST : KUI_COLOR_OFF, LV_STATE_PRESSED);
}

/* The chosen dice, showing their highest value and turning; no total. */
static void dice_show(DiceAO * const me)
{
    uint8_t const sides = DICE_SIDES[me->sel.type];

    memset(me->values, sides, sizeof me->values);
    motion_reset(&l_motion, me->sel.type, me->sel.count, me->values);
    motion_idle(&l_motion);
    me->redraw_full = true;
    lv_label_set_text_fmt(me->title, "%u d%u", me->sel.count, sides);
    step_enable(me->minus, me->sel.count > 1);
    step_enable(me->plus, me->sel.count < DICE_MAX);
    result_clear(me);
    hint_show(me);
    dice_draw(me);
}

static void select_step(DiceAO * const me, int count, int type)
{
    if ((me->roll != ROLL_REST) || me->locked) {
        return;
    }
    dice_count_step(&me->sel, count);
    dice_type_step(&me->sel, type);
    dice_show(me);
}

static void prev_cb(lv_event_t * e) { select_step(lv_event_get_user_data(e), 0, -1); }
static void next_cb(lv_event_t * e) { select_step(lv_event_get_user_data(e), 0, 1); }
static void minus_cb(lv_event_t * e) { select_step(lv_event_get_user_data(e), -1, 0); }
static void lock_set(DiceAO * const me, bool locked);

/* The + circle is the padlock while locked. */
static void plus_cb(lv_event_t * e)
{
    DiceAO * const me = lv_event_get_user_data(e);

    if (me->locked) {
        lock_set(me, false);
        lv_indev_wait_release(lv_indev_active()); /* holding on must not add dice */
    } else {
        select_step(me, 1, 0);
    }
}

/* Put the middle of obj at x, y on the glass. */
static void place(lv_obj_t * obj, int32_t x, int32_t y)
{
    lv_obj_align(obj, LV_ALIGN_CENTER, x - SCREEN_W / 2, y - SCREEN_H / 2);
}

static lv_obj_t * label_new(lv_obj_t * parent, const lv_font_t * font)
{
    lv_obj_t * const label = lv_label_create(parent);

    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, KUI_COLOR_TEXT_ON_BG, 0);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    return label;
}

static void hold_press(DiceAO * const me, bool by_touch);

/* Touching the dice rolls them until the finger lifts. */
static void dice_cb(lv_event_t * e)
{
    DiceAO * const me = lv_event_get_user_data(e);

    if (!me->locked) {
        hold_press(me, true);
    }
}

/* A chevron beside the title, in a touch area larger than itself. */
static lv_obj_t * chevron_new(DiceAO * const me, int32_t x, const lv_image_dsc_t * glyph, lv_event_cb_t cb)
{
    lv_obj_t * const area = lv_obj_create(lv_screen_active());

    lv_obj_remove_style_all(area);
    lv_obj_set_size(area, 72, 72);
    lv_obj_set_ext_click_area(area, 10);
    lv_obj_set_style_radius(area, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(area, KUI_COLOR_OFF, 0);
    lv_obj_set_style_bg_opa(area, LV_OPA_COVER, LV_STATE_PRESSED);
    place(area, x, TITLE_Y);
    lv_obj_add_event_cb(area, cb, LV_EVENT_CLICKED, me);

    lv_obj_t * const image = lv_image_create(area);

    lv_image_set_src(image, glyph);
    lv_obj_set_style_image_recolor(image, KUI_COLOR_TEXT_MUTED, 0);
    lv_obj_set_style_image_recolor_opa(image, LV_OPA_COVER, 0);
    lv_obj_center(image);
    return area;
}

/* One stroke of a + or -, centred in its parent. */
static void stroke_new(lv_obj_t * parent, int32_t w, int32_t h)
{
    lv_obj_t * const bar = lv_obj_create(parent);

    lv_obj_remove_style_all(bar);
    lv_obj_set_size(bar, w, h);
    lv_obj_set_style_radius(bar, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(bar, KUI_COLOR_TEXT_ON_BG, 0);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
    lv_obj_set_clickable(bar, false);
    lv_obj_center(bar);
}

/* A round button in the bottom row; returns its sign. */
static lv_obj_t * round_new(DiceAO * const me, int32_t x, bool plus, lv_event_cb_t cb)
{
    lv_obj_t * const button = lv_button_create(lv_screen_active());

    lv_obj_remove_style_all(button);
    lv_obj_set_size(button, ROUND_SIZE, ROUND_SIZE);
    lv_obj_set_ext_click_area(button, 8);
    lv_obj_set_style_radius(button, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(button, KUI_COLOR_OFF, 0);
    lv_obj_set_style_bg_color(button, KUI_COLOR_REST, LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(button, LV_OPA_COVER, 0);
    place(button, x, BOTTOM_Y);
    /* A tap is one step; holding repeats. */
    lv_obj_add_event_cb(button, cb, LV_EVENT_SHORT_CLICKED, me);
    lv_obj_add_event_cb(button, cb, LV_EVENT_LONG_PRESSED, me);
    lv_obj_add_event_cb(button, cb, LV_EVENT_LONG_PRESSED_REPEAT, me);

    lv_obj_t * const sign = lv_obj_create(button);

    lv_obj_remove_style_all(sign);
    lv_obj_set_size(sign, 34, 34);
    lv_obj_set_clickable(sign, false);
    lv_obj_center(sign);
    stroke_new(sign, 34, 6);
    if (plus) {
        stroke_new(sign, 6, 34);
    }
    return sign;
}

/* 410x502 with 114 px corners: title row at 44, dice 80..380, bottom row at 434. */
static void ui_build(DiceAO * const me)
{
    lv_obj_t * const scr = lv_screen_active();

    lv_obj_set_style_bg_color(scr, KUI_COLOR_BG, 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    me->title = label_new(scr, &kui_font_heading);
    place(me->title, SCREEN_W / 2, TITLE_Y);

    me->pic = kscreen_pic_create(MOTION_W, MOTION_H);
    if (me->pic != NULL) {
        me->canvas = lv_canvas_create(scr);
    }
    if (me->canvas != NULL) {
        lv_canvas_set_draw_buf(me->canvas, &me->pic->buf);
        lv_obj_align(me->canvas, LV_ALIGN_TOP_MID, 0, CANVAS_TOP);
        lv_obj_set_clickable(me->canvas, true);
        lv_obj_add_event_cb(me->canvas, dice_cb, LV_EVENT_PRESSED, me);
    } else {
        KLOG_E(TAG, "no canvas; rolling shows the total only");
    }

    me->prev = chevron_new(me, 100, &kui_glyph_chev_l_30, prev_cb);
    me->next = chevron_new(me, SCREEN_W - 100, &kui_glyph_chev_r_30, next_cb);
    me->minus = round_new(me, ROUND_X, false, minus_cb);
    me->plus = round_new(me, SCREEN_W - ROUND_X, true, plus_cb);
    me->padlock = lv_image_create(lv_obj_get_parent(me->plus));
    lv_image_set_src(me->padlock, &kui_glyph_lock_30);
    lv_obj_set_style_image_recolor(me->padlock, KUI_COLOR_ON_ACCENT, 0);
    lv_obj_set_style_image_recolor_opa(me->padlock, LV_OPA_COVER, 0);
    lv_obj_center(me->padlock);
    lv_obj_set_hidden(me->padlock, true);
    me->total = label_new(scr, &kui_font_title_60);
    place(me->total, SCREEN_W / 2, BOTTOM_Y);
    me->hint = label_new(scr, &kui_font_caption);
    lv_label_set_recolor(me->hint, true);
    place(me->hint, SCREEN_W / 2, BOTTOM_Y);
    me->tip = label_new(scr, &kui_font_caption);
    lv_label_set_recolor(me->tip, true);
    place(me->tip, SCREEN_W / 2, TIP_Y);

    me->ring = lv_obj_create(scr);
    lv_obj_remove_style_all(me->ring);
    lv_obj_set_size(me->ring, SCREEN_W, SCREEN_H);
    lv_obj_set_style_radius(me->ring, GLASS_RADIUS, 0);
    lv_obj_set_style_border_width(me->ring, 6, 0);
    lv_obj_set_clickable(me->ring, false);

    die3d_init();
    if (me->canvas != NULL) {
        draw_init(me);
    }
    me->input_ms = now_ms();
    dice_show(me);
}

/* ---- The LED -------------------------------------------------------------- */

/* Off, but for a short green or red flash on the best or worst possible roll. */
static void led_update(DiceAO * const me)
{
    uint32_t led = 0U;

    if (!me->screen.parked && (me->roll == ROLL_REST) && (now_ms() - me->result_ms < LED_MS)) {
        led = me->result == RESULT_BEST ? KUI_PALETTE_OK_GREEN
              : me->result == RESULT_WORST ? KUI_PALETTE_DANGER_RED : 0U;
    }
    if ((led != me->led) && (kode_sys_led_set_rgb((uint8_t)(led >> 16), (uint8_t)(led >> 8), (uint8_t)led) == KODE_OK)) {
        me->led = led; /* a refused value goes again next time */
    }
}

/* ---- Sound ---------------------------------------------------------------- */

static bool rolling(DiceAO const * const me)
{
    return (me->roll == ROLL_SHAKE) || (me->roll == ROLL_BUTTON);
}

/* The shake's energy, or a held roll's if that is higher. */
static float roll_energy(DiceAO const * const me)
{
    return (me->roll == ROLL_BUTTON) && (me->energy < ENERGY_HELD) ? ENERGY_HELD : me->energy;
}

static sound_in_t sound_in(DiceAO const * const me)
{
    return (sound_in_t){ .rolling = rolling(me), .parked = me->screen.parked,
                         .energy = roll_energy(me), .dice = me->sel.count,
                         .sides = DICE_SIDES[me->sel.type] };
}

static void sound_update(DiceAO * const me)
{
    sound_in_t const in = sound_in(me);

    sound_pump(&me->super, &in);
}

/* ---- Lock ----------------------------------------------------------------- */

/* A shake going on now starts no roll until it has paused. */
static void shake_drop(DiceAO * const me)
{
    if (shake_active(&me->shake) || (me->energy > ENERGY_MOVING)) {
        shake_spend(&me->shake, now_ms());
    }
}

static void lock_set(DiceAO * const me, bool locked)
{
    lv_obj_t * const button = lv_obj_get_parent(me->plus);

    if (!locked) {
        shake_drop(me);
    }
    me->locked = locked;
    lv_obj_set_hidden(me->prev, locked);
    lv_obj_set_hidden(me->next, locked);
    lv_obj_set_hidden(lv_obj_get_parent(me->minus), locked);
    lv_obj_set_hidden(me->plus, locked);
    lv_obj_set_hidden(me->padlock, !locked);
    lv_obj_set_style_bg_color(button, locked ? lv_color_hex(KUI_PALETTE_BOLD_YELLOW) : KUI_COLOR_OFF, 0);
    if (locked) {
        lv_obj_set_style_bg_color(button, lv_color_hex(LOCK_PRESSED), LV_STATE_PRESSED);
    } else {
        step_enable(me->plus, me->sel.count < DICE_MAX);
    }
    hint_show(me);
    buzz(me, TICK_MS, TICK_GAIN_LOCK);
}

/* ---- Rolling -------------------------------------------------------------- */

/* The next animation frame, period after this one began. */
static void frame_arm(DiceAO * const me, int64_t start, uint32_t period)
{
    uint32_t const spent = (uint32_t)((esp_timer_get_time() - start) / 1000);
    uint32_t const wait = spent + FRAME_GAP_MS < period ? period - spent : FRAME_GAP_MS;

    (void)QTimeEvt_rearm(&me->frame, KQP_TICKS_PER_MS(wait));
}

/* A frame of the slow turn; frames stop by not being armed again. */
static void idle_frame(DiceAO * const me)
{
    int64_t const start = esp_timer_get_time();

    (void)motion_step(&l_motion, (uint32_t)((start - me->frame_us) / 1000));
    me->frame_us = start;
    dice_draw(me);
    frame_arm(me, start, IDLE_FRAME_MS);
}

static void roll_start(DiceAO * const me, roll_t roll)
{
    me->roll = roll;
    me->red.spoilt = true; /* red pressed before this cannot lock it */
    me->roll_ms = now_ms();
    me->began_ms = me->roll_ms;
    me->build = 0.0f;
    me->blue_up = false;
    me->push_ms = me->roll_ms;
    me->frame_us = esp_timer_get_time();
    me->frames = 0U;
    me->draw_sum_us = me->draw_max_us = me->gap_sum_us = me->gap_max_us = 0U;
    result_clear(me);
    hint_show(me);
    motion_kick(&l_motion, esp_random);
    (void)QTimeEvt_rearm(&me->frame, KQP_TICKS_PER_MS(FRAME_MS)); /* the slow turn may have it armed */
    sound_update(me);
}

static void roll_settle(DiceAO * const me)
{
    for (int i = 0; i < me->sel.count; i++) {
        me->values[i] = dice_roll_one(DICE_SIDES[me->sel.type], esp_random);
    }
    motion_settle(&l_motion, me->values);
    me->roll = ROLL_SETTLE;
    sound_land(me->sel.count); /* its thud meets the landing buzz */
    sound_update(me);
}

/* Blue went down: a new roll, or the shake's roll becomes the button's. */
static void hold_press(DiceAO * const me, bool by_touch)
{
    me->by_touch = by_touch;
    if (!rolling(me)) {
        roll_start(me, ROLL_BUTTON);
        return;
    }
    if (me->roll == ROLL_SHAKE) {
        me->roll = ROLL_BUTTON;
        me->roll_ms = now_ms();
        me->push_ms = me->roll_ms;
    }
    me->blue_up = false;
}

/* A frame of a button roll: land once let go, push the dice while held. */
static void held_frame(DiceAO * const me)
{
    if (me->by_touch ? !me->screen.pressed : (kode_sys_button_read_mask() & (1U << KODE_SYS_BUTTON_TOP)) == 0U) {
        me->blue_up = true; /* also when the release event was lost */
    }
    if (me->blue_up) {
        if (now_ms() - me->roll_ms >= HOLD_MIN_MS) {
            shake_drop(me);
            roll_settle(me);
        }
    } else if (now_ms() - me->push_ms >= PUSH_PERIOD_MS) {
        float const angle = (float)esp_random() * (6.2831853f / 4294967296.0f);

        motion_push(&l_motion, PUSH_HELD_G * cosf(angle), PUSH_HELD_G * sinf(angle));
        me->push_ms = now_ms();
    }
}

/* The dice are at rest: total, ring, buzz and the log line. */
static void roll_done(DiceAO * const me)
{
    char list[DICE_MAX * 3 + 1];
    unsigned total = 0U;
    int len = 0;
    int best = 0, worst = 0;

    for (int i = 0; i < me->sel.count; i++) {
        total += me->values[i];
        best += me->values[i] == DICE_SIDES[me->sel.type];
        worst += me->values[i] == 1U;
        len += snprintf(list + len, sizeof list - len, " %u", me->values[i]);
    }
    lv_label_set_text_fmt(me->total, "%u", total);
    me->roll = ROLL_REST;
    me->result = best == me->sel.count ? RESULT_BEST
                 : worst == me->sel.count ? RESULT_WORST : RESULT_PLAIN;
    me->result_ms = now_ms();
    hint_show(me);
    if (me->result != RESULT_PLAIN) {
        lv_obj_set_style_border_color(me->ring, lv_color_hex(me->result == RESULT_BEST
                                      ? KUI_PALETTE_OK_GREEN : KUI_PALETTE_DANGER_RED), 0);
        lv_obj_set_hidden(me->ring, false);
    }
    buzz(me, (uint16_t)(THUMP_MS_MIN + THUMP_MS_BUILD * me->build),
         (uint8_t)(THUMP_GAIN_MIN + THUMP_GAIN_BUILD * me->build));
    KLOG_N(TAG, "d%u x%u:%s total %u; draw avg %u max %u ms; frame avg %u max %u ms",
           DICE_SIDES[me->sel.type], me->sel.count, list, total,
           (unsigned)(me->draw_sum_us / me->frames / 1000U), (unsigned)(me->draw_max_us / 1000U),
           (unsigned)(me->gap_sum_us / me->frames / 1000U), (unsigned)(me->gap_max_us / 1000U));
    KLOG_N(TAG, "sound: longest wait for a top-up %u ms", (unsigned)sound_gap_ms());
    if (++me->rolls == STACK_LOG_ROLLS) {
        KLOG_I(TAG, "stack never used: dice %u of %u, dice_draw %u of %u bytes",
               (unsigned)uxTaskGetStackHighWaterMark(NULL), (unsigned)STACK_BYTES,
               me->worker != NULL ? (unsigned)uxTaskGetStackHighWaterMark(me->worker) : 0U,
               (unsigned)KQP_AO_STACK_BYTES);
    }
}

/* A tick for a hit, or a pulse when none came for a while: both stronger, and
 * the pulse faster, the longer the roll has lasted. */
static void haptic_tick(DiceAO * const me, bool hit, float firm)
{
    uint32_t const since = now_ms() - me->tick_ms;
    float const pulse = PULSE_SLOW_MS + (PULSE_FAST_MS - PULSE_SLOW_MS) * me->build;

    if (hit ? since < TICK_GAP_MS : (float)since < pulse) {
        return;
    }
    buzz(me, TICK_MS, (uint8_t)(TICK_GAIN_MIN + TICK_GAIN_HIT * firm
                               + TICK_GAIN_BUILD * me->build));
    me->tick_ms = now_ms();
}

static void roll_frame(DiceAO * const me)
{
    int64_t const start = esp_timer_get_time();
    uint32_t const gap = (uint32_t)(start - me->frame_us);

    me->frame_us = start;
    if ((me->roll == ROLL_SHAKE) && (now_ms() - me->sample_ms > IMU_SILENT_MS)) {
        shake_init(&me->shake); /* no sample will end it */
        roll_settle(me);
    } else if (me->roll == ROLL_BUTTON) {
        held_frame(me);
    }

    bool const rest = motion_step(&l_motion, gap / 1000U);
    float const hit = motion_impact(&l_motion); /* read every frame, so none is left over */

    if (rolling(me)) {
        float firm = 0.0f;

        me->build = roll_build(now_ms() - me->began_ms);
        if (hit > HIT_MIN_PXS) {
            float const over = (hit - HIT_MIN_PXS) / (HIT_FULL_PXS - HIT_MIN_PXS);
            sound_in_t const in = sound_in(me);
            float const share = (over < 1.0f ? over : 1.0f)
                                * (HIT_SOFT_SHARE + (1.0f - HIT_SOFT_SHARE) * in.energy);

            sound_hit(&in, share);
            firm = share > in.energy ? share : in.energy;
        }
        haptic_tick(me, hit > HIT_MIN_PXS, firm);
    }
    sound_update(me); /* the ring is short: top it up before a long draw */
    int64_t const drawing = esp_timer_get_time();
    dice_draw(me);
    uint32_t const draw = (uint32_t)(esp_timer_get_time() - drawing);

    me->frames++;
    me->draw_sum_us += draw;
    me->gap_sum_us += gap;
    if (draw > me->draw_max_us) {
        me->draw_max_us = draw;
    }
    if (gap > me->gap_max_us) {
        me->gap_max_us = gap;
    }

    if (rest) {
        roll_done(me);
    } else {
        frame_arm(me, start, FRAME_MS);
    }
}

/* ---- Motion sensor -------------------------------------------------------- */

static void imu_answer(DiceAO * const me, kode_sys_imu_answer_t const * const a)
{
    me->imu_pending = false;
    if (a->rc == KODE_IO_ERROR) { /* no IMU, or just one failed I2C read */
        me->energy = 0.0f;
        if (me->roll == ROLL_SHAKE) {
            shake_init(&me->shake);
            roll_settle(me);
        }
        if (++me->imu_errors >= IMU_ERRORS_MAX) {
            me->imu_absent = true;
            hint_show(me);
            KLOG_W(TAG, "no IMU; the Action button still rolls");
        }
        return;
    }
    if (a->rc != KODE_OK) {
        return; /* asked again on the next tick */
    }

    int32_t const * const mg = a->sample.a_mg;

    me->imu_errors = 0U;
    me->sample_ms = now_ms();
    if ((int32_t)(me->buzz_end - me->sample_ms) > 0) {
        /* The motor is running: as if lying still, so that it neither starts nor
         * prolongs a shake, and one that is over still ends. */
        int32_t const still[3] = { (int32_t)me->shake.g[0], (int32_t)me->shake.g[1], (int32_t)me->shake.g[2] };

        (void)shake_feed(&me->shake, still, me->sample_ms);
    } else {
        (void)shake_feed(&me->shake, mg, me->sample_ms);
        me->energy = shake_energy(&me->shake, me->energy, mg);
    }
    /* Also a shake that began during a settle and goes on. */
    if ((me->roll == ROLL_REST) && !me->locked && shake_active(&me->shake)) {
        roll_start(me, ROLL_SHAKE);
    }
    if ((me->roll == ROLL_SHAKE) && !shake_active(&me->shake)) {
        roll_settle(me);
        return;
    }
    /* A held roll takes a shake's pushes too. */
    if (!rolling(me) || !shake_active(&me->shake)) {
        return;
    }
    motion_push(&l_motion,
                PUSH_X_SIGN * ((float)mg[PUSH_X_AXIS] - me->shake.g[PUSH_X_AXIS]) / 1000.0f,
                PUSH_Y_SIGN * ((float)mg[PUSH_Y_AXIS] - me->shake.g[PUSH_Y_AXIS]) / 1000.0f);
}

/* ---- The AO --------------------------------------------------------------- */

void DiceAO_ctor(void)
{
    DiceAO * const me = &l_ao;

    QActive_ctor(&me->super, Q_STATE_CAST(&DiceAO_initial));
    kscreen_ctor(&me->screen, &me->super, (enum_t)DICE_SCREEN_SIG);
    QTimeEvt_ctorX(&me->imu, &me->super, (enum_t)DICE_IMU_SIG, 0U);
    QTimeEvt_ctorX(&me->frame, &me->super, (enum_t)DICE_FRAME_SIG, 0U);
    dice_sel_init(&me->sel);
    shake_init(&me->shake);
    sound_init(esp_random());
}

void DiceAO_start(void)
{
    QActive_setAttr(&l_ao.super, TASK_NAME_ATTR, "dice");
    /* The level the SDK keeps for a renderer, as in its display_lvgl example. */
    QACTIVE_START(&l_ao.super, KODE_PRIO_USER_GUI,
                  l_queue, Q_DIM(l_queue),
                  l_stack, sizeof(l_stack),
                  (void *)0);
}

static QState DiceAO_initial(DiceAO * const me, void const * const par)
{
    (void)par;
    QActive_subscribe(&me->super, BUTTON_EVT_SIG);
    kscreen_start(&me->screen); /* subscribes, then asks for the panel */
    return Q_TRAN(&DiceAO_waiting);
}

/* Waiting for AO_Display's answer: LVGL is not started yet. */
static QState DiceAO_waiting(DiceAO * const me, QEvt const * const e)
{
    if ((e->sig == DISPLAY_STATE_SIG)
        && (kscreen_open(&me->screen, (DisplayStateEvt const *)e) == KODE_OK)) {
        return Q_TRAN(&DiceAO_drawing);
    }
    return Q_SUPER(&QHsm_top);
}

static QState DiceAO_drawing(DiceAO * const me, QEvt const * const e)
{
    switch (e->sig) {
        case Q_ENTRY_SIG:
            ui_build(me);
            QTimeEvt_armX(&me->imu, KQP_TICKS_PER_MS(IMU_PERIOD_MS), 0U);
            return Q_HANDLED();

        case DICE_SCREEN_SIG:
            kscreen_tick(&me->screen); /* re-arms its own one-shot */
            sound_update(me);          /* a render and its flush take a while */
            return Q_HANDLED();

        case DICE_IMU_SIG:
            QTimeEvt_armX(&me->imu, KQP_TICKS_PER_MS(IMU_PERIOD_MS), 0U);
            if (!me->imu_pending && !me->imu_absent) {
                me->imu_pending = kode_sys_imu_read(&me->super) == KODE_OK;
            }
            sound_update(me);
            led_update(me);
            if (me->worker_busy) {
                dice_draw(me); /* the dropped frame */
            }
            if (waiting(me) && (QTimeEvt_getCtr(&me->frame) == 0U)) {
                idle_frame(me); /* after a change, a wake or any input */
            }
            return Q_HANDLED();

        case IMU_SAMPLE_RSP_SIG:
            imu_answer(me, (kode_sys_imu_answer_t const *)e);
            return Q_HANDLED();

        case DICE_FRAME_SIG:
            if (me->roll != ROLL_REST) {
                roll_frame(me);
                sound_update(me);
            } else if (waiting(me)) {
                idle_frame(me);
            }
            return Q_HANDLED();

        case AUDIO_STREAM_OPEN_RSP_SIG:
            sound_opened((kode_status_t)((kode_sys_audio_answer_t const *)e)->rc);
            sound_update(me);
            return Q_HANDLED();

        case AUDIO_STREAM_CLOSE_RSP_SIG:
            sound_closed();
            sound_update(me); /* a roll may have begun meanwhile */
            return Q_HANDLED();

        case TOUCH_EVT_SIG:
            me->input_ms = now_ms();
            kscreen_touch(&me->screen, (TouchEvt const *)e);
            return Q_HANDLED();

        case DISPLAY_REPAINT_SIG:
            kscreen_repaint(&me->screen);
            me->redraw_full = true;
            dice_draw(me);
            return Q_HANDLED();

        case DISPLAY_PARK_SIG: /* the glass is going to sleep */
            kscreen_park(&me->screen, ((DisplayParkEvt const *)e)->seq);
            return Q_HANDLED();

        case POWER_CRITICAL_SIG:
            kscreen_critical(&me->screen, (PowerCriticalEvt const *)e);
            return Q_HANDLED();

        case BUTTON_EVT_SIG: {
            ButtonEvt const * const be = (ButtonEvt const *)e;

            bool const red = be->id == KODE_SYS_BUTTON_BOT;
            /* A press does not lock if the dice are moving or have no result, if
             * another button is down, or if it finds the glass asleep. */
            bool const spoil = (me->roll != ROLL_REST) || (me->result == RESULT_NONE) || me->screen.parked
                               || ((kode_sys_button_read_mask() & ~(1U << KODE_SYS_BUTTON_BOT)) != 0U);
            bool const lock = red_short(&me->red, be->id, red, be->pressed, be->t_ms, spoil);

            me->input_ms = now_ms();
            if (lock && (me->roll == ROLL_REST) && (me->result != RESULT_NONE)) {
                lock_set(me, !me->locked);
            }
            if ((be->id == KODE_SYS_BUTTON_TOP) && !be->pressed && !me->by_touch) {
                me->blue_up = true; /* the next frame lands the roll */
            }
            if (!be->pressed || me->locked) {
                return Q_HANDLED();
            }
            switch ((uint32_t)be->id) { /* holding Back is KodeOS's */
                case KODE_SYS_BUTTON_UP:    select_step(me, 1, 0); break;
                case KODE_SYS_BUTTON_DOWN:  select_step(me, -1, 0); break;
                case KODE_SYS_BUTTON_LEFT:  select_step(me, 0, -1); break;
                case KODE_SYS_BUTTON_RIGHT: select_step(me, 0, 1); break;
                case KODE_SYS_BUTTON_TOP:   hold_press(me, false); break;
                default: break;
            }
            return Q_HANDLED();
        }

        default:
            return Q_SUPER(&QHsm_top);
    }
}
