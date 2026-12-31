/* Host test driver for mods/head_gestures/gesture.h. SPDX-License-Identifier: AGPL-3.0-or-later */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../gesture.h"

#define DT_US 10000ULL /* 100 Hz */

static int feed_const(hg_detector *d, const hg_config *c, uint64_t *t,
                      float yaw, float pitch, float roll, int ms) {
    int fired = HG_GEST_NONE;
    int steps = ms / 10;
    for (int i = 0; i < steps; i++) {
        *t += DT_US;
        int g = hg_detector_update(d, c, yaw, pitch, roll, *t);
        if (g != HG_GEST_NONE) {
            assert(fired == HG_GEST_NONE);
            fired = g;
        }
    }
    return fired;
}

static void test_config_parsing(void) {
    hg_config c;
    hg_config_defaults(&c);
    assert(c.auto_start == 1);
    assert(c.left_action == HG_ACT_HUD);
    assert(c.right_action == HG_ACT_RECORD);
    assert(c.nod_action == HG_ACT_OFF);
    assert(c.trigger_mode == HG_MODE_DOUBLE);
    assert(c.angle_deg == 35);
    assert(c.hud_seconds == 5);
    assert(c.hud_position == HG_POS_TOP_CENTER);
    assert(c.beep_feedback == 1);

    const char *txt =
        "auto_start=0\n"
        "left_action=Quick Mute\n"
        "right_action=Real View\n"
        "nod_action=Open Console\n"
        "trigger_mode=Hold (0.6 s)\n"
        "angle_deg=90\n"
        "hud_seconds=1\n"
        "hud_position=Bottom center\n"
        "beep_feedback=off\n";
    hg_config_parse(txt, &c);
    assert(c.auto_start == 0);
    assert(c.left_action == HG_ACT_MUTE);
    assert(c.right_action == HG_ACT_REALVIEW);
    assert(c.nod_action == HG_ACT_CONSOLE);
    assert(c.trigger_mode == HG_MODE_HOLD);
    assert(c.angle_deg == HG_ANGLE_MAX);
    assert(c.hud_seconds == HG_HUD_SEC_MIN);
    assert(c.hud_position == HG_POS_BOTTOM_CENTER);
    assert(c.beep_feedback == 0);

    hg_config_parse("right_action=Osmo Action 6 REC\n", &c);
    assert(c.right_action == HG_ACT_OSMO_REC);
    assert(strcmp(hg_action_name(HG_ACT_OSMO_REC), "Osmo Action 6 REC") == 0);
    assert(strcmp(hg_action_short(HG_ACT_OSMO_REC), "OSMO") == 0);
}

static void test_wrap_and_drift(void) {
    assert(fabsf(hg_wrap_deg(190.0f) - (-170.0f)) < 1e-4f);
    assert(fabsf(hg_wrap_deg(-190.0f) - 170.0f) < 1e-4f);
    assert(fabsf(hg_wrap_deg(179.0f - (-179.0f)) - (-2.0f)) < 1e-4f);

    /* Slow 2 deg/s yaw drift over 40 s across the ±180° boundary must NEVER false-trigger */
    hg_detector d;
    hg_config c;
    hg_detector_reset(&d);
    hg_config_defaults(&c);
    c.trigger_mode = HG_MODE_SINGLE;

    uint64_t t = 1000000ULL;
    float yaw = 160.0f;
    for (int i = 0; i < 4000; i++) {
        t += DT_US;
        yaw = hg_wrap_deg(yaw + 0.02f); /* 2 deg/s drift */
        int g = hg_detector_update(&d, &c, yaw, 0.0f, 0.0f, t);
        assert(g == HG_GEST_NONE);
    }
    /* Baseline must have tracked smoothly near yaw */
    assert(fabsf(hg_wrap_deg(yaw - d.yaw_ref)) < 15.0f);
}

static void test_flight_bobbing_never_triggers(void) {
    hg_detector d;
    hg_config c;
    hg_detector_reset(&d);
    hg_config_defaults(&c);
    uint64_t t = 1000000ULL;
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 1200) == HG_GEST_NONE);

    /* Simulate realistic ±22 deg FPV head sway & ±15 deg pitch over 10 seconds */
    for (int i = 0; i < 1000; i++) {
        t += DT_US;
        float sec = (float)i * 0.01f;
        float y = 22.0f * sinf(sec * 2.1f);
        float p = 14.0f * cosf(sec * 1.7f);
        float r = 10.0f * sinf(sec * 1.3f);
        assert(hg_detector_update(&d, &c, y, p, r, t) == HG_GEST_NONE);
    }
}

static void test_double_gesture_safe_mode(void) {
    hg_detector d;
    hg_config c;
    hg_detector_reset(&d);
    hg_config_defaults(&c);
    c.trigger_mode = HG_MODE_DOUBLE;
    c.angle_deg = 35;

    uint64_t t = 1000000ULL;
    /* Warmup */
    assert(feed_const(&d, &c, &t, 170.0f, 0.0f, 0.0f, 1200) == HG_GEST_NONE);

    /* Single casual glance right across ±180° wrap (+45° -> -145°) must NOT fire in Double mode */
    assert(feed_const(&d, &c, &t, -145.0f, 0.0f, 0.0f, 250) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 170.0f, 0.0f, 0.0f, 1800) == HG_GEST_NONE);

    /* Deliberate DOUBLE turn right across ±180° wrap MUST fire HG_GEST_RIGHT */
    assert(feed_const(&d, &c, &t, -145.0f, 0.0f, 0.0f, 220) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 170.0f, 0.0f, 0.0f, 250) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, -145.0f, 0.0f, 0.0f, 200) == HG_GEST_RIGHT);
    assert(feed_const(&d, &c, &t, 170.0f, 0.0f, 0.0f, 200) == HG_GEST_NONE);

    /* Immediate repeat inside 1.8 s cooldown must be suppressed */
    assert(feed_const(&d, &c, &t, -145.0f, 0.0f, 0.0f, 180) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 170.0f, 0.0f, 0.0f, 180) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, -145.0f, 0.0f, 0.0f, 180) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 170.0f, 0.0f, 0.0f, 1900) == HG_GEST_NONE);

    /* After cooldown, deliberate DOUBLE turn left MUST fire HG_GEST_LEFT */
    assert(feed_const(&d, &c, &t, 125.0f, 0.0f, 0.0f, 220) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 170.0f, 0.0f, 0.0f, 220) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 125.0f, 0.0f, 0.0f, 180) == HG_GEST_LEFT);
}

static void test_hold_and_single_modes(void) {
    hg_detector d;
    hg_config c;
    hg_detector_reset(&d);
    hg_config_defaults(&c);
    c.trigger_mode = HG_MODE_HOLD;
    c.angle_deg = 35;

    uint64_t t = 1000000ULL;
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 1200) == HG_GEST_NONE);
    /* Short 300 ms glance must not trigger Hold (600 ms) */
    assert(feed_const(&d, &c, &t, -45.0f, 0.0f, 0.0f, 300) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 400) == HG_GEST_NONE);
    /* Sustained 700 ms turn left triggers exactly once */
    assert(feed_const(&d, &c, &t, -45.0f, 0.0f, 0.0f, 700) == HG_GEST_LEFT);
    assert(feed_const(&d, &c, &t, -45.0f, 0.0f, 0.0f, 500) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 1900) == HG_GEST_NONE);

    /* Single flick mode: nod up (+32° > 28° pitch thresh) + return triggers HG_GEST_NOD_UP */
    c.trigger_mode = HG_MODE_SINGLE;
    assert(feed_const(&d, &c, &t, 0.0f, 33.0f, 0.0f, 220) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 100) == HG_GEST_NOD_UP);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 2000) == HG_GEST_NONE);

    /* Invert yaw swaps left and right cleanly */
    c.invert_yaw = 1;
    assert(feed_const(&d, &c, &t, 45.0f, 0.0f, 0.0f, 220) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 100) == HG_GEST_LEFT);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 2000) == HG_GEST_NONE);
    c.invert_yaw = 0;

    /* Long look (> 1.2 s) returning to center must NOT bounce into opposite direction */
    assert(feed_const(&d, &c, &t, 45.0f, 0.0f, 0.0f, 1500) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 100) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, -45.0f, 0.0f, 0.0f, 200) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 200) == HG_GEST_NONE);
}

static void test_cross_axis_and_roll_rejection(void) {
    hg_detector d;
    hg_config c;
    hg_detector_reset(&d);
    hg_config_defaults(&c);
    c.trigger_mode = HG_MODE_SINGLE;
    c.angle_deg = 35;

    uint64_t t = 1000000ULL;
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 1200) == HG_GEST_NONE);

    /* Diagonal movement (yaw +40, pitch +38 -> ratio < 1.35) rejected */
    assert(feed_const(&d, &c, &t, 40.0f, 38.0f, 0.0f, 220) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 300) == HG_GEST_NONE);

    /* Excessive head roll (55°) rejected */
    assert(feed_const(&d, &c, &t, 45.0f, 0.0f, 55.0f, 220) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 300) == HG_GEST_NONE);

    /* 30 ms sub-glitch spike rejected */
    assert(feed_const(&d, &c, &t, -50.0f, 0.0f, 0.0f, 30) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 300) == HG_GEST_NONE);

    /* NaN / Inf never crashes or corrupts baseline */
    assert(hg_detector_update(&d, &c, NAN, 0.0f, 0.0f, t + DT_US) == HG_GEST_NONE);
    assert(hg_detector_update(&d, &c, INFINITY, 0.0f, 0.0f, t + 2 * DT_US) == HG_GEST_NONE);
}

static void test_gap_recenter_and_warmup(void) {
    hg_detector d;
    hg_config c;
    hg_detector_reset(&d);
    hg_config_defaults(&c);
    c.trigger_mode = HG_MODE_SINGLE;

    uint64_t t = 1000000ULL;
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 1200) == HG_GEST_NONE);

    /* Simulate 2-second IMU pause and waking up facing 110° */
    t += 2000000ULL;
    assert(hg_detector_update(&d, &c, 110.0f, 5.0f, 0.0f, t) == HG_GEST_NONE);
    assert(fabsf(d.yaw_ref - 110.0f) < 1e-4f);
    /* During 1 s warmup after resume, even large turns must not trigger */
    assert(feed_const(&d, &c, &t, 165.0f, 5.0f, 0.0f, 250) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 110.0f, 5.0f, 0.0f, 250) == HG_GEST_NONE);
}

static void test_dvr_feedback_formatting(void) {
    char sub[64];
    hg_rec_feedback fb;

    /* Clean start */
    hg_format_rec_feedback(1, 0, 1, sub, sizeof sub, &fb);
    assert(fb.ok == 1 && fb.recording == 1);
    assert(strcmp(fb.title, "DVR RECORDING") == 0);

    /* Clean stop */
    hg_format_rec_feedback(1, 0, 0, sub, sizeof sub, &fb);
    assert(fb.ok == 1 && fb.recording == 0);
    assert(strcmp(fb.title, "DVR STOPPED") == 0);
    assert(strstr(fb.sub, "DCIM") != NULL);

    /* DJI -1008 refusal (no video source / no microSD on desk) MUST NOT claim recording */
    hg_format_rec_feedback(1, -1008, 1, sub, sizeof sub, &fb);
    assert(fb.ok == 0 && fb.recording == 0);
    assert(strcmp(fb.title, "DVR UNAVAILABLE") == 0);
    assert(strstr(fb.sub, "microSD") != NULL);

    /* Busy stopping */
    hg_format_rec_feedback(1, HG_REC_ERR_STOPPING, 0, sub, sizeof sub, &fb);
    assert(fb.ok == 0 && strcmp(fb.title, "DVR BUSY") == 0);

    /* Generic DJI error */
    hg_format_rec_feedback(1, -42, 1, sub, sizeof sub, &fb);
    assert(fb.ok == 0 && strcmp(fb.title, "DVR ERROR") == 0);
    assert(strstr(fb.sub, "-42") != NULL);

    /* Preload timeout */
    hg_format_rec_feedback(0, 0, 1, sub, sizeof sub, &fb);
    assert(fb.ok == 0 && strcmp(fb.title, "DVR NO RESPONSE") == 0);
}

static void test_post_action_preserves_neutral_center(void) {
    /* Double mode: 2nd turn fires while head is STILL turned (+42°).
     * Calling hg_detector_post_action() MUST NOT overwrite yaw_ref with +42°! */
    hg_detector d;
    hg_config c;
    hg_detector_reset(&d);
    hg_config_defaults(&c);
    c.trigger_mode = HG_MODE_DOUBLE;
    c.angle_deg = 35;

    uint64_t t = 1000000ULL;
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 1200) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 42.0f, 0.0f, 0.0f, 200) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 200) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 42.0f, 0.0f, 0.0f, 120) == HG_GEST_RIGHT);

    /* Simulate a 2.5 s blocking action (e.g. Osmo BLE) while head is still at +42° */
    t += 2500000ULL;
    hg_detector_post_action(&d, &c, 42.0f, 0.0f, 0.0f, t, HG_COOLDOWN_US);
    assert(fabsf(d.yaw_ref) < 2.0f); /* Neutral center stayed at ~0°, NOT +42°! */

    /* Head returns straight forward (0°): MUST NOT trigger opposite LEFT gesture */
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 2000) == HG_GEST_NONE);
    assert(fabsf(d.yaw_ref) < 2.0f);

    /* Next Double turn right at normal +42° (NOT +80°!) MUST trigger cleanly */
    assert(feed_const(&d, &c, &t, 42.0f, 0.0f, 0.0f, 200) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 200) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, 42.0f, 0.0f, 0.0f, 120) == HG_GEST_RIGHT);

    /* Hold mode: fires while head is STILL held at -42° -> center stays ~0° */
    hg_detector_reset(&d);
    c.trigger_mode = HG_MODE_HOLD;
    t = 1000000ULL;
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 1200) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, -42.0f, 0.0f, 0.0f, 650) == HG_GEST_LEFT);
    hg_detector_post_action(&d, &c, -42.0f, 0.0f, 0.0f, t + 50000ULL, HG_COOLDOWN_US);
    t += 50000ULL;
    assert(fabsf(d.yaw_ref) < 2.0f);
    assert(feed_const(&d, &c, &t, 0.0f, 0.0f, 0.0f, 2000) == HG_GEST_NONE);
    assert(feed_const(&d, &c, &t, -42.0f, 0.0f, 0.0f, 650) == HG_GEST_LEFT);
}

static void test_armed_guard_fail_closed(void) {
    int known = 0;
    /* 1. Missing symbols -> fail closed (armed = 1) */
    assert(hg_eval_armed_state(0, 1, 0, 0, &known, 0) == 1);
    assert(known == 0);
    /* 2. NULL EW status object -> fail closed (armed = 1) */
    assert(hg_eval_armed_state(1, 0, 0, 0, &known, 0) == 1);
    assert(known == 0);
    /* 3. Bench boot: symbols ok, status object present, no drone yet -> disarmed (0) */
    int armed = hg_eval_armed_state(1, 1, 0, 0, &known, 1);
    assert(armed == 0 && known == 1);
    /* 4. Drone connects disarmed -> 0 */
    armed = hg_eval_armed_state(1, 1, 1, 0, &known, armed);
    assert(armed == 0);
    /* 5. Drone arms -> 1 */
    armed = hg_eval_armed_state(1, 1, 1, 1, &known, armed);
    assert(armed == 1);
    /* 6. Mid-flight link loss (conn=0 while flying) -> MUST STAY ARMED (1)! */
    armed = hg_eval_armed_state(1, 1, 0, 0, &known, armed);
    assert(armed == 1);
    /* 7. Link returns and pilot disarms -> 0, then battery unplugged (conn=0) -> stays 0 */
    armed = hg_eval_armed_state(1, 1, 1, 0, &known, armed);
    assert(armed == 0);
    armed = hg_eval_armed_state(1, 1, 0, 0, &known, armed);
    assert(armed == 0);

    /* DVR stop blocked while armed feedback + allow_stop_armed config default */
    char sub[64];
    hg_rec_feedback fb;
    hg_format_rec_feedback(1, HG_REC_ERR_ARMED_STOP, 0, sub, sizeof sub, &fb);
    assert(fb.ok == 0 && strcmp(fb.title, "DVR STOP BLOCKED") == 0);

    hg_config cfg;
    hg_config_defaults(&cfg);
    assert(cfg.allow_stop_armed == 0);
    assert(hg_config_uses_mute(&cfg) == 0);
    hg_config_parse("allow_stop_armed=1\nleft_action=Quick Mute\n", &cfg);
    assert(cfg.allow_stop_armed == 1);
    assert(hg_config_uses_mute(&cfg) == 1);
}

int main(void) {
    test_config_parsing();
    test_wrap_and_drift();
    test_flight_bobbing_never_triggers();
    test_double_gesture_safe_mode();
    test_hold_and_single_modes();
    test_cross_axis_and_roll_rejection();
    test_gap_recenter_and_warmup();
    test_dvr_feedback_formatting();
    test_post_action_preserves_neutral_center();
    test_armed_guard_fail_closed();
    puts("head_gestures driver OK");
    return 0;
}
