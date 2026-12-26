// Creator 5 mainBoardGD motor-control regressions
//
// Copyright (C) 2026
//
// This file may be distributed under the terms of the GNU GPLv3 license.


#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "c5_mclib.h"

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define MODE_DISABLED 0u
#define MODE_HOLD 1u
#define MODE_RUN 2u
#define MOTOR_STOP_TIMEOUT 0x07f28150u
#define MOTOR_HOLD_DELAY 100000000u

static int failures;

static void check_pwm_shape(const char *name,
                            const struct c5_mclib_output *out);

#define CHECK(condition, message) do {                                  \
        if (!(condition)) {                                             \
            fprintf(stderr, "%s\n", (message));                        \
            failures++;                                                 \
        }                                                               \
    } while (0)

static uint32_t
float_bits(float value)
{
    union {
        float f;
        uint32_t u;
    } bits = { .f = value };
    return bits.u;
}

// Force explicit PI gains (milli-units) for controller regressions.
static void
set_pi_gains(struct c5_mclib_motor *m, uint32_t kp, uint32_t ki)
{
    m->d_pi.kp = m->q_pi.kp = (float)kp / 1000.0f;
    m->d_pi.ki = m->q_pi.ki = (float)ki / 1000.0f;
}

static void
expect_u32(const char *name, uint32_t actual, uint32_t expected)
{
    if (actual == expected)
        return;
    fprintf(stderr, "%s: expected %u, got %u\n", name, expected, actual);
    failures++;
}

static void
expect_float_close(const char *name, float actual, float expected,
                   float tolerance)
{
    if (fabsf(actual - expected) <= tolerance)
        return;
    fprintf(stderr, "%s: expected %.9g, got %.9g\n",
            name, (double)expected, (double)actual);
    failures++;
}

static void
expect_output(const char *name, const struct c5_mclib_output *out,
              uint8_t signs, const uint32_t expected[8])
{
    if (out->signs != signs) {
        fprintf(stderr, "%s signs: expected %u, got %u\n",
                name, signs, out->signs);
        failures++;
    }
    for (uint8_t i = 0; i < 8; i++) {
        if (out->compare[i] == expected[i])
            continue;
        fprintf(stderr, "%s compare[%u]: expected %u, got %u\n",
                name, i, expected[i], out->compare[i]);
        failures++;
    }
    check_pwm_shape(name, out);
}

static uint8_t
outputs_equal(const struct c5_mclib_output *a,
              const struct c5_mclib_output *b)
{
    return a->signs == b->signs
        && !memcmp(a->compare, b->compare, sizeof(a->compare));
}

static void
fill_output(struct c5_mclib_output *out)
{
    for (uint8_t i = 0; i < 8; i++)
        out->compare[i] = 0xa5a50000u + i;
    out->signs = 0x5au;
}

static uint8_t
output_is_sentinel(const struct c5_mclib_output *out)
{
    if (out->signs != 0x5au)
        return 0;
    for (uint8_t i = 0; i < 8; i++)
        if (out->compare[i] != 0xa5a50000u + i)
            return 0;
    return 1;
}

static void
check_pwm_shape(const char *name, const struct c5_mclib_output *out)
{
    if (out->signs & ~3u) {
        fprintf(stderr, "%s invalid sign bits: %u\n", name, out->signs);
        failures++;
    }
    for (uint8_t phase = 0; phase < 2; phase++) {
        const uint32_t *v = &out->compare[phase * 4];
        uint8_t negative = (out->signs >> phase) & 1u;
        if (!negative) {
            if (!(v[0] == v[3] && v[0] >= v[2] && v[1] >= v[0])) {
                fprintf(stderr, "%s phase %u positive PWM layout\n",
                        name, phase);
                failures++;
            }
        } else if (!(v[1] == v[2] && v[1] >= v[0] && v[3] >= v[1])) {
            fprintf(stderr, "%s phase %u negative PWM layout\n",
                    name, phase);
            failures++;
        }
        for (uint8_t i = 0; i < 4; i++) {
            if (v[i] <= 14999u)
                continue;
            fprintf(stderr, "%s phase %u compare %u exceeds period\n",
                    name, phase, v[i]);
            failures++;
        }
    }
}

static void
setup_z(struct c5_mclib_motor *m, uint32_t run_ma, uint32_t hold_ma)
{
    memset(m, 0xa5, sizeof(*m));
    c5_mclib_init(m, 2);
    c5_mclib_configure(m, 1700, 2600, 172900);
    c5_mclib_microstep(m, 1, 4);
    c5_mclib_current(m, run_ma, hold_ma);
}

static void
setup_xy(struct c5_mclib_motor *m, uint8_t axis,
         uint32_t run_ma, uint32_t hold_ma)
{
    memset(m, 0xa5, sizeof(*m));
    c5_mclib_init(m, axis);
    c5_mclib_configure(m, 1400, 3000, 250000);
    c5_mclib_microstep(m, 1, 4);
    c5_mclib_current(m, run_ma, hold_ma);
}

static uint32_t
step_many(struct c5_mclib_motor *m, uint32_t now,
          uint32_t period, uint16_t count)
{
    for (uint16_t i = 0; i < count; i++) {
        now += period;
        c5_mclib_step(m, now);
    }
    return now;
}

static void
test_reference_waveforms(void)
{
    static const uint32_t zero_current[8] = {
        7799, 8399, 7200, 7799, 7799, 8399, 7200, 7799,
    };
    static const uint32_t one_amp[8] = {
        3772, 11227, 11227, 11227, 11227, 11227, 3772, 11227,
    };
    static const uint32_t forward_step[8] = {
        3424, 11575, 11575, 11575, 10844, 10844, 4155, 10844,
    };
    static const uint32_t reverse_step[8] = {
        4155, 10844, 10844, 10844, 11575, 11575, 3424, 11575,
    };
    static const uint32_t noninterpolated_step[8] = {
        7799, 8398, 7200, 7799, 2228, 12771, 12771, 12771,
    };
    struct c5_mclib_motor m;
    struct c5_mclib_output out;

    setup_z(&m, 0, 0);
    c5_mclib_enable(&m, 0);
    CHECK(c5_mclib_update(&m, 0, 0.0f, 0.0f, &out) == 1,
          "zero-current update admission");
    expect_output("zero-current waveform", &out, 0, zero_current);

    setup_z(&m, 1000, 1000);
    c5_mclib_enable(&m, 0);
    CHECK(c5_mclib_update(&m, 0, 0.0f, 0.0f, &out) == 1,
          "one-amp update admission");
    expect_output("one-amp waveform", &out, 1, one_amp);

    setup_z(&m, 1000, 1000);
    c5_mclib_direction(&m, 1);
    c5_mclib_enable(&m, 0);
    c5_mclib_step(&m, 0);
    CHECK(c5_mclib_update(&m, 0, 0.0f, 0.0f, &out) == 1,
          "forward-step update admission");
    expect_output("forward-step waveform", &out, 1, forward_step);

    setup_z(&m, 1000, 1000);
    c5_mclib_microstep(&m, 0, 4);
    c5_mclib_direction(&m, 1);
    c5_mclib_enable(&m, 0);
    uint32_t now = step_many(&m, 0, 20000, 24);
    expect_u32("noninterpolated step angle bits",
               float_bits(m.command_angle), 0x40490fdcu);
    CHECK(c5_mclib_update(&m, now, 0.0f, 0.0f, &out) == 1,
          "noninterpolated step update admission");
    expect_output("noninterpolated step waveform", &out, 2,
                  noninterpolated_step);

    setup_z(&m, 1000, 1000);
    c5_mclib_direction(&m, 0);
    c5_mclib_enable(&m, 0);
    c5_mclib_step(&m, 0);
    CHECK(c5_mclib_update(&m, 0, 0.0f, 0.0f, &out) == 1,
          "reverse-step update admission");
    expect_output("reverse-step waveform", &out, 1, reverse_step);
}

static void
test_electrical_cycle(void)
{
    struct c5_mclib_motor reference, cycle, single;
    struct c5_mclib_output reference_out, cycle_out, single_out;

    setup_z(&reference, 1000, 1000);
    c5_mclib_enable(&reference, 0);
    c5_mclib_update(&reference, 0, 0.0f, 0.0f, &reference_out);

    setup_z(&cycle, 1000, 1000);
    c5_mclib_enable(&cycle, 0);
    uint32_t now = step_many(&cycle, 0, 20000, 64);
    c5_mclib_update(&cycle, now, 0.0f, 0.0f, &cycle_out);
    CHECK(outputs_equal(&reference_out, &cycle_out),
          "64 exponent-4 steps must wrap one electrical cycle");

    setup_z(&single, 1000, 1000);
    c5_mclib_enable(&single, 0);
    c5_mclib_step(&single, 20000);
    c5_mclib_update(&single, 20000, 0.0f, 0.0f, &single_out);
    CHECK(!outputs_equal(&reference_out, &single_out),
          "one step must change the electrical waveform");
}

static void
test_stall_gating_and_wrap(void)
{
    struct c5_mclib_motor m;
    struct c5_mclib_output out;

    setup_z(&m, 1000, 1000);
    c5_mclib_stall_threshold(&m, 600);
    c5_mclib_enable(&m, 0);
    uint32_t now = step_many(&m, 0, 20000, 248);
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    CHECK(c5_mclib_stalled(&m) == 0,
          "quarter marker 16 must not expose stall");
    now = step_many(&m, now, 20000, 16);
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    CHECK(c5_mclib_stalled(&m) == 1,
          "quarter marker 17 may expose stall");
    c5_mclib_update(&m, now + 37500u, 0.0f, 0.0f, &out);
    CHECK(c5_mclib_stalled(&m) == 1,
          "elapsed 37500 is the non-slow boundary");
    c5_mclib_update(&m, now + 37501u, 0.0f, 0.0f, &out);
    CHECK(c5_mclib_stalled(&m) == 0,
          "elapsed 37501 must clear stall history");
    CHECK(m.quarter_count == 0 && m.slow == 1,
          "slow update must clear quarter history");

    setup_z(&m, 1000, 1000);
    c5_mclib_stall_threshold(&m, 600);
    uint32_t start = UINT32_MAX - 100000u;
    c5_mclib_enable(&m, start);
    now = step_many(&m, start, 20000, 264);
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    CHECK(c5_mclib_stalled(&m) == 1,
          "modulo-32 timer wrap must preserve stall intervals");
    expect_u32("wrapped step period", m.last_period, 20000u);
}

static void
test_health_counters(void)
{
    struct c5_mclib_motor m;
    struct c5_mclib_output out;
    struct c5_mclib_health h;

    setup_z(&m, 1000, 1000);
    c5_mclib_stall_threshold(&m, 600);
    c5_mclib_enable(&m, 0);
    uint32_t now = step_many(&m, 0, 20000, 264);
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    c5_mclib_update(&m, now + 100u, 0.0f, 0.0f, &out);
    c5_mclib_take_health(&m, &h);
    CHECK(h.stall_count == 1, "one stall edge must count once");
    CHECK(h.samples == 2, "armed updates must be sampled");
    CHECK(h.slips == 0 && h.slip_total == 0,
          "a steady error must not count slips");
    CHECK(h.torque_min <= h.torque_max && h.error_min <= h.error_max,
          "ranges must be ordered");
    c5_mclib_take_health(&m, &h);
    CHECK(h.stall_count == 0 && h.samples == 0,
          "taking the health must reset the counters");
    c5_mclib_update(&m, now + 37501u, 0.0f, 0.0f, &out);
    c5_mclib_take_health(&m, &h);
    CHECK(h.samples == 0, "slow updates must not be sampled");
}

static void
test_slip_tracking(void)
{
    struct c5_mclib_motor m;
    struct c5_mclib_health h;
    int i;

    // X/Y in reverse: the error jitters across the +-pi wrap; no slips
    c5_mclib_init(&m, 0);
    for (i = 0; i < 2000; i++)
        c5_mclib_track_health(&m, (i & 1) ? 3.1f : -3.1f, 1, 1);
    c5_mclib_take_health(&m, &h);
    CHECK(h.slips == 0 && h.slip_total == 0,
          "jitter across the wrap must not count slips");

    // a real slip: the error keeps drifting a whole cycle and more
    c5_mclib_init(&m, 0);
    float e = 0.0f;
    for (i = 0; i < 800; i++) {
        e += 0.01f;
        if (e > 3.14159265f)
            e -= 6.2831853f;
        c5_mclib_track_health(&m, e, 1, 1);
    }
    c5_mclib_take_health(&m, &h);
    CHECK(h.slips == 1 && h.slip_total == 1,
          "an 8 rad drift must count one cycle");
    CHECK(h.error_max > 7.9f && h.error_max < 8.1f,
          "error range must be the unwrapped drift");

    // drifting back the other way cancels out in the net count
    for (i = 0; i < 800; i++) {
        e -= 0.01f;
        if (e < -3.14159265f)
            e += 6.2831853f;
        c5_mclib_track_health(&m, e, 1, 1);
    }
    c5_mclib_take_health(&m, &h);
    CHECK(h.slips == -1, "drifting back must count a cycle back");

    // disarming restarts from the new error
    c5_mclib_track_health(&m, 0.0f, 0, 0);
    c5_mclib_track_health(&m, 3.0f, 1, 1);
    c5_mclib_track_health(&m, -3.0f, 1, 1);
    c5_mclib_take_health(&m, &h);
    CHECK(h.slips == 0, "rearming must take the error as the new reference");

    // tracking without the stall detector armed: drift counts, torque doesn't
    c5_mclib_init(&m, 0);
    e = 0.0f;
    for (i = 0; i < 800; i++) {
        e += 0.01f;
        if (e > 3.14159265f)
            e -= 6.2831853f;
        c5_mclib_track_health(&m, e, 0, 1);
    }
    c5_mclib_take_health(&m, &h);
    CHECK(h.slips == 1 && h.samples == 0 && h.tracked == 800,
          "tracking alone must count slips but not torque samples");
}

static void
test_slip_gaps(void)
{
    struct c5_mclib_motor m;
    struct c5_mclib_health h;
    int i;

    // A gap keeps the reference: the drift goes on from the last sample
    c5_mclib_init(&m, 0);
    c5_mclib_track_health(&m, 0.0f, 0, C5_TRACK_ON);
    c5_mclib_track_health(&m, 1.0f, 0, C5_TRACK_ON);
    c5_mclib_track_health(&m, 0.0f, 0, C5_TRACK_GAP);
    c5_mclib_track_health(&m, 2.0f, 0, C5_TRACK_ON);
    c5_mclib_take_health(&m, &h);
    CHECK(h.tracked == 3 && h.drift > 1.99f && h.drift < 2.01f,
          "a gap must keep the reference");

    // An offset off the whole cycle fades; a counted cycle stays
    c5_mclib_init(&m, 0);
    for (i = 0; i < 200000; i++)
        c5_mclib_track_health(&m, 2.0f, 0, C5_TRACK_ON);
    c5_mclib_track_health(&m, 3.0f, 0, C5_TRACK_ON);
    for (i = 0; i < 100000; i++)
        c5_mclib_track_health(&m, 3.0f, 0, C5_TRACK_ON);
    c5_mclib_take_health(&m, &h);
    CHECK(h.drift < 0.01f && h.drift > -0.01f && h.slips == 0,
          "an offset must fade back to the cycle");
    float e = 0.0f;
    for (i = 0; i < 800; i++) {
        e += 0.01f;
        if (e > 3.14159265f)
            e -= 6.2831853f;
        c5_mclib_track_health(&m, e, 0, C5_TRACK_ON);
    }
    for (i = 0; i < 100000; i++)
        c5_mclib_track_health(&m, e, 0, C5_TRACK_ON);
    c5_mclib_take_health(&m, &h);
    CHECK(h.slips == 1 && h.drift > 6.27f && h.drift < 6.29f,
          "a counted cycle must stay counted");
}

static void
test_slip_modes(void)
{
    struct c5_mclib_motor m;
    struct c5_mclib_output out;
    struct c5_mclib_health h;

    setup_z(&m, 1000, 1000);
    c5_mclib_enable(&m, 0);
    c5_mclib_update(&m, 100u, 0.0f, 0.0f, &out);
    c5_mclib_take_health(&m, &h);
    CHECK(h.tracked == 0, "moving mode must not track while holding");

    // Holding still there's no back-EMF to follow: a gap, not a sample
    c5_mclib_slip_mode(&m, C5_SLIP_HOLDING);
    c5_mclib_update(&m, 200u, 0.0f, 0.0f, &out);
    c5_mclib_take_health(&m, &h);
    CHECK(h.tracked == 0 && h.samples == 0,
          "holding still without back-EMF must not be tracked");
    CHECK(m.track_source == 0u, "a gap must not pick an angle source");

    // Once the standstill part is learned, back-EMF from the rotor moving
    // is tracked
    for (uint32_t i = 0; i < 2100u; i++)
        c5_mclib_update(&m, 300u + i, 0.0f, 0.0f, &out);
    m.observer.filtered_injection_a = 0.0f;
    m.observer.filtered_injection_b = 0.0f;
    c5_mclib_take_health(&m, &h);
    m.emf_resid_d = 1.0f;
    m.emf_resid_q = 0.0f;
    m.emf_base_d = -1.0f;
    m.observer.filter_coefficient = 0.0f;
    c5_mclib_update(&m, 5000u, 0.0f, 0.0f, &out);
    c5_mclib_take_health(&m, &h);
    CHECK(h.tracked == 1 && m.track_source == 2u,
          "back-EMF while holding must be tracked");

    c5_mclib_disable(&m);
    c5_mclib_slip_mode(&m, C5_SLIP_ALWAYS);
    c5_mclib_update(&m, 300u, 0.0f, 0.0f, &out);
    c5_mclib_take_health(&m, &h);
    CHECK(h.tracked == 0, "a disabled motor must never track");

    c5_mclib_slip_mode(&m, 9u);
    CHECK(m.slip_mode == C5_SLIP_ALWAYS, "unknown modes clamp to always");
}

static void
test_hold_run_and_current_ramp(void)
{
    static const uint32_t run_current[8] = {
        6631, 8368, 8368, 8368, 8799, 8799, 6200, 8799,
    };
    static const uint32_t hold_current[8] = {
        7065, 7934, 7934, 7934, 8149, 8149, 6850, 8149,
    };
    struct c5_mclib_motor m;
    struct c5_mclib_output out;

    setup_z(&m, 1000, 500);
    set_pi_gains(&m, 5000, 0);
    c5_mclib_enable(&m, 10);
    CHECK(m.mode == MODE_HOLD, "enable must enter HOLD");
    c5_mclib_step(&m, 20);
    CHECK(m.mode == MODE_RUN, "first step must enter RUN");
    expect_u32("configured exponent-4 timeout", m.last_period,
               MOTOR_STOP_TIMEOUT);

    c5_mclib_update(&m, 20u + MOTOR_STOP_TIMEOUT,
                    0.0f, 0.0f, &out);
    CHECK(m.mode == MODE_RUN,
          "stop timeout equality must remain RUN");
    expect_output("timeout equality waveform", &out, 1, run_current);

    c5_mclib_update(&m, 21u + MOTOR_STOP_TIMEOUT,
                    0.0f, 0.0f, &out);
    CHECK(m.mode == MODE_HOLD,
          "stop timeout plus one must enter HOLD");
    expect_float_close("current before ramp", m.active_current,
                       1.0f, 0.0f);
    expect_output("hold transition waveform", &out, 1, run_current);

    c5_mclib_update(&m, 20u + MOTOR_STOP_TIMEOUT + MOTOR_HOLD_DELAY,
                    0.0f, 0.0f, &out);
    expect_float_close("ramp delay equality", m.active_current,
                       1.0f, 0.0f);
    expect_output("ramp equality waveform", &out, 1, run_current);

    c5_mclib_update(&m, 21u + MOTOR_STOP_TIMEOUT + MOTOR_HOLD_DELAY,
                    0.0f, 0.0f, &out);
    CHECK(m.active_current < 1.0f && m.active_current >= 0.5f,
          "ramp starts strictly after hold delay");
    expect_output("first ramp waveform", &out, 1, run_current);

    for (uint32_t i = 0; i < 50000; i++)
        c5_mclib_update(&m,
                        21u + MOTOR_STOP_TIMEOUT + MOTOR_HOLD_DELAY,
                        0.0f, 0.0f, &out);
    CHECK(m.active_current >= 0.5f,
          "current ramp must not cross hold current");
    expect_float_close("current ramp floor", m.active_current,
                       0.5f, 0x1p-20f);
    expect_output("ramp floor waveform", &out, 1, hold_current);

    c5_mclib_step(&m, 22u + MOTOR_STOP_TIMEOUT + MOTOR_HOLD_DELAY);
    CHECK(m.mode == MODE_RUN, "step after hold must restore RUN");
    expect_float_close("step restores run current", m.active_current,
                       1.0f, 0.0f);
    c5_mclib_update(&m,
                    22u + MOTOR_STOP_TIMEOUT + MOTOR_HOLD_DELAY,
                    0.0f, 0.0f, &out);
    expect_output("restored run waveform", &out, 1, run_current);
}

static void
test_acquisition(void)
{
    struct c5_mclib_acq a;
    float ia = NAN, ib = NAN;
    memset(&a, 0xa5, sizeof(a));
    c5_mclib_acq_init(&a);
    for (uint16_t i = 1; i < 2000; i++)
        CHECK(c5_mclib_acquire(&a, 8192, 8192, &ia, &ib) == 0,
              "samples 1..1999 must remain in calibration");
    CHECK(c5_mclib_acquire(&a, 8192, 8192, &ia, &ib) == 1,
          "sample 2000 must install offsets and be admitted");
    expect_u32("calibrated phase A bits", float_bits(ia), 0xbd23d70au);
    expect_u32("calibrated phase B bits", float_bits(ib), 0xbd23d70au);

    CHECK(c5_mclib_acquire(&a, 8292, 8292, &ia, &ib) == 1,
          "ready acquisition must admit samples");
    expect_u32("delta-100 phase A bits", float_bits(ia), 0xbc575c28u);
    expect_u32("delta-100 phase B bits", float_bits(ib), 0xbc575c28u);
    c5_mclib_acq_polarity(&a, 1);
    c5_mclib_acquire(&a, 8292, 8292, &ia, &ib);
    expect_u32("phase A polarity bits", float_bits(ia), 0x3c575c28u);
    expect_u32("phase B unchanged polarity bits", float_bits(ib),
               0xbc575c28u);
    c5_mclib_acq_polarity(&a, 2);
    c5_mclib_acquire(&a, 8292, 8292, &ia, &ib);
    expect_u32("phase A restored polarity bits", float_bits(ia),
               0xbc575c28u);
    expect_u32("phase B polarity bits", float_bits(ib), 0x3c575c28u);

    c5_mclib_acq_init(&a);
    CHECK(c5_mclib_acquire(&a, 8192, 8192, &ia, &ib) == 0,
          "acquisition reinit must restart calibration");

    c5_mclib_acq_init(&a);
    int16_t raw = 0;
    for (uint16_t i = 0; i < 2000; i++) {
        raw = (int16_t)(8192 + ((i * 37u) % 257u) - 128);
        uint8_t admitted = c5_mclib_acquire(&a, raw, raw, &ia, &ib);
        CHECK(admitted == (i == 1999),
              "nonconstant calibration admission boundary");
    }
    expect_u32("shift-8 IIR phase A bits", float_bits(ia), 0xbca07ae1u);
    expect_u32("shift-8 IIR phase B bits", float_bits(ib), 0xbca07ae1u);
}

static uint32_t
prepare_xy_period(struct c5_mclib_motor *m, uint8_t direction,
                  uint32_t period)
{
    setup_xy(m, 0, 1000, 1000);
    c5_mclib_direction(m, direction);
    c5_mclib_enable(m, 0);
    c5_mclib_step(m, 10);
    c5_mclib_step(m, 10u + period);
    return 10u + period;
}

static void
test_xy_crossover_resonance_and_limits(void)
{
    static const uint32_t enter_fast[8] = {
        1472, 13527, 13527, 13527, 11957, 11957, 3042, 11957,
    };
    static const uint32_t stay_slow[8] = {
        2487, 12512, 12512, 12512, 10848, 10848, 4151, 10848,
    };
    static const uint32_t retain_fast[8] = {
        1334, 13665, 13665, 13665, 11765, 11765, 3234, 11765,
    };
    struct c5_mclib_motor m;
    struct c5_mclib_output out;
    uint32_t now = prepare_xy_period(&m, 1, 2242);
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    CHECK(m.fast_mode == 1, "XY enters fast mode below 2243");
    expect_output("crossover 2242 waveform", &out, 1, enter_fast);

    now = prepare_xy_period(&m, 1, 2243);
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    CHECK(m.fast_mode == 0, "XY does not enter fast mode at 2243");
    expect_output("crossover 2243 waveform", &out, 1, stay_slow);

    now = prepare_xy_period(&m, 1, 2242);
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    c5_mclib_step(&m, now + 2443u);
    now += 2443u;
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    CHECK(m.fast_mode == 1, "XY retains fast mode at 2443");
    expect_output("crossover 2443 waveform", &out, 1, retain_fast);
    c5_mclib_step(&m, now + 2444u);
    now += 2444u;
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    CHECK(m.fast_mode == 0, "XY exits fast mode above 2443");
    // Leaving fast mode carries on from the voltage it applied (the stock
    // code jumped ~2200 counts on phase B here)
    expect_output("crossover 2444 waveform", &out, 1, retain_fast);

    const uint8_t slots[] = { 1, 2, 4 };
    for (uint8_t direction = 0; direction < 2; direction++) {
        for (uint8_t i = 0; i < ARRAY_SIZE(slots); i++) {
            struct c5_mclib_motor baseline, damped;
            struct c5_mclib_output base_out, damped_out;
            uint8_t tdx = slots[i];

            now = prepare_xy_period(&baseline, direction, 2468);
            prepare_xy_period(&damped, direction, 2468);
            c5_mclib_resonance(&damped, tdx, 500, 300, 1700);
            c5_mclib_update(&baseline, now, 0.0f, 0.0f, &base_out);
            c5_mclib_update(&damped, now, 0.0f, 0.0f, &damped_out);
            CHECK(!outputs_equal(&base_out, &damped_out),
                  "TDX slots 1/2/4 must affect the output");

            struct c5_mclib_motor selected_phase, unselected_phase;
            struct c5_mclib_output selected_out, unselected_out;
            prepare_xy_period(&selected_phase, direction, 2468);
            prepare_xy_period(&unselected_phase, direction, 2468);
            if (direction) {
                c5_mclib_resonance(&selected_phase, tdx,
                                    500, 900, 1700);
                c5_mclib_resonance(&unselected_phase, tdx,
                                    500, 300, 900);
            } else {
                c5_mclib_resonance(&selected_phase, tdx,
                                    500, 300, 900);
                c5_mclib_resonance(&unselected_phase, tdx,
                                    500, 900, 1700);
            }
            c5_mclib_update(&selected_phase, now,
                            0.0f, 0.0f, &selected_out);
            c5_mclib_update(&unselected_phase, now,
                            0.0f, 0.0f, &unselected_out);
            CHECK(!outputs_equal(&damped_out, &selected_out),
                  "changing the direction-selected TDX phase must matter");
            CHECK(outputs_equal(&damped_out, &unselected_out),
                  "changing the unselected TDX phase must not matter");
        }
    }

    struct c5_mclib_motor baseline, ignored;
    struct c5_mclib_output base_out, ignored_out;
    now = prepare_xy_period(&baseline, 1, 2468);
    prepare_xy_period(&ignored, 1, 2468);
    c5_mclib_resonance(&ignored, 6, 5000, 300, 1700);
    c5_mclib_update(&baseline, now, 0.0f, 0.0f, &base_out);
    c5_mclib_update(&ignored, now, 0.0f, 0.0f, &ignored_out);
    CHECK(outputs_equal(&base_out, &ignored_out),
          "TDX values at or above 6 must be ignored");

    setup_z(&m, 100000, 100000);
    set_pi_gains(&m, 1000000, 1000000);
    c5_mclib_enable(&m, 0);
    c5_mclib_step(&m, 20000);
    c5_mclib_update(&m, 20000, -1000.0f, 1000.0f, &out);
    check_pwm_shape("limited high-error waveform", &out);
    float normalized[2];
    for (uint8_t phase = 0; phase < 2; phase++) {
        const uint32_t *v = &out.compare[phase * 4];
        uint32_t primary = (out.signs & (1u << phase)) ? v[1] : v[0];
        normalized[phase] = (float)primary / 7500.0f - 1.0f;
    }
    float norm_squared = normalized[0] * normalized[0]
        + normalized[1] * normalized[1];
    float normalized_limit = 23.99f / 24.0f;
    CHECK(norm_squared <= normalized_limit * normalized_limit + 0.001f,
          "circular voltage limit must bound the phase vector");
    CHECK(norm_squared > 0.90f,
          "high-error vector must exercise the PI/circular limit");
}

static void
expect_disabled_untouched(const char *name, struct c5_mclib_motor *m,
                          uint32_t now)
{
    struct c5_mclib_output out;
    fill_output(&out);
    CHECK(c5_mclib_update(m, now, 0.0f, 0.0f, &out) == 0, name);
    CHECK(output_is_sentinel(&out),
          "disabled update must not touch output storage");
    CHECK(c5_mclib_stalled(m) == 0,
          "disabled motor must not expose stall");
}

static void
test_disable_admission(void)
{
    struct c5_mclib_motor m;
    struct c5_mclib_output out;

    memset(&m, 0xa5, sizeof(m));
    c5_mclib_init(&m, 2);
    c5_mclib_disable(&m);
    expect_disabled_untouched("disable before configuration", &m, 0);

    setup_z(&m, 1000, 1000);
    c5_mclib_enable(&m, 0);
    c5_mclib_disable(&m);
    expect_disabled_untouched("disable from HOLD", &m, 0);

    setup_z(&m, 1000, 1000);
    c5_mclib_enable(&m, 0);
    c5_mclib_step(&m, 20000);
    c5_mclib_disable(&m);
    expect_disabled_untouched("disable from RUN", &m, 20000);
    expect_disabled_untouched("disable persists without re-enable", &m,
                              20001);
    c5_mclib_enable(&m, 20001);
    CHECK(c5_mclib_update(&m, 20001, 0.0f, 0.0f, &out) == 1,
          "explicit enable must restore update admission");

    uint32_t now = prepare_xy_period(&m, 1, 2242);
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    CHECK(m.fast_mode == 1, "fast setup for disable test");
    c5_mclib_disable(&m);
    expect_disabled_untouched("disable from fast RUN", &m, now);
}

static void
test_retained_fast_history(void)
{
    struct c5_mclib_motor retained, fresh;
    struct c5_mclib_output before, after, fresh_out;
    setup_xy(&retained, 0, 1000, 1000);
    c5_mclib_stall_threshold(&retained, 1000);
    c5_mclib_enable(&retained, 0);
    uint32_t now = step_many(&retained, 0, 20000, 264);
    c5_mclib_step(&retained, now + 2242u);
    now += 2242u;
    c5_mclib_update(&retained, now, 0.0f, 0.0f, &before);
    CHECK(retained.fast_mode == 1 && retained.quarter_count >= 17,
          "setup must enter fast mode with quarter history");

    uint8_t quarters = retained.quarter_count;
    c5_mclib_disable(&retained);
    CHECK(retained.fast_mode == 1 && retained.quarter_count == quarters,
          "disable must retain fast and quarter history");
    c5_mclib_enable(&retained, now);
    c5_mclib_update(&retained, now, 0.0f, 0.0f, &after);
    CHECK(retained.fast_mode == 1 && retained.quarter_count == quarters,
          "rapid re-enable must retain short-period history");
    CHECK(c5_mclib_stalled(&retained) == 1,
          "retained quarter history may immediately expose stall");

    setup_xy(&fresh, 0, 1000, 1000);
    c5_mclib_enable(&fresh, now);
    c5_mclib_update(&fresh, now, 0.0f, 0.0f, &fresh_out);
    CHECK(!outputs_equal(&after, &fresh_out),
          "retained-history waveform must differ from a cold enable");

    c5_mclib_update(&retained, now + 37501u, 0.0f, 0.0f, &after);
    CHECK(retained.fast_mode == 0 && retained.quarter_count == 0,
          "slow update must clear retained fast/quarter history");
    CHECK(c5_mclib_stalled(&retained) == 0,
          "slow update must gate retained stall");
}

static void
test_pi_saturation_reversal_recovery(void)
{
    static const uint32_t positive_saturated[8] = {
        2198, 12801, 12801, 12801, 12801, 12801, 2198, 12801,
    };
    static const uint32_t reversed_through_zero[8] = {
        7799, 8394, 7200, 7799, 7200, 7799, 7799, 8394,
    };
    static const uint32_t negative_saturated[8] = {
        12801, 12801, 2198, 12801, 2198, 12801, 12801, 12801,
    };
    static const uint32_t recovered_through_zero[8] = {
        7200, 7799, 7799, 8394, 7799, 8394, 7200, 7799,
    };
    struct c5_mclib_motor m;
    struct c5_mclib_output out;

    setup_z(&m, 1000, 1000);
    set_pi_gains(&m, 0, 100);
    c5_mclib_enable(&m, 0);

    for (uint16_t i = 0; i < 300; i++)
        c5_mclib_update(&m, 0, 0.0f, 0.0f, &out);
    expect_output("PI positive saturation", &out, 1,
                  positive_saturated);
    for (uint16_t i = 0; i < 100; i++)
        c5_mclib_update(&m, 0, 0.0f, 0.0f, &out);
    expect_output("PI clipped positive plateau", &out, 1,
                  positive_saturated);

    // These currents transform to d=0 and q just below 2 at the enabled
    // 45-degree command angle, reversing the one-amp q-axis error.
    for (uint16_t i = 0; i < 240; i++)
        c5_mclib_update(&m, 0,
                        -0x1.6a09e6p+0f, 0x1.6a09e2p+0f, &out);
    expect_output("PI reversal through zero", &out, 2,
                  reversed_through_zero);
    for (uint16_t i = 0; i < 260; i++)
        c5_mclib_update(&m, 0,
                        -0x1.6a09e6p+0f, 0x1.6a09e2p+0f, &out);
    expect_output("PI negative saturation", &out, 2,
                  negative_saturated);
    for (uint16_t i = 0; i < 100; i++)
        c5_mclib_update(&m, 0,
                        -0x1.6a09e6p+0f, 0x1.6a09e2p+0f, &out);
    expect_output("PI clipped negative plateau", &out, 2,
                  negative_saturated);

    for (uint16_t i = 0; i < 240; i++)
        c5_mclib_update(&m, 0, 0.0f, 0.0f, &out);
    expect_output("PI recovery through zero", &out, 1,
                  recovered_through_zero);
    for (uint16_t i = 0; i < 240; i++)
        c5_mclib_update(&m, 0, 0.0f, 0.0f, &out);
    expect_output("PI recovered positive saturation", &out, 1,
                  positive_saturated);
}


static void
test_zero_period_steps(void)
{
    static const uint32_t zero_period[8] = {
        7171, 7828, 7828, 7828, 14989, 14989, 10, 14989,
    };
    struct c5_mclib_motor m;
    struct c5_mclib_output out;

    setup_xy(&m, 0, 1000, 1000);
    c5_mclib_direction(&m, 1);
    c5_mclib_enable(&m, 100);
    c5_mclib_step(&m, 100);
    c5_mclib_step(&m, 100);
    expect_u32("same-timestamp XY period", m.last_period, 0);
    CHECK(c5_mclib_update(&m, 100, 0.0f, 0.0f, &out) == 1,
          "zero-period XY update must be defined");
    expect_output("zero-period XY UDIV/interpolation waveform",
                  &out, 1, zero_period);
}

static float
phase_angle(uint16_t phase)
{
    return (float)phase * 0x1.921fb8p-14f;
}

static void
test_next_step_interpolation(void)
{
    struct c5_mclib_motor m;
    struct c5_mclib_output out;
    const uint32_t period = 20000;

    setup_z(&m, 1000, 1000);
    c5_mclib_direction(&m, 1);
    c5_mclib_enable(&m, 0);
    uint32_t now = step_many(&m, 0, period, 4);
    uint16_t phase = m.phase, inc = m.phase_increment;

    // Slowing down: the next step is two periods away, so halfway through
    // the last period the angle is a quarter of the way to it.
    c5_mclib_next_step(&m, now + 2 * period, C5_NEXT_AT);
    c5_mclib_update(&m, now + period / 2, 0.0f, 0.0f, &out);
    expect_float_close("slowing step quarter way", m.command_angle,
                       phase_angle(phase + inc / 4), 1e-6f);
    c5_mclib_update(&m, now + period, 0.0f, 0.0f, &out);
    expect_float_close("slowing step halfway", m.command_angle,
                       phase_angle(phase + inc / 2), 1e-6f);

    // Without the next step's time it assumes the period repeats
    c5_mclib_next_step(&m, 0, C5_NEXT_UNKNOWN);
    c5_mclib_update(&m, now + period / 2, 0.0f, 0.0f, &out);
    expect_float_close("unknown next step halfway", m.command_angle,
                       phase_angle(phase + inc / 2), 1e-6f);

    // Last queued step: hold on it rather than run past
    c5_mclib_next_step(&m, 0, C5_NEXT_NONE);
    c5_mclib_update(&m, now + period, 0.0f, 0.0f, &out);
    expect_float_close("no next step holds", m.command_angle,
                       phase_angle(phase), 1e-6f);

    // A step forgets the old next step
    c5_mclib_step(&m, now + period);
    expect_u32("step resets next state", m.next_state, C5_NEXT_UNKNOWN);

    // Reversal: the next step goes back, so the angle heads back too
    now += period;
    phase = m.phase;
    c5_mclib_direction(&m, 0);
    c5_mclib_next_step(&m, now + period, C5_NEXT_AT);
    c5_mclib_update(&m, now + period / 2, 0.0f, 0.0f, &out);
    expect_float_close("reversing step halfway", m.command_angle,
                       phase_angle(phase - inc / 2), 1e-6f);

    // Past the scheduled time it stops just short of the next step
    c5_mclib_update(&m, now + 3 * period, 0.0f, 0.0f, &out);
    expect_float_close("late step clamps", m.command_angle,
                       phase_angle(phase - inc + 1), 1e-6f);
}

// An X motor (1.7 ohm, 2.6 mH, 50 pole pairs) with a load, driven up to
// speed (mm/s), along at it and back to a stop. Returns the most current
// while slowing down; slipped is set if it ended elsewhere.
static float
run_loaded_move(float speed, float accel, float load, uint8_t *slipped)
{
    struct c5_mclib_motor m;
    struct c5_mclib_output out;
    const double step = 40.4 / 3200., dt = 5e-6, ke = 0.1729;
    const double ramp = speed / accel, cruise = 0.05, start = 0.05;
    const double ramp_dist = 0.5 * accel * ramp * ramp;
    const double total = 2. * ramp_dist + speed * cruise;
    const uint32_t steps = (uint32_t)(total / step);
    double ia = 0., ib = 0., omega = 0.;
    double theta = 0.75 * M_PI;     // rotor at rest, a quarter turn ahead
    double origin = theta;
    float peak = 0.0f;
    uint32_t done = 0;

    memset(&m, 0, sizeof(m));
    c5_mclib_init(&m, 0);
    c5_mclib_configure(&m, 1700, 2600, 172900);
    c5_mclib_microstep(&m, 1, 4);
    c5_mclib_current(&m, 1800, 1500);
    c5_mclib_feedforward(&m, 100);
    c5_mclib_direction(&m, 1);
    c5_mclib_enable(&m, 0);

    double due = -1.;
    for (uint32_t k = 1; k * 5e-5 < start + 2. * ramp + cruise + 0.05; k++) {
        double t = k * 5e-5;
        while (done < steps) {
            if (due < 0.) {
                double x = (done + 0.5) * step;
                if (x < ramp_dist)
                    due = sqrt(2. * x / accel);
                else if (x < total - ramp_dist)
                    due = ramp + (x - ramp_dist) / speed;
                else
                    due = 2. * ramp + cruise
                        - sqrt(2. * fmax(total - x, 0.) / accel);
                due += start;
                c5_mclib_next_step(&m, (uint32_t)(due * 1e8), C5_NEXT_AT);
            }
            if (due > t)
                break;
            c5_mclib_step(&m, (uint32_t)(due * 1e8));
            due = -1.;
            if (++done == steps)
                c5_mclib_next_step(&m, 0, C5_NEXT_NONE);
        }
        c5_mclib_update(&m, (uint32_t)(t * 1e8), ia, ib, &out);
        for (uint8_t i = 0; i < 10; i++) {
            double s = sin(theta), c = cos(theta);
            ia += dt * (m.previous_voltage_a - 1.7 * ia + ke * omega * s)
                / 0.0026;
            ib += dt * (m.previous_voltage_b - 1.7 * ib - ke * omega * c)
                / 0.0026;
            double friction = fabs(omega) > 0.05
                ? copysign(0.03, omega) : 0.03 * omega / 0.05;
            omega += dt * (ke * (ib * c - ia * s) - 4e-4 * omega - friction
                           - load) / 2.8e-5;
            theta += dt * omega * 50.;
        }
        if (t > start + ramp + cruise)
            peak = fmaxf(peak, (float)hypot(ia, ib));
    }
    *slipped = fabs(theta - origin - steps * (M_PI / 32.)) > M_PI;
    return peak;
}

static void
test_loaded_moves(void)
{
    uint8_t slipped;
    // Above ~380 mm/s the voltage can't drive the whole 1.8 A. Slowing down
    // from there used to overshoot it to 2.2 A and more.
    static const float speeds[] = { 200.f, 420.f, 500.f, 550.f, 600.f };
    for (uint8_t i = 0; i < ARRAY_SIZE(speeds); i++) {
        float peak = run_loaded_move(speeds[i], 10000.f, 0.0f, &slipped);
        CHECK(!slipped, "an unloaded move must not slip");
        if (peak > 2.0f) {
            fprintf(stderr, "slowing from %.0f mm/s: %.2f A\n",
                    (double)speeds[i], (double)peak);
            failures++;
        }
    }
    // and the load it held before still has to fit
    run_loaded_move(300.f, 10000.f, 0.20f, &slipped);
    CHECK(!slipped, "0.20 Nm at 300 mm/s must hold");
    run_loaded_move(550.f, 10000.f, 0.19f, &slipped);
    CHECK(!slipped, "0.19 Nm at 550 mm/s must hold");
    run_loaded_move(600.f, 10000.f, 0.16f, &slipped);
    CHECK(!slipped, "0.16 Nm at 600 mm/s must hold");
    run_loaded_move(300.f, 10000.f, 0.30f, &slipped);
    CHECK(slipped, "more than the motor's torque must slip");
}

// The correction for one table harmonic, as vfa_correction sends it: lead
// for the current loop, angle run ahead by the delay
static float
compensated(const struct c5_mclib_motor *m, float k, float omega, float sp,
            float cp)
{
    float x = k * omega * m->inductance / m->d_pi.kp;
    float angle = k * (m->command_angle + omega * m->vfa_delay);
    return (sp - x * cp) * sinf(angle) + (cp + x * sp) * cosf(angle);
}

static void
test_ripple_correction(void)
{
    struct c5_mclib_motor m;
    struct c5_mclib_output out;
    // exponent 4: 64 steps per electrical cycle, so 20000-tick steps at
    // 100MHz run the electrical angle at 100e6 / (20000 * 64) = 78.125 Hz
    const uint32_t period = 20000;
    const float omega = 2.0f * (float)M_PI * 78.125f;

    setup_z(&m, 1000, 1000);
    c5_mclib_direction(&m, 1);
    c5_mclib_enable(&m, 0);
    expect_float_close("default delay", m.vfa_delay, 75e-6f, 1e-9f);
    c5_mclib_ripple(&m, 4, 1, 0, 1, 50000, 50, 0);
    CHECK(m.ripple_active, "a ripple table turns correction on");
    c5_mclib_update(&m, 20, 0.0f, 0.0f, &out);
    expect_float_close("no correction while holding", m.reference_d,
                       0.0f, 1e-9f);

    uint32_t now = step_many(&m, 0, period, 3);
    c5_mclib_next_step(&m, now + period, C5_NEXT_AT);
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    expect_float_close("one point, compensated", m.reference_d,
                       -compensated(&m, 4.0f, omega, 0.05f, 0.0f), 3e-4f);

    // The delay runs the angle ahead; with none, only the lead is left
    c5_mclib_vfa_delay(&m, 0);
    c5_mclib_update(&m, now + 1, 0.0f, 0.0f, &out);
    float x = 4.0f * omega * m.inductance / m.d_pi.kp;
    float angle = 4.0f * m.command_angle;
    expect_float_close("lead without delay", m.reference_d,
                       -0.05f * (sinf(angle) + x * cosf(angle)), 3e-4f);
    CHECK(x > 0.05f, "the lead must be measurable at 78 Hz");
    c5_mclib_vfa_delay(&m, 120000);
    expect_float_close("delay in ns", m.vfa_delay, 120e-6f, 1e-9f);

    // Past a table's last point (40, 50 Hz) its last value holds
    c5_mclib_ripple(&m, 4, 1, 0, 2, 40000, 30, 0);
    c5_mclib_ripple(&m, 4, 1, 1, 2, 50000, 50, 0);
    c5_mclib_update(&m, now + 2, 0.0f, 0.0f, &out);
    expect_float_close("last point holds above the table", m.reference_d,
                       -compensated(&m, 4.0f, omega, 0.05f, 0.0f), 3e-4f);
    // Below a table's first point (100, 200 Hz) its first value holds
    c5_mclib_ripple(&m, 4, 1, 0, 2, 100000, 50, 0);
    c5_mclib_ripple(&m, 4, 1, 1, 2, 200000, 30, 0);
    c5_mclib_update(&m, now + 3, 0.0f, 0.0f, &out);
    expect_float_close("first point holds below the table", m.reference_d,
                       -compensated(&m, 4.0f, omega, 0.05f, 0.0f), 3e-4f);

    // Two points: 60 Hz 50 mA at 0, 100 Hz 50 mA at pi/2; 78.125 Hz is
    // 45% of the way, so sin part 27.5 mA and cos part 22.5 mA
    c5_mclib_ripple(&m, 4, 1, 0, 2, 60000, 50, 0);
    c5_mclib_ripple(&m, 4, 1, 1, 2, 100000, 50, 1571);
    c5_mclib_update(&m, now + 4, 0.0f, 0.0f, &out);
    expect_float_close("interpolated correction", m.reference_d,
                       -compensated(&m, 4.0f, omega, 0.0275f, 0.0225f),
                       3e-4f);

    // Reverse has its own (empty) table
    c5_mclib_direction(&m, 0);
    c5_mclib_update(&m, now + 5, 0.0f, 0.0f, &out);
    expect_float_close("reverse table empty", m.reference_d, 0.0f, 1e-9f);

    c5_mclib_ripple(&m, 4, 1, 0, 0, 0, 0, 0);
    CHECK(!m.ripple_active, "count 0 clears the table");
    c5_mclib_ripple(&m, 9, 1, 0, 1, 50000, 50, 0);
    c5_mclib_ripple(&m, 4, 1, 3, 2, 50000, 50, 0);
    CHECK(!m.ripple_active, "bad harmonic or index is ignored");
}

static void
test_ripple_replaces_stock_damping(void)
{
    struct c5_mclib_motor m;
    struct c5_mclib_output out;
    const uint32_t period = 20000; // 78.125 Hz electrical

    setup_xy(&m, 0, 1000, 1000);
    c5_mclib_direction(&m, 1);
    c5_mclib_enable(&m, 0);
    c5_mclib_resonance(&m, 4, 40, 0, 0);
    CHECK(m.ripple_active, "stock damping alone turns correction on");
    uint32_t now = step_many(&m, 0, period, 3);
    c5_mclib_next_step(&m, now + period, C5_NEXT_AT);
    c5_mclib_update(&m, now, 0.0f, 0.0f, &out);
    // Stock damping is as it always was: no lead, no delay
    expect_float_close("stock damping applies without a table",
                       m.reference_d, -0.04f * sinf(4.0f * m.command_angle),
                       2e-4f);

    // A zero table takes harmonic 4 over at every speed, even far outside
    // its points
    c5_mclib_ripple(&m, 4, 1, 0, 2, 10000, 0, 0);
    c5_mclib_ripple(&m, 4, 1, 1, 2, 20000, 0, 0);
    c5_mclib_update(&m, now + 1, 0.0f, 0.0f, &out);
    expect_float_close("a table replaces stock damping", m.reference_d,
                       0.0f, 1e-9f);

    // Clearing the table hands harmonic 4 back to stock damping
    c5_mclib_ripple(&m, 4, 1, 0, 0, 0, 0, 0);
    c5_mclib_update(&m, now + 2, 0.0f, 0.0f, &out);
    expect_float_close("stock damping returns without the table",
                       m.reference_d, -0.04f * sinf(4.0f * m.command_angle),
                       2e-4f);
    c5_mclib_resonance(&m, 4, 0, 0, 0);
    CHECK(!m.ripple_active, "no table and no damping turns it off");
}

static void
test_stock_boot_microstep_defaults(void)
{
    struct c5_mclib_motor m;

    c5_mclib_init(&m, 0);
    c5_mclib_direction(&m, 1);
    c5_mclib_step(&m, 0);
    expect_u32("XY boot phase increment", m.phase, 8192u + 512u);
    c5_mclib_enable(&m, 0);
    c5_mclib_step(&m, 0);
    expect_u32("XY boot stop timeout", m.last_period, 8333333u << 3);

    c5_mclib_init(&m, 2);
    c5_mclib_direction(&m, 1);
    c5_mclib_step(&m, 0);
    expect_u32("Z boot phase increment", m.phase, 8192u + 1024u);
    c5_mclib_enable(&m, 0);
    c5_mclib_step(&m, 0);
    expect_u32("Z boot stop timeout", m.last_period, 8333333u << 4);
}

static void
test_nonfinite_control_faults(void)
{
    struct c5_mclib_motor m;
    struct c5_mclib_output out;

    setup_z(&m, 1000, 1000);
    c5_mclib_enable(&m, 0);
    m.q_pi.integral = NAN;
    CHECK(c5_mclib_update(&m, 0, 0.0f, 0.0f, &out) == 2,
          "NaN control state must report an invalid-output fault");

    setup_z(&m, 1000, 1000);
    c5_mclib_enable(&m, 0);
    CHECK(c5_mclib_update(&m, 0, INFINITY, INFINITY, &out) == 2,
          "infinite currents must report an invalid-output fault");
}

int
main(void)
{
    test_reference_waveforms();
    test_electrical_cycle();
    test_stall_gating_and_wrap();
    test_health_counters();
    test_slip_tracking();
    test_slip_gaps();
    test_slip_modes();
    test_hold_run_and_current_ramp();
    test_acquisition();
    test_xy_crossover_resonance_and_limits();
    test_disable_admission();
    test_retained_fast_history();
    test_pi_saturation_reversal_recovery();
    test_zero_period_steps();
    test_next_step_interpolation();
    test_loaded_moves();
    test_ripple_correction();
    test_ripple_replaces_stock_damping();
    test_stock_boot_microstep_defaults();
    test_nonfinite_control_faults();
    return failures ? 1 : 0;
}
