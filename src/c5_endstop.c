// Creator 5 end stop handling.
//
// Copyright (C) 2016-2021  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_C5_LEVELBOARD
#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // struct gpio
#include "board/internal.h" // GPIO
#include "board/irq.h" // irq_disable
#if CONFIG_C5_LEVELBOARD
#include "c5_levelboard.h" // c5_levelboard_cancel
#endif
#if CONFIG_C5_EBOARD
#include "c5_eboard.h" // c5_eboard_arm
#endif
#include "command.h" // DECL_COMMAND
#include "sched.h" // struct timer
#include "trsync.h" // trsync_do_trigger

struct endstop {
    struct timer time;
    struct gpio_in pin;
    uint32_t rest_time, sample_time, nextwake;
    struct trsync *ts;
    uint8_t flags, sample_count, trigger_count, trigger_reason;
};

enum { ESF_PIN_HIGH=1<<0, ESF_HOMING=1<<1, ESF_PROBE_START=1<<2 };

static uint_fast8_t endstop_oversample_event(struct timer *t);
static uint_fast8_t endstop_oversample_event_with_value(struct timer *t,
                                                        uint8_t val);

#if CONFIG_C5_EBOARD
static uint8_t
c5_endstop_is_probe(struct gpio_in pin)
{
    return pin.regs == GPIOG && pin.bit == GPIO2BIT(GPIO('G', 0));
}
#endif

static uint8_t
c5_endstop_read(struct gpio_in pin)
{
#if CONFIG_C5_LEVELBOARD
    if (pin.regs == GPIOD && pin.bit == GPIO2BIT(GPIO('D', 0)))
        return c5_levelboard_eddy_state();
#elif CONFIG_C5_EBOARD
    if (c5_endstop_is_probe(pin))
        return c5_eboard_eddy_state();
#endif
    return gpio_in_read(pin);
}

// Timer callback for an end stop
static uint_fast8_t
endstop_event(struct timer *t)
{
    struct endstop *e = container_of(t, struct endstop, time);
#if CONFIG_C5_EBOARD
    // At the clock the move starts, not when the command comes: the nozzle
    // can still be on the bed from the last touch then
    if (e->flags & ESF_PROBE_START) {
        e->flags &= ~ESF_PROBE_START;
        c5_eboard_probe_start();
    }
#endif
    uint8_t val = c5_endstop_read(e->pin);
    uint32_t nextwake = e->time.waketime + e->rest_time;
    if ((val ? ~e->flags : e->flags) & ESF_PIN_HIGH) {
        // No match - reschedule for the next attempt
        e->time.waketime = nextwake;
        return SF_RESCHEDULE;
    }
    e->nextwake = nextwake;
    e->time.func = endstop_oversample_event;
#if CONFIG_C5_LEVELBOARD
    return endstop_oversample_event_with_value(t, val);
#else
    return endstop_oversample_event(t);
#endif
}

// Timer callback for an end stop that is sampling extra times
static uint_fast8_t
endstop_oversample_event_with_value(struct timer *t, uint8_t val)
{
    struct endstop *e = container_of(t, struct endstop, time);
    if ((val ? ~e->flags : e->flags) & ESF_PIN_HIGH) {
        // No longer matching - reschedule for the next attempt
        e->time.func = endstop_event;
        e->time.waketime = e->nextwake;
        e->trigger_count = e->sample_count;
        return SF_RESCHEDULE;
    }
    uint8_t count = e->trigger_count - 1;
    if (!count) {
        trsync_do_trigger(e->ts, e->trigger_reason);
        return SF_DONE;
    }
    e->trigger_count = count;
    e->time.waketime += e->sample_time;
    return SF_RESCHEDULE;
}

static uint_fast8_t
endstop_oversample_event(struct timer *t)
{
    struct endstop *e = container_of(t, struct endstop, time);
    return endstop_oversample_event_with_value(t, c5_endstop_read(e->pin));
}

static struct gpio_in
c5_endstop_setup(uint32_t pin, int32_t pull_up)
{
#if CONFIG_C5_LEVELBOARD
    // PD0 is only a virtual eddy endstop. It is also BOOT0, so configuring
    // the requested input pull-up would select the ROM bootloader on reset.
    if (pin == GPIO('D', 0))
        return (struct gpio_in) { .regs=GPIOD, .bit=GPIO2BIT(pin) };
#endif
#if CONFIG_C5_EBOARD
    if (pin == GPIO('G', 0))
        return (struct gpio_in) { .regs=GPIOG, .bit=GPIO2BIT(pin) };
#endif
    return gpio_in_setup(pin, pull_up);
}

void
command_config_endstop(uint32_t *args)
{
    struct endstop *e = oid_alloc(args[0], command_config_endstop, sizeof(*e));
    e->pin = c5_endstop_setup(args[1], args[2]);
}
DECL_COMMAND(command_config_endstop, "config_endstop oid=%c pin=%c pull_up=%c");

// Home an axis
void
command_endstop_home(uint32_t *args)
{
    struct endstop *e = oid_lookup(args[0], command_config_endstop);
    sched_del_timer(&e->time);
    e->time.waketime = args[1];
    e->sample_time = args[2];
    e->sample_count = args[3];
    if (!e->sample_count) {
        // Disable end stop checking
        e->ts = NULL;
        e->flags = 0;
#if CONFIG_C5_LEVELBOARD
        c5_levelboard_cancel();
#elif CONFIG_C5_EBOARD
        if (c5_endstop_is_probe(e->pin))
            c5_eboard_probe_end();
#endif
        return;
    }
#if CONFIG_C5_EBOARD
    c5_eboard_arm();
#endif
    e->rest_time = args[4];
    e->time.func = endstop_event;
    e->trigger_count = e->sample_count;
    e->flags = ESF_HOMING | (args[5] ? ESF_PIN_HIGH : 0);
#if CONFIG_C5_EBOARD
    if (c5_endstop_is_probe(e->pin))
        e->flags |= ESF_PROBE_START;
#endif
    e->ts = trsync_oid_lookup(args[6]);
    e->trigger_reason = args[7];
    sched_add_timer(&e->time);
}
DECL_COMMAND(command_endstop_home,
             "endstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c"
             " rest_ticks=%u pin_value=%c trsync_oid=%c trigger_reason=%c");

void
command_endstop_recover_state(uint32_t *args)
{
    struct endstop *e = oid_lookup(args[0], command_config_endstop);
    irq_disable();
    sched_del_timer(&e->time);
    e->trigger_count = e->sample_count;
    e->flags = 0;
    e->ts = NULL;
#if CONFIG_C5_LEVELBOARD
    c5_levelboard_recover();
#elif CONFIG_C5_EBOARD
    if (c5_endstop_is_probe(e->pin))
        c5_eboard_probe_end();
    c5_eboard_arm();
#endif
    irq_enable();
}
DECL_COMMAND(command_endstop_recover_state, "endstop_recover_state oid=%c");

void
command_endstop_query_state(uint32_t *args)
{
    uint8_t oid = args[0];
    struct endstop *e = oid_lookup(oid, command_config_endstop);

    irq_disable();
    uint8_t eflags = e->flags;
    uint32_t nextwake = e->nextwake;
    irq_enable();

    sendf("endstop_state oid=%c homing=%c next_clock=%u pin_value=%c"
          , oid, !!(eflags & ESF_HOMING), nextwake, c5_endstop_read(e->pin));
}
DECL_COMMAND(command_endstop_query_state, "endstop_query_state oid=%c");
