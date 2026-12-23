/*
 * Host tests for components/presence_hold - no ESP-IDF or hardware needed:
 *   cc -std=gnu11 -Wall -Wextra -I components/presence_hold/include \
 *      components/presence_hold/src/presence_hold.c test/host/test_presence_hold.c -lm -o /tmp/t && /tmp/t
 *
 * A simulated LD2450 (10 frames per second, position noise) feeds the real module. The
 * room applies the same rules as shs_on_state_change(): presence starts with a counted
 * target, the hold can only extend it, and the 30 s occupancy delay runs after that.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "presence_hold.h"

#define DELAY_MS 30000

typedef struct { bool here; double x, y, nx, ny; } dot_t;

static presence_hold_t hold;
static uint32_t now_ms;
static dot_t dots[3];
static double noise_mm;
static bool presence;
static uint32_t last_raw_ms;
static int count;
static presence_hold_target_t last_points[3];
static int last_count;
static bool in_printer_zone(int16_t x, int16_t y);
static bool printer_zone, exclude_zone;
static int failures;

static double gauss(void) {
    double u = (rand() + 1.0) / (RAND_MAX + 2.0), v = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2 * log(u)) * cos(2 * M_PI * v);
}

static void room_reset(uint16_t limit_s, uint32_t start_ms) {
    memset(&hold, 0, sizeof(hold));
    memset(dots, 0, sizeof(dots));
    presence_hold_set_limit(&hold, limit_s);
    now_ms = start_ms;
    noise_mm = 40;
    printer_zone = exclude_zone = false;
    presence = false;
    count = last_count = 0;
}

static void frame(void) {
    presence_hold_target_t p[3];
    int n = 0;
    now_ms += 100;
    memset(p, 0, sizeof(p));
    for (int i = 0; i < 3; i++) {
        if (!dots[i].here) continue;
        dots[i].nx = 0.8 * dots[i].nx + 0.6 * noise_mm * gauss();
        dots[i].ny = 0.8 * dots[i].ny + 0.6 * noise_mm * gauss();
        p[n].x = (int16_t)(dots[i].x + dots[i].nx);
        p[n].y = (int16_t)(dots[i].y + dots[i].ny);
        p[n].interference = printer_zone && in_printer_zone(p[n].x, p[n].y);
        p[n].counts = !p[n].interference && !(exclude_zone && in_printer_zone(p[n].x, p[n].y));
        n++;
    }
    /* The driver only calls back when something changed */
    if (n != last_count || memcmp(p, last_points, sizeof(p[0]) * (size_t)n) != 0) {
        presence_hold_update(&hold, now_ms, p, n);
        memcpy(last_points, p, sizeof(p[0]) * (size_t)n);
        last_count = n;
    }
    count = 0;
    for (int i = 0; i < n; i++) count += p[i].counts;
    /* shs_on_state_change() */
    bool raw = count > 0 ? presence || !presence_hold_only_strays(&hold, now_ms)
                         : presence && presence_hold_active(&hold, now_ms);
    if (raw) last_raw_ms = now_ms;
    presence = raw || (presence && now_ms - last_raw_ms < DELAY_MS);
}

static void wait_s(double s) {
    for (int i = 0; i < (int)(s * 10 + 0.5); i++) frame();
}

static void enter(int i, double x, double y) {
    dots[i] = (dot_t){.here = true, .x = x, .y = y};
}

static void leave_view(int i) {
    dots[i].here = false;
}

static void walk(int i, double x, double y, double speed_m_s) {
    double dx = x - dots[i].x, dy = y - dots[i].y, d = hypot(dx, dy);
    int steps = (int)ceil(d / (speed_m_s * 100));
    for (int k = 0; k < steps; k++) {
        dots[i].x += dx / steps;
        dots[i].y += dy / steps;
        frame();
    }
}

/* Printer in an interference zone: targets in there don't count */
#define PRINTER_X 1050
static bool in_printer_zone(int16_t x, int16_t y) {
    return x >= 0 && x <= 2000 && y >= 1000 && y <= 2300;
}

/* Seconds until presence clears, or -1 if it is still on after max_s */
static double clears_after(double max_s) {
    uint32_t start = now_ms;
    while (now_ms - start < max_s * 1000) {
        frame();
        if (!presence) return (now_ms - start) / 1000.0;
    }
    return -1;
}

/* Seconds until presence comes on, or -1 if it is still off after max_s */
static double comes_on_after(double max_s) {
    uint32_t start = now_ms;
    while (now_ms - start < max_s * 1000) {
        frame();
        if (presence) return (now_ms - start) / 1000.0;
    }
    return -1;
}

static void check(const char *what, bool ok, double value) {
    printf("  %-4s %s (%.1f)\n", ok ? "ok" : "FAIL", what, value);
    if (!ok) failures++;
}

static bool near(double v, double want) {
    return fabs(v - want) <= 1.5;
}

/* An empty room with a running printer, whose dot slips out of its interference zone */
static void run_strays(uint16_t limit_s, uint32_t start_ms) {
    double s;
    bool ever = false;

    room_reset(limit_s, start_ms);
    printer_zone = true;
    enter(0, 200, 1600); wait_s(600);
    for (int i = 0; i < 20; i++) {
        dots[0].x = -200; wait_s(3); ever |= presence;
        dots[0].x = 200; wait_s(60); ever |= presence;
    }
    check("printer dot steps out for 3 s, 20 times: stays off", !ever, ever);

    ever = false;
    for (int i = 0; i < 20; i++) {
        leave_view(0); wait_s(0.5); enter(0, -200, 1500); wait_s(1); ever |= presence;
        leave_view(0); wait_s(0.5); enter(0, -250, 1700); wait_s(2); ever |= presence;
        leave_view(0); wait_s(0.5); enter(0, 200, 1600); wait_s(30); ever |= presence;
    }
    check("...or disappears and shows up next to the zone: stays off", !ever, ever);

    room_reset(limit_s, start_ms);
    printer_zone = true;
    enter(0, 200, 1600); wait_s(60); dots[0].x = -200;
    s = comes_on_after(20);
    check("a dot that stays out: comes on after 5 s", s >= 4.9 && s <= 5.3, s);

    room_reset(limit_s, start_ms);
    printer_zone = true;
    enter(0, 200, 1600); wait_s(60); s = 0;
    for (int i = 0; i < 40 && !presence; i++) {
        dots[0].here = i % 5 != 4; dots[0].x = -200; frame(); s += 0.1; wait_s(0.2); s += 0.2;
    }
    check("...also when it flickers", presence && s <= 5.6, s);

    room_reset(limit_s, start_ms);
    printer_zone = true;
    enter(0, 200, 1600); wait_s(60); walk(0, -120, 1600, 1.0); uint32_t out_ms = now_ms;
    walk(0, -1200, 1700, 1.0);
    s = (now_ms - out_ms) / 1000.0;
    check("somebody walks out of the zone: on by the time they reach the desk", presence, s);

    room_reset(limit_s, start_ms);
    printer_zone = true;
    enter(0, PRINTER_X, 1600); wait_s(60); enter(1, -200, 4200);
    s = comes_on_after(5);
    check("somebody walks in while the printer runs: on at once", s >= 0 && s <= 0.2, s);

    room_reset(limit_s, start_ms);
    printer_zone = true;
    enter(0, 200, 1600); wait_s(60); dots[0].x = -200; wait_s(1); enter(1, -200, 4200);
    s = comes_on_after(5);
    check("...also with the printer dot outside the zone", s >= 0 && s <= 0.2, s);

    room_reset(limit_s, start_ms);
    printer_zone = true;
    enter(0, PRINTER_X, 1600); wait_s(60); leave_view(0); frame(); enter(0, -1200, 1800);
    s = comes_on_after(5);
    check("the dot jumps from the printer to somebody 2 m away: on at once", s >= 0 && s <= 0.2, s);

    room_reset(limit_s, start_ms);
    printer_zone = true;
    enter(0, PRINTER_X, 1600); wait_s(60); leave_view(0); wait_s(2); enter(0, -200, 1600);
    s = comes_on_after(5);
    check("a dot next to the zone 2 s after the printer's is gone: on at once", s >= 0 && s <= 0.2, s);

    room_reset(limit_s, start_ms);
    exclude_zone = true;
    enter(0, 200, 1600); wait_s(60); dots[0].x = -200;
    s = comes_on_after(5);
    check("somebody steps out of an exclude zone: on at once", s >= 0 && s <= 0.2, s);

    /* It must never end presence */
    room_reset(limit_s, start_ms);
    printer_zone = true;
    enter(0, -1200, 1800); wait_s(5); walk(0, 200, 1600, 1.0); wait_s(5);
    bool on = presence;
    for (int i = 0; i < 100; i++) {
        dots[0].x = i % 2 ? 200 : -200; wait_s(3); on &= presence;
    }
    check("presence that is on, dot goes in and out of the zone: stays on", on, on);
}

static double left_s(void) {
    return presence_hold_remaining_ms(&hold, now_ms) / 1000.0;
}

/* The time left, as shown in Zigbee2MQTT */
static void run_remaining(uint32_t start_ms) {
    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60);
    check("time left: 0 with somebody in view", left_s() == 0, left_s());
    leave_view(0); frame();
    check("time left: the whole limit when they are lost", near(left_s(), 180), left_s());
    wait_s(100);
    check("time left: 80 s after 100 s", near(left_s(), 80), left_s());
    enter(0, -1200, 1800); wait_s(5);
    check("time left: 0 when seen again", left_s() == 0, left_s());
    leave_view(0); frame();
    check("time left: starts over at the next loss", near(left_s(), 180), left_s());
    wait_s(178);
    check("time left: almost over", left_s() > 0 && left_s() < 3, left_s());
    wait_s(4);
    check("time left: 0 afterwards", left_s() == 0, left_s());

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); walk(0, -200, 4200, 1.0); leave_view(0); frame();
    check("time left: 0 after walking out", left_s() == 0, left_s());

    room_reset(180, start_ms);
    enter(0, -1200, 1800); enter(1, 1200, 2500); wait_s(60); leave_view(0); wait_s(100);
    check("time left: doesn't run while the other person is in view", near(left_s(), 180), left_s());
    walk(1, 200, 4500, 1.0); leave_view(1); wait_s(50);
    check("time left: runs once they are gone too", near(left_s(), 130), left_s());

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); leave_view(0); wait_s(20);
    presence_hold_set_limit(&hold, 60);
    check("time left: follows a lower limit at once", near(left_s(), 40), left_s());
    presence_hold_set_limit(&hold, 0);
    check("time left: 0 when switched off", left_s() == 0, left_s());
}

static void run_all(uint32_t start_ms) {
    run_remaining(start_ms);
    double s;

    run_strays(180, start_ms);

    room_reset(180, start_ms);
    enter(0, 0, 4000); walk(0, -1200, 1800, 1.0); wait_s(60); leave_view(0);
    s = clears_after(400);
    check("sitting still, never seen again: held 180 s + 30 s delay", near(s, 210), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); leave_view(0); wait_s(150);
    bool on = presence;
    enter(0, -1150, 1850); wait_s(5); leave_view(0); wait_s(150);
    check("seen again for 5 s: held for another 180 s", on && presence, presence);

    room_reset(180, start_ms);
    printer_zone = true;
    enter(0, -1200, 1800); wait_s(60); walk(0, PRINTER_X, 1600, 3.0);
    s = clears_after(400);
    check("dot slides into the printer zone at 3 m/s: held", near(s, 210), s);

    room_reset(180, start_ms);
    printer_zone = true;
    enter(0, -1200, 1800); wait_s(60);
    bool on_all = true;
    for (int i = 0; i < 20; i++) {      /* As recorded: seen for 4 s, then on the printer for 35 s */
        walk(0, PRINTER_X, 1600, 3.0);
        for (int k = 0; k < 350; k++) { frame(); on_all &= presence; }
        walk(0, -1200, 1800, 3.0);
        for (int k = 0; k < 40; k++) { frame(); on_all &= presence; }
    }
    check("dot keeps going back and forth to the printer: stays on", on_all, on_all);
    walk(0, -200, 4000, 1.0); leave_view(0);
    s = clears_after(400);
    check("...then walks out: clears after 30 s", near(s, 30), s);

    room_reset(180, start_ms);
    printer_zone = true;
    enter(0, -1200, 1800); wait_s(60); walk(0, PRINTER_X, 1600, 1.0);
    s = clears_after(400);
    /* The zone is entered 1 s before the walk ends */
    check("dot drifts into the printer zone at walking pace: held", s > 205 && s < 211, s);

    static const double slow[] = {0.2, 0.3, 0.4, 0.5};
    for (int i = 0; i < 4; i++) {
        room_reset(180, start_ms);
        printer_zone = true;
        enter(1, PRINTER_X, 1600);
        enter(0, -1200, 1800); wait_s(60); walk(0, PRINTER_X - 100, 1700, slow[i]); wait_s(30);
        leave_view(0);
        check("dot drifts to the printer slowly, as recorded: held", presence_hold_active(&hold, now_ms), slow[i]);
    }

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); walk(0, 400, 1700, 0.4); leave_view(0);
    s = clears_after(400);
    check("dot drifts away slowly and is lost: held", near(s, 210), s);

    room_reset(180, start_ms);
    printer_zone = true;
    enter(0, -1200, 1800); wait_s(60); walk(0, 460, 460, 1.0); walk(0, PRINTER_X, 1600, 3.0);
    s = clears_after(400);
    check("walks to the door, then the dot goes to the printer: clears after 30 s", s >= 28.5 && s <= 31.5, s);

    room_reset(180, start_ms);
    printer_zone = true;
    enter(0, -1200, 1800); wait_s(60); walk(0, 3500, 1500, 1.0); leave_view(0);
    s = clears_after(400);
    check("walks through the printer zone and out the other side: clears after 30 s", near(s, 30), s);

    room_reset(180, start_ms);
    printer_zone = true;
    enter(0, -1200, 1800); wait_s(60); walk(0, PRINTER_X, 1600, 1.0); wait_s(60);
    walk(0, -1200, 1800, 1.0); walk(0, -200, 4500, 1.0); leave_view(0);
    s = clears_after(400);
    check("dot goes to the printer and back, then walks out: clears after 30 s", near(s, 30), s);

    room_reset(180, start_ms);
    printer_zone = true;
    enter(0, -1200, 1800); wait_s(60);
    for (int i = 0; i < 12; i++) {          /* Stays around the edge of the zone, for 5 minutes */
        walk(0, 400, 1700, 0.8); wait_s(11);
        walk(0, -120, 1700, 0.8); wait_s(2); walk(0, 400, 1700, 0.8); wait_s(9);
    }
    check("dot wanders in and out of the zone: hold still ends", !presence_hold_active(&hold, now_ms), presence);

    room_reset(180, start_ms);
    exclude_zone = true;
    enter(0, -1200, 1800); wait_s(60); walk(0, PRINTER_X, 1600, 1.0);
    s = clears_after(400);
    /* The zone is entered 1 s before the walk ends, and watched for up to 0.8 s */
    check("walks into an exclude zone: clears after 30 s, as before", s >= 28.5 && s <= 30.5, s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); walk(0, 1500, 2000, 0.4); walk(0, 0, 4500, 1.0); leave_view(0);
    s = clears_after(400);
    check("rolls away slowly, then walks out: clears after 30 s", near(s, 30), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); walk(0, 400, 1700, 3.0); wait_s(20); leave_view(0);
    s = clears_after(400);
    check("dot slides away, stays next to the printer, then goes: held", s > 150, s);

    room_reset(180, start_ms);
    enter(0, 0, 4000); walk(0, -1200, 1800, 1.0); wait_s(60); walk(0, 0, 4000, 1.0); leave_view(0);
    s = clears_after(400);
    check("walks out: clears after the 30 s delay", near(s, 30), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); walk(0, 0, 4000, 1.0); noise_mm = 0; wait_s(8); leave_view(0);
    s = clears_after(400);
    check("walks out, radar freezes the dot for 8 s: clears after 30 s", near(s, 30), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); walk(0, 0, 3600, 1.0); wait_s(5); walk(0, 0, 4000, 1.0); leave_view(0);
    s = clears_after(400);
    check("walks out, stops at the door for 5 s first: clears after 30 s", near(s, 30), s);

    room_reset(180, start_ms);
    enter(0, 0, 4000); walk(0, 500, 2500, 1.2); walk(0, 0, 4000, 1.2); leave_view(0);
    s = clears_after(400);
    check("walks in and straight out: clears after 30 s", near(s, 30), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); leave_view(0); wait_s(40);
    enter(0, -900, 2000); walk(0, 0, 4000, 1.0); leave_view(0);
    s = clears_after(400);
    check("lost, then seen getting up and walking out: clears after 30 s", near(s, 30), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); enter(1, 1500, 3000); wait_s(60); leave_view(0); wait_s(20);
    walk(1, 0, 4500, 1.0); leave_view(1);
    s = clears_after(400);
    check("two people, one sits unseen while the other walks out: held", s > 150, s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); enter(1, 1500, 3000); wait_s(60);
    walk(0, 0, 4500, 1.0); leave_view(0); walk(1, 0, 4500, 1.0); leave_view(1);
    s = clears_after(400);
    check("two people, both walk out: clears after 30 s", near(s, 30), s);

    /* Two people, one walks past the other. The radar shows them as one dot from there on */
    room_reset(180, start_ms);
    enter(0, -1200, 1800); enter(1, 600, 1900); wait_s(60);
    walk(1, -700, 1800, 1.0); leave_view(0); walk(1, 0, 300, 1.0); leave_view(1);
    s = clears_after(400);
    check("the seated one disappears as the other walks past: held", near(s, 210), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); enter(1, 600, 1900); wait_s(60);
    walk(1, -700, 1800, 1.0); leave_view(1); wait_s(0.5); walk(0, 0, 300, 1.0); leave_view(0);
    s = clears_after(400);
    check("...or the seated one's dot goes along with the other: held", s > 205 && s < 214, s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); enter(1, 600, 1900); wait_s(60);
    walk(1, -700, 1800, 1.0); leave_view(0); leave_view(1); wait_s(0.6);
    enter(1, -700, 1500); walk(1, 0, 300, 1.0); leave_view(1);
    s = clears_after(400);
    check("...or both disappear and only the other comes back: held", s > 205 && s < 214, s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); enter(1, 600, 1900); wait_s(60);
    walk(1, -700, 1800, 1.0); leave_view(1); wait_s(20); enter(1, -300, 1700); wait_s(3);
    walk(1, 0, 300, 1.0); leave_view(1); wait_s(20); walk(0, 0, 300, 1.0); leave_view(0);
    s = clears_after(400);
    check("one dot for a while, then two again, both walk out: clears after 30 s", near(s, 30), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); enter(1, 1500, 3000); wait_s(60); leave_view(0); wait_s(900);
    walk(1, 0, 4500, 1.0); leave_view(1);
    s = clears_after(400);
    check("hidden for 15 min while the other is in view, who then leaves: held", near(s, 210), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); enter(1, 1500, 3000); wait_s(60); leave_view(0); wait_s(2400);
    walk(1, 0, 4500, 1.0); leave_view(1);
    s = clears_after(400);
    check("...but not for 40 min: clears after 30 s", near(s, 30), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); enter(1, 1500, 3000); wait_s(60); leave_view(0); wait_s(300);
    enter(0, -1100, 1700); wait_s(1); walk(0, 0, 300, 1.0); leave_view(0); wait_s(20);
    walk(1, 0, 4500, 1.0); leave_view(1);
    s = clears_after(400);
    check("hidden, then seen walking out, the other follows: clears after 30 s", near(s, 30), s);

    room_reset(180, start_ms);
    printer_zone = true;
    bool ever = false;
    enter(0, PRINTER_X, 1600);
    for (int i = 0; i < 36000; i++) { frame(); ever |= presence; }
    check("empty room, printer running for an hour: never turns on", !ever, ever);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); leave_view(0); clears_after(400);
    ever = false;
    for (int i = 0; i < 36000; i++) { frame(); ever |= presence; }
    check("after clearing: doesn't come back by itself", !ever, ever);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); leave_view(0); wait_s(60);
    presence_hold_set_limit(&hold, 0);
    s = clears_after(400);
    check("switched off during a hold: clears after the 30 s delay", near(s, 30), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60); leave_view(0); wait_s(20);
    presence_hold_set_limit(&hold, 60);
    s = clears_after(400);
    check("limit lowered to 60 s during a hold: applies at once", near(s, 70), s);

    room_reset(180, start_ms);
    enter(0, -1200, 1800); wait_s(60);
    memset(&hold, 0, sizeof(hold)); presence_hold_set_limit(&hold, 180);
    presence = false; leave_view(0); wait_s(5);
    check("restart: starts empty", !presence, presence);

    room_reset(0, start_ms);
    enter(0, -1200, 1800); wait_s(60); leave_view(0);
    s = clears_after(400);
    check("off (default): clears after 30 s", near(s, 30), s);

    room_reset(0, start_ms);
    printer_zone = true;
    enter(0, 200, 1600); wait_s(60); dots[0].x = -200;
    s = comes_on_after(5);
    check("off (default): a dot out of the zone turns presence on at once", s >= 0 && s <= 0.2, s);
}

/* Frames that queued up while the task was blocked all arrive with the same time */
static void run_burst(void) {
    room_reset(180, 5000);
    noise_mm = 0;
    presence_hold_target_t p = {-1200, 1800, true, false};
    for (int i = 0; i < 600; i++) {
        now_ms += 100;
        p.x = (int16_t)(-1200 + 20 * (i % 3));
        presence_hold_update(&hold, now_ms, &p, 1);
    }
    now_ms += 1000;
    for (int i = 0; i < 10; i++) {          /* 1 s of walking at 1.2 m/s in one go */
        p.y = (int16_t)(p.y + 120);
        presence_hold_update(&hold, now_ms, &p, 1);
    }
    now_ms += 100;
    presence_hold_update(&hold, now_ms, &p, 0);
    check("walking frames arriving in one burst: not a jump", !presence_hold_active(&hold, now_ms), 0);
}

/* Random input must never break the promises that hold for any input */
static void run_random(void) {
    bool off_ok = true, bounded = true, started = false, stray_ok = true, left_ok = true;
    for (int round = 0; round < 300; round++) {
        uint16_t limit = (uint16_t)(rand() % 601);
        room_reset(limit, (uint32_t)rand() * 7u);
        uint32_t last_target = now_ms;
        bool seen = false;
        uint32_t zone_ms = now_ms;          /* A dot in an interference zone until then */
        bool in_zone = false;
        for (int i = 0; i < 3000; i++) {
            presence_hold_target_t p[3];
            int n = rand() % 4 == 0 ? rand() % 4 : 0;
            for (int j = 0; j < n; j++) {
                p[j].x = (int16_t)(rand() % 6001 - 3000);
                p[j].y = (int16_t)(rand() % 6001);
                p[j].counts = rand() % 4 != 0;
                p[j].interference = !p[j].counts && rand() % 2;
            }
            now_ms += (uint32_t)(rand() % 50 == 0 ? rand() % 100000 : rand() % 300);
            /* A target is known to be there until the update that removes it */
            if (last_count > 0) last_target = now_ms;
            presence_hold_update(&hold, now_ms, p, n);
            last_count = n;
            seen |= n > 0;
            if (in_zone) zone_ms = now_ms;
            bool counted = in_zone = false;
            for (int j = 0; j < n; j++) {
                counted |= p[j].counts;
                in_zone |= p[j].interference;
            }
            bool strays = presence_hold_only_strays(&hold, now_ms);
            if (strays && (limit == 0 || !counted || now_ms - zone_ms > 6000)) stray_ok = false;
            bool active = presence_hold_active(&hold, now_ms);
            if (limit == 0 && active) off_ok = false;
            if (!seen && active) started = true;
            if (active && n == 0 && now_ms - last_target >= limit * 1000u) bounded = false;
            uint32_t left = presence_hold_remaining_ms(&hold, now_ms);
            if ((left > 0) != active || left > limit * 1000u) left_ok = false;
            if (left > 0 && n == 0) {       /* Exact, as long as nobody is seen again */
                presence_hold_t copy = hold;
                if (!presence_hold_active(&copy, now_ms + left - 1) ||
                    presence_hold_active(&copy, now_ms + left)) left_ok = false;
            }
        }
    }
    check("random input: never active when off", off_ok, 0);
    check("random input: never active before a target was seen", !started, 0);
    check("random input: never longer than the limit", bounded, 0);
    check("random input: the time left is exact", left_ok, 0);
    check("random input: only dots from an interference zone wait, 5 s at most", stray_ok, 0);
}

/* Leaving must end presence as before, also for quick walkers and a noisy radar */
static void run_exits(void) {
    static const double noise[] = {40, 60, 100}, speed[] = {0.8, 1.0, 1.2, 1.5}, dist[] = {1.0, 1.5, 2.5};
    int held = 0, total = 0;
    for (int n = 0; n < 3; n++) for (int v = 0; v < 4; v++) for (int d = 0; d < 3; d++) {
        for (int k = 0; k < 200; k++) {
            room_reset(180, 5000);
            noise_mm = noise[n];
            enter(0, -1200, 1800); wait_s(20);
            walk(0, -1200, 1800 + dist[d] * 1000, speed[v]); leave_view(0); frame();
            held += presence_hold_active(&hold, now_ms);
            total++;
        }
    }
    check("7200 walk-outs, 0.8-1.5 m/s, 1-2.5 m to the door: % held by mistake < 2", held * 100.0 / total < 2, held * 100.0 / total);

    held = total = 0;
    for (int n = 0; n < 3; n++) for (int k = 0; k < 500; k++) {
        room_reset(180, 5000);
        noise_mm = noise[n];
        enter(0, -1200, 1800); wait_s(20); leave_view(0); frame();
        held += presence_hold_active(&hold, now_ms);
        total++;
    }
    check("1500 times lost while sitting: % held > 95", held * 100.0 / total > 95, held * 100.0 / total);
}

int main(void) {
    srand(1);
    printf("normal clock:\n");
    run_all(5000);
    printf("millisecond counter wraps around (day 49):\n");
    for (uint32_t back = 20000; back <= 200000; back += 60000) run_all(0u - back);
    printf("other:\n");
    run_burst();
    run_exits();
    run_random();
    printf(failures ? "%d FAILED\n" : "all passed\n", failures);
    return failures != 0;
}
