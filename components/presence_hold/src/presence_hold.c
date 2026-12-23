/**
 * @file presence_hold.c
 * @brief See presence_hold.h
 */

#include "presence_hold.h"

#include <string.h>

#define STILL_RADIUS_MM     750     /* Staying this close to the anchor is "still" */
#define SETTLE_MS           10000   /* Still for this long = sitting down */
#define RESETTLE_MS         2000    /* Same, back in a seat they just used */
#define ANCHOR_TAU_MS       5000    /* Time constant of the anchor average */
#define MAX_CREDIT_MS       1000    /* A dot that doesn't move at all isn't a person */
#define MATCH_RADIUS_MM     600     /* Max movement of one target between two frames */
#define LEAVE_MS            1000    /* Away from the anchor for this long = moved elsewhere */

/* Seated people stay under about 0.6 m/s, position noise included, and walk at
 * 0.8-1.5 m/s indoors. When the radar moves its dot to another reflector it mostly jumps
 * there, at 2-5 m/s. */
#define SPEED_WINDOW_MS     400
#define WALK_SPEED_MM_S     700
#define JUMP_SPEED_MM_S     2000
#define JUMP_FRAMES         2       /* For this many frames in a row, so noise can't fake it */
#define JUMP_RECENT_MS      1500    /* Moved again within this time = part of the jump */
#define DECIDE_MS           800     /* A jump may still be building up when the dot enters an
                                     * ignored area: keep watching it this long */

/* The dot can also drift to the other reflector, at 0.3-0.6 m/s. So leaving a seat only
 * counts when the dot moved at walking pace: this far in two steps of STEP_MS, and part of
 * it in each step (a dot that hops moves in one of them). */
#define STEP_MS             500
#define STEP_MM             250
#define WALK_MM             750

/* Into an interference zone the dot drifts at any speed, also at walking pace. But it goes
 * straight there from the seat, which a person on their way out rarely does. */
#define PATH_STEP_MM        300     /* Remember places this far apart */
#define PATH_WIDTH_MM       400     /* Straight = all of them this close to the line */

#define GOT_UP_RADIUS_MM    1000    /* A target appearing this close to a lost person... */
#define GOT_UP_MS           1000    /* ...and staying away this long is that person */
#define MIN_FRAME_MS        80      /* The LD2450 sends a frame every 100 ms */

/* The radar shows two people close together as one dot */
#define PERSON_MS           1000    /* In view for this long = a person, not a flicker */
#define MERGE_RADIUS_MM     1000    /* Lost this close to somebody = merged with them */
#define REAPPEAR_MS         2000    /* A walker's dot that comes back within this time... */
#define REAPPEAR_RADIUS_MM  1000    /* ...and distance is the same person */
#define COMPANY_MS          1800000 /* Remember hidden people this long while others are in view */

/* A machine's dot that slips out of its interference zone mostly goes back within 4 s and
 * stays close to it */
#define STRAY_MS            5000    /* Out for this long... */
#define STRAY_MM            1000    /* ...or gone this far = a person */
#define STRAY_GONE_MS       1000    /* A dot appearing this soon after one in the zone
                                     * disappeared, within STRAY_MM, can be the same one */

/* Coordinates are within +/-6 m, so squared distances fit in 32 bits */
static int32_t dist2(int32_t x1, int32_t y1, int32_t x2, int32_t y2) {
    return (x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2);
}

static int32_t sq(int32_t v) {
    return v * v;
}

static int32_t anchor_dist2(const presence_hold_track_t *t, int32_t x, int32_t y) {
    return dist2(x, y, t->anchor_x16 / 16, t->anchor_y16 / 16);
}

static bool is_settled(const presence_hold_track_t *t) {
    return t->still_ms >= SETTLE_MS;
}

/* Start over at the current position, as somebody who isn't sitting (yet) */
static void restart(presence_hold_track_t *t) {
    t->anchor_x16 = t->history_x[0] * 16;
    t->anchor_y16 = t->history_y[0] * 16;
    t->still_ms = 0;
    t->outside = false;
}

static int32_t follow(int32_t anchor_x16, int16_t pos, uint32_t dt_ms) {
    int64_t delta = (int64_t)pos * 16 - anchor_x16;
    return anchor_x16 + (int32_t)(delta * dt_ms / (int32_t)(ANCHOR_TAU_MS + dt_ms));
}

/* True if the target covered SPEED_WINDOW_MS up to its last movement at this speed or more.
 * Time since then is ignored on purpose: the radar can freeze a dot for seconds after the
 * person walked out, and that must still count as walking. */
static bool faster_than(const presence_hold_track_t *t, int32_t speed_mm_s) {
    /* Position at the start of the window: the newest one that is old enough */
    int i = 0;
    while (i < t->history_len && t->history_ms[0] - t->history_ms[i] < SPEED_WINDOW_MS) i++;
    if (i == t->history_len) return false;  /* Appeared too recently to tell */
    return dist2(t->history_x[0], t->history_y[0], t->history_x[i], t->history_y[i]) >=
           sq(speed_mm_s * SPEED_WINDOW_MS / 1000);
}

/* Index of the newest position at least age_ms older than the last one, or -1 */
static int history_at(const presence_hold_track_t *t, uint32_t age_ms) {
    for (int i = 0; i < t->history_len; i++) {
        if (t->history_ms[0] - t->history_ms[i] >= age_ms) return i;
    }
    return -1;
}

/* Moving like a person walks, see WALK_MM */
static bool is_walking(const presence_hold_track_t *t) {
    int a = history_at(t, STEP_MS), b = history_at(t, 2 * STEP_MS);
    if (b < 0) return false;
    int32_t x = t->history_x[0], y = t->history_y[0];
    return dist2(x, y, t->history_x[a], t->history_y[a]) >= sq(STEP_MM) &&
           dist2(t->history_x[a], t->history_y[a], t->history_x[b], t->history_y[b]) >= sq(STEP_MM) &&
           dist2(x, y, t->history_x[b], t->history_y[b]) >= sq(WALK_MM);
}

/* The last movement was part of a jump */
static bool just_jumped(const presence_hold_track_t *t) {
    return t->jumped && t->moved_ms - t->jump_ms <= JUMP_RECENT_MS;
}

/* Away from where they sat, and walked to get there */
static bool walked_away(const presence_hold_track_t *t) {
    return t->outside && t->walked && (int32_t)(t->walked_ms - t->outside_ms) >= -2 * STEP_MS;
}

/* The target stopped counting. Is the person still sitting there? */
static bool still_there(const presence_hold_track_t *t) {
    if (!is_settled(t)) return false;
    if (t->guest) return true;              /* One of the two is */
    return just_jumped(t) || (!walked_away(t) && !faster_than(t, WALK_SPEED_MM_S));
}

/* This person walks: nobody sits in the seats they walk away from */
static void vacate(presence_hold_t *h, const presence_hold_track_t *t) {
    int before = history_at(t, 2 * STEP_MS);
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        presence_hold_track_t *s = &h->tracks[i];
        if (s->used && s->lost && s->dot == t->dot &&
            anchor_dist2(s, t->history_x[0], t->history_y[0]) >
            anchor_dist2(s, t->history_x[before], t->history_y[before])) s->vacant = true;
    }
}

/* The person remembered as one dot is being seen as another one */
static void relink(presence_hold_t *h, uint32_t dot, uint32_t new_dot) {
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        presence_hold_track_t *s = &h->tracks[i];
        if (!s->used || !s->lost) continue;
        if (s->dot == dot) s->dot = new_dot;
        for (int j = 0; j < PRESENCE_HOLD_MAX_TARGETS - 1; j++) {
            if (s->others[j] == dot) s->others[j] = new_dot;
        }
    }
}

static bool is_stray(const presence_hold_track_t *t, uint32_t now_ms) {
    return t->stray && now_ms - t->stray_ms < STRAY_MS;
}

/* Did the target just come out of an interference zone, and is it still close to there? */
static void check_stray(presence_hold_track_t *t, const presence_hold_target_t *p, uint32_t now_ms) {
    if (p->interference) {
        t->stray = false;
    } else if (t->interference) {
        t->stray = true;
        t->stray_ms = now_ms;
        t->stray_x = p->x;
        t->stray_y = p->y;
    } else if (t->stray && dist2(p->x, p->y, t->stray_x, t->stray_y) >= sq(STRAY_MM)) {
        t->stray = false;
    }
    t->interference = p->interference;
}

/* In view where it counts, long enough to be a person */
static bool is_person(const presence_hold_track_t *t, uint32_t now_ms) {
    return t->used && !t->lost && t->counts && now_ms - t->first_ms >= PERSON_MS;
}

static void list_people(presence_hold_t *h, uint32_t now_ms) {
    int n = 0;
    memset(h->people, 0, sizeof(h->people));
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS && n < PRESENCE_HOLD_MAX_TARGETS; i++) {
        if (is_person(&h->tracks[i], now_ms)) h->people[n++] = h->tracks[i].dot;
    }
}

/* The radar lost the person of this seat just now. Remember who else was there: their dots
 * can't be this person, however close they come. */
static void lose(presence_hold_t *h, presence_hold_track_t *seat, uint32_t now_ms) {
    int n = 0;
    seat->lost = true;
    seat->lost_ms = now_ms;
    memset(seat->others, 0, sizeof(seat->others));
    /* Two people as one dot, and it left: one of them still sits here, without a dot */
    if (seat->guest) seat->others[n++] = seat->dot;
    for (int i = 0; i < PRESENCE_HOLD_MAX_TARGETS && n < PRESENCE_HOLD_MAX_TARGETS - 1; i++) {
        if (h->people[i] && h->people[i] != seat->dot) seat->others[n++] = h->people[i];
    }
    if (seat->guest) seat->dot = ++h->last_dot;
    seat->guest = false;
}

static bool is_other(const presence_hold_track_t *seat, const presence_hold_track_t *t) {
    for (int i = 0; i < PRESENCE_HOLD_MAX_TARGETS - 1; i++) {
        if (seat->others[i] == t->dot) return true;
    }
    return false;
}

/* A dot disappeared while its person walked. Next to somebody who sits, that is because the
 * radar shows them as one. */
static void lose_walker(presence_hold_t *h, const presence_hold_track_t *t, uint32_t now_ms) {
    h->gone_dot = t->dot;
    h->gone_ms = now_ms;
    h->gone_x = t->history_x[0];
    h->gone_y = t->history_y[0];
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        presence_hold_track_t *s = &h->tracks[i];
        if (s != t && s->used && !s->lost && s->counts && is_settled(s) &&
            anchor_dist2(s, h->gone_x, h->gone_y) <= sq(MERGE_RADIUS_MM)) {
            s->guest = true;
            s->guest_ms = now_ms;
        }
    }
}

/* Two dots again where there was one for two people */
static void part(presence_hold_t *h, uint32_t now_ms) {
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        presence_hold_track_t *s = &h->tracks[i];
        if (!s->used || s->lost || !s->guest) continue;
        for (int j = 0; j < PRESENCE_HOLD_MAX_TRACKS; j++) {
            const presence_hold_track_t *t = &h->tracks[j];
            if (t != s && is_person(t, now_ms) && (int32_t)(t->counts_ms - s->guest_ms) >= 0 &&
                anchor_dist2(s, t->born_x, t->born_y) <= sq(REAPPEAR_RADIUS_MM)) s->guest = false;
        }
    }
}

/* Somebody hidden who had company doesn't expire while anybody is in view */
static bool has_company(const presence_hold_t *h, const presence_hold_track_t *seat, uint32_t now_ms) {
    if (seat->vacant || !seat->others[0] || now_ms - seat->lost_ms >= COMPANY_MS) return false;
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        const presence_hold_track_t *t = &h->tracks[i];
        if (t->used && !t->lost && t->counts) return true;
    }
    return false;
}

/* Remember that the target came past here */
static void add_to_path(presence_hold_track_t *t, int16_t x, int16_t y) {
    if (t->path_len > PRESENCE_HOLD_PATH) return;
    for (int i = 0; i < t->path_len; i++) {
        if (dist2(x, y, t->path_x[i], t->path_y[i]) < sq(PATH_STEP_MM)) return;
    }
    if (t->path_len < PRESENCE_HOLD_PATH) {
        t->path_x[t->path_len] = x;
        t->path_y[t->path_len] = y;
    }
    t->path_len++;
}

/* The target went in a straight line from this seat to where it is now */
static bool came_straight_from(const presence_hold_track_t *seat, const presence_hold_track_t *t) {
    if (t->path_len > PRESENCE_HOLD_PATH) return false;
    int32_t ax = seat->anchor_x16 / 16, ay = seat->anchor_y16 / 16;
    int32_t bx = t->history_x[0] - ax, by = t->history_y[0] - ay;
    int64_t len2 = dist2(bx, by, 0, 0);
    for (int i = 0; i < t->path_len; i++) {
        int32_t px = t->path_x[i] - ax, py = t->path_y[i] - ay;
        int64_t along = (int64_t)px * bx + (int64_t)py * by;
        int64_t across = (int64_t)px * by - (int64_t)py * bx;
        if (along <= 0) {                   /* Still around the seat */
            if (dist2(px, py, 0, 0) > sq(GOT_UP_RADIUS_MM)) return false;
        } else if (along < len2) {
            if (across * across > sq(PATH_WIDTH_MM) * len2) return false;
        } else if (dist2(px, py, bx, by) > sq(PATH_WIDTH_MM)) {
            return false;
        }
    }
    return true;
}

/* The dot entered an interference zone, where the radar's dots go by themselves. If it came
 * straight from the seat its person left last, don't believe that they left. */
static void doubt_leaving(presence_hold_t *h, presence_hold_track_t *t, uint32_t now_ms) {
    presence_hold_track_t *seat = NULL;
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        presence_hold_track_t *s = &h->tracks[i];
        if (!s->used || !s->lost || s->dot != t->dot) continue;
        if (!seat || now_ms - s->seen_ms < now_ms - seat->seen_ms) seat = s;
    }
    if (seat && came_straight_from(seat, t)) {
        seat->vacant = false;
        /* Only once: a dot wandering in and out of the zone must not keep this up forever */
        if (!t->drawn) seat->seen_ms = now_ms;
    }
}

/* This person is still in view, and didn't walk since they sat there */
static void refresh_seats(presence_hold_t *h, uint32_t dot, uint32_t now_ms) {
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        presence_hold_track_t *t = &h->tracks[i];
        if (t->used && t->lost && !t->vacant && t->dot == dot) t->seen_ms = now_ms;
    }
}

static presence_hold_track_t *free_track(presence_hold_t *h, uint32_t now_ms) {
    presence_hold_track_t *best = NULL;
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        presence_hold_track_t *t = &h->tracks[i];
        if (!t->used) return t;
        if (!t->lost) continue;
        /* Give up a vacant seat before a person, then the oldest */
        if (!best || (t->vacant && !best->vacant) ||
            (t->vacant == best->vacant && now_ms - t->seen_ms > now_ms - best->seen_ms)) best = t;
    }
    return best;    /* At most 3 tracks are visible, so one of the 6 is always free or lost */
}

/* The dot moved on from where somebody sat. Remember them (the dot went elsewhere without
 * them) or just their seat (they walked), and keep following the dot: if it turns out to
 * walk later on, vacate() corrects this. */
static void split(presence_hold_t *h, presence_hold_track_t *t, bool vacant, uint32_t now_ms) {
    if (is_settled(t)) {
        presence_hold_track_t *seat = free_track(h, now_ms);
        *seat = *t;
        seat->vacant = vacant && !t->guest;
        seat->seen_ms = now_ms;
        lose(h, seat, now_ms);
        /* After a jump the dot isn't them any more, so it says nothing about them */
        if (just_jumped(t)) t->dot = ++h->last_dot;
    }
    t->guest = false;
    restart(t);
}

static void forget_expired(presence_hold_t *h, uint32_t now_ms) {
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        presence_hold_track_t *t = &h->tracks[i];
        if (!t->used || !t->lost) continue;
        if (has_company(h, t, now_ms)) t->seen_ms = now_ms;
        if (now_ms - t->seen_ms >= h->limit_ms) t->used = false;
    }
}

static void move_to(presence_hold_track_t *t, const presence_hold_target_t *p,
                    uint32_t now_ms, uint32_t frame_ms) {
    memmove(&t->history_x[1], &t->history_x[0], sizeof(t->history_x) - sizeof(t->history_x[0]));
    memmove(&t->history_y[1], &t->history_y[0], sizeof(t->history_y) - sizeof(t->history_y[0]));
    memmove(&t->history_ms[1], &t->history_ms[0], sizeof(t->history_ms) - sizeof(t->history_ms[0]));
    t->history_x[0] = p->x;
    t->history_y[0] = p->y;
    t->history_ms[0] = frame_ms;
    if (t->history_len < PRESENCE_HOLD_HISTORY) t->history_len++;
    t->seen_ms = t->moved_ms = now_ms;
}

/* The target stayed where it was from the last update until now */
static void account_time(presence_hold_track_t *t, uint32_t now_ms, uint32_t dt_ms) {
    t->seen_ms = now_ms;
    if (!t->counts || t->outside) return;
    if (dt_ms > MAX_CREDIT_MS) dt_ms = MAX_CREDIT_MS;
    t->anchor_x16 = follow(t->anchor_x16, t->history_x[0], dt_ms);
    t->anchor_y16 = follow(t->anchor_y16, t->history_y[0], dt_ms);
    t->still_ms += dt_ms;
    if (t->still_ms > SETTLE_MS) t->still_ms = SETTLE_MS;
}

/* A visible target has a new position */
static void follow_target(presence_hold_t *h, presence_hold_track_t *t,
                          const presence_hold_target_t *p, uint32_t now_ms, uint32_t frame_ms) {
    move_to(t, p, now_ms, frame_ms);
    t->fast_frames = faster_than(t, JUMP_SPEED_MM_S) ? t->fast_frames + 1 : 0;
    if (t->fast_frames >= JUMP_FRAMES) {
        t->jumped = true;
        t->jump_ms = now_ms;
    }
    check_stray(t, p, now_ms);

    if (anchor_dist2(t, p->x, p->y) <= sq(STILL_RADIUS_MM)) {
        t->outside = false;
    } else if (!t->outside) {
        t->outside = true;
        t->outside_ms = now_ms;
    }

    if (is_settled(t) && !t->outside) {
        t->path_len = 0;
        t->drawn = false;
    } else {
        add_to_path(t, p->x, p->y);
    }

    bool changed = t->counts != p->counts;
    if (changed) {
        t->counts = p->counts;
        t->counts_ms = now_ms;
        t->born_x = p->x;
        t->born_y = p->y;
    }
    bool watch = t->counts || (!p->interference && now_ms - t->counts_ms < DECIDE_MS);
    if (watch && !just_jumped(t) && is_walking(t)) {
        t->walked = true;
        t->walked_ms = now_ms;
        vacate(h, t);
    }
    if (t->counts) {
        if (changed && !is_settled(t)) {
            restart(t);
        } else if (t->outside && now_ms - t->outside_ms >= LEAVE_MS) {
            split(h, t, walked_away(t) && !just_jumped(t), now_ms);
        }
    } else if (changed && p->interference) {
        /* Within LEAVE_MS after leaving the seat, or straight from it */
        if (is_settled(t)) split(h, t, false, now_ms);
        else doubt_leaving(h, t, now_ms);
        t->drawn = true;
    } else if (is_settled(t)) {
        if (just_jumped(t) || (changed && still_there(t))) split(h, t, false, now_ms);
        else if (now_ms - t->counts_ms >= DECIDE_MS) split(h, t, walked_away(t), now_ms);
    }
}

/* Is this visible target the person who sat there? */
static void check_seat(presence_hold_t *h, presence_hold_track_t *seat,
                       presence_hold_track_t *t, uint32_t now_ms) {
    if (is_other(seat, t)) return;
    if (anchor_dist2(seat, t->history_x[0], t->history_y[0]) <= sq(STILL_RADIUS_MM)) {
        /* Back where they sat: carry on from there */
        uint32_t still_ms = seat->vacant ? SETTLE_MS - RESETTLE_MS : SETTLE_MS;
        t->anchor_x16 = seat->anchor_x16;
        t->anchor_y16 = seat->anchor_y16;
        if (t->still_ms < still_ms) t->still_ms = still_ms;
        t->outside = false;
        seat->used = false;
        relink(h, seat->dot, t->dot);
    } else if (anchor_dist2(seat, t->born_x, t->born_y) <= sq(GOT_UP_RADIUS_MM) &&
               now_ms - t->counts_ms >= GOT_UP_MS) {
        /* Appeared next to the seat and stays away from it: it's them. When this dot walks,
         * they got up. */
        relink(h, seat->dot, t->dot);
    }
}

void presence_hold_set_limit(presence_hold_t *h, uint16_t seconds) {
    if (seconds == 0) memset(h, 0, sizeof(*h));
    h->limit_ms = (uint32_t)seconds * 1000;
}

void presence_hold_update(presence_hold_t *h, uint32_t now_ms,
                          const presence_hold_target_t *targets, int count) {
    if (h->limit_ms == 0) return;
    if (count > PRESENCE_HOLD_MAX_TARGETS) count = PRESENCE_HOLD_MAX_TARGETS;

    /* Frames that waited while the task was busy arrive together. Keep them at least
     * MIN_FRAME_MS apart, or a walking person would seem to jump. */
    uint32_t dt_ms = 0, frame_ms = now_ms;
    if (h->started) {
        dt_ms = now_ms - h->last_update_ms;
        if ((int32_t)(now_ms - h->frame_ms) < MIN_FRAME_MS) frame_ms = h->frame_ms + MIN_FRAME_MS;
    }
    h->started = true;
    h->last_update_ms = now_ms;
    h->frame_ms = frame_ms;

    forget_expired(h, now_ms);
    list_people(h, now_ms);
    bool unmatched[PRESENCE_HOLD_MAX_TRACKS];
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        presence_hold_track_t *t = &h->tracks[i];
        unmatched[i] = t->used && !t->lost;
        if (!unmatched[i]) continue;
        account_time(t, now_ms, dt_ms);
        /* Once they sit somewhere else, the old seat is on its way out */
        if (t->counts && !is_settled(t) && !t->drawn) refresh_seats(h, t->dot, now_ms);
    }

    /* Match targets to visible tracks by position, closest pair first. The radar's own
     * target numbers are no help: they get swapped when targets cross or disappear. */
    int track_of[PRESENCE_HOLD_MAX_TARGETS] = {-1, -1, -1};
    for (;;) {
        int best_track = -1, best_target = -1;
        int32_t best = sq(MATCH_RADIUS_MM) + 1;
        for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
            if (!unmatched[i]) continue;
            const presence_hold_track_t *t = &h->tracks[i];
            for (int j = 0; j < count; j++) {
                if (track_of[j] >= 0) continue;
                int32_t d = dist2(t->history_x[0], t->history_y[0], targets[j].x, targets[j].y);
                if (d < best) {
                    best = d;
                    best_track = i;
                    best_target = j;
                }
            }
        }
        if (best_track < 0) break;
        unmatched[best_track] = false;
        track_of[best_target] = best_track;
    }

    /* Tracks left without a target: the radar lost them */
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        if (!unmatched[i]) continue;
        presence_hold_track_t *t = &h->tracks[i];
        if (t->interference || is_stray(t, now_ms)) {
            h->stray_gone = true;
            h->stray_gone_ms = now_ms;
            h->stray_since_ms = t->interference ? now_ms : t->stray_ms;
            h->stray_gone_x = t->history_x[0];
            h->stray_gone_y = t->history_y[0];
        }
        t->used = is_settled(t);
        t->vacant = !still_there(t);
        bool person = t->counts && now_ms - t->first_ms >= PERSON_MS;
        if (person && t->vacant && !just_jumped(t) &&
            (t->walked || faster_than(t, WALK_SPEED_MM_S))) lose_walker(h, t, now_ms);
        if (t->used) lose(h, t, now_ms);
    }

    for (int j = 0; j < count; j++) {
        if (track_of[j] >= 0) {
            follow_target(h, &h->tracks[track_of[j]], &targets[j], now_ms, frame_ms);
        }
    }
    for (int j = 0; j < count; j++) {
        if (track_of[j] >= 0) continue;
        presence_hold_track_t *t = free_track(h, now_ms);
        memset(t, 0, sizeof(*t));
        t->used = true;
        t->dot = ++h->last_dot;
        t->first_ms = now_ms;
        t->counts = targets[j].counts;
        t->counts_ms = now_ms;
        t->born_x = targets[j].x;
        t->born_y = targets[j].y;
        t->interference = targets[j].interference;
        if (!t->interference && h->stray_gone && now_ms - h->stray_gone_ms <= STRAY_GONE_MS &&
            dist2(t->born_x, t->born_y, h->stray_gone_x, h->stray_gone_y) <= sq(STRAY_MM)) {
            t->stray = true;
            t->stray_ms = h->stray_since_ms;
            t->stray_x = targets[j].x;
            t->stray_y = targets[j].y;
        }
        if (h->gone_dot && now_ms - h->gone_ms <= REAPPEAR_MS &&
            dist2(t->born_x, t->born_y, h->gone_x, h->gone_y) <= sq(REAPPEAR_RADIUS_MM)) {
            t->dot = h->gone_dot;           /* The walker is back */
            h->gone_dot = 0;
        }
        move_to(t, &targets[j], now_ms, frame_ms);
        restart(t);
    }

    part(h, now_ms);

    /* Is a visible target one of the people we remember? Closest seat first: once it is
     * one of them, relink() makes it somebody else to the people who were there with them. */
    for (int j = 0; j < PRESENCE_HOLD_MAX_TRACKS; j++) {
        presence_hold_track_t *t = &h->tracks[j];
        if (!t->used || t->lost || !t->counts) continue;
        bool checked[PRESENCE_HOLD_MAX_TRACKS] = {false};
        for (;;) {
            int best = -1;
            for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
                const presence_hold_track_t *s = &h->tracks[i];
                if (checked[i] || !s->used || !s->lost) continue;
                if (best < 0 || anchor_dist2(s, t->born_x, t->born_y) <
                                anchor_dist2(&h->tracks[best], t->born_x, t->born_y)) best = i;
            }
            if (best < 0) break;
            checked[best] = true;
            check_seat(h, &h->tracks[best], t, now_ms);
        }
    }
}

uint32_t presence_hold_remaining_ms(presence_hold_t *h, uint32_t now_ms) {
    if (h->limit_ms == 0) return 0;
    forget_expired(h, now_ms);
    uint32_t longest = 0;
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        const presence_hold_track_t *t = &h->tracks[i];
        uint32_t left = 0;
        if (!t->used) continue;
        if (t->lost) {
            if (!t->vacant) left = h->limit_ms - (now_ms - t->seen_ms);
        } else if (!t->counts && is_settled(t) && now_ms - t->counts_ms < DECIDE_MS) {
            /* Just entered an ignored area, still deciding whether that was a jump */
            left = h->limit_ms;
        }
        if (left > longest) longest = left;
    }
    return longest;
}

bool presence_hold_active(presence_hold_t *h, uint32_t now_ms) {
    return presence_hold_remaining_ms(h, now_ms) > 0;
}

bool presence_hold_only_strays(const presence_hold_t *h, uint32_t now_ms) {
    if (h->limit_ms == 0) return false;
    bool found = false;
    for (int i = 0; i < PRESENCE_HOLD_MAX_TRACKS; i++) {
        const presence_hold_track_t *t = &h->tracks[i];
        if (!t->used || t->lost || !t->counts) continue;
        if (!is_stray(t, now_ms)) return false;
        found = true;
    }
    return found;
}
