/**
 * @file presence_hold.h
 * @brief Remembers people who were sitting still when the LD2450 lost them
 *
 * The LD2450 drops people who barely move, and its dot can slide from a person to a
 * stronger reflector nearby (a running 3D printer, a fan). Either way its target count
 * goes to 0 while somebody is still in the room.
 *
 * Someone who was sitting still can't leave without getting up and walking out, and the
 * radar sees that. So this module follows the targets and answers one question: did the
 * radar lose somebody, less than <limit> seconds ago, in a way that doesn't look like
 * leaving?
 *
 *   - gone while still                               -> hold
 *   - moved away faster or slower than people walk (the dot went to something else)
 *                                                    -> hold
 *   - went straight from the seat into an interference zone, at any speed
 *                                                    -> hold
 *   - gone while walking, or never sat still         -> no hold
 *   - seen again where they sat                      -> tracked again
 *   - seen getting up from there and walking off     -> hold dropped
 *   - somebody else walks off, also from right next to them, where the radar shows two
 *     people as one dot                              -> hold
 *
 * The limit starts when nobody is in view any more, if other people were in view when the
 * radar lost somebody: one of two people can stay hidden for as long as the other is there.
 *
 * A seat somebody got up from is remembered for the same time. Back in it, they count as
 * sitting almost at once: the radar often shows a seated person for only a few seconds.
 *
 * What it can't tell apart, and holds: leaving at less than about 0.7 m/s, walking
 * straight into an interference zone without coming out again, and leaving while the radar
 * shows them and somebody who walked up to them as one dot.
 *
 * Plain C without ESP-IDF dependencies, so the same code runs in test/host. Not thread
 * safe: the caller must serialize access.
 */

#ifndef PRESENCE_HOLD_H
#define PRESENCE_HOLD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PRESENCE_HOLD_MAX_TARGETS   3       /* The LD2450 reports up to 3 targets */
#define PRESENCE_HOLD_MAX_TRACKS    6       /* 3 visible + 3 remembered */
#define PRESENCE_HOLD_HISTORY       14      /* Recent positions per track, for its speed */
#define PRESENCE_HOLD_PATH          8       /* Places a target passed since it left its seat */

typedef struct {
    int16_t x, y;                           /* mm, sensor coordinates */
    bool    counts;                         /* Counts towards occupancy: false in an
                                             * interference zone, outside the room, ... */
    bool    interference;                   /* Doesn't count because of an interference zone:
                                             * something in there attracts the radar's dots */
} presence_hold_target_t;

typedef struct {
    bool     used;
    uint32_t dot;                           /* Which radar dot this is, or with lost: which
                                             * dot is or was the person who sat there */
    bool     lost;                          /* Not visible, remembered as sitting still */
    bool     vacant;                        /* With lost: they got up, only remember the seat */
    bool     counts;                        /* Visible where it counts towards occupancy... */
    uint32_t counts_ms;                     /* ...or not, since */
    int32_t  born_x, born_y;                /* Where it was at that moment */
    uint32_t seen_ms;                       /* Last time the target was known to be there */
    uint32_t moved_ms;                      /* Last time its position changed */
    int32_t  anchor_x16, anchor_y16;        /* Slow average of the position, 1/16 mm */
    uint32_t still_ms;                      /* Time spent around the anchor, capped */
    bool     outside;                       /* Currently away from the anchor... */
    uint32_t outside_ms;                    /* ...since */
    uint32_t fast_frames;                   /* Frames in a row above jump speed */
    bool     jumped;                        /* Moved faster than a person walks... */
    uint32_t jump_ms;                       /* ...most recently at this time */
    bool     walked;                        /* Moved like a person walks... */
    uint32_t walked_ms;                     /* ...most recently at this time */
    int16_t  history_x[PRESENCE_HOLD_HISTORY], history_y[PRESENCE_HOLD_HISTORY];  /* Newest first */
    uint32_t history_ms[PRESENCE_HOLD_HISTORY];
    uint8_t  history_len;
    int16_t  path_x[PRESENCE_HOLD_PATH], path_y[PRESENCE_HOLD_PATH];
    uint8_t  path_len;                      /* PRESENCE_HOLD_PATH + 1: went all over the place */
    bool     drawn;                         /* Has been in an interference zone since then */
    uint32_t first_ms;                      /* When this dot appeared */
    bool     guest;                         /* Somebody walked up to them and has no dot of
                                             * their own any more: this one may be both */
    uint32_t guest_ms;                      /* ...since */
    uint32_t lost_ms;                       /* With lost: since */
    uint32_t others[PRESENCE_HOLD_MAX_TARGETS - 1];  /* With lost: dots of other people who
                                             * were in view at that moment, 0 = none */
    bool     interference;                  /* Visible in an interference zone */
    bool     stray;                         /* Came out of one, may not be a person... */
    uint32_t stray_ms;                      /* ...since */
    int16_t  stray_x, stray_y;              /* Where it came out */
} presence_hold_track_t;

typedef struct {
    uint32_t limit_ms;                      /* 0 = off */
    bool     started;
    uint32_t last_update_ms;
    uint32_t frame_ms;                      /* Time of the last frame, see presence_hold.c */
    uint32_t last_dot;
    uint32_t people[PRESENCE_HOLD_MAX_TARGETS];  /* Dots of the people in view, 0 = none */
    uint32_t gone_dot;                      /* The last dot lost while walking... */
    uint32_t gone_ms;                       /* ...when... */
    int32_t  gone_x, gone_y;                /* ...and where */
    bool     stray_gone;                    /* A dot in an interference zone, or a stray one,
                                             * disappeared... */
    uint32_t stray_gone_ms;                 /* ...at this time... */
    uint32_t stray_since_ms;                /* ...out of the zone since... */
    int32_t  stray_gone_x, stray_gone_y;    /* ...and was here */
    presence_hold_track_t tracks[PRESENCE_HOLD_MAX_TRACKS];
} presence_hold_t;

/** Set how long a lost person is remembered. 0 turns the module off and forgets everyone. */
void presence_hold_set_limit(presence_hold_t *h, uint16_t seconds);

/**
 * Feed all current targets, also the ones that don't count towards occupancy. Call it
 * whenever the LD2450 targets change: until the next call they are taken to be where
 * they were.
 */
void presence_hold_update(presence_hold_t *h, uint32_t now_ms,
                          const presence_hold_target_t *targets, int count);

/** True while somebody is remembered as sitting still. Always false when off. */
bool presence_hold_active(presence_hold_t *h, uint32_t now_ms);

/**
 * How long presence_hold_active() stays true if the radar doesn't see anybody again, 0 when
 * it is false. While somebody hidden has company it stays at the limit, see above.
 */
uint32_t presence_hold_remaining_ms(presence_hold_t *h, uint32_t now_ms);

/**
 * True while every target that counts came straight out of an interference zone and hasn't
 * proved to be a person yet, by staying out for 5 s or going 1 m. The dot of a machine in
 * there slips out of the zone now and then, which must not turn presence on in an empty
 * room. Only meant for that: don't use it to end presence. Always false when off.
 */
bool presence_hold_only_strays(const presence_hold_t *h, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* PRESENCE_HOLD_H */
