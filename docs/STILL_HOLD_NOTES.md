# Still Hold: engineering notes

Written 2026-12-22, last updated for v1.3.7. For how to use the setting, see [Still Hold in the README](../README.md#still-hold).

**Status:** in public beta since v1.3.6. The current beta is v1.3.7 (pre-release `v1.3.7-beta`, offered through `ota/index-beta.json` on the `still-hold` branch). v1.3.2 to v1.3.5 were test builds. The plan is to release this as v1.4.0, which is why the README and the converters already say v1.4.0.

## The problem

Reported in issue #16 and seen on two sensors: `occupancy_ld2410` turns off with somebody still in the room.

`shs_on_state_change()` ignores the LD2410 whenever the LD2450 counts 0 targets. The check is there because the LD2410 reports people in empty rooms (LD2450 interference). It also means the LD2410 can only confirm what the LD2450 already sees. Over the recorded history of the two sensors, the LD2450 plus the cooldown alone gave the same result as `occupancy_ld2410` more than 99.9% of the time.

So every way the LD2450 can lose a person turns presence off:

| What the LD2450 does | Seen in recordings |
|---|---|
| Drops somebody who sits still | yes |
| Its dot jumps from the person to a stronger reflector (running 3D printer in an interference zone) | yes, jumps of about 2 m |
| Its dot drifts there slowly | yes, at 0.4 to 1.4 m/s, which looks like walking |
| Merges the person's dot with another one | with a printer's dot: yes. With another person's: reported, but not in a recording yet |

At sensitivity 10 the LD2410 trigger threshold is 0, so a higher static sensitivity can't fix this and can make the LD2410 report somebody all the time.

## The idea

Somebody who was sitting still can't leave without getting up and walking out, and the LD2450 sees that. If it loses a person who was still, or loses them in a way that doesn't look like walking, they are taken to be still there for up to `still_hold` seconds.

`components/presence_hold` does this. It is plain C without ESP-IDF dependencies. The LD2450 callback feeds it every dot, including the ones in interference zones and outside the room. The LD2410 callback asks it one question when the target count is 0: is somebody being held? The hold needs presence to be on already, so it can't start presence.

### Rules

| Situation | Result |
|---|---|
| Still for 10 s within 750 mm (2 s in a seat they just used), then the dot vanishes | hold |
| Dot leaves faster than 2 m/s or slower than 0.7 m/s | hold |
| Dot goes straight from the seat into an interference zone, any speed | hold |
| Dot leaves at walking speed | no hold |
| Dot vanishes while walking, or the person never sat still | no hold |
| Seen again at the seat | tracked again, the time starts over at the next loss |
| Dot goes through an interference zone and comes out again | counts as leaving |

### Two people (v1.3.5)

- The dots in view when somebody is lost are remembered as other people. They can't take over the lost person's seat, however close they pass.
- When a walker's dot disappears within 1 m of a seated person, the remaining dot may stand for both. If it leaves, one of them is taken to be still there.
- A walker's dot that comes back within 2 s and 1 m is the same person.
- One dot claims at most one seat, the closest.
- A hidden person doesn't expire while anybody else is in view (30 minutes at most). The `still_hold` time starts when the last visible person is gone.

### Turning presence on (v1.3.6)

The rules above only keep presence on. This one is about an empty room: the dot of a machine sometimes slips out of its interference zone, which counted as somebody walking in.

- While presence is off, a dot that comes out of an interference zone has to stay out for 5 s or get 1 m away from where it came out before presence starts.
- The same goes for a dot that appears within 1 s and 1 m of where a dot in the zone (or one that is still waiting) disappeared. The 5 s keep counting from when the first one came out.
- Any other dot starts presence at once, also when a machine's dot is waiting at the same time.
- Going back into the zone starts the 5 s over.
- It never ends or shortens presence that is already on, and like everything here it is off when `still_hold` is 0.

`presence_hold_only_strays()` answers this, and `shs_on_state_change()` asks it only while presence is off.

The limits come from 26 minutes of recordings next to a running printer: 39 times a dot came out of the zone. 20 of them went back or disappeared within 3.6 s, and never got more than 0.75 m away. The other 19 mostly went on to the person in the room, half of them within 1.6 s.

The constants are at the top of `presence_hold.c`.

### Countdown (v1.3.7)

`presence_hold_remaining_ms()` returns how long the hold lasts if the LD2450 doesn't see anybody again. `shs_on_state_change()` reports it as `0xF005` in whole seconds, rounded up:

- The first value goes out 5 s after the hold starts, then one every 5 s. In 17 hours on one sensor, 249 of 370 holds were shorter than 5 s, so those don't send a countdown.
- It sends 0 when the hold ends, and once within the first minute after a start, because Zigbee2MQTT may still have a value from before it.
- The converter also sets it to 0 when `still_hold_active` is off, in case the last report got lost. The sensor repeats `still_hold_active` every minute.

A timer in Home Assistant that starts with `still_hold_active` isn't accurate. The `still_hold` time starts when the person was last known to be there, which can be well before `still_hold_active` turns on.

## Versions

| Version | What changed | Why |
|---|---|---|
| v1.3.2 | First version of `still_hold`, plus `ld2410_diagnostics` | See above |
| v1.3.3 | Sends the new attributes without needing a reporting entry | v1.3.2 restarted the sensor, see below |
| v1.3.4 | Holds for slow drifts and for anything that goes straight into an interference zone | On a real sensor v1.3.3 still dropped presence 7 times in 35 minutes at a desk. The one drop with recorded positions was a 0.4 m/s drift to a printer |
| v1.3.5 | Two-person rules | In simulation v1.3.4 forgot the seated person when the other one passed close by, or when they had been hidden for longer than `still_hold`. v1.3.4 never ran on a sensor |
| v1.3.6 | A dot slipping out of an interference zone doesn't turn presence on right away | With v1.3.5 presence came on in an empty room, once in an hour of printing. The printer's dot had been outside its zone for 2.8 s |
| v1.3.7 | `still_hold_remaining`. Presence works exactly as in v1.3.6 | To see how long presence will still be held |

## The restart bug in v1.3.2

`esp_zb_zcl_report_attr_cmd_req()` asserts, and restarts the device, when the stack has no reporting entry for the attribute (`esp_zigbee_zcl_command.c:263`).

At boot the stack replaces its reporting table with the one saved in `zb_storage`. A sensor that was paired with older firmware therefore has no entry for an attribute that firmware didn't have. A brand-new sensor does, which is why the first tests missed it.

What v1.3.3 does about it:

- `shs_zb_send_occ_attr()` sends `0xF003` and `0xF004` as a ZCL report through the APS layer. That needs no entry.
- `shs_zb_can_report()` checks for an entry before each existing report and skips the report if there is none.

v1.3.1 has the same weakness if its saved data misses an entry. That was only triggered in an emulator, never seen on a sensor.

**For any new reportable attribute:** test with saved data from the previous version, not only on a freshly erased sensor.

## Tests

### In this repository

`test/host/test_presence_hold.c` simulates an LD2450 (10 frames per second, position noise) and applies the same rules as the firmware. No hardware or ESP-IDF needed:

```
cc -std=gnu11 -Wall -Wextra -I components/presence_hold/include \
   components/presence_hold/src/presence_hold.c test/host/test_presence_hold.c -lm -o /tmp/t && /tmp/t
```

318 checks pass on v1.3.7, also with the address and undefined-behaviour sanitizers. If the address sanitizer prints `DEADLYSIGNAL` forever, start the test with `setarch -R`. The two-person tests fail on v1.3.4 and the new start tests fail without the v1.3.6 rule, as they should.

### Other checks

These tools use recordings from a home, so they aren't in this repository.

| Check | Result for v1.3.7 |
|---|---|
| `still_hold` on, against v1.3.6: the real callbacks, 300 random runs | Everything except the countdown identical, 155,865 Zigbee operations |
| Countdown through the real callbacks | A 180 s hold sends 175, 170, ... 5, 0. Correct with failing Zigbee calls, after a Zigbee outage and when the millisecond counter wraps |
| `still_hold` 0 against v1.3.1: the real `shs01.c` callbacks, 400 random runs, 1.6 million steps | All 1.3 million Zigbee operations identical |
| The same callbacks in scenarios: walk out, lost, drift, two people, wrap of the millisecond counter, failing Zigbee calls | All pass |
| Two people, one leaves, simulated in nine ways and at five passing distances | Held 99.2 to 100%. v1.3.4: between 0 and 10% in many of them |
| Both people leave, or one person alone leaves | Wrongly held 0 to 0.7% |
| Replay of about 15 minutes of recordings at a desk | No drops. v1.3.1 drops 4 times |
| Same recordings, all dots removed at any one moment | Held 91.5% (v1.3.4: 88.2%), same as v1.3.5 |
| Recorded walks, cut off halfway | Wrongly held 5 of 28 (v1.3.4: 4), same as v1.3.5 |
| Machine's dot out of its zone for 3.5 s, 60 times in an hour, through the real callbacks | Presence stays off. With `still_hold` 0 it comes on, as in v1.3.1 |
| Somebody walks out of an interference zone at 1 m/s | Presence on after 1.3 s at most (v1.3.1: 0.3 s) |
| Somebody walks in, or the dot jumps from the machine to somebody 2 m away | No delay |
| When presence came on in all recordings, v1.3.5 against v1.3.6 | 17 times against 16 (the missing one was most likely a printer's dot). 12 came on at the same moment, 4 between 0.8 and 3.1 s later |
| Leaving a simulated room, dot vanishes at the door | Wrongly held 100% at 0.5 m/s, 96% at 0.6 and 13% at 0.7. At 0.8 m/s and up 0% |
| Firmware image in an emulator, with saved data of a paired v1.3.1 and v1.3.6 | No restarts. v1.3.2 does restart |
| Converters (Zigbee2MQTT 1.x and 2.x), old and new firmware mixed | All pass |

The thresholds were tuned on the same desk recordings that the replay uses, so those numbers are optimistic.

### On a real sensor

v1.3.5 on one sensor, first afternoon, `still_hold` 180, a 3D printer running in an interference zone:

- Presence stayed on at the desk while the LD2450 lost the person for more than 30 s at least five times.
- The longest loss was 199 s. It ended 11 s before presence would have cleared. That is the reason for suggesting 300 when 180 isn't enough.
- Walking out cleared presence 29 s after the last target, with `occupancy_delay` at 30.

Since then v1.3.5 also runs on three more sensors, all with `still_hold` 300.

v1.3.6 was installed over Zigbee (OTA) from v1.3.5 on the first sensor. That took 72 minutes, the sensor kept its settings, and in the first 17 hours it didn't lose presence with somebody in the room, as far as known.

Not tested yet: v1.3.7 on a sensor, an OTA update from v1.3.1, two real people on purpose.

## Tried and dropped

**Raising `occupancy_delay` instead.** Works, but every normal exit then takes minutes to clear.

**Trusting the LD2410 while the LD2450 counts 0.** At high sensitivity it can report somebody all the time, so every exit would last for the full hold.

**Extending the hold while the LD2410 static energy is high.** It looked good at first: 72 to 100 with somebody at the desk, about 33 in what was probably an empty room. The low values turned out to be from when the printer was idle. With the printer running, the empty room averaged 88 against 99 with somebody there, both at 2.1 m. It would keep an empty room lit for a whole print. Always note whether machines are running when comparing LD2410 readings.

**Separating two merged dots.** Not possible from the LD2450 output. Once merged, there is only one position.

## Known limits

- Holds up to `still_hold` + `occupancy_delay` seconds too long if somebody leaves slower than about 0.7 m/s, sits within a metre of the door, goes straight into an interference zone and stays unseen, or leaves while merged with somebody who stays.
- Two people the LD2450 has only ever shown as one dot count as one.
- Somebody hidden for longer than `still_hold`, with nobody else in view, still loses presence.
- An interference zone that is too small lets some of the machine's dots out. In the test about 4% of a printer's dots landed just outside its zone. v1.3.6 ignores the short ones while presence is off, but a dot that stays out for more than 5 s still turns presence on, and any of them keeps presence on that already is.
- Somebody who enters through an interference zone and stops within a metre of it turns presence on 5 s later. If their dot keeps going in and out of the zone, the 5 s start over each time.

## Related: zones and outline refused by older firmware

The room outline needs v1.1.0 and polygon zones need v1.3.0. Older firmware refuses those attributes with `UNSUPPORTED_ATTRIBUTE` and uses plain rectangles. The converter only logs this and the Zone Configurator still says "Zone configuration applied!".

On a corner mount the difference is large. In the test room, the rectangles ignored 47% of the floor where the drawn zones ignored 13%. After updating from an older version, press **Save to Sensor** again and look for `SHS01 ZONE: Written boundary` in the Zigbee2MQTT log.

Showing refused writes in the converter and the add-on would be a useful improvement. Not done.

## Before releasing v1.4.0

- [x] Publish a beta
- [ ] 2 to 3 days on the first sensor: no restarts, no presence lost while sitting, none left on after leaving
- [ ] A few days on a second sensor in another room, including one of two people leaving
- [x] An OTA update from v1.3.5, using the beta index
- [ ] One from v1.3.1
- [ ] Set the version in `main/shs01.h` (`SHS_BASIC_SW_BUILD_ID` and `SHS_OTA_FILE_VERSION` 0x01040000)
- [ ] Build, then `tools/make_release.py`
- [ ] Merge, publish the release, update `ota/index.json` (this offers the update to everybody who uses the index)
- [ ] Point `ota/index-beta.json` at v1.4.0 as well, and keep the `still-hold` branch, because beta testers use that address
- [ ] Reply on issue #16
