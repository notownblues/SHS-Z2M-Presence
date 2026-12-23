# SHS-Z2M-Presence

**Dual mmWave Presence Sensor Firmware for ESP32-C6 with Zigbee2MQTT Support**

![SHS-Z2M-Presence](docs/SHS_case3.webp)

---

## Overview

This project is a continuation of the original [**Smart Home Scene** DIY Zigbee mmWave presence sensor](https://smarthomescene.com/guides/diy-zigbee-mmwave-presence-sensor-with-esp32-c6-and-ld2410/) made for the ESP32-C6 + LD2410. This enhanced firmware now supports the **LD2450** sensor for **multi-zone detection** and **multi-target tracking** (up to 3 simultaneous targets).

The sensor is fully compatible with **Zigbee2MQTT** and works seamlessly with Home Assistant.

### Companion Home Assistant Add-on

![Zone Configurator Add-on](docs/zone-configurator.png)

For the best experience, install the **SHS Z2M Presence Zone Configurator** add-on for Home Assistant. It allows you to:

- Create rooms with custom floor plans
- Add furniture and obstacles to your map
- Draw and configure detection zones visually
- Set up interference zones to filter false positives
- Real-time target tracking visualization

**[SHS Z2M Presence Zones Add-on →](https://github.com/notownblues/SHS-Z2M-Presence-Zones)**

---

## Community

I wanted to thank both **u/otherworld-dev** and **Rune** from [runesblog.com](https://runesblog.com) for their amazing contributions to this project. It's been incredible to see people work together on this, and also the support this project has received from the community.

### Custom PCB — by u/otherworld-dev

After discovering this project on r/homeassistant, u/otherworld-dev designed a custom PCB that integrates the ESP32-C6, LD2410C, and LD2450 into a single clean board — no breadboard or loose wiring required.

> ⚠️ **The PCB is only compatible with the [ESP32-C6-DevKitC-1-N8](https://eu.mouser.com/ProductDetail/Espressif-Systems/ESP32-C6-DevKitC-1-N8).** Other ESP32-C6 boards will not work as the pins won't align properly with the PCB.

| | |
|---|---|
| ![PCB Front](docs/SHS_PCB_front.JPG) | ![PCB Back](docs/SHS_PCB_%20back.JPG) |

**[Order the PCB on PCBWay →](https://www.pcbway.com/project/shareproject/SHS_Z2M_Presence_ESP_32_439c9c21.html)**

### 3D Printed Case — by Rune (runesblog.com)

I came across [Rune's work](https://www.facebook.com/groups/HomeAssistant/permalink/4289785924626078/) in the Home Assistant Facebook group a few months back. He'd been designing enclosures for ESP boards which I loved. I reached out, and he was kind enough to design a case specifically for this project. Please make sure to check his work at [runesblog.com](https://runesblog.com).

| | |
|---|---|
| ![Case parts](docs/SHS_case1.webp) | ![Case assembly](docs/SHS_case2.webp) |
| ![Case installed](docs/SHS_case3.webp) | ![Case in room](docs/SHS_case4.webp) |

**[Download the 3D model on MakerWorld →](https://makerworld.com/en/models/2959145-shs-z2m-presence-adjustable-case-mount#profileId-3316652)**

---

## Hardware Requirements

| Component | Purpose |
|-----------|---------|
| ESP32-C6 | Zigbee-enabled microcontroller |
| LD2410C | Presence detection (moving/static) |
| LD2450 | Multi-target position tracking & zones |

---

## Hardware Setup

Choose the setup option that best matches your situation:

### Option 1: Custom PCB

The easiest path. The [community-designed PCB](#custom-pcb--by-uotherworld-dev) integrates all components on a single board — flash the firmware and pair the device, no wiring needed.

**[Order on PCBWay →](https://www.pcbway.com/project/shareproject/SHS_Z2M_Presence_ESP_32_439c9c21.html)**

### Option 2: 3D Printed Case

Pair the custom PCB with Rune's adjustable ceiling mount case for a clean, finished install.

**[Download on MakerWorld →](https://makerworld.com/en/models/2959145-shs-z2m-presence-adjustable-case-mount#profileId-3316652)**

### Option 3: Standard ESP32-C6 Wiring

For a DIY build on a bare ESP32-C6 development board.

![ESP32-C6 Wiring Diagram](docs/esp32-c6-wiring.webp)

#### LD2410C
- TX (LD2410C) → GPIO4 (RX1) on ESP32-C6
- RX (LD2410C) → GPIO5 (TX1) on ESP32-C6
- VCC → 5V
- GND → GND

#### LD2450
- TX (LD2450) → GPIO19 (RX0) on ESP32-C6
- RX (LD2450) → GPIO18 (TX0) on ESP32-C6
- VCC → 5V
- GND → GND

> **Note:** Some ESP32-C6 boards have 2 x 5V pins and some have one. Both sensors can share the same 5V pin or use separate ones if available.

---

## Sensor Orientation

When placing the LD2450 sensor in your case, ensure the sensor is oriented exactly as shown in the image below.

![LD2450 Orientation](docs/ld2450-mounting.webp)

The 4 antenna patches (gold squares) must be positioned at the **top** of the enclosure, facing your detection area. This is critical for correct coordinate mapping.

> ⚠️ **Important**: Incorrect sensor orientation will result in inverted target coordinates in the [SHS Z2M Presence Zones Add-on](https://github.com/notownblues/SHS-Z2M-Presence-Zones).

---

## Features

- **Dual Sensor Cross-Validation**: LD2410C and LD2450 work together to reduce false positives
- **Multi-Zone Support**: Up to 5 configurable zones with different operation modes
- **Zone Shapes**: Each zone is a rectangle or a polygon of up to 8 corners, so zones can follow the walls on a corner mount
- **Multi-Target Tracking**: Track up to 3 simultaneous targets with X/Y positions
- **Zone Types**: Detection (inclusion), Filter (exclusion), and Interference (false positive filtering)
- **Still Hold**: Keeps presence on for people who sit still after the LD2450 loses them, and stops a machine from turning it on in an empty room (off by default, see [Still Hold](#still-hold))
- **Room Boundary**: Ignore targets outside your room's outline (up to 8 corners), without using a zone
- **Zigbee Router Mode**: Stable connection that also extends your Zigbee mesh
- **Wireless Updates (OTA)**: Update the firmware from the Zigbee2MQTT OTA tab, no USB needed (v1.2.0+, see [OTA Updates](#ota-updates-via-zigbee2mqtt))
- **Persistent Configuration**: Zone settings saved to flash memory

---

## Firmware Flashing

  ### Option 1: Flash firmware with ESPHome Web (Recommended)

  The easiest way to flash the firmware (no development environment needed).

  1. Download `SHS_Z2M_Presence_vX.X.X_merged.bin` from the [Releases page](https://github.com/notownblues/SHS-Z2M-Presence/releases)

  2. Go to [ESPHome Web Tool](https://web.esphome.io/)

  3. Click **"CONNECT"** and select your ESP32-C6 serial port

  4. Once connected, click **"INSTALL"**

  5. Select **"Choose File"** and pick the downloaded `.bin` file

  6. Click **"INSTALL"** and wait for completion (~15 seconds)

  > **Tip:** If the device isn't detected, hold the **BOOT** button while plugging in the USB cable, then try again.

  > **Note:** From v1.2.0 the firmware uses a 4MB flash layout with two app slots for [OTA updates](#ota-updates-via-zigbee2mqtt). Once a device runs v1.2.0 or later, it can be updated wirelessly from Zigbee2MQTT instead of over USB.

  ### Option 2: Build from Source

  For developers who want to modify the firmware or build from source, follow the complete tutorial by Smart Home Scene:

  [DIY Zigbee mmWave Presence Sensor with ESP32-C6 and LD2410 →](https://smarthomescene.com/diy/diy-zigbee-mmwave-presence-sensor-with-esp32-c6-and-ld2410/)
  
---

## Setting Up the Zigbee2MQTT Converter

After pairing your sensor, you need to add the external converter to Zigbee2MQTT for full functionality.

### Which converter file to use

| File | Z2M Version | Module Format |
|------|-------------|---------------|
| `shs01_enhanced.mjs` | **2.0+** (recommended) | ES Module |
| `shs01_enhanced.js` | **1.x** (legacy) | CommonJS |

> **Note:** Zigbee2MQTT 2.0+ requires `.mjs` (ES Module) converters. If your device shows as `"NOT supported"` or the converter file gets renamed to `.invalid`, you need the `.mjs` version.

Download the correct converter from the [Releases page](https://github.com/notownblues/SHS-Z2M-Presence/releases) and copy it to your Zigbee2MQTT external converters folder:

**For Home Assistant Add-on:**
```
/homeassistant/zigbee2mqtt/external_converters/
```

**For Docker/Standalone:**
```
/opt/zigbee2mqtt/data/external_converters/
```

> **Important:** Only place **one** converter file in the directory (either `.mjs` or `.js`, not both). Remove any old converter files or `.invalid` copies for this device.

Restart Zigbee2MQTT for the changes to take effect. Your device should now expose all available entities.

If some or all entities show as "Null" or "N/A", click the "Configure" button straight after pairing to refresh the states.

---

## OTA Updates via Zigbee2MQTT

From firmware **v1.2.0**, the sensor can be updated over Zigbee from the Zigbee2MQTT **OTA** tab, so you don't have to unmount it and plug in USB.

### One-time setup

1. **Flash the latest firmware over USB** (v1.2.0 or newer) using [Firmware Flashing](#firmware-flashing). Older firmware has no room for a second app slot, so this one flash must be done by cable. Every later update can go over the air.
   > **Note:** Flashing a merged `.bin` resets the settings stored on the device (sensitivities, cooldowns, zones and room boundary) to their defaults. Zigbee pairing data is stored in a separate area that isn't touched, so the sensor normally stays paired. If it doesn't reappear in Z2M, pair it again. Afterwards, send your zones again with **Save to Sensor** in the Zone Configurator add-on.
2. **Update the converter** to the latest `shs01_enhanced.mjs` (or `.js` for Zigbee2MQTT 1.x) from the [Releases page](https://github.com/notownblues/SHS-Z2M-Presence/releases) and restart Zigbee2MQTT.
3. **Re-interview the device:** in Z2M open the device, go to **About**, and click **Interview**. Z2M learns about the OTA cluster during the interview.
4. **Add the OTA index to `configuration.yaml`** (see below), then restart Zigbee2MQTT.

### Adding the OTA index to configuration.yaml

Zigbee2MQTT only knows about SHS01 updates once you point it at this repository's OTA index. Open Zigbee2MQTT's own `configuration.yaml`:

- **Home Assistant add-on:** `/homeassistant/zigbee2mqtt/configuration.yaml` (edit it with the File editor or Studio Code Server add-on)
- **Docker / standalone:** `data/configuration.yaml` in your Zigbee2MQTT folder

Add an `ota:` section at the **top level** of the file. The end of the file is a good place, for example just before the `version:` line:

```yaml
blocklist: []
ota:
  zigbee_ota_override_index_location:
    https://raw.githubusercontent.com/notownblues/SHS-Z2M-Presence/main/ota/index.json
version: 5
```

Save the file and restart Zigbee2MQTT.

### Updating

1. In Z2M, open the **OTA** tab and click **Check for new updates** next to the sensor. Z2M also checks once a day on its own.
2. If a newer version is listed, click **Update firmware**.
3. Leave the sensor powered. With Z2M's default OTA settings, a full image (~700 KB) takes **about an hour**. The sensor keeps detecting and reporting during the download.
4. When the download finishes, the sensor restarts into the new firmware and reconnects.

### Beta versions

Beta versions are marked **Pre-release** on the [Releases page](https://github.com/notownblues/SHS-Z2M-Presence/releases). They have been tested less, and Zigbee2MQTT doesn't offer them unless you use the beta index:

```yaml
ota:
  zigbee_ota_override_index_location:
    https://raw.githubusercontent.com/notownblues/SHS-Z2M-Presence/still-hold/ota/index-beta.json
```

Install the converter from the same pre-release too, restart Zigbee2MQTT, and update one sensor first. When the final version is out, change the address back to the one above. To go back to an older version, flash its merged `.bin` over USB.

---

## What the Sensor Exposes

Once properly configured, the sensor exposes the following entities in Zigbee2MQTT:

### Occupancy & Detection

| Entity | Description |
|--------|-------------|
| `occupancy_ld2410` | LD2410C presence detection (moving or static) |
| `occupancy_ld2450` | LD2450 overall presence (based on target count) |
| `moving_target` | Moving target detected by LD2410C |
| `static_target` | Static target detected by LD2410C |
| `ld2450_target_count` | Number of active targets (0-3) |
| `still_hold_active` | Presence is being kept on by [Still Hold](#still-hold) |
| `still_hold_remaining` | Seconds until [Still Hold](#still-hold) gives up (0 = not holding) |
| `ld2410_raw_state`, `ld2410_raw_*_energy`, `ld2410_raw_static_distance` | Raw LD2410C readings, only while `ld2410_diagnostics` is on |

### Zone Detection

| Entity | Description |
|--------|-------------|
| `zone1_occupied` - `zone5_occupied` | Binary occupancy per zone |
| `zone_1_targets` - `zone_5_targets` | Target count per zone |

### Position Data (Config Mode Only)

| Entity | Description |
|--------|-------------|
| `target1_x`, `target1_y`, `target1_distance` | Target 1 position (mm) |
| `target2_x`, `target2_y`, `target2_distance` | Target 2 position (mm) |
| `target3_x`, `target3_y`, `target3_distance` | Target 3 position (mm) |

### Configuration Options

| Entity | Range | Description |
|--------|-------|-------------|
| `moving_cooldown` | 0-300s | Time before motion clears |
| `occupancy_delay` | 0-300s | Time before occupancy clears |
| `moving_sensitivity` | 0-10 | Moving detection sensitivity |
| `static_sensitivity` | 0-10 | Static detection sensitivity |
| `moving_max_distance` | 0-6m | Maximum moving detection range |
| `static_max_distance` | 1.5-6m | Maximum static detection range |
| `position_reporting` | On/Off | Enable Config Mode |
| `still_hold` | 0-600s | Keep presence on for people who sit still, see [Still Hold](#still-hold) (0 = off) |
| `ld2410_diagnostics` | On/Off | Report raw LD2410 readings, for troubleshooting |

---

## Config Mode (Position Reporting)

The firmware includes a **Config Mode** that enables real-time position reporting. This mode is essential for configuring zones and visualizing target tracking in the Zone Configurator add-on.

### Activating Config Mode

Config Mode can be activated via:

1. **Zigbee2MQTT**: Toggle the `position_reporting` switch ON
2. **Zone Configurator Add-on**: Click the "Enable Position Reporting" button
3. **Physical Button**: Click the BOOT button **3 times** quickly

To deactivate, use the same methods (toggle OFF, click button, or 3 more clicks).

When Config Mode is activated or deactivated, the onboard LED will toggle to provide visual feedback.

### ⚠️ Important Warnings

> **Use Config Mode only during zone configuration!**

Config Mode streams X/Y coordinates, distances, and target data continuously, generating **significantly more Zigbee traffic** than normal operation.

**Testing Results:**
This mode was tested for 2 weeks during 5-10 minutes at a time on a network with 100+ devices using a ZBDongle-P coordinator and did not cause any network crashes. However, every setup is different. If your network already has "chatty" devices, prolonged use of Config Mode could potentially cause instability.

**Best Practices:**
- Enable Config Mode only while actively configuring zones in the Zone Configurator
- Disable it immediately after completing your configuration
- The sensor works perfectly without Config Mode — zone detection and occupancy function independently

When Config Mode is OFF, the sensor still processes zones locally and reports occupancy states correctly. Only the real-time position streaming is disabled.

---

## Zone Types

The sensor supports 4 zone operation modes:

| Type | Behavior | Use Case |
|------|----------|----------|
| **Off** | Zone disabled | Default state |
| **Detection** | Only detect targets INSIDE zones | Focus on specific areas (bed, desk, couch) |
| **Filter** | Ignore targets INSIDE zones | Exclude areas (doorways, windows with moving curtains) |
| **Interference** | Treat targets as false positives | Filter reflections and sensor artifacts |

The global **Zone Mode** (Off / Include / Exclude) decides how Detection zones affect the main occupancy:

- **Off**: every target counts.
- **Include**: only targets inside a Detection zone count.
- **Exclude**: only targets outside all Detection zones count.

Interference zones are always ignored, whatever the mode. If no Detection zones are enabled, every target outside Interference zones counts.

## Zone Shapes

Zones are rectangles along the sensor's own axes. Since firmware v1.3.0 each zone can instead be a polygon of up to 8 corners. That matters for a corner mount: the sensor's axes are then at 45° to the walls, so a zone that is square to the room (over a dining table, say) is a tilted shape for the sensor. The [Zone Configurator add-on](https://github.com/notownblues/SHS-Z2M-Presence-Zones) (v2.10.0+) sends polygons automatically. Polygon zones work with every zone type and Zone Mode, and are stored in flash.

Zigbee attributes (Config cluster `0xFDCD`, endpoint 1): zone N (1-5) uses the block starting at `0x0100 + (N-1) * 0x20`. `+0` is the point count (uint8, below 3 = use the rectangle) and `+1`..`+16` the x/y of up to 8 points (int16, mm, sensor coordinates), so zone 1 is `0x0100`-`0x0110` and zone 5 is `0x0180`-`0x0190`. The converter accepts them as `zone_config.zoneN_polygon: [{x, y}, ...]`; an empty array switches the zone back to its rectangle. Keep sending `zoneN_x1`..`zoneN_y2` as well: older firmware ignores the polygon and uses the rectangle.

## Room Boundary

Since firmware v1.1.0 the sensor can ignore targets outside a room outline, for example people seen through a wall. Draw it with the Room Outline tool in the [Zone Configurator add-on](https://github.com/notownblues/SHS-Z2M-Presence-Zones) and click Save to Sensor.

Targets outside the outline don't count towards occupancy, the target count, zone occupancy, or the LD2410C cross-check. Position reporting still shows them, so the add-on can draw them faded. The outline is stored in flash and doesn't use any of the 5 zones.

Zigbee attributes (Config cluster `0xFDCD`, endpoint 1): `0x0070` point count (uint8, below 3 = off) and `0x0071`-`0x0080` the x/y of up to 8 points (int16, mm, sensor coordinates). The converter accepts them as `zone_config.boundary: [{x, y}, ...]`.

---

## Dual Sensor Interference Mitigation

During development and testing, I discovered that the LD2450 was causing interference on the LD2410C. This resulted in false presence triggers every few minutes with sudden energy spikes, even when no one was in the room.

**Solution implemented:** The LD2410C presence is only reported if the LD2450 has also detected at least one target. This cross-validation approach significantly reduces false positives while maintaining reliable detection.

It also makes `occupancy_ld2410` depend on the LD2450, which can lose people who sit still. That is what [Still Hold](#still-hold) is for.

## Still Hold

Since firmware v1.4.0, which is still in beta (v1.3.7, see [Beta versions](#beta-versions)). Off by default.

### Why I Added It

The lights kept turning off on people who were still in the room. Someone would be sitting at a desk, or two people would be sitting together and one would leave, and whoever stayed ended up in the dark.

The cause is the cross-check above. The LD2450 tracks movement, so it can lose someone who sits still. Its target can also slide or drift from a person to a stronger reflector nearby, such as a 3D printer running in an Interference zone, and it can show two people who are close together as one target. Once the target count drops to 0, the LD2410C is ignored, and `occupancy_ld2410` turns off when `occupancy_delay` runs out. Turning up `static_sensitivity` doesn't help, because it only affects the LD2410C.

### What It Helps With

Set `still_hold` to a number of seconds and presence stays on when:

- the LD2450 loses you while you sit still
- its target moves from you into an Interference zone
- two people sit there, the LD2450 only shows one of them, and that one leaves

The last one also works when the two got so close that they became one target, as long as the LD2450 showed them as two before that. All three need `still_hold` above 0. At 0 the sensor decides presence as it did before v1.4.0.

Presence then stays on until the LD2450 sees the person again, for at most `still_hold` seconds, followed by the normal `occupancy_delay`. While somebody else is still in view, those seconds don't start counting yet.

180 is a good start. In a test at a desk near a running 3D printer, the LD2450 once lost the person for 199 seconds, so use 300 if presence still drops while you sit there.

If you walk out, the LD2450 sees you get up and leave, and `occupancy_ld2410` clears after `occupancy_delay` as before. Still Hold only extends presence that is already on, so it can't turn presence on in an empty room.

It also helps with the lights coming on in an empty room. The target of a running machine sometimes slips out of its Interference zone for a few seconds, and that used to count as somebody walking in. With Still Hold on, a target that comes straight out of an Interference zone while presence is off has to stay out for 5 seconds or get 1 metre away first. Somebody who appears anywhere else turns presence on right away.

### Limits

Somebody counts as sitting still after about 10 seconds in the same spot, or 2 seconds when they return to a spot they just used. Two people the LD2450 has only ever shown as one target count as one person.

Presence can stay on for up to `still_hold` + `occupancy_delay` seconds after you leave if the LD2450 can't tell that you left. That can happen when:

- your seat is within a metre of the door
- you walk very slowly
- you go straight from your seat into an Interference zone and don't come out again
- the LD2450 didn't see one of several people leave

If you enter the room through an Interference zone, `occupancy_ld2410` can come on up to 5 seconds later than before. Walking at a normal pace takes you 1 metre away in about a second.

### Settings and Troubleshooting

`still_hold` is saved on the sensor. While it is on, `still_hold_active` shows when presence is being held (`static_target` is on as well).

`still_hold_remaining` counts down the seconds that are left. It starts once a hold has lasted 5 seconds, because most of them are shorter than that, and updates every 5 seconds. It goes to 0 when the LD2450 sees you again or the time is up. If the time is up, presence clears `occupancy_delay` seconds later.

Still Hold doesn't affect the LD2450 entities, so `occupancy_ld2450` and `ld2450_target_count` still react to a machine's target right away.

To see what the LD2410C detects by itself, before the cross-check and cooldowns, turn on `ld2410_diagnostics`. It fills the `ld2410_raw_*` entities every 5 seconds and turns itself off when the sensor restarts.

Zigbee attributes: `0x000B` (`still_hold`, uint16) and `0x000C` (`ld2410_diagnostics`, bool) on the Config cluster `0xFDCD`, endpoint 1; `0xF003` (`still_hold_active`, bool), `0xF004` (raw reading, uint32) and `0xF005` (`still_hold_remaining`, uint16) on the Occupancy cluster, endpoint 2.

How it works inside, how it was tested and what I tried and dropped is in [docs/STILL_HOLD_NOTES.md](docs/STILL_HOLD_NOTES.md).

---

## Credits

This project would not have been possible without the excellent work from **[Smart Home Scene](https://smarthomescene.com)**. Their original DIY Zigbee mmWave presence sensor guide and firmware provided the foundation for this enhanced version.

**Original Project:** [DIY Zigbee mmWave Presence Sensor with ESP32-C6 and LD2410](https://smarthomescene.com/guides/diy-zigbee-mmwave-presence-sensor-with-esp32-c6-and-ld2410/)

---

## Contributing

Contributions are welcome! Feel free to:

- **Report issues** or bugs you encounter
- **Submit feature requests** for improvements
- **Create pull requests** with fixes or new features
- **Design enclosure cases** — I would love to see community-designed cases for this sensor!

If you find this project useful, consider giving it a star!



