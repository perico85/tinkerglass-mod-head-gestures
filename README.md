# Head Gestures (`head_gestures`)

Hands-free **100 Hz IMU head gestures** for **DJI Goggles 3** — keep both hands on your transmitter sticks while triggering a translucent live Telemetry HUD, 1080p goggles DVR, **DJI Osmo Action 6 BLE recording**, Quick Mute, Real View, or the tinkerglass console.

> **Tested on real hardware:** DJI Goggles 3 (`zv902`, firmware `01.00.1600`) including live hands-free Osmo Action 6 REC triggering paired with [`tinkerglass-mod-osmo-action`](https://github.com/perico85/tinkerglass-mod-osmo-action).

## Features

- **100 Hz IMU gesture DSP via `core.hub`:** Subscribes strictly through `tg_hub.h` (releases `test:3` immediately when toggled off so DJI native Head Tracking works normally).
- **3 trigger modes:** Double gesture (recommended in flight), Hold (0.6 s), and Single flick (with slow drift tracking, long-look return settle guard, and post-action IMU backlog drain that preserves your neutral center).
- **Foreground app pause:** Automatically pauses gestures while any tinkerglass fullscreen app/menu is open (`display/gui_hidden`).
- **Neutral center calibration & invert:** Run **Calibrate Head Center** from the Head Gestures menu anytime to zero your current head pose (`0°`) with an OLED confirmation toast, or toggle **Invert left / right** live.
- **6 assignable actions (Turn Left, Turn Right, Tilt Up):**
  - **Telemetry HUD:** Translucent theme-aware glass card showing goggles battery & pack temp, CPU/RF thermals, cooling fan RPM, microSD free space, armed/flight timer, and live yaw/pitch tape.
  - **Toggle Record:** Starts/stops goggles 1080p DVR via `RecordManager` on the UI thread (blocks stopping an active recording while armed by default; configurable via *Allow DVR stop while armed*).
  - **Osmo Action 6 REC:** Triggers your linked DJI Osmo Action 4 / 5 Pro / 6 over native Goggles 3 BLE when [`tinkerglass-mod-osmo-action`](https://github.com/perico85/tinkerglass-mod-osmo-action) is installed (with live OLED toast showing REC state, battery %, and free microSD).
  - **Quick Mute:** Silences all goggles buzzer tones (including warning beeps) on demand, shows a persistent amber `MUTE` Home/pill indicator, and automatically unmutes whenever Head Gestures stops, is disabled, or Quick Mute is unassigned.
  - **Real View:** Single UI-thread toggle for front cameras (fail-closed armed guard retained across link loss; blocked while armed or in Analog/fpvOS mode).
  - **Open Console:** Opens `core.settings` via `TG_FILE_LAUNCH` (fail-closed blocked while armed).

## Safety & Architecture

- Minimal preload bridge (`head_gestures.so`) inside `dji_glasses` running all DJI object calls (`DuOSDCommonStatus`, `RecordManager`, `VstManager`, `VirtualLvManager`) strictly on the Embedded Wizard UI thread via `core.display->ui_post`.
- All 100 Hz IMU DSP, telemetry reads, and OLED overlay rendering run out-of-process in `head_gestures_daemon`, exchanging live state with `head_gestures.so` purely in RAM over an owner-only (`0600`) Unix socket (`run/head_gestures/bridge.sock`) — zero flash writes for live state.
- Uses `LOCK_EX | LOCK_NB` on `display/overlay.lock` and releases it immediately on hide, so it never conflicts with Analog FPV's HUD. Never modifies `/system` or `/vendor`.

## License

AGPL-3.0-or-later. See [LICENSE](LICENSE) and [NOTICE](NOTICE).
