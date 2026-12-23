> ⚠️ **Test build, not an official INAV release.** Built from `feature/dji-rc-headtracker` @ 7cbded3, on top of INAV `maintenance-10.x`. Use it with the matching [Configurator test build](https://github.com/KyokushinPL/inav-configurator/releases/tag/10.0.0-headtracker-e3975f6).

## What it does
INAV reads the head position from **DJI Goggles 3 / N3** (through the O4 air unit) and moves a camera gimbal or any servo with it. The head position is available as the `Head Tracker Pan`, `Tilt` and `Roll` inputs in the Mixer tab, and drives a serial gimbal while `GIMBAL HEADTRACKER` is active.

## Two modes (`headtracker_type`)
- **`SBUS`**: for any radio, such as ELRS. The air unit's SBUS output goes as a second SBUS stream to its own UART. Your receiver stays as it is.
- **`DJI_RC`**: for the DJI FPV Remote Controller 3. The air unit is the receiver, and the head position comes in on normal RC channels.

## Hardware and wiring
- **SBUS**: connect the air unit's SBUS output to the **RX pin of a free hardware UART**, not your receiver's UART. F7 and H7 boards invert the signal internally. F4 and AT32 boards need a hardware inverter on that UART, or an external inverter with an `_INVERTED` mode. Set the speed in the goggles under Settings > Control > Protocol (Standard or Fast).
- **DJI_RC**: set up the air unit as the receiver, as usual (SBUS from its HD connector).

## Gimbals
- **3-axis** (pan, roll, tilt from the base to the camera): use all three `Head Tracker` inputs.
- **2-axis and 1-axis**: any build. Tilt-only (for example Caddx GM1): only a `Head Tracker Tilt` rule.
- **Tilt-only serial gimbal**: set `headtracker_yaw_channel` and `headtracker_roll_channel` to 0.
- Otherwise keep all three channels on, even for a 1- or 2-axis gimbal. With an axis at 0, the camera can swing when you look near straight up or down, or after turning more than 270°.

## Settings
| Setting | Default | Values |
| --- | --- | --- |
| `headtracker_type` | `NONE` | `NONE`, `SERIAL`, `MSP`, `DJI_RC`, `SBUS` |
| `headtracker_pitch_channel` / `_yaw_` / `_roll_` | 14 / 15 / 16 | 0 - 32, 0 = axis off |
| `headtracker_sbus_mode` | `FAST` | `STANDARD` (100000), `FAST` (200000), `STANDARD_INVERTED`, `FAST_INVERTED` |
| `headtracker_reverse` | `NONE` | `NONE`, `PAN`, `TILT`, `ROLL`, `PAN_TILT`, `PAN_ROLL`, `TILT_ROLL`, `ALL`. SBUS only, leave `NONE` for DJI Goggles 3 / N3 |
| `headtracker_pan_ratio` / `_tilt_` / `_roll_` | 1 | 0 - 5, head movement vs output movement |

The channels are goggles SBUS channels with `SBUS`, and receiver channels with `DJI_RC`. With `DJI_RC`, reverse a channel in the radio instead of `headtracker_reverse`.

## Setup in the Configurator
1. **Ports** (SBUS only): select **SBUS Headtracker** in the Peripherals column of a free hardware UART, with no other function on it. The baud rate shown there is not used.

   ![Ports tab with SBUS Headtracker on UART1](https://raw.githubusercontent.com/KyokushinPL/inav/7cbded303816bca515c04715a02cb726e35bbbe7/docs/assets/images/headtracker-ports.png)

2. **Configuration > Headtracker**: set the type and the three channels. For SBUS, also set the SBUS mode to match the goggles. **Tracker axis reverse** is shown for SBUS only.

   ![Headtracker type selector](https://raw.githubusercontent.com/KyokushinPL/inav/7cbded303816bca515c04715a02cb726e35bbbe7/docs/assets/images/headtracker-type.png)

   ![Headtracker section with SBUS](https://raw.githubusercontent.com/KyokushinPL/inav/7cbded303816bca515c04715a02cb726e35bbbe7/docs/assets/images/headtracker-config-sbus.png)

   ![Headtracker section with DJI_RC](https://raw.githubusercontent.com/KyokushinPL/inav/7cbded303816bca515c04715a02cb726e35bbbe7/docs/assets/images/headtracker-config-rc.png)

3. **Modes**: assign **HEADTRACKER RECENTER** to a momentary button. Each change of the switch makes the current head position the new center.

   ![HEADTRACKER RECENTER in the Modes tab](https://raw.githubusercontent.com/KyokushinPL/inav/7cbded303816bca515c04715a02cb726e35bbbe7/docs/assets/images/headtracker-modes-recenter.png)

4. **Mixer**: add rules with the `Head Tracker` inputs, or use `GIMBAL HEADTRACKER` for a serial gimbal.

CLI for SBUS: `serial N HEADTRACKER_SBUS` (N = UART index, 0 = UART1), then `set headtracker_type = SBUS`, `set headtracker_sbus_mode = FAST`, `save`.

## Safety
- Each output moves at most ±500 µs around servo center, and changes gradually (about 0.3 s across the full range).
- Outputs go to **servo center** when the signal is lost: no SBUS frame for 100 ms or air unit failsafe (SBUS), or receiver signal lost or failsafe (DJI_RC).
- A bad frame (a jump of more than 45° from the last good ones) is ignored, for at most 300 ms.
- Nothing else is changed. A servo moves only if you add a mixer rule for it, and SBUS uses only the UART you assign.
- Check the direction and end points of every servo on the bench, with the propeller removed, before flight.

## Tested hardware
DJI Goggles 3 and Goggles N3 with the DJI O4 air unit PRO, RC-FPV3 and ELRS controller, C-20 Gimball, and 1-axis pan servo. Other SBUS head trackers should work if they send standard SBUS with one axis per channel (1500 µs straight ahead, 1000 - 2000 µs for a full turn).

Full guide: [docs/Headtracker.md](https://github.com/KyokushinPL/inav/blob/feature/dji-rc-headtracker/docs/Headtracker.md)

## Files
`inav_10.0.0_<TARGET>_ci-20261223-7cbded3.hex` for every CI target (including **TBS_LUCID_H7_WING_MINI**), plus SITL for Windows, Linux and Linux arm64.

## Links
Firmware PR iNavFlight/inav#12291 · Configurator PR iNavFlight/inav-configurator#2877
