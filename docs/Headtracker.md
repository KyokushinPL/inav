# Headtracker

INAV can use the head tracking of DJI Goggles 3 and Goggles N3 to move a camera gimbal or any servo. The goggles send the head position through the DJI O4 air unit. INAV reads it in one of two ways, selected with `headtracker_type`:

* `SBUS`: the head position arrives as a second SBUS stream from the air unit, on its own UART. Use it when you fly with another radio link, such as ELRS. The receiver stays on its own UART and is not changed.
* `DJI_RC`: the head position arrives as normal RC channels, on the same link as the sticks. Use it with the DJI FPV Remote Controller 3, where the air unit is the receiver.

Only one headtracker type is active at a time. Both types produce the same pan, tilt and roll outputs and both use the [HEADTRACKER RECENTER](#headtracker-recenter-mode) mode. The screenshots and CLI blocks in this guide are examples.

![Example: Headtracker type selector](assets/images/headtracker-type.png)

# Outputs

The head position is available in two places, like any other INAV headtracker:

* **Servo mixer.** The `Head Tracker Pan`, `Head Tracker Tilt` and `Head Tracker Roll` inputs in the Mixer tab. Each moves at most ±500 µs around the servo center. Use the mixer weight to scale or reverse the movement. The inputs are 0 (servo center) while `GIMBAL CENTER` is active.
* **Serial gimbal.** While the `GIMBAL HEADTRACKER` mode is active, the serial gimbal follows the head instead of its RC channels. See [Serial Gimbal](Serial%20Gimbal.md).

The driver treats the full 1000 - 2000 µs span of a goggles channel as one full turn of the head. With a ratio of 1, a turn of ±180° moves the output to its ends. To get more servo travel for a smaller head movement, raise `headtracker_pan_ratio`, `headtracker_tilt_ratio` and `headtracker_roll_ratio`. Past either end of the range the output holds. It does not jump to the opposite side.

The output moves at most a fixed step per new sample, so a sudden jump in the input, or a recenter, takes about 0.3 s to cross the full range.

## Gimbal requirements

**3-axis gimbals** must have their motors or servos in this order, from the base to the camera: pan (yaw), then roll, then tilt (pitch), with the tilt motor next to the camera. This is the usual order of camera gimbals, also called yaw-roll-pitch or Z-X-Y (SimpleBGC calls it Camera-PITCH-ROLL-YAW). In this order, looking straight up or down is not a dead spot: there the roll motor moves the view sideways as fast as the head turns, so pan never has to spin. The dead spot moves to a 90° sideways tilt of the head, which a neck cannot reach. INAV takes a gimbal as 3-axis when a servo mixer rule uses `Head Tracker Roll`, or when a serial gimbal started at boot and has the `GIMBAL HEADTRACKER` mode assigned (the Walksnail GM series is built in this order), and then sends the pan, roll and tilt angles for this order. The serial gimbal and the servo mixer get the same values.

A gimbal built pan, tilt, then roll on the camera does not meet this requirement. With a `Head Tracker Roll` mixer rule it points wrong when the head looks up or down and tilts to the side at the same time (about 15° off at 45° up with the head tilted 30°). Use it as a 2-axis gimbal instead: without a roll mixer rule it pans and tilts correctly, and roll stays at center.

**2-axis pan and tilt gimbals** have the dead spot straight up and down, however they are built. To keep pointing there, pan would have to turn faster than the head (2× at 60°, about 6× at 80°). INAV does not do that: the camera lags behind and catches up, so the picture does not swing (see [Tracker angle requirements](#tracker-angle-requirements)).

**1-axis gimbals.** Keep all three head channels set, also for a single pan servo: INAV needs pitch and roll to keep pan steady near straight up and to tell bad frames. A channel set to 0 turns this off for all axes, and a pan servo can then swing near straight up. INAV takes a gimbal on the servo mixer as tilt-only (for example the Caddx GM1) when it has a `Head Tracker Tilt` rule and no `Head Tracker Pan` or `Head Tracker Roll` rule. Its tilt then follows the head's pitch. INAV cannot see the axes of a serial gimbal: for a tilt-only serial gimbal, set `headtracker_yaw_channel` and `headtracker_roll_channel` to 0.

To check a 3-axis gimbal on the bench, point the camera straight up with the tilt input, then move the roll input. The picture must slide sideways. If it only rotates, roll sits on the camera.

# Safety

* **Loss of signal.** The outputs go to neutral (servo center) when the head position cannot be trusted:
  * `SBUS`: no SBUS frame for 100 ms, or the air unit flags failsafe.
  * `DJI_RC`: the receiver reports no signal, the flight channels are invalid, or failsafe is active.

  When the signal returns, the output starts from neutral and moves to the head position at the normal rate.
* **Channel 0 turns an axis off.** An axis with channel 0, or with a channel above the number of channels the link provides (16 for `SBUS`, the receiver's channel count for `DJI_RC`), stays exactly at neutral.
* **Nothing else is changed.** The headtracker only feeds the mixer inputs and the serial gimbal listed above. It does not take over motor or servo outputs on its own: a servo moves only if you add a mixer rule for it.
* **SBUS uses only the UART you assign.** The firmware does not claim a port by itself. The port must be a hardware UART with no other function. The `serial` CLI command refuses any other port.

Always check the direction and the end points of every servo that the headtracker drives on the bench, with the propeller removed, before flight.

# Setup with SBUS

Use this with another radio link, such as ELRS. Connect the SBUS output of the O4 air unit to the RX pin of a free hardware UART. Do not connect it to the UART of your receiver.

The DJI SBUS link is 8E2 and inverted. Its speed is set in the goggles under Settings > Control > Protocol: Standard (100000 baud) or Fast (200000 baud). Set `headtracker_sbus_mode` to match. Head pitch, yaw and roll default to SBUS channels 14, 15 and 16.

1. In the Ports tab, select `SBUS Headtracker` in the Peripherals column of a free hardware UART. Leave every other function on that UART off. The baud rate shown is not used: the speed comes from `headtracker_sbus_mode`.

   ![Example: Ports tab with SBUS Headtracker on UART1](assets/images/headtracker-ports.png)

2. In the Configuration tab, in the Headtracker section, set **Headtracker type** to `SBUS`. Set **Head tracker SBUS mode** to the same speed as the goggles: `STANDARD` or `FAST`. Use `STANDARD_INVERTED` or `FAST_INVERTED` only if your hardware needs it (see below).

   ![Example: Headtracker section with SBUS](assets/images/headtracker-config-sbus.png)

3. In the Modes tab, assign `HEADTRACKER RECENTER` to a switch or button.
4. Add mixer rules with the `Head Tracker` inputs, or assign `GIMBAL HEADTRACKER` for a serial gimbal.

CLI. Run `serial` first and pick a hardware UART that has no function yet. Enter `serial N HEADTRACKER_SBUS` with `N` the index of that UART (`0` is UART1). A UART that already has a function is refused. Then paste, for example:

```
set headtracker_type = SBUS
set headtracker_pitch_channel = 14
set headtracker_yaw_channel = 15
set headtracker_roll_channel = 16
set headtracker_sbus_mode = FAST
save
```

`serial N +HEADTRACKER_SBUS` and `serial N -HEADTRACKER_SBUS` also work.

## UART requirements

* A hardware UART, `UART1` to `UART8`, with an RX pin on your board. Software serial is not supported. Some boards wire a UART for TX only; those cannot be used. On RP2350 boards, `UART3` and `UART4` cannot be used, as they do not support 8E2.
* `SBUS Headtracker` must be the only function on that UART, and only one UART can have it.
* The signal is standard inverted SBUS. F7 and H7 flight controllers can invert it internally on any UART, and RP2350 flight controllers on UART1 and UART2. F4 and AT32 flight controllers need a hardware inverter on that UART. Without one, feed a non-inverted signal (for example through an external inverter) and set `headtracker_sbus_mode` to `STANDARD_INVERTED` or `FAST_INVERTED`. The `_INVERTED` values work the same way as `serialrx_inverted = ON` for an SBUS receiver.

## Other SBUS head trackers

Only DJI Goggles 3 / N3 are tested. Another tracker should work if it sends standard SBUS (25-byte frames starting with `0x0F`, 8E2, 100000 or 200000 baud) with each head axis on its own channel: 1500 µs straight ahead, 1000 - 2000 µs for one full turn. Set `headtracker_sbus_mode` and the three channel settings to match. It must also send its angles as described in [Tracker angle requirements](#tracker-angle-requirements).

## Tracker angle requirements

This applies to `SBUS` and `DJI_RC`. With all three axes on, looking past straight up or down works without camera swings only if the tracker sends its angles the standard aviation way:

* **Order:** yaw, then pitch, then roll (Z-Y-X). Pan is the turn left or right, tilt is the look up or down (at most ±90° as sent, past that the tracker turns pan and roll by half a turn), roll is the tilt of the head to the side.
* **Signs:** the aviation standard, as DJI Goggles 3 and N3 send them: turning the head right, looking up and tilting the head toward the right shoulder all give values above 1500 µs. For an axis that counts the other way, set `headtracker_reverse`.
* **Scale:** one full turn over the 1000 - 2000 µs range: 1000 µs is 180° left (or down), 1500 µs straight ahead, 2000 µs 180° right (or up). A 90° turn moves the channel 250 µs.

DJI Goggles 3 and N3 meet these requirements (checked on the bench with Goggles 3), so `headtracker_reverse` stays at `NONE` for them. Reversing a servo instead of setting `headtracker_reverse` is not the same: near straight up or down the camera can then swing.

With all three axes on and no `Head Tracker Roll` mixer rule (a 2-axis gimbal), the camera never turns faster than the head times that axis's ratio (`headtracker_pan_ratio`, `headtracker_tilt_ratio`, `headtracker_roll_ratio`), apart from a slow catch-up of at most about 9° per second times the ratio, which brings a lagging camera to a head that has stopped. This holds while the camera follows the head. When tracking starts again (after a pause, a recenter, or a frame taken as real after the 300 ms hold below), the camera catches up at the fixed step per sample instead, 22.5° times the ratio. When you look up or down steeply, it would have to pan faster than the head turns to keep pointing (2× at 60°, about 4× at 75°). It does not: it lags behind and catches up, so the picture never swings. Tilt is the one exception: while pan lags behind the head (near straight up or down, or at its end stop), tilt aims at where the head looks in the plane pan points in, so it can move although the head does not pitch. A 3-axis gimbal (with a `Head Tracker Roll` mixer rule) needs no lag: its camera goes to the head's position, at most the fixed step per sample. A frame in which the head would have turned more than 45° since each of the last three good frames is ignored for pan and roll (and for tilt, if tilt itself jumped that far), for at most 300 ms, as INAV does with a bad receiver value. After that, the next new frame is taken as real. An axis held at its end stop stays there until the head comes back into range.

# Setup with DJI_RC

Use this with the DJI FPV Remote Controller 3. The receiver is the air unit, normally connected as SBUS from its HD connector and set up like any other receiver (see [Rx](Rx.md)). By default, pitch, yaw and roll of the head come in on channels 14, 15 and 16.

1. In the Configuration tab, in the Headtracker section, set **Headtracker type** to `DJI_RC`.
2. Check the pitch, yaw and roll channel numbers. In the Receiver tab, the three channels should move with your head.

   ![Example: Headtracker section with DJI_RC](assets/images/headtracker-config-rc.png)

3. In the Modes tab, assign `HEADTRACKER RECENTER` to a switch or button.
4. Add mixer rules with the `Head Tracker` inputs, or assign `GIMBAL HEADTRACKER` for a serial gimbal.

CLI, for example:

```
set headtracker_type = DJI_RC
set headtracker_pitch_channel = 14
set headtracker_yaw_channel = 15
set headtracker_roll_channel = 16
save
```

# HEADTRACKER RECENTER mode

The mode is listed in the Modes tab when `headtracker_type` is `SBUS` or `DJI_RC`.

Every change of the mode, on and off, stores the current head position as the new zero. Movement after that is relative to this zero. A momentary button or a spring loaded switch works well: one press recenters, and the release recenters again at the same position.

![Example: HEADTRACKER RECENTER in the Modes tab](assets/images/headtracker-modes-recenter.png)

A recenter made while the signal is lost is applied when the signal returns.

# Settings

The three channel settings are shared by `SBUS` and `DJI_RC`: they are goggles SBUS channels with `SBUS` and receiver channels with `DJI_RC`.

| Setting | Default | Range | Description |
| --- | --- | --- | --- |
| `headtracker_type` | `NONE` | `NONE`, `SERIAL`, `MSP`, `DJI_RC`, `SBUS` | Headtracker source |
| `headtracker_pitch_channel` | 14 | 0 - 32 | Channel for head pitch (tilt). 0 = off |
| `headtracker_yaw_channel` | 15 | 0 - 32 | Channel for head yaw (pan). 0 = off |
| `headtracker_roll_channel` | 16 | 0 - 32 | Channel for head roll. 0 = off |
| `headtracker_sbus_mode` | `FAST` | `STANDARD`, `FAST`, `STANDARD_INVERTED`, `FAST_INVERTED` | Same speed as the goggles: `STANDARD` = 100000 baud, `FAST` = 200000 baud. `_INVERTED` is for a non-inverted signal, like `serialrx_inverted = ON`. See [UART requirements](#uart-requirements) |
| `headtracker_reverse` | `NONE` | `NONE`, `PAN`, `TILT`, `ROLL`, `PAN_TILT`, `PAN_ROLL`, `TILT_ROLL`, `ALL` | Tracker axes that count the other way from the standard, see [Tracker angle requirements](#tracker-angle-requirements). `NONE` for DJI Goggles 3 and N3 |
| `headtracker_pan_ratio`, `headtracker_tilt_ratio`, `headtracker_roll_ratio` | 1 | 0 - 5 | Head movement vs output movement |

See [Settings](Settings.md) for the full list.

# Troubleshooting

* **`HEADTRACKER RECENTER` is not in the Modes tab.** Set `headtracker_type` to `SBUS` or `DJI_RC`, save and reconnect.
* **SBUS: the outputs stay at center.** Check that `SBUS Headtracker` is on the UART that the air unit is wired to, that the wire goes to RX, that the speed in `headtracker_sbus_mode` matches the goggles (Standard or Fast), and the inverter note above. Set `debug_mode = HEADTRACKER` and watch the debug values in the Sensors tab or a blackbox log: values 0 to 2 are pan, tilt and roll as the tracker sends them (before `headtracker_reverse`), value 3 is the SBUS flags byte.
* **`HEADTRACKER_SBUS needs its own hardware UART with an RX pin and 8E2` in the CLI.** The port has another function, is a software serial port, has no RX pin on your board, or cannot do 8E2. Pick another UART.
* **A head channel moves the wrong way.** Look straight ahead and move one axis at a time: in the Receiver tab with `DJI_RC`, in the debug values 0 to 2 with `SBUS`. Turning right, looking up and tilting right must all raise the value. If an axis goes down, set `headtracker_reverse` for it. Do not fix this with a servo reverse.
* **The channels are right, but a servo moves the wrong way.** Use a negative weight in the mixer rule, or reverse it in the gimbal.
* **Another head tracker.** Its channels must meet the [Tracker angle requirements](#tracker-angle-requirements): a 90° head turn moves the channel 250 µs from 1500 µs, in the right direction.
  * HeadTracker (dlloydev): set each axis's gain until a 90° turn gives 250 µs, and use its per-axis Reverse for the direction.
  * Goggles whose head tracking reaches the radio through its trainer port or an ELRS backpack (for example HDZero, Skyzone, Fat Shark, Orqa): scale and reverse each head channel with a mix in the radio, then use `DJI_RC`. Check the scale: such trackers may cover less than a full turn.
