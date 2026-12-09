# INAV 10 RC2, DJI head tracking

This build is based on INAV 10.0.0 RC2. It adds head tracking for DJI Goggles 3. The work is on [`feature/dji-rc-headtracker`](https://github.com/KyokushinPL/inav/tree/feature/dji-rc-headtracker). It is still in development.

Two sources are supported. Both write the same pan, tilt and roll outputs and use the same recenter. Only one source is active at a time.

## DJI RC

For the DJI FPV Remote Controller 3. Pitch, yaw and roll come from the active RC link. The defaults are channels 14, 15 and 16. The controller is the receiver, normally SBUS from the HD connector.

## DJI SBUS

For another radio, such as ELRS. The goggles send head tracking as their own SBUS stream, on a UART that is not the receiver. The radio stays where it is. Pitch, yaw and roll default to SBUS channels 14, 15 and 16. The link is 200000 baud, 8E2, inverted.

A step between 1000 µs and 2000 µs stays on the same side of the new zero. Past either end of the output range the axis holds. It does not jump to the opposite side. Both directions have the same travel.

## HEADTRACKER RECENTER

Used by both sources. On every change of the mode, press or release, the current head position becomes zero. Movement after that is relative to this zero. A momentary switch is suitable.

## Setup

DJI RC:

```
set headtracker_type = DJI_RC
set headtracker_dji_rc_pitch_channel = 14
set headtracker_dji_rc_yaw_channel = 15
set headtracker_dji_rc_roll_channel = 16
save
```

DJI SBUS. Leave the receiver on its own UART. `serial 0` is UART1:

```
set headtracker_type = DJI_SBUS
set headtracker_dji_sbus_pitch_channel = 14
set headtracker_dji_sbus_yaw_channel = 15
set headtracker_dji_sbus_roll_channel = 16
set headtracker_dji_sbus_fast = ON
set headtracker_dji_sbus_inverted = ON
serial 0 DJI_SBUS
save
```

`DJI_RC` can also be selected in the Configurator under Configuration, Headtracker. Assign HEADTRACKER RECENTER in the Modes tab. The Ports tab does not list `DJI_SBUS`. Saving that tab clears the function, so set the SBUS port from the CLI.
