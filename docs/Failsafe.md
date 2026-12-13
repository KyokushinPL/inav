# Failsafe

Failsafe is a state the flight controller is meant to enter when the radio receiver loses the RC link. Any of these of these conditions will trigger it:

* Any flight channel (pitch, roll, throttle or yaw) sends no pulses
* Any channel is outside the valid range between `rx_min_usec` and `rx_max_usec`
* The FAILSAFE aux mode is activated

If the failsafe happens while the flight controller is disarmed, it only prevent arming. If it happens while armed, the failsafe policy configured in `failsafe_procedure` is engaged. The available procedures are:

* __DROP:__ Just kill the motors and disarm (crash the craft).
* __LAND:__ (replaces **SET-THR** from INAV 4.0) Performs an Emergency Landing. Enables auto-level mode (for multirotor) or enters a preconfigured roll/pitch/yaw spiral down (for airplanes). If altitude sensors are working an actively controlled descent is performed using the Emergency Landing descent speed (`nav_emerg_landing_speed`). If altitude sensors are unavailable descent is performed with the throttle set to a predefined value (`failsafe_throttle`). The descent can be limited to a predefined time (`failsafe_off_delay`) after which the craft disarms. This is meant to get the craft to a safe-ish landing (or more realistically, a controlled crash). Other than using altitude sensors for an actively controlled descent it doesn't require any extra sensors other than basic gyros and accelerometers.
* __SET-THR:__ (Pre INAV 4.0) Same as **LAND** except it doesn't use an Emergency Landing but is limited instead to just setting the throttle to a predefined value (`failsafe_throttle`) to perform a descent. It doesn't require any extra sensors other than basic gyros and accelerometers.
* __RTH:__ (Return To Home) One of the key features of INAV, it automatically navigates the craft back to the home position and (optionally) lands it. Similarly to all other automated navigation methods, it requires GPS for any type of craft, plus compass and barometer for multicopters.
* __NONE:__ Do nothing. This is meant to let the craft perform a fully automated flight (eg. waypoint flight) outside of radio range. Highly unsafe when used with manual flight.

Note that:
* Should the failsafe disarm the flight controller (**DROP**, **LAND/SET-THR** after `failsafe_off_delay` or **RTH** with `nav_disarm_on_landing` ON), the flight controller will be disarmed and re-arming will be locked until the signal from the receiver is restored for 30 seconds AND the arming switch is in the OFF position (when an arm switch is in use).

* Prior to starting failsafe it is checked if the throttle position has been below `min_throttle` for the last `failsafe_throttle_low_delay` seconds. If it was, the craft is assumed to be on the ground and is simply disarmed. This feature can be disabled completely by setting `failsafe_throttle_low_delay` to zero, which may be necessary to do if the craft may fly long with zero throttle (eg. gliders).

## Notes about safety

* If the craft is landed but armed, the failsafe may make the motors and props spin again and even make the craft take off (in case of **RTH** failsafe). Take expecially care of this when using `MOTOR_STOP` feature. **Props will spin up without warning**. Have a look at the `failsafe_throttle_low_delay` setting explained above to learn when this could happen.

* If any required navigation sensor becomes unavailable during a Return to Home (eg. loss of GPS fix), an emergency landing, as used by the **LAND** procedure, will be performed after a short timeout. An emergency landing would also be performed right when the failsafe is triggered if any required sensor is reported as unavailable.

* The **SET-THR** procedure doesn't control descent in any way other than setting a fixed throttle. This is also the case for the **LAND** procedure when altitude sensors are unavailable. Thus, appropriate testing must be performed to find the right throttle value. Consider that a constant throttle setting will yield different thrusts depending on battery voltage, so when you evaluate the throttle value do it with a loaded battery. Failure to do so may cause a flyaway.

* When the failsafe mode is aborted (RC signal restored/failsafe switch set to OFF), the current stick positions will be enforced immediately. Be ready to react quickly.

## RX configuration

In order to engage failsafe mode correctly, you must configure your receiver to do one of the following on signal loss:

* Send no signal/pulses over the channels
* Send an invalid signal over the channels (for example, send values lower than `rx_min_usec`)
* Set an aux channel to engage FAILSAFE mode.

and

* Ensure your receiver does not set any aux channel so that the craft would disarm.

## Failsafe Settings

Failsafe delays are configured in 0.1 second units. Distances are in centimeters (1/100 of a meter).

### Parameters relevant to all failsafe procedures

#### `failsafe_procedure`

Selects the failsafe procedure. Valid procedures are **DROP**, **LAND/SET-THR**, **RTH** and **NONE**. See above for a description of each one.

#### `failsafe_delay`

Guard time for failsafe activation when rx channel data is lost or invalid.  This is the amount of time the flight controller waits to see if it begins receiving a valid signal again before activating failsafe. Does not apply when activating the FAILSAFE aux mode.

#### `failsafe_recovery_delay`

Guard time for failsafe de-activation after signal is recovered.  This is the amount of time the flight controller waits to see if the signal is consistent before turning off failsafe procedure. Usefull to avoid swithing in and out of failsafe RTH. Does not apply when disactivating the FAILSAFE aux mode.

#### `failsafe_stick_threshold`

This parameter defines recovery from failsafe by stick motion. When set to zero failsafe procedure will be cleared as soon as RC link is recovered. When this is set to a non-zero value - failsafe won't clear immediately when if RC link is recovered, you will have to move any of Roll/Pitch/Yaw sticks more than this value to exit failsafe.

The use-case is the Return To Home failsafe: when on the edge of radio coverage you may end up entering and exiting failsafe if radio link is sporadic - happens a lot with long-range pilots. Setting `failsafe_stick_threshold` to a certain value (i.e. 100) RTH will be initiated on first signal loss and will continue as long as pilots want it to continue. When RC link is solid (based on RSSI etc) pilot will move sticks and regain control.

#### `failsafe_throttle_low_delay`

Time throttle level must have been below 'min_throttle' to _only disarm_ instead of _full failsafe procedure_. Set to zero to disable.

#### `failsafe_min_distance`

If failsafe happens when craft is closer than this distance in centimeters from home, failsafe will not execute regular failsafe_procedure, but will execute procedure specified in failsafe_min_distance_procedure instead. 0 = Normal failsafe_procedure always taken.

#### `failsafe_min_distance_procedure`

What failsafe procedure to initiate in Stage 2 when craft is closer to home than failsafe_min_distance.

#### `rx_min_usec`

The lowest channel value considered valid.

#### `rx_max_usec`

The highest channel value considered valid.

## Video link failsafe

Loss of the pilot's FPV video link can be treated exactly like loss of the RC link. When `failsafe_video_link` is enabled and the video link is lost, the failsafe system behaves as if no valid RX data was received: the normal `failsafe_procedure`, `failsafe_min_distance`, `failsafe_throttle_low_delay` and `failsafe_stick_threshold` rules all apply, and arming is blocked while the video link is lost.

The OSD shows `!VIDEO LINK LOST!` instead of `!RC RX LINK LOST!` when the RC link is up but the video link is not.

### Video link sources

A source is only used after it has been seen since boot, so enabling the setting on a craft without the hardware does nothing.

* **Pushed video link status** - `MSP2_COMMON_SET_VIDEO_LINK_STATUS` (0x1010), sent at 5-10 Hz by the goggles, the air unit or a ground station on any regular MSP port or the `MSP_OSD` DisplayPort port, and over CRSF from an ELRS TX module (not on the legacy `DJI_HD_OSD` port). Link quality values 101-254 are rejected. Payload: `version` (u8, 1), `source` (u8: 0 air unit, 1 goggle, 2 ground station), `flags` (u8: bit 0 link up, bit 1 recording), `link_quality` (u8, %, 255 = unknown), `rssi` (u8, -dBm, 0 = unknown). The link counts as lost when a source reports it down, reports a link quality below `failsafe_video_min_lq`, or stops sending for 1 second.
* **Air unit polling** - an MSP DisplayPort air unit (DJI O3/O4, HDZero, Walksnail) polls the flight controller continuously on the `MSP_OSD` port. If it stops for 1 second (power loss, cable, reboot) the video link counts as lost. Note that a stock DJI O3 keeps polling when the goggles lose the picture, so this source alone does not detect lost reception.

### Settings

#### `failsafe_video_link`

`OFF` (default), `ON` (every source seen since boot), `STATUS_ONLY` (only pushed status), `AIR_UNIT_ONLY` (only air unit polling). With `STATUS_ONLY` and `AIR_UNIT_ONLY` the selected source must have reported at least once before the video link counts as up, so arming is blocked until it does.

#### `failsafe_video_delay`

Guard time in deciseconds before video link loss counts as RX loss. It replaces `failsafe_delay` for video loss. Default 10 (1 s).

#### `failsafe_video_min_lq`

Link quality in percent below which the video link counts as lost, for sources that report link quality. 0 (default) disables the check.

### Bench testing

The CLI command `vtxpoll` shows the video link state and a per-command histogram of the MSP requests made by the air unit. `debug_mode = VIDEO_LINK` logs, every second: `debug[0]` requests in the last second, `debug[1]` distinct command ids, `debug[2]` a fingerprint of the set of polled command ids, `debug[3]` ms since the last air unit request, `debug[4..7]` the four most polled commands as `(cmd << 16) | count`.

### Parameters relevant to **RTH** failsafe procedure

#### `nav_min_rth_distance`

If the failsafe happens while the craft is within this distance from the home position, the home position is considered immediately reached.

#### `nav_rth_climb_first`

If ON the craft rises to `nav_rth_altitude` before heading to home position. if OFF the craft climbs on the way to home position.

#### `nav_rth_climb_ignore_emerg`

When this option is OFF (default) and when you initiate RTH without GPS fix - aircraft will initiate emergency descent and go down. If you set this option to ON - aircraft will reach the RTH target altitude before initiating emergency descent. This is done for cases where GPS coverage is poor (i.e. in the mountains) - allowing UAV to climb up might improve GPS coverage and allow safe return instead of landing in a place where UAV might be impossible to recover.

#### `nav_rth_tail_first`

Only relevant for multirotors. If this is OFF the craft will head to home position head first, if ON it'll be tail first

#### `nav_rth_altitude`

The altitude used as reference for the RTH procedure.

#### `nav_rth_alt_mode`

How and when to reach `nav_rth_altitude`. Please read [the page on the wiki](https://github.com/iNavFlight/inav/wiki/Navigation-modes#rth-altitude-control-modes) for a description of the available modes.

#### `nav_rth_abort_threshold`

If the craft increases its distance from the point the failsafe was triggered first by this amount, RTH procedure is aborted and an emergency landing is initiated. It's meant to avoid flyaways due to navigation issues, like strong winds.

#### `nav_rth_allow_landing`

Enables landing when home position is reached. If OFF the craft will hover indefinitely over the home position.

#### `nav_disarm_on_landing`

Instructs the flight controller to disarm the craft when landing is detected

### Parameters relevant to **LAND/SET-THR** failsafe procedure

#### `failsafe_off_delay`

Delay after failsafe activates before motors finally turn off.  This is the amount of time 'failsafe_throttle' is active.  If you fly at higher altitudes you may need more time to descend safely. Set to zero to keep `failsafe_throttle` active indefinitely.

#### `nav_emerg_landing_speed`

(**LAND** only) Actively controlled descent speed when altitude sensors are available. If altitude sensors aren't available landing descent falls back to using the fixed thottle setting `failsafe_throttle` so ensure this is also set correctly.

#### `failsafe_throttle`

Throttle level used for landing.  Specify a value that causes the aircraft to descend at about 1M/sec. Default is set to 1000 which should correspond to throttle off.

#### `failsafe_fw_roll_angle`

This parameter defines the amount of roll angle (in 1/10 deg units) to execute on failsafe. Negative = LEFT

#### `failsafe_fw_pitch_angle`

This parameter defines the amount of pitch angle (in 1/10 deg units) to execute on failsafe for an airplane. Negative = CLIMB

#### `failsafe_fw_yaw_rate`

This parameter defines the amount of yaw rate (in deg per second units) to execute on failsafe for an airplane. Negative = LEFT

