## Wiring Summary for Leader–Follower Haptic Teleoperation

### Leader Arduino Wiring

```text
Leader motor Pin 1 M1   -> Leader Hapkit board / motor driver M1
Leader motor Pin 2 GND  -> Leader Arduino GND
Leader motor Pin 3 A    -> Leader Arduino D2
Leader motor Pin 4 B    -> Leader Arduino D3
Leader motor Pin 5 VCC  -> Leader Arduino 5V
Leader motor Pin 6 M2   -> Leader Hapkit board / motor driver M2
```

### Follower Arduino Wiring

```
Follower motor Pin 1 M1   -> Follower Hapkit board / motor driver M1
Follower motor Pin 2 GND  -> Follower Arduino GND
Follower motor Pin 3 A    -> Follower Arduino D2
Follower motor Pin 4 B    -> Follower Arduino D3
Follower motor Pin 5 VCC  -> Follower Arduino 5V
Follower motor Pin 6 M2   -> Follower Hapkit board / motor driver M2
```

### Follower Force Sensor Wiring

Using the Arduino internal pull-up method, no external resistor is needed.

```
Force sensor one side   -> Follower Arduino A0
Force sensor other side -> Follower Arduino GND
```

### Arduino-to-Arduino Communication Wiring

```
Leader Arduino D11   -> Follower Arduino D10
Follower Arduino D11 -> Leader Arduino D10
Leader Arduino GND   -> Follower Arduino GND
```

### Control Notes

The leader sketch sends an absolute normalized position command:

```text
L:0      -> leader open
L:1000   -> leader closed
```

The current calibration is:

```text
Leader closed  = 0
Leader open    = -370
Follower closed = 0
Follower open   = -1200
```

The follower maps the leader command to absolute follower encoder counts using
`FOLLOWER_OPEN_COUNT` and `FOLLOWER_CLOSED_COUNT` in
`follower/follower/follower.ino`. Boot both mechanisms at the closed mechanical
position so encoder count `0` matches closed.

The follower uses a damped position controller, not only proportional position
control. `Kp` pulls toward the absolute target, `Kd` damps follower velocity,
and the target slew/filter settings reduce sudden jumps from noisy commands.
If the follower still feels delayed, increase `TARGET_SLEW_COUNTS_PER_SECOND`
or `TARGET_ALPHA`. If it overshoots, lower `Kp` or raise `Kd` slightly.

Set `USE_FORCE` in `leader/leader/leader.ino` to enable or disable leader-side
force feedback. When `USE_FORCE` is `false`, the system still sends leader
position commands and the follower still runs position control, but the leader
motor stays off.

Leader force feedback uses `FORCE_RESPONSE_EXPONENT` to make small force sensor
readings feel more obvious, `FORCE_GAIN` for overall sensitivity, `FORCE_ALPHA`
and `FEEDBACK_PWM_SLEW_PER_SECOND` to smooth force changes, and `LEADER_KD` for
velocity damping. Smaller `FORCE_RESPONSE_EXPONENT` values make light contact
feel stronger. `FORCE_THRESHOLD` and `FORCE_RELEASE_THRESHOLD` add hysteresis so
small force sensor noise does not rapidly switch the leader motor on and off. If
stronger force oscillates, reduce `MIN_FEEDBACK_PWM`, reduce `FORCE_GAIN`, lower
`FEEDBACK_PWM_SLEW_PER_SECOND`, or increase `LEADER_KD` slightly. By default,
leader damping cannot reverse the motor direction; set `DAMPING_CAN_REVERSE_MOTOR`
to `true` only when you have verified the damping direction is correct.
