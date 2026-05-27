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
Small command deadbands are applied at both ends: `LEADER_SEND_DEADBAND_COUNTS`
holds tiny leader encoder jitter, and `LEADER_CMD_DEADBAND` ignores tiny
received command changes on the follower.
The follower also uses motion hysteresis: it starts moving only when the target
error exceeds `MOVE_START_BAND`, then stops once error is below `MOVE_STOP_BAND`.
This prevents the motor from constantly hunting around the target.

The follower uses a damped position controller, not only proportional position
control. `Kp` pulls toward the absolute target, `Kd` damps follower velocity,
and the target slew/filter settings reduce sudden jumps from noisy commands.
If the follower still feels delayed, increase `TARGET_SLEW_COUNTS_PER_SECOND`
or `TARGET_ALPHA`. If it overshoots, lower `Kp` or raise `Kd` slightly.

The follower sends binary contact feedback:

```text
F:raw,0   -> no contact
F:raw,1   -> contact
```

Contact is detected with `CONTACT_RAW_THRESHOLD` and a short sample window in
`follower/follower/follower.ino`. With `INPUT_PULLUP`, no contact is high ADC
and contact is lower ADC, so lower `CONTACT_RAW_THRESHOLD` if contact triggers
too easily.

Set `USE_FORCE` in `leader/leader/leader.ino` to enable or disable leader-side
virtual wall feedback. On the first stable contact packet, the leader records
the current encoder count as `virtualWallCount` and latches the wall. While the
wall is latched, leader motion farther toward closed is resisted and the
position command sent to the follower is clamped at the wall, so the follower
will not command a closer target. The wall releases only after the leader backs
open by `WALL_RELEASE_OPEN_COUNTS` or after `WALL_NO_CONTACT_RELEASE_COUNT`
consecutive no-contact packets. `WALL_CONTACT_CONFIRM_COUNT` prevents one brief
false contact from creating a wall. `WALL_CONTACT_LATENCY_COMP_MS` places the
wall slightly earlier when contact arrives while the leader is closing quickly.
Tune wall feel with `WALL_KP`, `WALL_KD`, `MIN_WALL_PWM`, and `MAX_WALL_PWM`.
If the wall pushes the wrong way, flip `INVERT_FORCE_DIRECTION`.
