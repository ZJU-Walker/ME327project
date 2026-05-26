## Wiring Summary for Leader–Follower Haptic Teleoperation

### Leader Arduino Wiring

```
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