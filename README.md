# ESP32-S3 Time-of-Flight Radar

A short-range radar. A servo sweeps through 180 degrees while a laser distance sensor looks for anything within one meter and raises an alarm. Six FreeRTOS tasks share the work around one state machine.

**Built with:** C++ (Arduino), FreeRTOS, ESP32-S3, VL53L4CD time-of-flight sensor, PlatformIO

![A hand moves in front of the sensor and the light turns from green to red](docs/demo.gif)

*A hand comes into range and sets off the alarm. Played at 2x speed. Recorded with an earlier version of the code. [Watch the full demo](docs/demo.mp4) (no sound).*

## Behavior

| State | Servo | LED | Buzzer |
|---|---|---|---|
| `STARTUP` | One full test sweep | Alternates green and red | Short beeps |
| `READY` | Centered | Solid green | Off |
| `ACTIVE` | Sweeps at about 100 degrees per second | Blinks green | Off |
| `DETECTED` | Sweeps | Flashes red | On |

A button switches between `READY` and `ACTIVE`, and also cancels an alarm. The sensor works in both states. An alarm stays on until nothing has been in range for 3 seconds, then the radar returns to the state it was in before.

## Design

```mermaid
flowchart TB
    ISR[Button interrupt] -- semaphore --> BTN[Button task]
    BTN -- semaphore --> SM[State manager]
    TOF[Sensor task] -- mutex-protected reading --> SM
    SM -- system state --> SERVO[Servo task]
    SM -- system state --> LED[LED task]
    SM -- system state --> BUZ[Buzzer task]
```

- **One owner for the state.** Only the state manager changes the system state. The output tasks just react to it, so each stays short and independent.
- **Short interrupt.** The button interrupt only gives a semaphore. A task does the debouncing.
- **Consistent readings.** A mutex keeps the detection flag and its timestamp together when they pass between tasks.
- **Priorities.** The state manager runs first, then the sensor and button, then the servo, LED and buzzer.

## Wiring

| Part | ESP32-S3 pin |
|---|---|
| VL53L4CD sensor (SDA, SCL) | 41, 42 |
| Servo signal | 40 |
| Buzzer | 39 |
| Button to GND | 37 |
| Status light | On-board RGB LED |

Connect the sensor's XSHUT pin to 3.3 V.

## Build and flash

With [PlatformIO](https://platformio.org):

```sh
pio run --target upload
pio device monitor
```

The serial monitor shows each distance reading and state change.

If a module labeled VL53L4CX gives invalid readings with its own library, try the VL53L4CD library. That is what worked for the sensor used here.
