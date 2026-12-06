# How the Warehouse Robot Controller Works (Beginner's Guide)

Welcome! If you have never built a robot before, this guide will walk you through every piece of how our warehouse robot thinks, moves, and stays safe—using plain language and simple analogies.

---

## 1. The Big Picture: Sense → Think → Act

Every robot, from a tiny toy car to a real warehouse delivery robot, repeats the same three steps dozens of times per second:

1. **Sense** — Read information from the world.
   - *Are my left and right sensors still over the painted route line?*
   - *Is there a box, shelf, or person blocking my path ahead?*
2. **Think** — Make a safe decision based on those readings.
   - *Should I go straight, steer left, steer right, or stop?*
3. **Act** — Turn the motors on or off to carry out that decision.

In our Arduino Uno code (`sketch.ino`), `loop()` runs this **Sense → Think → Act** cycle every 50 milliseconds (20 times per second!).

---

## 2. Meet the Simulation Parts

You don't need real wheels or infrared sensors to learn how the controller works. In **Wokwi**, we simulate each real robot part with a simple electronic component:

| Real Warehouse Robot Part | Wokwi Simulation Part | What It Means |
|---|---|---|
| **Left & Right Line Sensors** (infrared sensors facing the floor) | **Two Slide Switches** (`sw_left`, `sw_right`) | **Switch ON (right)** = sensor sees the marked route (`HIGH`). **Switch OFF (left)** = sensor wandered off onto blank floor (`LOW`). |
| **Front Distance Sensor** (ultrasonic bumper) | **HC-SR04 Sensor** (`ultrasonic`) | Measures how many centimeters (`cm`) away the nearest obstacle is. |
| **Left & Right Wheel Motors** | **Two Green LEDs** (`led_left`, `led_right`) | **LED glowing** = that side's motor is spinning forward. **LED dark** = that wheel is stopped. |

*(Each LED also has a 220 Ω resistor in series—that protects real LEDs from burning out when connected to a 5V Arduino pin.)*

---

## 3. How Two Wheels Steer Without a Steering Wheel

Warehouse robots usually don't steer like cars. Instead, they use **differential steering**—just like pushing a shopping cart or rowing a rowboat:

- Push **both sides** forward → you go **straight**.
- Hold the **left side still** and push only the **right side** → you pivot **left**.
- Hold the **right side still** and push only the **left side** → you pivot **right**.
- Stop **both sides** → you **stop**.

### How Does the Robot Know Which Way It Drifted?

Imagine a strip of tape on the warehouse floor, with two sensors (`L` and `R`) positioned over the tape:

```text
1. CENTERED ON ROUTE (L=1, R=1)        2. DRIFTED RIGHT (L=1, R=0)
       [ L ] [ R ]                              [ L ]   [ R ]
       |  TAPE   |                          |  TAPE   |
       ===========                          ===========
   Left Motor : ON                      Left Motor : OFF
   Right Motor: ON                      Right Motor: ON  -> Pivots LEFT back to tape!

3. DRIFTED LEFT (L=0, R=1)             4. COMPLETELY OFF ROUTE (L=0, R=0)
   [ L ]   [ R ]                        [ L ] [ R ]
       |  TAPE   |                                  |  TAPE   |
       ===========                                  ===========
   Left Motor : ON                      Left Motor : OFF
   Right Motor: OFF -> Pivots RIGHT!    Right Motor: OFF -> Stops safely!
```

Look closely at #2 (**Drifted Right**):
- The robot drifted toward the right side, so its **right** sensor slipped off the tape (`R = 0`), while its **left** sensor is still touching the tape (`L = 1`).
- To get back onto the tape, the robot needs to steer **left**—so it stops the **Left** motor and keeps the **Right** motor running!

---

## 4. Safety First: Why Obstacles Always Win

Suppose the robot drifted slightly left and wants to steer right—**but** a worker drops a crate 12 cm in front of it. Should the robot keep turning?

**No!** It must stop immediately.

In [`robot_controller.h`](../robot_controller.h), our `decideRobotAction()` function checks rules in strict **priority order**:

1. **First: Is the ultrasonic sensor healthy?**
   If `distanceCm < 0` (meaning no echo returned, e.g., an unplugged wire), the robot enters `STATE_SENSOR_FAULT` and turns **both motors OFF**. Never drive blind!
2. **Second: Is an obstacle within `20.0 cm`?**
   If `distanceCm <= 20.0`, the robot enters `STATE_OBSTACLE_STOP` and turns **both motors OFF**—even if the line sensors say "go forward" or "turn".
3. **Third: Follow the marked route.**
   Only when the path ahead is clear (`distanceCm > 20.0`) do we look at the two switches to go forward, turn left, turn right, or stop if off-route.

---

## 5. How the Distance Sensor Measures Centimeters

The **HC-SR04** works like a bat using echolocation:

1. Arduino sends a tiny 10-microsecond pulse on `TRIG` (Pin 9).
2. The sensor emits an ultrasonic chirp and raises `ECHO` (Pin 10) to `HIGH`.
3. When the sound bounces off a box and returns, `ECHO` drops back to `LOW`.
4. Sound travels at roughly `0.0343 cm` per microsecond. Since the sound traveled **to** the box **and back**, we divide by `2`:

$$\text{distance (cm)} = \frac{\text{echo duration (}\mu\text{s)} \times 0.0343}{2}$$

For example, if an object is `20 cm` away, the round-trip echo takes about `1166` microseconds (`1.166 ms`).

---

## 6. Walking Through `decideRobotAction()`

Here is the core decision function from `robot_controller.h`:

```cpp
RobotDecision decideRobotAction(bool leftOnLine, bool rightOnLine, float distanceCm) {
  if (distanceCm < 0.0f) {
    return { STATE_SENSOR_FAULT, false, false, "STOP (SENSOR FAULT)" };
  }
  if (distanceCm <= OBSTACLE_STOP_CM) {
    return { STATE_OBSTACLE_STOP, false, false, "STOP (OBSTACLE)" };
  }
  if (leftOnLine && rightOnLine) {
    return { STATE_FORWARD, true, true, "FORWARD" };
  }
  if (leftOnLine && !rightOnLine) {
    return { STATE_CORRECT_LEFT, false, true, "TURN LEFT (CORRECT DRIFT)" };
  }
  if (!leftOnLine && rightOnLine) {
    return { STATE_CORRECT_RIGHT, true, false, "TURN RIGHT (CORRECT DRIFT)" };
  }
  return { STATE_OFF_ROUTE_STOP, false, false, "STOP (OFF ROUTE)" };
}
```

Notice how clean it is:
- **No hidden global variables**: Given the same 3 inputs, it *always* returns the exact same output.
- **Easy to test**: Because it doesn't touch pins directly, we can test every case automatically (both in Python/C++ and directly in Wokwi's Serial Monitor by sending `T`).

---

## 7. Hands-On Mini Challenges to Try Next

Once you've run the simulation in Wokwi, try experimenting:

1. **Test the boundary**: Set the HC-SR04 slider to `21 cm`, then `20 cm`. Watch both green LEDs switch off right at `20.0 cm`.
2. **Change the safety margin**: Edit `OBSTACLE_STOP_CM` in `robot_controller.h` from `20.0f` to `35.0f` for a faster robot that needs more braking room.
3. **Think like an engineer (Hysteresis)**: What happens if a box sits right at `20.0 cm` and sensor noise fluctuates between `19.9 cm` and `20.1 cm`? The motors would flicker on and off! Try adding a *resume threshold* (stop at `<= 20 cm`, only resume moving when `>= 25 cm`).
