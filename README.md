[View the published ME 4305 Romi portfolio](https://hwesling.github.io/ME-405/) · [Browse the project firmware on GitHub](https://github.com/hwesling/ME-405/tree/trin)

**MECHA 15 · Trinity Hamilton and Harry Wesling · Cal Poly**

## Contents

[Project Overview](#project-overview) · [Course Strategy](#course-strategy) · [Hardware and Sensors](#hardware-and-sensors) · [Software Design](#software-design) · [Demonstration Videos](#demonstration-videos) · [Results and Limitations](#results-and-limitations) · [Code Setup and Running](#code-setup-and-running)

## Project Overview

We programmed a two-wheeled Pololu Romi to navigate an obstacle course under its own power. Starting at CP#0, the robot had to change lanes, enter a parking garage and touch its wall, push a cup into a marked target, complete a loop, weave through a slalom, and reverse into CP#8 at the starting location. A person could give the start signal. From its first motion onward, Romi had to choose its own wheel commands.

![Course map with the starting area, garage, cup target, loop and slalom](assets/game-track.png)

The track presents two different steering problems. On tape, the robot can measure how far the line lies from its center. In the garage or while pushing the cup, there may be no tape under the chassis. Our strategy was to use reflectance for steering on tape, wheel rotation for travel distance, IMU heading for turns and off-line motion, and a physical switch for wall contact. The checkpoint dots give a reviewer places to time the run. The firmware advances on measurements it can make onboard.

## Course Strategy

Romi records its heading at the start. The course controller calls this direction `h0`, with `h90` and `h180` measured 90° and 180° to its right. The garage, wall, exit, and cup headings are offset from h0 or measured headings. The post-cup states use h90 and h180 directly. Reusing these references gives the robot a direction to steer toward when it leaves the tape.

| Segment | How Romi drives | What triggers the next maneuver |
| --- | --- | --- |
| Lane change, CP#0 to CP#1 | Follow the tape for 0.16 m. Drive a right arc, then a left arc by commanding different inner and outer wheel speeds. Arc 1 ends at 32° right of start ehading, arc 3 at within 2° of start heading. Both are IMU-based. | During the second arc, a line with a total line weight sum greater than or equal to 1.2 gives a valid centroid. The line controller immediately steers onto it and sets `new_line`. If the second arc ends first, the robot continues a straight search, holding 10° right of starting heading at base speed with a 20 second timeout. |
| Garage approach, past CP#2 | Follow the new line until heading is greater than or equal to 60° right of start. | Pivot to `h90`, or 89° as needed. Within 2° for 3 consecutive samples, advance 0.10 m into the garage. |
| Wall contact and exit | Turn to `h180`, or turn to garage heading +80° (about 169° right of start) with 2° tolerance and 4 settling samples, then drive until either bumper closes. Reverse 0.01 m and turn left toward `h90`. | Once the left turn has swept at least 45°, two consecutive valid line readings return control to the line,  search straight for up to 0.20 m. |
| Cup detour and CP#3 | At an all-black bar, 6 sensors above 0.6 for 2 samples, only after 0.10 m of travel advance another 0.05 m and pivot back to `h0`, or a 85° left of the heading at bar detection. Push at 5 rad/s until the measured travel reaches 0.32 m. | Reverse a fixed distance of 0.33 m. Pivot to `h90`, advance 0.0875 m, then turn to `h180` for the loop approach. |
| Loop, CP#4A–CP#4D | Follow the approach for 0.45 m, then reduce the following speed. The loop exit is referenced to `h180`. | Arm the exit once the heading differs from `h180` by at least 45°. Accept a return within 4° or a crossing between two readings. The crossing test excludes the ±π angle wrap. |
| Slalom, CP#5–CP#6 | Align to `h180`, leave the loop with an 8° left bias, and look for the slalom line after 0.05 m. At 0.125 m without a line, pivot left for another search. | A valid line can take over during the pivot, its settling pauses, or the straight search. Once following, arm the finish after a 45° departure from `h0` and start the final turn when the heading returns within 8°. |
| Reverse finish, CP#7–CP#8 | Pivot 45° right of the original heading and reverse with heading correction. | At `distance() <= -FINISH_REVERSE_M` (−0.41 m), stop the wheels, clear `line_go`, set `man_done`, and enter `S23_DONE`. |

## Hardware and Sensors

| Component | How the firmware uses it |
| --- | --- |
| Differential drive and motor drivers | Independent PWM and direction commands let Romi travel straight, trace an arc or pivot in place. Timer 1 supplies 20 kHz PWM on PA8 (right) and PA9 (left). |
| Quadrature encoders | Timer 3 reads the right encoder on PB4/PB5 and Timer 8 reads the left on PC6/PC7. The right count sign is inverted so forward travel has the same sign on both sides. Course odometry uses 1,440 counts/revolution and a 0.035 m wheel radius. |
| Reflectance array | Twelve analog channels span the chassis. Each channel has its own black and white calibration. Sensor 3 had unreliable readings so it was replaced by the average of sensors 2 and 4. Normalizing each reading lets the controller use sensor position in millimeters to locate the tape and count dark channels at the cup marker. |
| BNO055 IMU | At startup the Nucleo configures the IMU on I²C bus 2 at 400 kHz and restores its calibration profile when available. The race controller reads heading in radians and wraps angle differences so a turn across the angle boundary stays small. |
| Bump switches | PH1 (left) and PH0 (right) use internal pull-ups. Contact pulls either input low. The bumper driver polls both pins, allowing the course controller to begin its reverse move on the first observed contact. |
| Start and operator interface | The Nucleo blue button on PC13 supplies an untethered start input. USB serial provides an initial bench interface for calibration, wheel tests and maneuver commands, when the full course is run this interface is not shown or used. |

## Software Design

**One task owns both wheel requests during the run.** At boot, two 50 ms motor tasks run at priority 2 and the serial user task runs at priority 0 with a configured period of 0 ms. The main loop polls the blue switch between scheduler calls. A fresh press with line calibration loaded captures the heading, clears `man_done`, sets `man_go` and `line_go`, and schedules `TaskRace.run()` at priority 1 with a 20 ms period. A held button at reset must be released and pressed again. TaskRace is registered at startup and the blue button initiates its run code.

![Task communication showing the race controller, wheel controllers, serial interface and start switch](assets/diagrams/task-communication.svg)

During `S0_LANE`, the race task advances the lane generator it inherited from `TaskLine`. The lane controller consumes the maneuver request and sets `new_line` when it reacquires the target. On that same update, the race task switches to `S1_GARAGE_APPROACH`. The race and line routines share one object, so this handoff needs no second scheduled task and no inter-task completion flag. [Editable task diagram](assets/diagrams/task-communication.drawio)

**From a line to a steering command.** Each of the twelve reflectance channels is scaled to 0-1 using its own stored white and black readings. Channel 3 is treated as faulty and replaced with the verage of channels 2 and 4. The steering routing sums the twelve weights. If the sum is below 0.75, Romi has too little signal to steer and drives straight. Otherwise it computes a weighted centroid in millimeters, using each sensor's position across the array (+24 mm on the left to - 24 mm on the right). The steering correction is the line-gain `line_kp` (0.35 at startup) times the centroid plus a fixed 1.0 mm offset. The correction is clamped to plus or minus 0.6 times the commanded speed, so one wheel never reverses during ordinary following. It is subtracted from the left wheel and added to the right, so a line to the left shows the left wheel and turns Romi towards it. Wheel setpoints are capped at plus or minus 15 rad/s. For a short window after Romi first acquires a line (15 control cycles after the lane change, 30 after the garage exit), the controller caps speed at 2.5 rad/s and the correction at plus or minus 1.0 rad/s to prevent a sharp swerve onto the new line.


```python
correction = self.line_kp.value * (centroid_mm +1.0)
correction = max(-max_correction, min(max_correction, correction))
self.left_sp.value = self.limit_wheel_speed(speed - correction)
self.right_sp.value = self.limit_wheel_speed(speed + correction)
```

Steering and detection use different tests. Steering uses the normalized weights directly, with no contrast check. A separate detector `line_present()` decides whether a line exists when Romi is searching off the line, such as when leaving the loop and looking for the slalom. It requires a peak weight of at least 0.45 and a contrast of at least 0.25. Other acquisitions are simpler, with the lane change and garage exit line each trigger when the weight sum reaches 1.2. The cup bar is recognized separately, when at least six channels read above 0.5 on two consecutive samples after Romi has traveled 0.1 m from the garage exit. While crossing the bar, Romi drives straight on its exit heading instead of line following. 


**Following the slalom and handling a lost line.** The slalom uses the same steering routine as the rest of the course, but at a fixed 0.5 rad/s. The difference is that the motor speed Kp is raised from its default 0.7 on entering the slalom, so the wheels track the changing setpoints more tightly. If the weight sum falls below 0.75, the controller has no reliable centroid. It does not remember which side the line was last on. It drives both wheels straight at a constant 0.5 rad/s until another line is found. The slalom ends on heading at CP7. Once Romi's heading is within 8° of the initial heading, Romi pivots to a 45° right of the start heading and completes the reverse to the finish.

**From wheel speed to motor effort.** Each motor task updates its encoder and converts the measured count change per microsecond to rad/s using 1,440 counts per revolution. The PI controller compares measured speed with the wheel's live setpoint, limits the requested voltage to ±7.2 V, and converts it to PWM duty. It accumulates speed error using elapsed time and holds the integral when further integration would push the voltage farther into saturation. Startup settings are `kp = 0.3`, `ki = 0.5`, `line_kp = 0.35`, and `base_speed = 5.0` rad/s. Bench samples contain time, setpoint, measured encoder speed and voltage.

**From a maneuver to its successor.** Each ordinary course-state change records both encoder positions and a timestamp. Distance uses the mean wheel travel since that baseline. The CP3, loop enter and exit, and slalom search run through a pivot, stop, wait 300 ms, and recheck the heading before releasing the next motion. The garage section pivots using `turn_to_heading` with sample-count settling. That final check matters when the wheels reach the target angle while the chassis is still moving. The controller allows three corrective turns. After the lane phase, an active state that exceeds 40 seconds enters `S24_ERROR`.

| Course FSM sheet | What to look for |
| --- | --- |
| [Lane change and garage entry](assets/diagrams/race-garage.svg) | Heading arms the garage entrance. A settled heading can skip the alignment turn if it is within 2°. |
| [Wall contact and garage exit](assets/diagrams/race-exit.svg) | Bumper contact starts reverse travel. |
| [Cup detour and loop approach](assets/diagrams/race-cup.svg) | The all-black bar locates the detour. Return is a fixed 0.33 m reverse. |
| [Loop exit and slalom acquisition](assets/diagrams/race-loop.svg) | Heading arms the exit, and several line-detection paths converge at the slalom. |
| [Slalom and reverse finish](assets/diagrams/race-finish.svg) | The finish check requires a departure and return to the initial heading. |
| [Checked pivots and error exits](assets/diagrams/race-pivot.svg) | Shared settle states retry a pivot or stop the course. |

![Slalom and reverse-finish course states](assets/diagrams/race-finish.svg)

[Editable full-course FSM](assets/diagrams/racetrack-fsm.drawio)

## Demonstration Videos

Official Romi Run:
https://studio.youtube.com/video/WbEW5gRyDrU/edit

Additional test run failing to reach CP8:
https://studio.youtube.com/video/Pw1Y2zkK-y4/edit

Additional test run failing to reach CP5 and CP8:
https://studio.youtube.com/video/e7ZbPnXCSis/edit

## Results and Limitations

Task race is initiated on startup with the pre installed nucleo Blue Button initiating the course. With line readings, wheel counts, headings, and bumper contact, Romi reached through the lane, garage, cup, loop and slalom states and cleared both motor enables. This checks the software handoffs. Physical tracking accuracy and checkpoint times require recorded runs.

The encoders establish how far the wheels turned during the push. Confirming that the cup landed inside the target requires an outside view. The same distinction applies at the loop: the controller detects a return to its exit heading, while the video shows whether the chassis crossed each required checkpoint. The farthest checkpoint reached, elapsed times and penalties are awaiting recorded trial evidence.
<!-- Add the farthest official checkpoint, progress repeated in at least two trials, and individual times or penalties from the recordings. -->

## Code Setup and Running

1. Use the firmware folder in this package. It contains the selected revisions under the names MicroPython imports. The entry point is [main.py](firmware/main.py). The course sequence lives in [taskrace.py](firmware/taskrace.py), the inherited line and lane routines in [taskline.py](firmware/taskline.py), and encoder-feedback PI in [taskmotor.py](firmware/taskmotor.py).
2. On the STM32 Nucleo, use MicroPython with `pyb` and the course `cotask` scheduler (including any dependencies from your lab installation). Copy the **contents** of the firmware folder to the board alongside that scheduler. The two calibration JSON files belong beside the Python modules.
3. Reset the board and check the serial messages. Startup disables the motors, checks the BNO055 chip ID, and restores or calibrates its profile. If line calibration is missing, press **B** and follow the black and white prompts for all twelve channels.
4. Position Romi at CP#0 facing the starting line. With the board powered and the button released, press the blue button once at the start signal. This build launches the race from the blue button; the serial F/M commands alone do not schedule it. Reset for another course run.

The included bench interface prints the same four fields recorded by the demo motor task.
