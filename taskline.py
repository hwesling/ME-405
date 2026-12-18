""" MECHA 15 - ROMI """
"""Line following and IMU lane-change task controlled by man_go/man_done."""

from math import pi
from time import ticks_diff, ticks_us


S0_WAIT = 0
S1_LINE_FOLLOW = 1
S2_MAN_FOLLOW_START = 2
S3_DEPART = 3
S4_TURN_BACK = 4
S5_FOLLOW_TARGET = 5
S6_DONE = 6
S7_SEARCH_TARGET = 7
S8_START_MOTORS = 8
S9_COURSE = 9


class TaskLine:
    def __init__(self, read_values, calibration, positions,
                 left_sp, right_sp, base_speed, line_kp,
                 line_go, l_go, r_go, imu, left_enc, right_enc,
                 man_go, man_done, course_enabled=False, bump_pressed=None):

        self.start_in_garage = False ### for testing make false for full course

        self.read_values = read_values
        self.calibration = calibration
        self.positions = positions
        self.left_sp = left_sp
        self.right_sp = right_sp
        self.base_speed = base_speed
        self.line_kp = line_kp
        self.line_go = line_go
        self.l_go = l_go
        self.r_go = r_go
        self.imu = imu
        self.left_enc = left_enc
        self.right_enc = right_enc
        self.man_go = man_go
        self.man_done = man_done
        self.course_enabled = course_enabled
        self.bump_pressed = bump_pressed  # Callable returning True on contact.

        # COURSE CALIBRATION:
        self.course_white_sum = 1.3
        self.course_black_sum = 8.0
        self.garage_advance_m = 0.15
        self.garage_reverse_speed = 2.0
        self.garage_right_deg = 70 # Positive means right; slightly over 90.
        self.cup_distance_m = 0.30
        self.cup_reverse_m = 0.33
        self.cup_follow_m = 0.04
        self.corner_to_loop_m = 0.36  # Following-line distance from corner.
        self.loop_exit_clearance_m = 0.10  # Ignore line for this distance.
        self.final_reverse_m = 0.41
        self.heading_right_sign = -1  # +1 if IMU increases on a right turn, else -1.
        self.loop_direction = 1  # +1 right/clockwise, -1 left/counterclockwise.
        self.garage_reverse_m = 0.01
        self.course_speed = 5.0
        self.pivot_speed = 2.0

        self.loop_speed = 3.0
    
        self.cup_speed = 2.0

        self.slalom_speed = 2.0
    

        self.cup_search_start_deg = 60

        self.corner_advance_m = 0.05

        self.settle_count = 0

        self.corner_follow_m = 0.04
        self.corner_straight_m = 0.08


        self.garage_align_speed = 1.0
        self.garage_align_tolerance_deg = 2

        self.heading_kp = 2.0
        self.heading_max_correction = 1.0
        self.garage_wall_speed = 4.0
        self.course_timeout_s = 40
        self.marker_samples_required = 2
        self.course_phase = None
        self.course_entered = False

        # Lane-change settings. +1 is left; use -1 for a right lane change.
        self.romi_length_m = 0.16
        self.line_spacing_m = 0.20
        self.lane_change_forward_m = 0.74
        self.wheel_track_m = 0.141
        x = self.lane_change_forward_m
        y = self.line_spacing_m
        self.turn_radius_m = (x*x + y*y) / (4*y)
        self.turn_ratio = ((self.turn_radius_m - self.wheel_track_m / 2) /
                           (self.turn_radius_m + self.wheel_track_m / 2))
        self.start_left_ticks = 0
        self.start_right_ticks = 0
        self.turn_sign = -1
        self.timeout_s = 20  # allows slow-speed travel; tune after testing

        # Distance to travel before each marker is checked (m)
        self.arm_m = {
            "garage_follow_white": 0.10,
            "cup_follow_black": 0.10,
            "corner_follow_white": 0.10,
            "final_follow_white": 0.10,
        }
        self.change_time = 0
        self.back_timeout_s = 20

        self.wheel_radius = 0.035
        self.counts_per_rev = 1440
        self.follow_ticks = self.romi_length_m * self.counts_per_rev / (2 * pi * self.wheel_radius)
        # Each of the two arcs has heading change 2*atan(y/x).
        from math import atan
        arc_m = self.turn_radius_m * 2 * atan(y / x)
        # Calculated target for each arc.
        arc_ticks = (
            arc_m * self.counts_per_rev
            / (2 * pi * self.wheel_radius)
        )
        
        # Make the first arc 5% longer.
        self.first_turn_ticks = arc_ticks * 1.09
        
        # Keep the second arc's fallback target unchanged.
        self.second_turn_ticks = arc_ticks
        self.motor_init_wait_us = 250_000
        self.max_wheel_speed = 15.0
        self.lost_line_sum = 0.75
        self.target_line_sum = 1.2
        self.white_sum_max = 0.25
        self.black_weight_min = 0.08
        self.white_samples_required = 3

        self.state = S0_WAIT
        self.start_follow_time = 0
        self.maneuver_start_time = 0
        self.previous_update_time = 0
        self.heading_start = 0.0
        self.lateral_displacement = 0.0
        self.white_samples = 0
        self.white_cleared = False


    def stop(self):
        self.left_sp.value = 0
        self.right_sp.value = 0
        self.line_go.value = False
        self.l_go.value = False
        self.r_go.value = False


    def finish_maneuver(self, message):
        print(message)
        self.stop()
        self.man_go.value = False
        self.man_done.value = True
        self.state = S6_DONE


    def limit_wheel_speed(self, speed):
        if speed > self.max_wheel_speed:
            return self.max_wheel_speed
        elif speed < -self.max_wheel_speed:
            return -self.max_wheel_speed
        return speed


    def get_weights(self):
        calibration = self.calibration.value
        if calibration is None:
            return None

        readings = self.read_values()
        if len(readings) != len(self.positions):
            return None

        weights = []
        for i in range(len(readings)):
            #ignoring bad 3rd sensor
            if i == 3:
                weights.append(0.0)
                continue
                
            white = calibration["white"][i]
            black = calibration["black"][i]
            span = black - white
            if span <= 0:
                return None

            weight = (readings[i] - white) / span
            if weight < 0:
                weight = 0
            elif weight > 1:
                weight = 1
            weights.append(weight)
        weights[3] = (weights[2] + weights[4])/2

        return weights


    def run_line_controller(self, weights, total, speed=None, max_correction=None):
        if self.settle_count > 0:
            self.settle_count -= 1
            speed = 2.5 if speed is None else min(speed, 2.5)
            max_correction = 1.0

        if speed is None:
            speed = self.base_speed.value
        if max_correction is None:
            max_correction = 0.6 * abs(speed)
    
        centroid_mm = sum(p * w for p, w in zip(self.positions, weights)) / total
        correction = self.line_kp.value * (centroid_mm + 1.0)
        correction = max(-max_correction, min(max_correction, correction))
    
        self.left_sp.value = self.limit_wheel_speed(speed - correction)
        self.right_sp.value = self.limit_wheel_speed(speed + correction)
        self.l_go.value = True
        self.r_go.value = True

    def remember_wheel_ticks(self):
        self.start_left_ticks = self.left_enc.get_position()
        self.start_right_ticks = self.right_enc.get_position()

    def average_wheel_ticks(self):
        left = self.left_enc.get_position() - self.start_left_ticks
        right = self.right_enc.get_position() - self.start_right_ticks
        return (left + right) / 2

    def run_curve(self, turn_sign):
        # Keep the wheel-speed ratio even when limiting the maximum speed.
        outer = max(0.0, min(self.base_speed.value, self.max_wheel_speed))
        ratio = max(0.0, min(self.turn_ratio, 1.0))
        inner = outer * ratio
        if turn_sign > 0:  # left turn
            self.left_sp.value, self.right_sp.value = inner, outer
        else:  # right turn
            self.left_sp.value, self.right_sp.value = outer, inner
        self.l_go.value = True
        self.r_go.value = True

    def check_line_clear(self, weights):
        if not self.white_cleared:
            if sum(weights) <= self.white_sum_max:
                self.white_samples += 1
            else:
                self.white_samples = 0
            if self.white_samples >= self.white_samples_required:
                self.white_cleared = True
                print("Original line cleared")

    def find_target(self):
        """Look for the target line during the second turn and search."""
        weights = self.get_weights()

        if weights is None:
            self.finish_maneuver("Line calibration invalid")
            return

        total = sum(weights)

        if total >= self.target_line_sum:
            centroid_mm = 0.0

            for i in range(len(weights)):
                centroid_mm += self.positions[i] * weights[i]

            centroid_mm /= total

            print(
                "Target line found:",
                "state =", self.state,
                "sum =", round(total, 2),
                "centroid =", round(centroid_mm, 1)
            )

            # Immediately replace the turn commands with line-follow commands.
            self.settle_count = 15
            self.run_line_controller(weights, total)

            print(
                "Line-follow commands:",
                "left =", round(self.left_sp.value, 2),
                "right =", round(self.right_sp.value, 2)
            )

            self.state = S5_FOLLOW_TARGET

    def begin_course_phase(self, phase):
        self.course_phase = phase
        self.course_entered = False
        print("Course:", phase)

    def course_fail(self, message):
        self.finish_maneuver("Course stopped: " + message)

    def course_drive(self, speed):
        self.left_sp.value = self.limit_wheel_speed(speed)
        self.right_sp.value = self.limit_wheel_speed(speed)
        self.l_go.value = True
        self.r_go.value = True
    def course_drive_heading(self, speed):
        """Drive forward or backward while holding the saved heading."""

        current_heading = self.imu.heading_rad()

        # Shortenot seeinst signed angle from current heading to target heading.
        heading_error = (
            self.straight_target_heading - current_heading + pi
        ) % (2 * pi) - pi

        # Positive means the robot needs a rightward correction.
        right_error = self.heading_right_sign * heading_error

        correction = self.heading_kp * right_error

        correction_limit = min(
            self.heading_max_correction,
            abs(speed)
        )

        correction = max(
            -correction_limit,
            min(correction_limit, correction)
        )

        self.left_sp.value = self.limit_wheel_speed(
            speed + correction
        )

        self.right_sp.value = self.limit_wheel_speed(
            speed - correction
        )

        self.l_go.value = True
        self.r_go.value = True

    def course_follow(self):
        weights = self.get_weights()
        if weights is None:
            self.course_fail("line calibration invalid")
            return None
        total = sum(weights)
        if total <= 0:
            self.course_drive(0)
        else:
            self.run_line_controller(weights, total)
        return total


    def course_distance(self, distance_m, speed, next_phase, following=False,
                        heading=None):

        if distance_m is None or distance_m <= 0:
            self.course_fail("set positive distance for " + self.course_phase)
            return
    
        if not following and self.heading_right_sign not in (-1, 1):
            self.course_fail("configure heading_right_sign")
            return
    
        if not self.course_entered:
            # Save the encoder positions for this movement.
            self.remember_wheel_ticks()
    
            # For straight driving, choose the heading to hold.
            if not following:
                self.straight_target_heading = (
                    self.imu.heading_rad() if heading is None else heading)
    
            self.course_entered = True
    
        target = (distance_m * self.counts_per_rev /
                  (2 * pi * self.wheel_radius))
        direction = 1 if speed > 0 else -1
    
        if direction * self.average_wheel_ticks() >= target:
            self.course_drive(0)
            self.begin_course_phase(next_phase)
    
        elif following:
            weights = self.get_weights()
            if weights is None:
                self.course_fail("line calibration invalid")
            elif sum(weights) >= self.lost_line_sum:
                self.run_line_controller(weights, sum(weights), abs(speed))
            # Otherwise keep the last wheel speeds until the line returns.
    
        else:
            self.course_drive_heading(speed)

    def course_turn(self, degrees_right, next_phase):
        if degrees_right is None or self.heading_right_sign not in (-1, 1):
            self.course_fail("configure turn angle and heading_right_sign")
            return
        if not self.course_entered:
            self.course_heading = self.imu.heading_rad()
            self.course_turned = 0.0
            self.course_entered = True
        heading = self.imu.heading_rad()
        delta = (heading - self.course_heading + pi) % (2 * pi) - pi
        self.course_heading = heading
        self.course_turned += self.heading_right_sign * delta
        direction = 1 if degrees_right > 0 else -1
      
      
        if direction * self.course_turned >= abs(degrees_right) * pi / 180:
            print("turn complete:", "requested = ", degrees_right, "measured = ", round(self.course_turned *180 / pi, 1)
                  )
            self.course_drive(0)
            self.begin_course_phase(next_phase)
        else:
            # Differential drive: right pivot has left wheel forward.
            self.left_sp.value = direction * self.pivot_speed
            self.right_sp.value = -direction * self.pivot_speed
            self.l_go.value = True
            self.r_go.value = True

    def course_find_line(self, next_phase, speed=None):

        if speed is None:
            speed = self.course_speed

        weights = self.get_weights()

        if weights is None:
            self.course_fail("line calibration invalid")
            return

        total = sum(weights)

        if total >= self.target_line_sum:
            self.settle_count = 30          # about 1 second
            self.run_line_controller(weights, total, speed)
            if next_phase == "final_follow_white":
                # Save the heading at the instant the post-circle
                # line is detected.
                self.slalom_start_heading = self.imu.heading_rad()
            self.begin_course_phase(next_phase)

        else:
            self.course_drive(speed)

    def course_follow_until(self, event, next_phase, speed=None):
        if speed is None:
            speed = self.course_speed
    
        if not self.course_entered:
            self.course_samples = 0
            self.remember_wheel_ticks()
            self.course_entered = True
    
        weights = self.get_weights()
        if weights is None:
            self.course_fail("line calibration invalid")
            return
    
        total = sum(weights)
        travel = (self.average_wheel_ticks() * 2 * pi * self.wheel_radius
                  / self.counts_per_rev)
        armed = travel >= self.arm_m.get(self.course_phase, 0.0)
    
        dark = sum(1 for w in weights if w > 0.5)
    
        if event == "white":
            detected = dark == 0 or total < self.lost_line_sum
            needed = 3
        else:
            detected = dark >= 6
            needed = 2
    
        self.course_samples = self.course_samples + 1 if armed and detected else 0
    
        if self.course_samples >= needed:
            if event == "black":
                self.line_heading = self.imu.heading_rad()
                self.cup_heading = (self.line_heading
                                    - self.heading_right_sign * (90 - 5) * pi / 180)            
            print("Marker at", round(travel, 3), "m, dark =", dark)
            self.course_drive(0)
            self.begin_course_phase(next_phase)
        elif detected or dark >= 5 or total < self.lost_line_sum:
            self.course_drive(speed)
        else:
            self.run_line_controller(weights, total, speed)

    def course_loop(self):
        if self.heading_right_sign not in (-1, 1) or self.loop_direction not in (-1, 1):
            self.course_fail("configure heading_right_sign and loop_direction")
            return
    
        if not self.course_entered:
            self.course_heading = self.imu.heading_rad()
            self.course_turned = 0.0
            self.loop_lost = 0
            self.course_entered = True
    
        heading = self.imu.heading_rad()
        delta = (heading - self.course_heading + pi) % (2 * pi) - pi
        self.course_heading = heading
        self.course_turned += self.heading_right_sign * delta
        turned_deg = self.loop_direction * self.course_turned * 180 / pi
    
        if turned_deg >= 356:
            print("Loop done, turned =", round(turned_deg, 1))
            self.course_drive(0)
            self.begin_course_phase("loop_exit_clearance")
            return
    
        weights = self.get_weights()
        if weights is None:
            self.course_fail("line calibration invalid")
        elif sum(weights) >= self.lost_line_sum:
            self.loop_lost = 0
            self.run_line_controller(weights, sum(weights), self.loop_speed)
        else:
            # Keep the last wheel speeds so it stays on the curve.
            self.loop_lost += 1
            if self.loop_lost >= 10:
                self.course_fail("line lost on loop at {} deg".format(round(turned_deg)))

    def degrees_right_to(self, target):
        error = (target - self.imu.heading_rad() + pi) % (2 * pi) - pi
        return self.heading_right_sign * error * 180 / pi

    def run_course(self):
        phase = self.course_phase
        if not self.course_entered:
            self.course_phase_start = ticks_us()
        if ticks_diff(ticks_us(), self.course_phase_start) > self.course_timeout_s * 1000000:
            self.course_fail("timeout in " + phase)
            return

        if phase == "garage_follow_white":

            if self.heading_right_sign not in (-1, 1):
                self.course_fail("configure heading_right_sign")

            elif not hasattr(self, "button_heading"):
                self.course_fail("button heading was not saved")

            else:
                # Mark the phase as entered so the existing timeout runs.
                if not self.course_entered:
                    self.course_entered = True

                current_heading = self.imu.heading_rad()

                # Calculate the signed heading difference from
                # the heading saved when the blue button was pressed.
                heading_change = (
                    current_heading - self.button_heading + pi
                ) % (2 * pi) - pi

                # Positive means Romi has turned right relative
                # to its button-start heading.
                right_change_deg = (
                    self.heading_right_sign
                    * heading_change
                    * 180 / pi
                )

                if right_change_deg >= 60:
                    print(
                        "Garage approach heading:",
                        round(right_change_deg, 1),
                        "degrees right"
                    )

                    # Target heading is exactly 90 degrees right
                    # of the heading saved at the button press.
                    # Target 85 degrees right of the button heading.
                    self.garage_target_heading = (
                        self.button_heading
                        + self.heading_right_sign * 89 * pi / 180
                    ) % (2 * pi)

                    self.course_drive(0)
                    self.begin_course_phase("garage_align")

                else:
                    # Continue following the line toward the garage.
                    weights = self.get_weights()

                    if weights is None:
                        self.course_fail("line calibration invalid")

                    else:
                        total = sum(weights)

                        if total < self.lost_line_sum:
                            # Continue straight if there is not enough
                            # signal for a reliable line centroid.
                            self.course_drive(self.course_speed)

                        else:
                            self.run_line_controller(weights, total)

        elif phase == "garage_align":

            if not self.course_entered:
                self.garage_align_samples = 0
                self.course_entered = True

            # Signed correction needed to reach the target heading.
            # Positive means Romi needs to turn right.
            error_deg = self.degrees_right_to(
                self.garage_target_heading
            )

            if abs(error_deg) <= self.garage_align_tolerance_deg:
                # Command zero and check that the heading stays
                # within tolerance for consecutive updates.
                self.course_drive(0)
                self.garage_align_samples += 1

                if self.garage_align_samples >= 3:
                    # Use the actual aligned heading as the
                    # reference for the forward garage advance.
                    self.garage_aligned_heading = self.imu.heading_rad()

                    print(
                        "Garage aligned; heading error:",
                        round(error_deg, 1),
                        "degrees"
                    )

                    self.begin_course_phase("garage_advance")

            else:
                self.garage_align_samples = 0

                # Pivot in place toward the target.
                if error_deg > 0:
                    # Right correction.
                    self.left_sp.value = self.garage_align_speed
                    self.right_sp.value = -self.garage_align_speed

                else:
                    # Left correction if Romi passed the target.
                    self.left_sp.value = -self.garage_align_speed
                    self.right_sp.value = self.garage_align_speed

                self.l_go.value = True
                self.r_go.value = True


        elif phase == "garage_advance":
            self.course_distance(
                self.garage_advance_m,
                self.course_speed,
                "garage_right",
                heading=self.garage_aligned_heading
            )

        elif phase == "garage_right":
            if not self.course_entered:
                target = self.button_heading + self.heading_right_sign * pi
                self.turn_deg = self.degrees_right_to(target)
            self.course_turn(self.turn_deg, "garage_wall")
        

        elif phase == "garage_wall":

            if self.bump_pressed is None:
                self.course_fail("connect bump_pressed callback")

            elif self.heading_right_sign not in (-1, 1):
                self.course_fail("configure heading_right_sign")

            else:
                if not self.course_entered:
                    # Save the heading once when entering this phase.
                    self.straight_target_heading = self.imu.heading_rad()
                    self.course_entered = True

                if self.bump_pressed():
                    self.wall_heading = self.imu.heading_rad()
                    # Contact reached: stop, then begin the 1 cm reverse.
                    self.course_drive(0)
                    self.begin_course_phase("garage_reverse")

                else:
                    # Continue toward the wall while holding heading.
                    self.course_drive_heading(self.garage_wall_speed)
        elif phase == "garage_reverse":
            self.course_distance(self.garage_reverse_m, -self.garage_reverse_speed, "garage_left")

        elif phase == "garage_left":
            if not self.course_entered:
                target = self.wall_heading - self.heading_right_sign * pi / 2
                self.garage_target_heading = target
                self.turn_deg = self.degrees_right_to(target)
            self.course_turn(self.turn_deg, "garage_find_line")
                
        elif phase == "garage_find_line":
            self.course_entered = True
            weights = self.get_weights()
            if weights is not None and sum(weights) < self.target_line_sum:
                self.straight_target_heading = self.garage_target_heading
                self.course_drive_heading(self.cup_speed)
            else:
                self.course_find_line("cup_follow_black", self.cup_speed)

        elif phase == "cup_follow_black":
            self.course_follow_until("black","cup_advance_10_ticks", self.cup_speed)

        elif phase == "cup_advance_10_ticks":
            # Drive forward two 2 cm squares after the black bar.
            self.course_distance(
                0.05,
                self.cup_speed,
                "cup_left"
            )

        elif phase == "cup_left":
            if not self.course_entered:
                self.turn_deg = self.degrees_right_to(self.cup_heading)
            self.course_turn(self.turn_deg, "cup_forward")
        elif phase == "cup_forward":
            self.course_distance(0.32, self.course_speed, "cup_reverse",
                                 heading=self.cup_heading)
        elif phase == "cup_reverse":
            self.course_distance(self.cup_reverse_m, -self.course_speed,
                                 "cup_right", heading=self.cup_heading)
        elif phase == "cup_right":
            if not self.course_entered:
                self.turn_deg = self.degrees_right_to(self.line_heading)
            self.course_turn(self.turn_deg, "cup_find_line")
        
        elif phase == "cup_find_line":      
            self.course_entered = True
            self.course_find_line("corner_follow_white")
        
        elif phase == "corner_follow_white":
            self.course_distance(self.corner_follow_m, 2.5,
                                 "corner_advance", following=True)
        
        elif phase == "corner_advance":
            self.course_distance(self.corner_straight_m, self.course_speed,
                                 "corner_right", heading=self.line_heading)        
        elif phase == "corner_right":
            self.course_turn(90, "corner_find_line")
        elif phase == "corner_find_line":
            self.course_entered = True
            self.course_find_line("loop_approach")
        elif phase == "loop_approach":
            self.course_distance(self.corner_to_loop_m, self.course_speed, "loop_follow", following=True)
        elif phase == "loop_follow":
            self.course_loop()
        elif phase == "loop_exit_clearance":
            self.course_distance(self.loop_exit_clearance_m, self.course_speed, "loop_find_line")
        elif phase == "loop_find_line":
            self.course_entered = True
            self.course_find_line("final_follow_white")

        elif phase == "final_follow_white":

            if self.heading_right_sign not in (-1, 1):
                self.course_fail("configure heading_right_sign")

            else:
                if not self.course_entered:
                    # Start from the heading saved when the new
                    # line was detected.
                    self.slalom_last_heading = self.slalom_start_heading
                    self.slalom_right_turn = 0.0
                    self.course_entered = True

                heading = self.imu.heading_rad()

                # Signed heading change since the last reading,
                # accounting for IMU wraparound.
                delta = (
                    heading - self.slalom_last_heading + pi
                ) % (2 * pi) - pi

                self.slalom_last_heading = heading

                # Positive accumulated change means a net right turn.
                self.slalom_right_turn += self.heading_right_sign * delta

                if self.slalom_right_turn >= pi:
                    print("Slalom: 180-degree right change reached")
                    self.course_drive(0)
                    self.begin_course_phase("final_right")

                else:
                    weights = self.get_weights()

                    if weights is None:
                        self.course_fail("line calibration invalid")

                    else:
                        total = sum(weights)

                        if total < self.lost_line_sum:
                            # Keep moving straight when there is not
                            # enough signal for a reliable centroid.
                            self.course_drive(self.slalom_speed)
                        else:
                            self.run_line_controller(weights, total, self.slalom_speed)

        elif phase == "final_right":
            self.course_turn(45, "final_reverse")
        elif phase == "final_reverse":
            self.course_distance(self.final_reverse_m, -self.course_speed, "complete")
        elif phase == "complete":
            self.finish_maneuver("Course complete")
        else:
            self.course_fail("unknown state " + str(phase))

    def run(self):
        while True:

            if self.state == S0_WAIT:
                if self.man_go.value:
                    # Normally main.py saves this at the button press.
                    # If it did not, capture it before motors start.
                    if not hasattr(self, "button_heading"):
                        self.button_heading = self.imu.heading_rad()
                        print("Starting heading saved by TaskLine")
                    # M was pressed: this is the only entry into the maneuver.
                    self.man_done.value = False
                    self.line_go.value = True
                    self.left_sp.value = 0
                    self.right_sp.value = 0
                    self.l_go.value = True
                    self.r_go.value = True
                    self.start_follow_time = ticks_us()
                    self.state = S8_START_MOTORS
                    print("Lane-change maneuver started")

                elif self.line_go.value:
                    # F was pressed: ordinary line following only.
                    self.state = S1_LINE_FOLLOW
                    print("Line following started")


            elif self.state == S1_LINE_FOLLOW:
                if not self.line_go.value:
                    self.stop()
                    self.state = S0_WAIT
                    yield self.state
                    continue

                weights = self.get_weights()
                if weights is None or sum(weights) < self.lost_line_sum:
                    print("Line lost or calibration invalid")
                    self.stop()
                    self.state = S0_WAIT
                else:
                    self.run_line_controller(weights, sum(weights))


            elif self.state == S8_START_MOTORS:

                # Give the motor tasks time to enable and zero
                # their encoders before either sequence begins.

                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Maneuver cancelled")

                elif ticks_diff(
                    ticks_us(), self.start_follow_time
                ) >= self.motor_init_wait_us:

                    self.remember_wheel_ticks()

                    if self.start_in_garage:
                        # Begin pointed toward the garage wall.
                        self.begin_course_phase("garage_wall")
                        self.state = S9_COURSE
                        print("Garage test started")

                    else:
                        # Original full-course start.
                        self.state = S2_MAN_FOLLOW_START

                        print(
                            "Following one Romi length: {:.0f} ticks"
                            .format(self.follow_ticks)
                        )

            elif self.state == S2_MAN_FOLLOW_START:

                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Lane-change maneuver cancelled")

                else:
                    weights = self.get_weights()

                    if weights is None:
                        self.finish_maneuver("Starting line calibration invalid")

                    else:
                        total = sum(weights)

                        if total > 0:
                            # Follow using the available sensor reading,
                            # without stopping just because it is below
                            # lost_line_sum.
                            self.run_line_controller(weights, total)

                        else:
                            # A centroid cannot be calculated when the
                            # sum is zero, so drive straight.
                            self.left_sp.value = self.base_speed.value
                            self.right_sp.value = self.base_speed.value
                            self.l_go.value = True
                            self.r_go.value = True

                        if self.average_wheel_ticks() >= self.follow_ticks:
                            self.heading_start = self.imu.heading_rad()
                            self.lateral_displacement = 0.0
                            self.previous_update_time = ticks_us()
                            self.maneuver_start_time = self.previous_update_time

                            self.white_samples = 0
                            self.white_cleared = False

                            self.remember_wheel_ticks()
                            self.state = S3_DEPART

                            print("First turn started")


            elif self.state == S3_DEPART:
                now = ticks_us()
                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Lane-change maneuver cancelled")
                elif ticks_diff(now, self.maneuver_start_time) / 1_000_000 > self.timeout_s:
                    self.finish_maneuver("First turn timed out")
                else:
                    self.run_curve(self.turn_sign)
                    weights = self.get_weights()
                    if weights is None:
                        self.finish_maneuver("Line calibration invalid")
                    else:
                        self.check_line_clear(weights)
                        travel = self.average_wheel_ticks()
                        if -self.degrees_right_to(self.heading_start) >= 32:
                            print("First turn: {:.0f} ticks; turn back".format(travel))
                            self.remember_wheel_ticks()
                            self.change_time = now
                            self.state = S4_TURN_BACK

            elif self.state == S4_TURN_BACK:
                now = ticks_us()

                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Lane-change maneuver cancelled")

                elif ticks_diff(now, self.change_time) / 1_000_000 > self.back_timeout_s:
                    self.finish_maneuver("Target line missed")

                else:
                    # Command the second turn.
                    self.run_curve(-self.turn_sign)

                    # Check for the line on every update during the turn.
                    self.find_target()

                    # Only continue the turn/search if no line was found.
                    if self.state == S4_TURN_BACK:
                        travel = self.average_wheel_ticks()

                        if -self.degrees_right_to(self.heading_start) <= 10:
                            self.straight_target_heading = (
                                self.heading_start + self.heading_right_sign * 10 * pi / 180)
                        
                            print(
                                "Second turn: {:.0f} ticks; search straight"
                                .format(travel)
                            )
                            self.state = S7_SEARCH_TARGET
            elif self.state == S7_SEARCH_TARGET:
                now = ticks_us()
                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Lane-change maneuver cancelled")
                elif ticks_diff(now, self.change_time) / 1_000_000 > self.back_timeout_s:
                    self.finish_maneuver("Target line missed")
                else:
                    speed = max(0.0, min(self.base_speed.value, self.max_wheel_speed))
                    self.course_drive_heading(speed)
                    self.find_target()

            elif self.state == S5_FOLLOW_TARGET:
                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Lane-change maneuver cancelled")
                else:
                    weights = self.get_weights()
                    if weights is None:
                        self.finish_maneuver("Line calibration invalid")
                    elif self.course_enabled:
                        # Keep following the acquired target line as the course begins.
                        self.begin_course_phase("garage_follow_white")
                        self.state = S9_COURSE
                    elif sum(weights) < self.lost_line_sum:
                        self.finish_maneuver("Target line lost")
                    else:
                        self.run_line_controller(weights, sum(weights))

            elif self.state == S9_COURSE:
                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Course cancelled")
                else:
                    self.run_course()

            elif self.state == S6_DONE:
                # TaskUser acknowledges this flag, then this task returns idle.
                if not self.man_done.value:
                    self.state = S0_WAIT


            else:
                self.finish_maneuver("TaskLine state error")

            yield self.state
