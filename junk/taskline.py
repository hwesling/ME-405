""" MECHA 15 - ROMI """
"""Line following and IMU lane-change task controlled by man_go/man_done."""

from math import pi
from time import ticks_diff, ticks_us
from course_sequence import CourseSequence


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


class TaskLine(CourseSequence):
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
        self.garage_advance_m = 0.15
        self.garage_reverse_speed = 2.0
        self.cup_reverse_m = 0.33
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
    



        self.settle_count = 0

        self.corner_follow_m = 0.04
        self.corner_straight_m = 0.08


        self.garage_align_speed = 1.0
        self.garage_align_tolerance_deg = 2

        self.heading_kp = 2.0
        self.heading_max_correction = 1.0
        self.garage_wall_speed = 4.0
        self.course_timeout_s = 40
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
        
        
        self.motor_init_wait_us = 250_000
        self.max_wheel_speed = 15.0
        self.lost_line_sum = 0.75
        self.target_line_sum = 1.2
        self.white_sum_max = 0.25
        self.white_samples_required = 3

        self.state = S0_WAIT
        self.start_follow_time = 0
        self.maneuver_start_time = 0
        self.previous_update_time = 0
        self.heading_start = 0.0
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
