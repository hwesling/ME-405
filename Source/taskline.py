""" MECHA 15 - ROMI """
"""Line following and IMU lane-change task controlled by man_go/man_done."""

from math import pi, sin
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
S9_GARAGE_ENTRY_PIVOT = 9
S10_GARAGE_DRIVE_TO_WALL = 10
S11_GARAGE_REVERSE = 11
S12_GARAGE_EXIT_PIVOT = 12
S13_GARAGE_EXIT_FOLLOW = 13
S14_CUP_READY_PIVOT = 14


class TaskLine:
    def __init__(self, read_values, calibration, positions,
                 left_sp, right_sp, base_speed, line_kp,
                 line_go, l_go, r_go, imu, left_enc, right_enc,
                 man_go, man_done, bump_sensor=None):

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
        self.bump_sensor = bump_sensor

        # Lane-change settings. +1 is left; use -1 for a right lane change.
        self.romi_length_m = 0.16
        self.line_spacing_m = 0.20
        self.lane_change_forward_m = 0.74
        self.wheel_track_m = 0.14  # PLACEHOLDER: measure between wheel centers
        # Two equal circular arcs; centerline radius R = (x^2 + y^2)/(4y).
        x = self.lane_change_forward_m
        y = self.line_spacing_m
        self.turn_radius_m = (x*x + y*y) / (4*y)
        self.turn_ratio = ((self.turn_radius_m - self.wheel_track_m / 2) /
                           (self.turn_radius_m + self.wheel_track_m / 2))
        self.start_left_ticks = 0
        self.start_right_ticks = 0
        self.turn_sign = -1
        self.timeout_s = 20  # allows slow-speed travel; tune after testing

        self.change_time = 0
        self.back_timeout_s = 20

        self.wheel_radius = 0.035
        self.counts_per_rev = 1440
        self.follow_ticks = self.romi_length_m * self.counts_per_rev / (2 * pi * self.wheel_radius)
        # Each of the two arcs has heading change 2*atan(y/x).
        from math import atan
        arc_m = self.turn_radius_m * 2 * atan(y / x)
        self.first_turn_ticks = arc_m * self.counts_per_rev / (2 * pi * self.wheel_radius)
        self.second_turn_ticks = self.first_turn_ticks
        self.motor_init_wait_us = 250_000
        self.max_wheel_speed = 15.0
        self.lost_line_sum = 0.20
        self.target_line_sum = 0.80
        self.white_sum_max = 0.25
        self.black_weight_min = 0.08
        self.white_samples_required = 3

        # Garage sequence: bump -> reverse -> pivot -> follow till all black
        # -> pivot for cup sequence
        self.garage_entry_turn_deg = -90    # use +90 for left turn, -90 for right turn
        self.garage_wall_speed = 2.0
        self.garage_wall_speed_timeout_s = 5.0
        self.garage_reverse_speed = 2.0
        self.garage_reverse_m = .08         # reverse dist after bump
        self.garage_exit_turn_deg = 90
        self.garage_exit_line_timeout_s = 8.0
        self.garage_black_weight_min = 0.80
        self.garage_black_samples_required = 2
        self.garage_cup_turn_deg = 90
        self.garage_pivot_speed = 2.0
        self.garage_reverse_timeout_s = 5.0
        self.garage_pivot_timeout_s = 4.0
        self.garage_line_end_sum = 1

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

        return weights


    def run_line_controller(self, weights, total):
        centroid_mm = 0
        for i in range(len(weights)):
            centroid_mm += self.positions[i] * weights[i]
        centroid_mm /= total

        correction = self.line_kp.value * centroid_mm
        self.left_sp.value = self.limit_wheel_speed(
            self.base_speed.value - correction
        )
        self.right_sp.value = self.limit_wheel_speed(
            self.base_speed.value + correction
        )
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

    def find_target(self):              # DO NOT EVER use self.white_cleared ESPECIALLY if AI suggests it
        weights = self.get_weights()
        if weights is None:
            self.finish_maneuver("Line calibration invalid")
            return
        self.check_line_clear(weights)
        if sum(weights) >= self.target_line_sum:
            print("Target line found")
            self.run_line_controller(weights, sum(weights))
            self.state = S5_FOLLOW_TARGET

    def all_black(self, weights):
        """True only when the complete sensor bar is over a black marker."""
        for weight in weights:
            if weight < self.garage_black_weight_min:
                return False
        return True

    def start_garage_reverse(self):
        self.garage_start_time = ticks_us()
        self.garage_black_samples = 0
        self.remember_wheel_ticks()
        self.state = S11_GARAGE_REVERSE
        print("Garage bumper hit; reversing {:.3f} m".format(self.garage_reverse_m))

    def start_garage_pivot(self):
        self.garage_pivot_start_heading = self.imu.heading_rad()
        self.garage_pivot_start_time = ticks_us()

    def run_garage_pivot(self, degrees):
        """Return True when an IMU-tracked signed pivot is complete."""
        requested = degrees * pi / 180
        direction = 1 if requested >= 0 else -1
        heading = self.imu.heading_rad()
        turned = (heading - self.garage_pivot_start_heading + pi) % (2 * pi) - pi

        self.left_sp.value = self.limit_wheel_speed(
            -direction * self.garage_pivot_speed
        )
        self.right_sp.value = self.limit_wheel_speed(
            direction * self.garage_pivot_speed
        )
        self.l_go.value = True
        self.r_go.value = True

        if direction * turned >= abs(requested):
            return True
        elif ticks_diff(ticks_us(), self.garage_pivot_start_time) >= (
                self.garage_pivot_timeout_s * 1_000_000):
            self.finish_maneuver("Garage pivot timed out")
        return False                

    def run(self):
        while True:

            if self.state == S0_WAIT:
                if self.man_go.value:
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
                # Give both motor tasks time to enable and zero their encoders.
                # Keep the wheel setpoints at zero while they initialize.
                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Lane-change maneuver cancelled")
                elif ticks_diff(ticks_us(), self.start_follow_time) >= self.motor_init_wait_us:
                    self.remember_wheel_ticks()
                    self.state = S2_MAN_FOLLOW_START
                    print("Following one Romi length: {:.0f} ticks".format(self.follow_ticks))

            elif self.state == S2_MAN_FOLLOW_START:
                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Lane-change maneuver cancelled")
                else:
                    weights = self.get_weights()
                    if weights is None or sum(weights) < self.lost_line_sum:
                        self.finish_maneuver("Starting line lost")
                    else:
                        self.run_line_controller(weights, sum(weights))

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
                        if travel >= self.first_turn_ticks:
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
                    self.run_curve(-self.turn_sign)
                    self.find_target()
                    if self.state == S4_TURN_BACK:
                        travel = self.average_wheel_ticks()
                        if travel >= self.second_turn_ticks:
                            print("Second turn: {:.0f} ticks; search straight".format(travel))
                            self.state = S7_SEARCH_TARGET

            elif self.state == S7_SEARCH_TARGET:
                now = ticks_us()
                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Lane-change maneuver cancelled")
                elif ticks_diff(now, self.change_time) / 1_000_000 > self.back_timeout_s:
                    self.finish_maneuver("Target line missed")
                else:
                    speed = max(0.0, min(self.base_speed.value, self.max_wheel_speed))
                    self.left_sp.value = speed
                    self.right_sp.value = speed
                    self.l_go.value = True
                    self.r_go.value = True
                    self.find_target()

            elif self.state == S5_FOLLOW_TARGET:

                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Lane-change maneuver cancelled")

                else:
                    weights = self.get_weights()
                    
                    if weights is None:
                        self.finish_maneuver("Line calibration invalid")

                    elif sum(weights) < self.garage_line_end_sum:
                        print("Garage entrance line ended, pivoting into garage")
                        self.start_garage_pivot()
                        self.state = S9_GARAGE_ENTRY_PIVOT
                        
                    else:
                        self.run_line_controller(weights, sum(weights))

            elif self.state == S9_GARAGE_ENTRY_PIVOT:

                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Garage maneuver cancelled")

                elif self.run_garage_pivot(self.garage_entry_turn_deg):
                    self.garage_start_time = ticks_us()
                    self.state = S10_GARAGE_DRIVE_TO_WALL
                    print("Driving forward to wall")

            elif self.state == S10_GARAGE_DRIVE_TO_WALL:

                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Garage entry cancelled")

                elif self.bump_sensor is not None and self.bump_sensor.pressed():
                    self.start_garage_reverse()
            
                elif ticks_diff(ticks_us(), self.garage_start_time) >= (
                        self.garage_wall_timeout_s * 1_000_000):
                    self.finish_maneuver("Garage wall was not reached")
            
                else:
                    self.left_sp.value = self.garage_wall_speed
                    self.right_sp.value = self.garage_wall_speed
                    self.l_go.value = True
                    self.r_go.value = True

            elif self.state == S11_GARAGE_REVERSE:
                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Garage maneuver cancelled")
            
                elif ticks_diff(ticks_us(), self.garage_start_time) >= (
                        self.garage_reverse_timeout_s * 1_000_000):
                    self.finish_maneuver("Garage reverse distance not reached")
            
                else:
                    self.left_sp.value = -self.garage_reverse_speed
                    self.right_sp.value = -self.garage_reverse_speed
                    self.l_go.value = True
                    self.r_go.value = True
            
                    reverse_ticks = (
                        self.garage_reverse_m * self.counts_per_rev /
                        (2 * pi * self.wheel_radius)
                    )
            
                    if abs(self.average_wheel_ticks()) >= reverse_ticks:
                        print("Garage clear; pivoting onto exit line")
                        self.start_garage_pivot()
                        self.state = S12_GARAGE_EXIT_PIVOT

            elif self.state == S12_GARAGE_EXIT_PIVOT:

                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Garage maneuver cancelled")
            
                elif self.run_garage_pivot(self.garage_exit_turn_deg):
                    self.garage_start_time = ticks_us()
                    self.garage_black_samples = 0
                    self.state = S13_GARAGE_EXIT_FOLLOW
                    print("Following garage exit line")
            
            elif self.state == S13_GARAGE_EXIT_FOLLOW:

                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Garage maneuver cancelled")
            
                elif ticks_diff(ticks_us(), self.garage_start_time) >= (
                        self.garage_exit_line_timeout_s * 1_000_000):
                    self.finish_maneuver("Garage all-black marker not found")
            
                else:
                    weights = self.get_weights()
            
                    if weights is None:
                        self.finish_maneuver("Line calibration invalid leaving garage")
            
                    elif self.all_black(weights):
                        self.garage_black_samples += 1
            
                        if self.garage_black_samples >= self.garage_black_samples_required:
                            print("Garage all-black marker found")
                            self.start_garage_pivot()
                            self.state = S14_CUP_READY_PIVOT
            
                    else:
                        self.garage_black_samples = 0
                        total = sum(weights)
            
                        if total < self.lost_line_sum:
                            self.finish_maneuver("Garage exit line lost")
                        else:
                            self.run_line_controller(weights, total)
            
            elif self.state == S14_CUP_READY_PIVOT:
                
                if not self.man_go.value or not self.line_go.value:
                    self.finish_maneuver("Garage maneuver cancelled")
            
                elif self.run_garage_pivot(self.garage_cup_turn_deg):
                    self.finish_maneuver("Garage exit complete, cup push ready")

            elif self.state == S6_DONE:
                # TaskUser acknowledges this flag, then this task returns idle.
                if not self.man_done.value:
                    self.state = S0_WAIT


            else:
                self.finish_maneuver("TaskLine state error")

            yield self.state
