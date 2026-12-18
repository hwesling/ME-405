
""" MECHA 15 - ROMI """
""" Outer-loop controller with line following and IMU yaw-rate feedback """

import time
import math


S0_FOLLOWING = 0
S1_DEPART = 1
S2_TURNING = 2
S3_STOPPING = 3
S4_ERROR = 4


class TaskLine:

    def __init__(self, read_values, calibration, positions,
                 left_sp, right_sp, base_speed, line_kp,
                 line_go, l_go, r_go, imu, man_go, man_done,
                 left_enc=None, right_enc=None):

        self.state = S0_FOLLOWING

        self.read_values = read_values
        self.calibration = calibration
        self.positions = positions

        self.left_sp = left_sp
        self.right_sp = right_sp
        self.base_speed = base_speed
        self.line_kp = line_kp
        self.line_steer_time = None
        self.line_steer = 0.0
        self.line_steer_rate = 20.0  # Retained for compatibility; not used for capture.
        self.line_peak_min = 0.45       # Trial normalized peak threshold.
        self.line_contrast_min = 0.25   # Trial peak minus background threshold.
        self.line_acquire_speed = 1.5
        self.line_min_speed = 1.0
        self.line_max_correction = 2.5
        self.line_reverse_limit = 1.0
        self.reset_line_tracking()

        self.line_go = line_go
        self.l_go = l_go
        self.r_go = r_go
        self.imu = imu

        self.man_go = man_go
        self.man_done = man_done
        self.left_enc = left_enc
        self.right_enc = right_enc
        self.turn_left_start = 0
        self.turn_right_start = 0

        # Lane-change configuration
        self.direction = 1            # 1 = right, -1 = left (IMU positive right)
        self.departure_delay_s = 2.0
        self.departure_distance_m = 0.16
        self.max_maneuver_time_s = 20.0
        # Geometry and tick targets from the supplied encoder maneuver.
        self.line_spacing_m = 0.20
        self.lane_change_forward_m = 0.8
        self.wheel_track_m = 0.141
        self.wheel_radius_m = 0.035
        self.counts_per_rev = 1440
        x = self.lane_change_forward_m
        y = self.line_spacing_m
        radius = (x*x + y*y) / (4*y)
        self.turn_ratio = ((radius - self.wheel_track_m/2) /
                           (radius + self.wheel_track_m/2))
        arc_m = radius * 2 * math.atan(y/x)
        arc_ticks = arc_m * self.counts_per_rev / (2 * math.pi * self.wheel_radius_m)
        self.first_turn_ticks = 1.1 * arc_ticks
        self.second_turn_ticks = 1.8* arc_ticks
        # Straight search after the second arc curves slightly toward the new
        # line (fraction of search speed); 0 = straight. Tune if it still misses.
        self.search_curve = 0.12
        self.departure_ticks = (self.departure_distance_m*self.counts_per_rev / (2*math.pi*self.wheel_radius_m))

        # S-turn configuration
        self.turn_angle = math.radians(45)
        self.turn_start_heading = 0.0
        self.heading_start = 0.0
        self.searching_for_line = False

        # Yaw-rate controller
        self.yaw_rate_command = 0.6
        self.yaw_rate_kp = 0.8

        # Sensor thresholds
        self.black_threshold = 0.8
        self.white_threshold = 0.2


        # Maneuver tracking
        self.lateral_disp = 0.0
        self.last_update_time = None
        self.maneuver_start_time = None
        self.line_follow_start_time = None
        self.line_detected_start_time = None

        self.new_line = False
        self.lane_change_done = False
        self.run_active = False
        self.maneuver_requested = False

    def stop(self):
        self.left_sp.value = 0
        self.right_sp.value = 0
        self.l_go.value = False
        self.r_go.value = False

    def set_wheel_speeds(self, left, right):
        """Apply wheel-speed setpoints and enable both motors."""

        self.left_sp.value = left
        self.right_sp.value = right
        self.l_go.value = True
        self.r_go.value = True

    def reset_line_tracking(self):
        self.line_filtered = None
        self.line_last_error = 0.0
        self.line_seen_time = None
        self.line_capture = True
        self.line_center_samples = 0
        self.line_command_base = self.line_min_speed

    def line_present(self, weights):
        return self.centroid_calculation(weights) is not None

    def track_line(self, weights, speed=None, initial=False, slow=False):
        """Nonblocking shared tracking and acquisition controller."""
        requested = abs(self.base_speed.value if speed is None else speed)
        now = time.ticks_ms()
        if self.all_black(weights):
            self.line_seen_time = None
            self.line_filtered = None
            self.line_capture = True
            self.line_center_samples = 0
            self.line_command_base = min(requested, self.line_acquire_speed)
            self.set_wheel_speeds(self.line_command_base, self.line_command_base)
            return True
        centroid = self.centroid_calculation(weights)
        if centroid is None:
            # Briefly steer toward the last reliable side, without stopping on
            # white. After 400 ms continue slowly straight under course limits.
            recent = (self.line_seen_time is not None and
                      time.ticks_diff(now, self.line_seen_time) <= 400)
            correction = 0.0
            if recent and abs(self.line_last_error) > 1.0:
                correction = 1.2 if self.line_last_error > 0 else -1.2
            self.line_filtered = None
            self.line_capture = True
            self.line_center_samples = 0
            self.line_command_base = min(requested, self.line_min_speed)
            self.set_wheel_speeds(self.line_command_base - correction,
                                  self.line_command_base + correction)
            return True
        error = centroid - 1.25
        # Smooth small centroid noise, but do not retain the opposite steering
        # direction when a slalom bend changes sides or after an acquisition.
        if self.line_filtered is None or error * self.line_filtered < 0:
            self.line_filtered = error
        else:
            self.line_filtered += 0.65 * (error - self.line_filtered)
        self.line_last_error = error
        self.line_seen_time = now
        if self.line_capture:
            self.line_center_samples = (self.line_center_samples + 1
                                        if abs(error) <= 5.0 else 0)
            if self.line_center_samples >= 3:
                self.line_capture = False
        if slow:
            # Slalom: reduce forward speed on tight bends.
            cap = min(requested, self.line_acquire_speed) if self.line_capture else requested

            base = max(
                min(cap, self.line_min_speed),
                cap / (1.0 + abs(error) / 8.0)
            )

            self.line_command_base = min(
                base, self.line_command_base + 0.15
            )
        else:
            # Normal following: use the requested speed immediately.
            self.line_command_base = requested
            
        base = self.line_command_base
        limit = min(self.line_max_correction, base + self.line_reverse_limit)
        correction = max(-limit, min(limit, self.line_kp.value * self.line_filtered))
        self.set_wheel_speeds(base - correction, base + correction)
        return True

    def set_yaw_rate(self, commanded_rate):
        measured_rate = self.imu.yaw_rate_rad_s()
    
        print("Yaw command:", commanded_rate,
              "Measured yaw rate:", measured_rate)
    
        yaw_correction = self.yaw_rate_kp * (
            commanded_rate - measured_rate
        )
    
        # Limit the correction to reduce aggressive wheel-speed changes.
        max_correction = 1.0
        yaw_correction = max(
            -max_correction,
            min(max_correction, yaw_correction)
        )
    
        base = abs(self.base_speed.value)
    
        left_sp = base + yaw_correction
        right_sp = base - yaw_correction
    
        print("Correction:", yaw_correction,
              "Left SP:", left_sp,
              "Right SP:", right_sp)
    
        self.set_wheel_speeds(left_sp, right_sp)
     
    def calibration_valid(self, calibration, readings):

        if not isinstance(calibration, dict):
            return False

        if "white" not in calibration or "black" not in calibration:
            return False

        if len(readings) != len(self.positions):
            return False

        if (len(calibration["white"]) != len(readings) or
                len(calibration["black"]) != len(readings)):
            return False

        for i in range(len(readings)):
            if calibration["black"][i] <= calibration["white"][i]:
                return False

        return True

    def sensor_weights(self, readings, calibration):
        """Normalize sensor readings: white ~= 0, black ~= 1."""

        weights = []

        for i in range(len(readings)):
            white = calibration["white"][i]
            black = calibration["black"][i]

            weight = (readings[i] - white) / (black - white)
            weight = max(0.0, min(1.0, weight))
            weights.append(weight)

        return weights

    def all_black(self, weights):
        """True when every sensor detects black."""

        if len(weights) != len(self.positions):
            return False

        return all(
            weight >= self.black_threshold for weight in weights
        )

    def centroid_calculation(self, weights):
        """Reject flat background and weight only contrast above its floor."""
        if not weights or len(weights) != len(self.positions):
            return None
        peak = max(weights)
        background = min(weights)
        contrast = peak - background
        if peak < self.line_peak_min or contrast < self.line_contrast_min:
            return None
        floor = background + 0.15 * contrast
        total = 0.0
        moment = 0.0
        for i in range(len(weights)):
            strength = max(0.0, weights[i] - floor)
            total += strength
            moment += self.positions[i] * strength
        return moment / total if total > 0 else None

    def relative_heading(self):
        """Heading relative to the start of the lane-change maneuver."""

        heading = self.imu.heading_rad()

        return (
            (heading - self.heading_start + math.pi)
            % (2 * math.pi)
        ) - math.pi

    def heading_change(self, reference_heading):
        """Wrapped heading change relative to a reference heading."""

        heading = self.imu.heading_rad()

        return (
            (heading - reference_heading + math.pi)
            % (2 * math.pi)
        ) - math.pi

    def forward_speed(self):
        """Estimate forward speed from wheel-speed setpoints."""

        omega_left = self.left_sp.value
        omega_right = self.right_sp.value
        wheel_radius_m = 0.035

        return wheel_radius_m * (omega_left + omega_right) / 2.0

    def update_lateral_disp(self, now):
        """Integrate estimated lateral displacement during the maneuver."""

        if self.last_update_time is None:
            self.last_update_time = now
            return

        dt_ms = time.ticks_diff(now, self.last_update_time)
        self.last_update_time = now

        if dt_ms <= 0:
            return

        dt = dt_ms / 1000.0
        velocity = self.forward_speed()
        heading = self.relative_heading()

        self.lateral_disp += velocity * math.sin(heading) * dt

   
    def reset_turn_ticks(self):
        self.turn_left_start = self.left_enc.get_position()
        self.turn_right_start = self.right_enc.get_position()

    def turn_ticks(self):
        left = self.left_enc.get_position() - self.turn_left_start
        right = self.right_enc.get_position() - self.turn_right_start
        return (left + right) / 2

    def run_lane_curve(self, right):
        outer = max(0.0, min(abs(self.base_speed.value), 15.0))
        inner = outer * max(0.0, min(self.turn_ratio, 1.0))
        if right:
            self.set_wheel_speeds(outer, inner)
        else:
            self.set_wheel_speeds(inner, outer)

    def start_lane_change(self, now):
        """Initialize the first turn."""

        if (self.left_enc is None or self.right_enc is None or
                self.first_turn_ticks is None or self.first_turn_ticks <= 0 or
                self.second_turn_ticks is None or self.second_turn_ticks <= 0):
            print("Set both lane-change tick targets and connect encoders")
            self.finish_run()
            return
        self.reset_turn_ticks()
        self.heading_start = self.imu.heading_rad()
        self.turn_start_heading = self.heading_start

        self.lateral_disp = 0.0
        self.last_update_time = now
        self.maneuver_start_time = now

        self.searching_for_line = False

        self.state = S1_DEPART
        print("Starting first turn")

    def finish_run(self):
        """Stop the robot and signal that the run has ended."""

        self.stop()
        self.line_go.value = False
        self.man_go.value = False
        self.man_done.value = True

        self.run_active = False
        self.state = S0_FOLLOWING


    def run(self):

        while True:

            # Immediate user stop
            if not self.line_go.value:
                self.stop()
                self.man_done.value = True
                self.man_go.value = False

                self.state = S0_FOLLOWING
                self.run_active = False

                yield 2
                continue

            calibration = self.calibration.value

            if calibration is None:
                print("No line calibration loaded")
                self.stop()
                self.line_go.value = False
                self.man_done.value = True
                self.run_active = False

                yield 2
                continue

            now = time.ticks_ms()
            # Accept a new M request while already following the line.
            
            if self.run_active and self.man_go.value:
                self.maneuver_requested = True
                self.lane_change_done = False
                self.line_follow_start_time = None
                self.man_done.value = False
                self.man_go.value = False

            # Initialize each new F or M run.
            if not self.run_active:

                self.maneuver_requested = self.man_go.value

                self.state = S0_FOLLOWING
                self.run_active = True
                self.reset_line_tracking()

                self.new_line = False
                self.lane_change_done = False
                self.searching_for_line = False

                self.heading_start = 0.0
                self.turn_start_heading = 0.0
                self.lateral_disp = 0.0
                self.last_update_time = None
                self.maneuver_start_time = None
                self.line_follow_start_time = None
                self.line_detected_start_time = None

                if self.maneuver_requested:
                    self.man_done.value = False
                else:
                    self.man_done.value = True

                # Capture the request before clearing the shared flag.
                self.man_go.value = False

            readings = self.read_values()

            # Validate sensor count and calibration.
            if not self.calibration_valid(calibration, readings):
                print("Invalid line calibration or sensor configuration")
                self.stop()
                self.line_go.value = False
                self.man_done.value = True
                self.run_active = False

                yield 2
                continue

            weights = self.sensor_weights(readings, calibration)
            centroid = self.centroid_calculation(weights)
            
   

            # Stop on the final black bar after reacquiring the new line.
            if self.new_line and self.all_black(weights):
                self.state = S3_STOPPING

            if self.state == S3_STOPPING:
                self.finish_run()
                yield 2
                continue

            if self.state == S4_ERROR:
                self.finish_run()
                yield 2
                continue

            centroid_mm = self.centroid_calculation(weights)

            # Update displacement while the maneuver is active.
            if self.state in (S1_DEPART, S2_TURNING):
                self.update_lateral_disp(now)


            if self.state == S0_FOLLOWING:

                if centroid_mm is None:
                    # No reliable line: brief last-side recovery, then slow straight.
                    self.line_detected_start_time = None
                    self.line_follow_start_time = None
                    self.track_line(weights)
                    yield 2
                    continue

                if self.line_detected_start_time is None:
                    self.line_detected_start_time = now
                    self.line_follow_start_time = now
                    print("Line detected")


                self.track_line(
                    weights,
                    initial=not self.lane_change_done
                )

                if self.left_enc is not None and self.right_enc is not None:
                    departed = self.turn_ticks() >= self.departure_ticks
                else:
                    departed = (time.ticks_diff(now, self.line_follow_start_time)
                                >= self.departure_delay_s *1000)
                    

                # Only M requests the lane-change maneuver.
                if (self.maneuver_requested
                        and not self.lane_change_done
                        and departed):

                    self.lane_change_done = True
                    self.start_lane_change(now)

       


            elif self.state == S1_DEPART:
                self.run_lane_curve(True)  # Right arc.
                if self.turn_ticks() >= self.first_turn_ticks:
                    self.reset_turn_ticks()
                    self.state = S2_TURNING
                    self.run_lane_curve(False)
                    print("First arc complete; starting left arc")

            elif self.state == S2_TURNING:
                if self.searching_for_line:
                    search_speed = min(abs(self.base_speed.value), 2.0)
                    k = self.search_curve * self.direction  # + = toward new line
                    self.set_wheel_speeds(search_speed * (1 + k),
                                          search_speed * (1 - k))
                else:
                    self.run_lane_curve(False)  # Left arc back to the line.

                # Search during the second turn and straight search. No white
                # gap is required; peak and contrast reject flat background.
                if self.line_present(weights):
                    print("Target line detected:", centroid_mm)
                    self.reset_line_tracking()
                    self.track_line(weights)
                    self.state = S0_FOLLOWING
                    self.new_line = True
                    self.searching_for_line = False
                    self.maneuver_requested = False
                    self.line_detected_start_time = now
                    self.line_follow_start_time = now
                elif (not self.searching_for_line and
                      self.turn_ticks() >= self.second_turn_ticks):
                    self.searching_for_line = True
                    print("Second arc complete; searching for line. rel heading deg=",
                          round(math.degrees(self.relative_heading()), 1),
                          "sum=", round(sum(weights), 2))

            if self.state in (S1_DEPART, S2_TURNING):

                maneuver_elapsed = time.ticks_diff(
                    now, self.maneuver_start_time
                )

                if maneuver_elapsed >= self.max_maneuver_time_s * 1000:
                    print("Lane-change timeout: target line not acquired")

                    self.state = S4_ERROR
                    self.finish_run()

                    yield 2
                    continue

            yield 2
