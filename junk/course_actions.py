from math import pi

class CourseActions:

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
