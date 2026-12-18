from math import pi
from time import ticks_diff, ticks_us
from course_actions import CourseActions

class CourseSequence(CourseActions):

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
