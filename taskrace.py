"""Course coordinator.
TaskLine handles the initial lane change. The garage, black bar and cup push
(S1-S12) use the logic from course_actions / course_sequence. From the CP3 turn
onward (S13+) the original TaskRace IMU-heading logic is unchanged.
The IMU heading decreases for a physical right turn.
"""
import math
import time
from taskline import TaskLine

# All distances in metres, headings in radians, speeds in wheel rad/s.
GRID = 0.025
WHEEL_RADIUS = 0.035
COUNTS_PER_REV = 1440
RIGHT_SIGN = -1                # IMU heading decreases for a right turn.
TURN_SPEED = 1.8
DRIVE_SPEED = 2.0
HEADING_GAIN = 2.0
HEADING_LIMIT = 0.8
TURN_TOL = math.radians(4)
GARAGE_TURN_TOL = math.radians(1)  # Tight settled heading for checked pivots.
GARAGE_PIVOT_SPEED = 2.4
PIVOT_MIN_SPEED = 1.8
PIVOT_LEAD_TICKS = 20
STATE_TIMEOUT_MS = 600000
GARAGE_SETTLE_MS = 300          # Pause used by checked pivots (S31/S32).

# --- Garage / bar / cup push (course_actions / course_sequence logic) ---
GARAGE_APPROACH_DEG = 60        # Right turn from start heading that ends line following.
GARAGE_TARGET_DEG = 89          # Garage alignment target, right of start heading.
GARAGE_ALIGN_TOL_DEG = 2.0      # Alignment tolerance (needs 3 consecutive samples).
GARAGE_ALIGN_SPEED = 1.0        # Pivot speed while aligning to the garage heading.
GARAGE_ALIGN_SAMPLES = 3
GARAGE_CENTER_M = 0.10          # Drive into the garage before the wall pivot.
GARAGE_WALL_TURN_DEG = 80       # Right turn from garage heading to face the wall.
GARAGE_EXIT_TURN_DEG = 80       # Left turn from wall heading to face the exit.
GARAGE_ADVANCE_SPEED = 5.0      # Garage advance speed (course_speed).
GARAGE_WALL_SPEED = 4.0         # Wall approach speed.
GARAGE_REVERSE_SPEED = 2.0
GARAGE_BACK_M = 0.01            # Reverse after bumping the wall.
GARAGE_SEARCH_M = 0.20          # Safety limit for the straight exit-line search.
GARAGE_SEARCH_SPEED = 2.0
PIVOT_TOL_DEG = 2             # turn_to_heading tolerance.
PIVOT_SETTLE_SAMPLES = 4
PIVOT_SPEED_FAST = 0.9
PIVOT_SPEED_SLOW = 0.35
PIVOT_SLOW_WINDOW_DEG = 15
CUP_FOLLOW_SPEED = 2.0          # Line-follow speed from garage exit to black bar.
BAR_ARM_M = 0.10                # Ignore black-bar detections before this distance.
BAR_DARK_COUNT = 6              # Sensors above 0.5 that count as the black bar.
BAR_SAMPLES = 2
BAR_EXTRA_M = 0.05             # Advance after the black bar.
BAR_ADVANCE_SPEED = 2.0
CUP_TURN_DEG = -85              # Right-turn degrees from bar heading to cup (negative = left).
CUP_FORWARD_M = 0.32            # Push distance (m).
CUP_REVERSE_M = 0.33            # Reverse distance after the push.
CUP_HEADING_GAIN = 2.0
CUP_HEADING_LIMIT = 1.0
CUP_SPEED = 5.0                 # rad/s for cup push and reverse.

# --- Original TaskRace constants (after the cup push) ---
AFTER_CUP_M = 3.5 * GRID
TO_LOOP_M = 18 * GRID           # From end of CP3 turn to loop entry.
LOOP_APPROACH_SPEED = 3.0
LOOP_EXIT_ARM_DEG = 45
LOOP_EXIT_M = 5 * GRID
LOOP_SPEED_DROP = 1.0
LOOP_EXIT_MIN_M = 2 * GRID
LOOP_EXIT_BIAS_DEG = 8
SLALOM_ENTRY_SPEED = 0.5
SLALOM_MOTOR_KP = 1.0           # Motor speed-loop Kp while following the slalom.
SLALOM_LINE_KP = 8.0            # Line-follow Kp while following the slalom.
FINISH_MOTOR_KP = 0.5           # Motor Kp from the final turn / reverse onward.
SLALOM_ENTRY_M = 5 * GRID
SLALOM_SEARCH_M = 5 * GRID
SLALOM_EXIT_STRAIGHT_M = 3 * GRID
SLALOM_ARM_DEG = 45
SLALOM_END_TOL = math.radians(8)
FINISH_REVERSE_M = 0.41

S0_LANE = 0
S1_GARAGE_APPROACH = 1
S2_GARAGE_CENTER = 2
S3_FACE_WALL = 3
S4_TO_WALL = 4
S5_BACK_FROM_WALL = 5
S6_FACE_EXIT = 6
S7_FIND_EXIT = 7
S8_EXIT_TO_BAR = 8
S9_BAR_EXTRA = 9
S10_FACE_CUP = 10
S11_PUSH_CUP = 11
S12_BACK_FROM_CUP = 12
S13_FACE_CP3 = 13
S14_TO_CP3 = 14
S15_FACE_LOOP = 15
S16_TO_LOOP = 16
S17_LOOP = 17
S18_LEAVE_LOOP = 18
S19_FIND_SLALOM = 19
S20_SLALOM = 20
S21_FACE_FINISH = 21
S22_REVERSE_FINISH = 22
S23_DONE = 23
S24_ERROR = 24
S25_GARAGE_ALIGN = 25
S26_SLALOM_STRAIGHT = 26
S31_PIVOT_PRE_SETTLE = 31
S32_PIVOT_POST_SETTLE = 32
S33_FACE_SLALOM_SEARCH = 33
S34_ALIGN_LOOP_EXIT = 34


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class TaskRace(TaskLine):
    def __init__(self, read_values, calibration, positions, left_sp, right_sp,
                 base_speed, line_kp, line_go, l_go, r_go, imu, man_go,
                 man_done, left_enc, right_enc, bump_pressed, motor_kp=None):
        super().__init__(read_values, calibration, positions, left_sp, right_sp,
                         base_speed, line_kp, line_go, l_go, r_go, imu,
                         man_go, man_done, left_enc, right_enc)
        self.left_enc, self.right_enc = left_enc, right_enc
        self.bump_pressed = bump_pressed
        self.motor_kp = motor_kp      # Cell shared with the motor tasks
        self.motor_kp_default = None if motor_kp is None else motor_kp.value
        self.line_kp_default = self.line_kp.value
        self.course_state = S0_LANE
        self.start_heading = None
        self.origin = (0, 0)
        self.state_time = 0
        self.target_heading = 0
        self.turn_dir = 1
        self.start_error = 0
        self.last_heading = 0
        self.loop_rotation = 0
        self.loop_exit_armed = False
        self.cup_distance = 0
        self.lane = super().run()
        self.last_approach_report = None
        self.last_report = None
        self.target_heading_report = 0.0
        self.last_loop_approach_report = None
        self.last_slalom_report = None
        self.slalom_armed = False
        # Garage / cup state (course_actions logic)
        self.turn_settle_count = 0
        self.align_samples = 0
        self.bar_samples = 0
        self.garage_target_heading = 0.0
        self.garage_aligned_heading = 0.0
        self.target_wall_heading = 0.0
        self.wall_heading = 0.0
        self.exit_heading = 0.0
        self.line_heading = 0.0
        self.cup_heading = 0.0
        # Checked pivot state (original)
        self.checked_turn_state = None
        self.checked_heading = 0.0
        self.checked_direction = 1
        self.checked_next_state = None
        self.checked_retries = 0

    def capture_start_heading(self):
        self.start_heading = self.imu.heading_rad()
        print('Start heading deg:', math.degrees(self.start_heading))

    def change(self, state):
        previous = self.course_state
        self.course_state = state
        if state in (S8_EXIT_TO_BAR, S16_TO_LOOP, S20_SLALOM) and state != previous:
            self.reset_line_tracking()
        if state == S20_SLALOM:
            self.slalom_armed = False
            self.set_motor_kp(SLALOM_MOTOR_KP)
            self.set_line_kp(SLALOM_LINE_KP)
        elif state == S21_FACE_FINISH:
            self.set_motor_kp(FINISH_MOTOR_KP)
            self.set_line_kp(self.line_kp_default)
        elif state == S23_DONE:
            self.set_motor_kp(self.motor_kp_default)
            self.set_line_kp(self.line_kp_default)
        self.turn_settle_count = 0
        self.align_samples = 0
        self.bar_samples = 0
        self.state_time = time.ticks_ms()
        self.origin = (self.left_enc.get_position(), self.right_enc.get_position())
        print('Course state:', state)

    def set_motor_kp(self, value):
        if self.motor_kp is not None and value is not None:
            self.motor_kp.value = value
            print('Motor Kp:', value)

    def set_line_kp(self, value):
        if value is not None:
            self.line_kp.value = value
            print('Line Kp:', value)

    def distance(self):
        dl = self.left_enc.get_position() - self.origin[0]
        dr = self.right_enc.get_position() - self.origin[1]
        return (dl + dr) * math.pi * WHEEL_RADIUS / COUNTS_PER_REV

    def need(self, distance, label):
        if distance is None or distance <= 0:
            self.fail('Set a measured positive ' + label)
            return False
        return True

    def fail(self, message):
        print('COURSE STOP:', message)
        self.stop()
        self.line_go.value = False
        self.man_go.value = False
        self.set_motor_kp(self.motor_kp_default)
        self.set_line_kp(self.line_kp_default)
        self.course_state = S24_ERROR

    def hold(self, speed, heading, gain=HEADING_GAIN, limit=HEADING_LIMIT):
        # Positive error = target is to the right. For forward and reverse,
        # opposite wheel commands rotate the chassis in the same direction.
        error = RIGHT_SIGN * wrap(heading - self.imu.heading_rad())
        correction = max(-limit, min(limit, gain * error))
        self.set_wheel_speeds(speed + correction, speed - correction)

    def turn_to_heading(self, target):
        """Pivot to an IMU heading (course_turn_to_heading). Returns True once
        the heading has stayed within tolerance for PIVOT_SETTLE_SAMPLES."""
        error_deg = self.degrees_right_to(target)
        if abs(error_deg) <= PIVOT_TOL_DEG:
            self.set_wheel_speeds(0, 0)
            self.turn_settle_count += 1
            if self.turn_settle_count >= PIVOT_SETTLE_SAMPLES:
                print('Heading turn complete: error deg =', round(error_deg, 1))
                return True
            return False
        self.turn_settle_count = 0
        speed = PIVOT_SPEED_FAST
        if abs(error_deg) <= PIVOT_SLOW_WINDOW_DEG:
            speed = PIVOT_SPEED_SLOW
        direction = 1 if error_deg > 0 else -1
        self.set_wheel_speeds(direction * speed, -direction * speed)
        return False

    def report(self, label, interval_ms=300):
        """Rate-limited console line: distance, heading error, commands, measured wheel speed."""
        now = time.ticks_ms()
        if (self.last_report is None or
                time.ticks_diff(now, self.last_report) >= interval_ms):
            factor = 2 * math.pi * 1000000 / COUNTS_PER_REV
            print(label, 'm=', round(self.distance(), 3),
                  'hdg err deg=', round(self.degrees_right_to(self.target_heading_report), 1),
                  'cmd L/R=', round(self.left_sp.value, 1), round(self.right_sp.value, 1),
                  'meas L/R=', round(self.left_enc.get_velocity() * factor, 1),
                  round(self.right_enc.get_velocity() * factor, 1))
            self.last_report = now

    def begin_turn(self, state, heading, direction):
        self.target_heading = heading
        self.turn_dir = direction
        self.start_error = direction * RIGHT_SIGN * wrap(heading - self.imu.heading_rad())
        self.change(state)

    def turn(self):
        """Original pivot used by S13/S15/S21/S33/S34 (IMU heading)."""
        error = self.turn_dir * RIGHT_SIGN * wrap(self.target_heading - self.imu.heading_rad())
        garage = self.course_state in (S13_FACE_CP3, S15_FACE_LOOP,
                                       S33_FACE_SLALOM_SEARCH, S34_ALIGN_LOOP_EXIT)
        tolerance = GARAGE_TURN_TOL if garage else TURN_TOL
        if garage:
            # A crossed target must be checked after settling, never accepted
            # merely because a directed error wrapped or became negative.
            if abs(error) <= tolerance:
                self.set_wheel_speeds(0, 0)
                return True
            if error < 0:
                self.turn_dir = -self.turn_dir
                self.origin = (self.left_enc.get_position(), self.right_enc.get_position())
                error = -error
        elif error <= TURN_TOL or error > self.start_error + math.pi / 2:
            self.set_wheel_speeds(0, 0)
            return True
        direction = self.turn_dir
        speed = TURN_SPEED
        if garage:
            # Taper near target; balance actual opposed encoder travel so a
            # delayed reverse wheel cannot leave the other wheel driving an arc.
            speed = min(GARAGE_PIVOT_SPEED, max(PIVOT_MIN_SPEED, error * 5))
            left_travel = direction * (self.left_enc.get_position() - self.origin[0])
            right_travel = -direction * (self.right_enc.get_position() - self.origin[1])
            lead = left_travel - right_travel
            left_speed = speed * max(0, 1 - max(0, lead) / PIVOT_LEAD_TICKS)
            right_speed = speed * max(0, 1 - max(0, -lead) / PIVOT_LEAD_TICKS)
            self.set_wheel_speeds(direction * left_speed, -direction * right_speed)
        else:
            self.set_wheel_speeds(direction * speed, -direction * speed)
        return False

    def checked_pivot(self, state, heading, direction, next_state):
        self.checked_turn_state = state
        self.checked_heading = heading
        self.checked_direction = direction
        self.checked_next_state = next_state
        self.checked_retries = 0
        self.set_wheel_speeds(0, 0)
        self.change(S31_PIVOT_PRE_SETTLE)

    def settle_checked_pivot(self, state):
        if self.checked_turn_state == S33_FACE_SLALOM_SEARCH:
            w = self.weights_now()
            if w is None:
                return
            if self.line_present(w):
                self.change(S20_SLALOM)
                self.follow(w)
                return
        self.set_wheel_speeds(0, 0)
        if time.ticks_diff(time.ticks_ms(), self.state_time) < GARAGE_SETTLE_MS:
            return
        if state == S31_PIVOT_PRE_SETTLE:
            self.begin_turn(self.checked_turn_state, self.checked_heading,
                            self.checked_direction)
            return
        error = RIGHT_SIGN * wrap(self.checked_heading - self.imu.heading_rad())
        print('Settled pivot', self.checked_turn_state,
              'heading error deg=', round(math.degrees(error), 1))
        if abs(error) <= GARAGE_TURN_TOL:
            self.change(self.checked_next_state)
            if self.checked_next_state == S16_TO_LOOP:
                w = self.weights_now()
                if w is not None: self.follow(w, LOOP_APPROACH_SPEED)
        elif self.checked_retries >= 3:
            self.fail('Course pivot heading did not settle after corrections')
        else:
            self.checked_retries += 1
            self.begin_turn(self.checked_turn_state, self.checked_heading,
                            1 if error > 0 else -1)

    def weights_now(self):
        w = self.get_weights()
        if w is None:
            self.fail('Invalid line calibration')
        return w

    def follow(self, weights, speed=None):
        if speed is None and self.course_state in (S7_FIND_EXIT, S8_EXIT_TO_BAR):
            speed = CUP_FOLLOW_SPEED
        if speed is None and self.course_state == S20_SLALOM:
            speed = SLALOM_ENTRY_SPEED
        return self.track_line(
            weights,
            speed,
            slow=(self.course_state == S20_SLALOM)
        )

    def search(self, weights, limit, next_state, speed=DRIVE_SPEED):
        if not self.need(limit, 'line search distance'):
            return
        self.hold(speed, self.target_heading)
        # No white-gap requirement: accept a strong line immediately.
        if (self.line_present(weights)):
            self.change(next_state)
            self.follow(weights)
            return
        if self.distance() >= limit:
            self.fail('Line not found within search distance')

    def run(self):
        while True:
            try:
                if self.course_state == S0_LANE:
                    if self.start_heading is None:
                        self.fail('Start heading not captured')
                    else:
                        next(self.lane)
                        if self.new_line:
                            self.change(S1_GARAGE_APPROACH)
                        elif not self.line_go.value:
                            self.fail('Lane change stopped or timed out')
                    yield self.course_state
                    continue
                if self.course_state in (S23_DONE, S24_ERROR):
                    yield self.course_state
                    continue
                if not self.line_go.value:
                    self.fail('Course disabled')
                    yield self.course_state
                    continue
                if time.ticks_diff(time.ticks_ms(), self.state_time) > STATE_TIMEOUT_MS:
                    self.fail('State timeout')
                    yield self.course_state
                    continue
                s = self.course_state
                h0 = self.start_heading
                h90 = wrap(h0 + RIGHT_SIGN * math.pi / 2)
                h180 = wrap(h0 + RIGHT_SIGN * math.pi)

                # ---------- Garage, bar and cup push (course_sequence) ----------
                if s == S1_GARAGE_APPROACH:
                    # Follow the line until Romi has turned GARAGE_APPROACH_DEG
                    # right of the start heading.
                    w = self.weights_now()
                    if w is not None:
                        right_deg = math.degrees(
                            RIGHT_SIGN * wrap(self.imu.heading_rad() - h0))
                        now = time.ticks_ms()
                        if (self.last_approach_report is None or
                                time.ticks_diff(now, self.last_approach_report) >= 1000):
                            print('Approach right deg=', round(right_deg, 1),
                                  'line sum=', round(sum(w), 2),
                                  'cmd L/R=', round(self.left_sp.value, 1),
                                  round(self.right_sp.value, 1))
                            self.last_approach_report = now
                        if right_deg >= GARAGE_APPROACH_DEG:
                            print('Garage approach heading:', round(right_deg, 1),
                                  'degrees right')
                            self.garage_target_heading = wrap(
                                h0 + RIGHT_SIGN * math.radians(GARAGE_TARGET_DEG))
                            self.set_wheel_speeds(0, 0)
                            self.change(S25_GARAGE_ALIGN)
                        else:
                            self.follow(w)
                elif s == S25_GARAGE_ALIGN:
                    error_deg = self.degrees_right_to(self.garage_target_heading)
                    if abs(error_deg) <= GARAGE_ALIGN_TOL_DEG:
                        self.set_wheel_speeds(0, 0)
                        self.align_samples += 1
                        if self.align_samples >= GARAGE_ALIGN_SAMPLES:
                            self.garage_aligned_heading = self.imu.heading_rad()
                            print('Garage aligned; heading error:',
                                  round(error_deg, 1), 'degrees')
                            self.change(S2_GARAGE_CENTER)
                    else:
                        self.align_samples = 0
                        direction = 1 if error_deg > 0 else -1
                        self.set_wheel_speeds(direction * GARAGE_ALIGN_SPEED,
                                              -direction * GARAGE_ALIGN_SPEED)
                elif s == S2_GARAGE_CENTER:
                    if self.need(GARAGE_CENTER_M, 'GARAGE_CENTER_M'):
                        if self.distance() >= GARAGE_CENTER_M:
                            self.set_wheel_speeds(0, 0)
                            self.target_wall_heading = wrap(
                                self.garage_target_heading +
                                RIGHT_SIGN * math.radians(GARAGE_WALL_TURN_DEG))
                            self.change(S3_FACE_WALL)
                        else:
                            self.hold(GARAGE_ADVANCE_SPEED, self.garage_aligned_heading, HEADING_GAIN, 1.0)
                elif s == S3_FACE_WALL:
                    if self.turn_to_heading(self.target_wall_heading):
                        self.change(S4_TO_WALL)
                elif s == S4_TO_WALL:
                    if self.bump_pressed():
                        self.wall_heading = self.imu.heading_rad()
                        self.set_wheel_speeds(0, 0)
                        self.change(S5_BACK_FROM_WALL)
                    else:
                        self.hold(GARAGE_WALL_SPEED, self.target_wall_heading, HEADING_GAIN, 1.0)
                elif s == S5_BACK_FROM_WALL:
                    if self.distance() <= -GARAGE_BACK_M:
                        self.set_wheel_speeds(0, 0)
                        # Left turn from the wall heading to face the exit.
                        self.exit_heading = wrap(
                            self.wall_heading -
                            RIGHT_SIGN * math.radians(GARAGE_EXIT_TURN_DEG))
                        self.change(S6_FACE_EXIT)
                    else:
                        self.hold(-GARAGE_REVERSE_SPEED, self.wall_heading)

                elif s == S6_FACE_EXIT:
                    if self.turn_to_heading(self.exit_heading):
                        self.change(S7_FIND_EXIT)
                elif s == S7_FIND_EXIT:
                    w = self.weights_now()
                    if w is not None:
                        if sum(w) >= self.target_line_sum:
                            self.settle_count = 30   # gentle steering right after acquiring
                            self.change(S8_EXIT_TO_BAR)
                            self.follow(w, CUP_FOLLOW_SPEED)
                        elif self.distance() >= GARAGE_SEARCH_M:
                            self.fail('Garage exit line not found within search distance')
                        else:
                            self.hold(GARAGE_SEARCH_SPEED, self.exit_heading)
                elif s == S8_EXIT_TO_BAR:
                    w = self.weights_now()
                    if w is not None:
                        total = sum(w)
                        dark = sum(1 for x in w if x > 0.5)
                        detected = dark >= BAR_DARK_COUNT
                        armed = self.distance() >= BAR_ARM_M
                        self.bar_samples = self.bar_samples + 1 if (armed and detected) else 0
                        if self.bar_samples >= BAR_SAMPLES:
                            self.line_heading = self.imu.heading_rad()
                            self.cup_heading = wrap(
                                self.line_heading +
                                RIGHT_SIGN * math.radians(CUP_TURN_DEG))
                            print('Cup bar detected; dark =', dark)
                            self.change(S9_BAR_EXTRA)
                            self.hold(BAR_ADVANCE_SPEED, self.line_heading)
                        elif detected or dark >= 5 or total < self.lost_line_sum:
                            # Crossing the bar: drive straight, do not steer.
                            self.hold(CUP_FOLLOW_SPEED, self.exit_heading)
                        else:
                            self.follow(w)
                elif s == S9_BAR_EXTRA:
                    if self.need(BAR_EXTRA_M, 'BAR_EXTRA_M'):
                        if self.distance() >= BAR_EXTRA_M:
                            self.set_wheel_speeds(0, 0)
                            self.change(S10_FACE_CUP)
                        else:
                            self.hold(BAR_ADVANCE_SPEED, self.line_heading)
                elif s == S10_FACE_CUP:
                    if self.turn_to_heading(self.cup_heading):
                        self.change(S11_PUSH_CUP)
                elif s == S11_PUSH_CUP:
                    if self.need(CUP_FORWARD_M, 'CUP_FORWARD_M'):
                        self.hold(CUP_SPEED, self.cup_heading,
                                  CUP_HEADING_GAIN, CUP_HEADING_LIMIT)
                        self.target_heading_report = self.cup_heading
                        self.report('Cup push')
                        if self.distance() >= CUP_FORWARD_M:
                            self.cup_distance = self.distance()
                            self.change(S12_BACK_FROM_CUP)
                elif s == S12_BACK_FROM_CUP:
                    self.hold(-CUP_SPEED, self.cup_heading,
                              CUP_HEADING_GAIN, CUP_HEADING_LIMIT)
                    self.target_heading_report = self.cup_heading
                    self.report('Cup reverse')
                    if self.distance() <= -CUP_REVERSE_M:
                        # From here on: original TaskRace IMU-heading logic.
                        self.checked_pivot(S13_FACE_CP3, h90, 1, S14_TO_CP3)

                # ---------- Original TaskRace after the cup push ----------
                elif s == S13_FACE_CP3:
                    if self.turn(): self.change(S32_PIVOT_POST_SETTLE)
                elif s == S14_TO_CP3:
                    self.hold(DRIVE_SPEED, h90)
                    if self.distance() >= AFTER_CUP_M:
                        self.checked_pivot(S15_FACE_LOOP, h180, 1, S16_TO_LOOP)
                elif s == S15_FACE_LOOP:
                    if self.turn(): self.change(S32_PIVOT_POST_SETTLE)
                elif s in (S31_PIVOT_PRE_SETTLE, S32_PIVOT_POST_SETTLE):
                    self.settle_checked_pivot(s)
                elif s == S16_TO_LOOP:
                    if self.need(TO_LOOP_M, 'TO_LOOP_M'):
                        w = self.weights_now()
                        if w is None:
                            yield self.course_state
                            continue
                        self.follow(w, LOOP_APPROACH_SPEED)
                        travel = self.distance()
                        now = time.ticks_ms()
                        if (self.last_loop_approach_report is None or
                                time.ticks_diff(now, self.last_loop_approach_report) >= 1000):
                            factor = 2 * math.pi * 1000000 / COUNTS_PER_REV
                            print('Loop approach m=', round(travel, 3),
                                  'target=', TO_LOOP_M,
                                  'cmd L/R=', round(self.left_sp.value, 1), round(self.right_sp.value, 1),
                                  'meas L/R=', round(self.left_enc.get_velocity()*factor, 1),
                                  round(self.right_enc.get_velocity()*factor, 1))
                            self.last_loop_approach_report = now
                        if travel >= TO_LOOP_M:
                            self.last_heading = self.imu.heading_rad()
                            self.target_heading = h180
                            self.loop_rotation = 0
                            self.loop_exit_armed = False
                            self.change(S17_LOOP)
                elif s == S17_LOOP:
                    w = self.weights_now()
                    if w is not None:
                        heading = self.imu.heading_rad()
                        previous_error = wrap(self.last_heading - h180)
                        error = wrap(heading - h180)
                        self.loop_rotation += wrap(heading - self.last_heading)
                        self.last_heading = heading
                        # Arm after departing the exit direction, not after a
                        # fixed distance or 300 degrees from a late entry sample.
                        if abs(error) >= math.radians(LOOP_EXIT_ARM_DEG):
                            self.loop_exit_armed = True
                        # Accept a sampled crossing too, but never the +/-pi wrap.
                        crossed = (previous_error * error < 0 and
                                   abs(previous_error - error) < math.pi)
                        if self.loop_exit_armed and (abs(error) <= TURN_TOL or crossed):
                            self.target_heading = h180
                            right_error = RIGHT_SIGN * wrap(h180 - heading)
                            self.checked_pivot(S34_ALIGN_LOOP_EXIT, h180,
                                               1 if right_error > 0 else -1,
                                               S18_LEAVE_LOOP)
                            print('Loop exit: aligning to start heading plus 180 deg')
                        else:
                            self.follow(w, max(1.0, abs(self.base_speed.value) - LOOP_SPEED_DROP))
                elif s == S18_LEAVE_LOOP:
                    # Robot has been exiting right of the new line, so aim a
                    # few degrees left and watch for the line from 2 squares on.
                    exit_heading = wrap(self.target_heading -
                                        RIGHT_SIGN * math.radians(LOOP_EXIT_BIAS_DEG))
                    self.hold(DRIVE_SPEED, exit_heading)
                    if self.distance() >= LOOP_EXIT_MIN_M:
                        w = self.weights_now()
                        if w is not None:
                            if (self.line_present(w)):
                                self.change(S20_SLALOM)
                                self.follow(w)
                            elif self.distance() >= LOOP_EXIT_M:
                                # Reported line is 1-2 squares to the left.
                                self.checked_pivot(S33_FACE_SLALOM_SEARCH,
                                                   wrap(h180 - RIGHT_SIGN * math.pi / 4),
                                                   -1, S19_FIND_SLALOM)
                elif s == S34_ALIGN_LOOP_EXIT:
                    if self.turn(): self.change(S32_PIVOT_POST_SETTLE)
                elif s == S33_FACE_SLALOM_SEARCH:
                    w = self.weights_now()
                    if w is not None:
                        if (self.line_present(w)):
                            self.change(S20_SLALOM)
                            self.follow(w)
                        elif self.turn():
                            self.change(S32_PIVOT_POST_SETTLE)
                elif s == S19_FIND_SLALOM:
                    w = self.weights_now()
                    if w is not None: self.search(w, SLALOM_SEARCH_M, S20_SLALOM)

                elif s == S20_SLALOM:
                    # Follow the line until the heading is back at the start heading.
                    w = self.weights_now()
                    if w is not None and self.follow(w):
                        heading_err = abs(wrap(self.imu.heading_rad() - h0))
                        if heading_err >= math.radians(SLALOM_ARM_DEG):
                            self.slalom_armed = True
                        now = time.ticks_ms()
                        if (self.last_slalom_report is None or
                                time.ticks_diff(now, self.last_slalom_report) >= 500):
                            c = self.centroid_calculation(w)
                            print('Slalom follow m=', round(self.distance(), 3),
                                  'heading err deg=', round(math.degrees(heading_err), 1),
                                  'armed=', self.slalom_armed,
                                  'sum=', round(sum(w), 1),
                                  'centroid mm=', None if c is None else round(c, 1),
                                  'cmd L/R=', round(self.left_sp.value, 1),
                                  round(self.right_sp.value, 1))
                            self.last_slalom_report = now
                        if self.slalom_armed and heading_err <= SLALOM_END_TOL:
                            print('Slalom end: heading back at start')
                            self.change(S26_SLALOM_STRAIGHT)

                elif s == S26_SLALOM_STRAIGHT:
                    self.hold(DRIVE_SPEED, h0)
                    if self.distance() >= SLALOM_EXIT_STRAIGHT_M:
                        self.begin_turn(S21_FACE_FINISH, wrap(h0 + RIGHT_SIGN * math.pi / 4),1)
                elif s == S21_FACE_FINISH:
                    if self.turn(): self.change(S22_REVERSE_FINISH)
                elif s == S22_REVERSE_FINISH:
                    if self.need(FINISH_REVERSE_M, 'FINISH_REVERSE_M'):
                        self.hold(-DRIVE_SPEED, self.target_heading)
                        if self.distance() <= -FINISH_REVERSE_M:
                            self.stop()
                            self.line_go.value = False
                            self.man_done.value = True
                            self.change(S23_DONE)
                else:
                    self.fail('Unknown course state')
            except Exception as error:
                self.fail('Exception: ' + str(error))
            yield self.course_state
