"""Draft course coordinator. See COURSE_SETUP.txt before enabling motion.
The attached TaskLine handles the initial lane change; this task then owns
wheel requests. The IMU heading decreases for a physical right turn.
"""
import math
import time
from taskline import TaskLine

# All distances in metres, headings in radians, speeds in wheel rad/s.
GRID = 0.025
WHEEL_RADIUS = 0.035
COUNTS_PER_REV = 1440
RIGHT_SIGN = -1                # IMU heading decreases for a right turn.
TURN_SPEED = 1.8                # Slightly faster (was 1.5).
DRIVE_SPEED = 2.0
HEADING_GAIN = 2.0
HEADING_LIMIT = 0.8
TURN_TOL = math.radians(4)
GARAGE_TURN_TOL = math.radians(1)  # Trial tighter settled garage heading.
GARAGE_PIVOT_SPEED = 2.4        # Slightly faster (was 2.0).
PIVOT_MIN_SPEED = 1.8           # Taper floor (was hard-coded 1.5).
BAR_ADVANCE_SPEED = 1.5         # Trial; previous 2 rad/s advance stalled/reported late.
PIVOT_LEAD_TICKS = 20            # About 3 mm wheel travel; taper leading wheel.
STATE_TIMEOUT_MS = 40000

GARAGE_ARM_M = 0.16            # Preliminary: one Romi length after reacquisition.
GARAGE_ALIGN_MIN_DEG = 60      # Trial value; verify this is past earlier bends.
GARAGE_ALIGN_MAX_DEG = 120
GARAGE_CENTER_M = 0.18          # 18 cm: add 2 squares before wall pivot.
GARAGE_BACK_M = 0.01            # Trial: 1 cm reverse, matching earlier course file.
GARAGE_DRIVE_SPEED = 3.0        # rad/s, trial garage forward wheel speed.
GARAGE_REVERSE_SPEED = 1.5      # rad/s, trial reverse wheel speed.
GARAGE_SETTLE_MS = 300          # Nonblocking pause before straight/turn motion.
GARAGE_EXIT_SPEED = 3.0         # Line-follow speed from garage exit to black bar (was base speed).
GARAGE_SEARCH_M = 5 * GRID     # Garage exit search: 5 squares = 0.125 m (was 3).
GARAGE_EXIT_PIVOT_SPEED = 1.5  # Slow left pivot while sweeping for the exit line.
GARAGE_SEARCH_SPEED = 1.5      # Straight search speed if the pivot ends without the line.
GARAGE_EXIT_LINE_MIN_DEG = 45  # Trial: arm line detection partway through turn.
GARAGE_EXIT_LINE_SAMPLES = 2
BAR_EXTRA_M = 0.030            # 3 cm: add 1 square after garage black bar.
CUP_FORWARD_M = 13 * GRID      # 13 squares = 0.325 m.
CUP_REVERSE_OFFSET_M = -GRID  # Previous +2 squares minus 3: push minus 2.5 cm.
CUP_HEADING_GAIN = 4.0         # Trial stronger hold during cup push/return.
CUP_HEADING_LIMIT = 1.2
CUP_SPEED = 3.0                 # rad/s for cup push and reverse.
AFTER_CUP_M = 3.5 * GRID  # 8.75 cm: subtract 5 squares from previous 21.25 cm.
TO_LOOP_M = 18 * GRID          # From end of CP3 turn to loop entry.
LOOP_APPROACH_SPEED = 3.0      # rad/s base speed while following toward loop.
LOOP_EXIT_ARM_DEG = 45         # Must leave exit heading before accepting its return.
LOOP_EXIT_M = 5 * GRID
LOOP_SPEED_DROP = 1.0          # In-loop follow speed = base speed minus this.
LOOP_EXIT_MIN_M = 2 * GRID     # Start looking for the new line this early.
LOOP_EXIT_BIAS_DEG = 8         # Aim this far left of exit heading (robot drifts right).
SLALOM_ENTRY_SPEED = 3.0       # Follow speed just after acquiring the slalom line.
SLALOM_ENTRY_M = 3 * GRID      # Distance on the slalom line before full base speed.
SLALOM_SEARCH_M = 5 * GRID     # Maximum slalom line search distance.
SLALOM_ARM_DEG = 45            # Must be this far from start heading before the end check counts.
SLALOM_END_TOL = math.radians(8)  # Slalom ends when heading is back within this of start.
# Drawing coordinates CP7 (400,500), CP0 (100,800), in mm.
# Robot centre / sensor offsets and CP7 stopping point still need measurement.
FINISH_REVERSE_M = 0.41       # From completion of the final 45-degree turn.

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
S26_GARAGE_ALIGN_SETTLE = 26
S27_GARAGE_REVERSE_SETTLE = 27
S28_GARAGE_FORWARD_SETTLE = 28
S29_WALL_HEADING_SETTLE = 29
S30_CUP_TURN_SETTLE = 30
S31_PIVOT_PRE_SETTLE = 31
S32_PIVOT_POST_SETTLE = 32
S33_FACE_SLALOM_SEARCH = 33
S34_ALIGN_LOOP_EXIT = 34


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class TaskRace(TaskLine):
    def __init__(self, read_values, calibration, positions, left_sp, right_sp,
                 base_speed, line_kp, line_go, l_go, r_go, imu, man_go,
                 man_done, left_enc, right_enc, bump_pressed):
        super().__init__(read_values, calibration, positions, left_sp, right_sp,
                         base_speed, line_kp, line_go, l_go, r_go, imu,
                         man_go, man_done, left_enc, right_enc)
        self.left_enc, self.right_enc = left_enc, right_enc
        self.bump_pressed = bump_pressed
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
        self.last_wall_pivot_report = None
        self.wall_alignment_retries = 0
        self.entry_alignment_retries = 0
        self.last_bar_report = None
        self.last_loop_approach_report = None
        self.garage_exit_turn_heading = None
        self.garage_exit_line_samples = 0
        self.last_slalom_report = None
        self.slalom_armed = False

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
        self.state_time = time.ticks_ms()
        self.origin = (self.left_enc.get_position(), self.right_enc.get_position())
        print('Course state:', state)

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
        self.course_state = S24_ERROR

    def hold(self, speed, heading, gain=HEADING_GAIN, limit=HEADING_LIMIT):
        # Positive error = target is to the right. For forward and reverse,
        # opposite wheel commands rotate the chassis in the same direction.
        error = RIGHT_SIGN * wrap(heading - self.imu.heading_rad())
        correction = max(-limit, min(limit, gain * error))
        self.set_wheel_speeds(speed + correction, speed - correction)

    def begin_turn(self, state, heading, direction):
        if state == S6_FACE_EXIT:
            self.garage_exit_turn_heading = self.imu.heading_rad()
            self.garage_exit_line_samples = 0
        self.target_heading = heading
        self.turn_dir = direction
        self.start_error = direction * RIGHT_SIGN * wrap(heading - self.imu.heading_rad())
        self.change(state)

    def turn(self):
        error = self.turn_dir * RIGHT_SIGN * wrap(self.target_heading - self.imu.heading_rad())
        garage = self.course_state in (S25_GARAGE_ALIGN, S3_FACE_WALL, S6_FACE_EXIT,
                                       S10_FACE_CUP, S13_FACE_CP3, S15_FACE_LOOP,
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
            if self.course_state == S6_FACE_EXIT:
                speed = min(speed, GARAGE_EXIT_PIVOT_SPEED)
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
        readings = self.read_values()
        cal = self.calibration.value
        if not self.calibration_valid(cal, readings):
            self.fail('Invalid line calibration')
            return None
        return self.sensor_weights(readings, cal)

    def follow(self, weights, speed=None):
        if speed is None and self.course_state in (
                S6_FACE_EXIT, S7_FIND_EXIT, S8_EXIT_TO_BAR):
            speed = GARAGE_EXIT_SPEED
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

                if s == S1_GARAGE_APPROACH:
                    if self.need(GARAGE_ARM_M, 'GARAGE_ARM_M'):
                        w = self.weights_now()
                        if w is not None and self.follow(w):
                            # Distance gating prevents the earlier S-bend from
                            # being mistaken for the turn after CP2.
                            heading = self.imu.heading_rad()
                            travel = self.distance()
                            now = time.ticks_ms()
                            if (self.last_approach_report is None or
                                time.ticks_diff(now, self.last_approach_report) >= 1000):
                                right_degrees = math.degrees(
                                    RIGHT_SIGN * wrap(heading - h0))
                                centroid = self.centroid_calculation(w)
                                # get_velocity() is updated by each motor task;
                                # its units are encoder counts per microsecond.
                                factor = 2 * math.pi * 1000000 / COUNTS_PER_REV
                                left_measured = self.left_enc.get_velocity() * factor
                                right_measured = self.right_enc.get_velocity() * factor
                                print('Approach m=', round(travel, 2),
                                      'right deg=', round(right_degrees, 1),
                                      'line sum=', round(sum(w), 1),
                                      'centroid mm=', None if centroid is None else round(centroid, 1),
                                      'cmd L/R=', round(self.left_sp.value, 1), round(self.right_sp.value, 1),
                                      'meas L/R=', round(left_measured, 1), round(right_measured, 1))
                                self.last_approach_report = now
                            right_change = RIGHT_SIGN * wrap(heading - h0)
                            armed = travel >= GARAGE_ARM_M
                            in_approach_window = (
                                math.radians(GARAGE_ALIGN_MIN_DEG) <= right_change <=
                                math.radians(GARAGE_ALIGN_MAX_DEG))
                            if armed and in_approach_window:
                                if abs(wrap(heading-h90)) < GARAGE_TURN_TOL:
                                    self.set_wheel_speeds(0, 0)
                                    self.change(S26_GARAGE_ALIGN_SETTLE)
                                else:
                                    # Begin alignment before relying on the
                                    # line to reach exactly 90 degrees.
                                    direction = 1 if right_change < math.pi/2 else -1
                                    print('Garage approach reached; aligning to 90 right')
                                    self.begin_turn(S25_GARAGE_ALIGN, h90, direction)
                                    self.turn()
                elif s == S25_GARAGE_ALIGN:
                    if self.turn(): self.change(S26_GARAGE_ALIGN_SETTLE)
                elif s == S26_GARAGE_ALIGN_SETTLE:
                    # Keep motor tasks enabled at zero; yield while settling.
                    self.set_wheel_speeds(0, 0)
                    if time.ticks_diff(time.ticks_ms(), self.state_time) >= GARAGE_SETTLE_MS:
                        error = RIGHT_SIGN * wrap(h90 - self.imu.heading_rad())
                        print('Entry settled heading error deg=', round(math.degrees(error), 1))
                        if abs(error) <= GARAGE_TURN_TOL:
                            self.change(S2_GARAGE_CENTER)
                        elif self.entry_alignment_retries >= 3:
                            self.fail('Entry heading did not settle after corrections')
                        else:
                            self.entry_alignment_retries += 1
                            self.begin_turn(S25_GARAGE_ALIGN, h90, 1 if error > 0 else -1)
                elif s == S2_GARAGE_CENTER:
                    if self.distance() >= GARAGE_CENTER_M:
                        self.set_wheel_speeds(0, 0)
                        self.change(S28_GARAGE_FORWARD_SETTLE)
                    else:
                        self.hold(GARAGE_DRIVE_SPEED, h90)
                elif s == S28_GARAGE_FORWARD_SETTLE:
                    # Clear forward motion before the in-place right pivot.
                    self.set_wheel_speeds(0, 0)
                    if time.ticks_diff(time.ticks_ms(), self.state_time) >= GARAGE_SETTLE_MS:
                        self.wall_alignment_retries = 0
                        self.begin_turn(S3_FACE_WALL, h180, 1)
                elif s == S3_FACE_WALL:
                    complete = self.turn()
                    now = time.ticks_ms()
                    if (self.last_wall_pivot_report is None or complete or
                            time.ticks_diff(now, self.last_wall_pivot_report) >= 500):
                        factor = 2 * math.pi * 1000000 / COUNTS_PER_REV
                        left_measured = self.left_enc.get_velocity() * factor
                        right_measured = self.right_enc.get_velocity() * factor
                        remaining = RIGHT_SIGN * wrap(
                            self.target_heading - self.imu.heading_rad())
                        print('Wall pivot remaining right deg=', round(math.degrees(remaining), 1),
                              'cmd L/R=', round(self.left_sp.value, 1), round(self.right_sp.value, 1),
                              'meas L/R=', round(left_measured, 1), round(right_measured, 1))
                        self.last_wall_pivot_report = now
                    if complete:
                        self.change(S29_WALL_HEADING_SETTLE)
                elif s == S29_WALL_HEADING_SETTLE:
                    self.set_wheel_speeds(0, 0)
                    if time.ticks_diff(time.ticks_ms(), self.state_time) >= GARAGE_SETTLE_MS:
                        right_error = RIGHT_SIGN * wrap(h180 - self.imu.heading_rad())
                        print('Wall settled heading error deg=', round(math.degrees(right_error), 1))
                        if abs(right_error) <= GARAGE_TURN_TOL:
                            self.change(S4_TO_WALL)
                        elif self.wall_alignment_retries >= 3:
                            self.fail('Wall heading did not settle after corrections')
                        else:
                            self.wall_alignment_retries += 1
                            direction = 1 if right_error > 0 else -1
                            self.begin_turn(S3_FACE_WALL, h180, direction)
                elif s == S4_TO_WALL:
                    if self.bump_pressed():
                        self.set_wheel_speeds(0, 0)
                        self.change(S5_BACK_FROM_WALL)
                    else:
                        self.hold(GARAGE_DRIVE_SPEED, h180)
                elif s == S5_BACK_FROM_WALL:
                    if self.distance() <= -GARAGE_BACK_M:
                        self.set_wheel_speeds(0, 0)
                        self.change(S27_GARAGE_REVERSE_SETTLE)
                    else:
                        self.hold(-GARAGE_REVERSE_SPEED, h180)
                elif s == S27_GARAGE_REVERSE_SETTLE:
                    self.set_wheel_speeds(0, 0)
                    if time.ticks_diff(time.ticks_ms(), self.state_time) >= GARAGE_SETTLE_MS:
                        self.begin_turn(S6_FACE_EXIT, h90, -1)
                elif s == S6_FACE_EXIT:
                    w = self.weights_now()
                    if w is not None:
                        # Ignore detections until partway through the left turn,
                        # so the approach line is less likely to be mistaken
                        # for the garage exit. No all-white requirement.
                        delta = wrap(self.imu.heading_rad() - self.garage_exit_turn_heading)
                        left_deg = math.degrees(-RIGHT_SIGN * delta)
                        line_seen = (left_deg >= GARAGE_EXIT_LINE_MIN_DEG and
                                     self.line_present(w))
                        self.garage_exit_line_samples = (
                            self.garage_exit_line_samples + 1 if line_seen else 0)
                        if self.garage_exit_line_samples >= GARAGE_EXIT_LINE_SAMPLES:
                            print('Garage exit line found during left turn')
                            self.change(S8_EXIT_TO_BAR)
                            self.follow(w)
                        elif self.turn():
                            self.target_heading = h90
                            self.change(S7_FIND_EXIT)
                elif s == S7_FIND_EXIT:
                    w = self.weights_now()
                    if w is not None: self.search(w, GARAGE_SEARCH_M, S8_EXIT_TO_BAR, GARAGE_SEARCH_SPEED)
                elif s == S8_EXIT_TO_BAR:
                    w = self.weights_now()
                    if w is not None:
                        if self.all_black(w):
                            print('Cup bar detected; extra forward m=', BAR_EXTRA_M,
                                  'weights=', w)
                            self.change(S9_BAR_EXTRA)
                            self.hold(BAR_ADVANCE_SPEED, h90)
                        else: self.follow(w)
                elif s == S9_BAR_EXTRA:
                    if self.need(BAR_EXTRA_M, 'BAR_EXTRA_M'):
                        self.hold(BAR_ADVANCE_SPEED, h90)
                        now = time.ticks_ms()
                        if (self.last_bar_report is None or
                                time.ticks_diff(now, self.last_bar_report) >= 1000):
                            print('Cup bar advance m=', round(self.distance(), 3),
                                  'target=', BAR_EXTRA_M,
                                  'cmd L/R=', self.left_sp.value, self.right_sp.value)
                            self.last_bar_report = now
                        if self.distance() >= BAR_EXTRA_M:
                            self.set_wheel_speeds(0, 0)
                            self.change(S30_CUP_TURN_SETTLE)
                elif s == S30_CUP_TURN_SETTLE:
                    self.set_wheel_speeds(0, 0)
                    if time.ticks_diff(time.ticks_ms(), self.state_time) >= GARAGE_SETTLE_MS:
                        self.checked_pivot(S10_FACE_CUP, h0, -1, S11_PUSH_CUP)
                elif s == S10_FACE_CUP:
                    if self.turn(): self.change(S32_PIVOT_POST_SETTLE)
                elif s == S11_PUSH_CUP:
                    if self.need(CUP_FORWARD_M, 'CUP_FORWARD_M'):
                        self.hold(CUP_SPEED, h0, CUP_HEADING_GAIN, CUP_HEADING_LIMIT)
                        if self.distance() >= CUP_FORWARD_M:
                            self.cup_distance = self.distance()
                            self.change(S12_BACK_FROM_CUP)
                elif s == S12_BACK_FROM_CUP:
                    self.hold(-CUP_SPEED, h0, CUP_HEADING_GAIN, CUP_HEADING_LIMIT)
                    if self.distance() <= -(self.cup_distance + CUP_REVERSE_OFFSET_M):
                        self.checked_pivot(S13_FACE_CP3, h90, 1, S14_TO_CP3)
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
                            self.begin_turn(S21_FACE_FINISH, wrap(h0+RIGHT_SIGN*math.pi/4), 1)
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
