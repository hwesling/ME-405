"""High-level race controller for the ME 4305 Romi.

This task owns the wheel-speed requests for an entire race.  It therefore
replaces the scheduled TaskLine task during a race, but it uses the same line
sensor calibration, motor tasks, IMU, and bumper driver.

Change the constants and ROUTE below to tune a course.  The low-level motor
and line-task files do not need route-specific edits.
"""

from math import pi, sin
from time import ticks_diff, ticks_us


# --------------------------- COURSE SETTINGS ------------------------------
# All speeds are wheel angular speeds in rad/s.  Distances are metres.
BASE_SPEED = 4.0
LINE_KP = 0.50                 # wheel-speed correction per centroid mm
MAX_WHEEL_SPEED = 12.0
WHEEL_RADIUS_M = 0.035
COUNTS_PER_REV = 1440

# A lane change first follows the initial line, then departs using IMU yaw
# control until it reaches half the desired lateral spacing, turns back, and
# reacquires the adjacent line.
LANE_DIRECTION = -1            # +1 = left, -1 = right
LANE_SPACING_M = 0.15
LANE_FOLLOW_BEFORE_S = 1.0
LANE_YAW_RATE_RAD_S = 1.0
LANE_YAW_KP = 0.35
LANE_TIMEOUT_S = 10.0

# Sensor thresholds use normalized blackness: white = 0.0, black = 1.0.
LINE_LOST_SUM = 0.05
LINE_SEEN_SUM = 1.2
WHITE_SUM_MAX = 0.80
BLACK_WEIGHT_MIN = 0.08
WHITE_SAMPLES_REQUIRED = 1
LINE_CONFIRM_S = 0.03
DEFAULT_TIMEOUT_S = 10.0

# Set False only if another task will set race_start.value = True.
AUTO_START = False

# Edit this route, rather than taskline.py.  Each tuple is one maneuver.
# Supported actions:
#   ("follow_distance", metres)       follow a line for a distance
#   ("follow_until_lost",)            follow until the line ends
#   ("lane_change",)                  execute the IMU lane change above
#   ("straight", metres)              + forward, - reverse
#   ("pivot", degrees)                + left/CCW, - right/CW
#   ("until_bump",)                   drive forward until either bumper
#   ("stop",)
ROUTE = (
    ("follow_distance", 0.18),
    ("lane_change",),
    ("follow_until_lost",),
    ("pivot", -90),
    ("until_bump",),
    ("straight", -0.15),
    ("pivot", -90),
    ("follow_until_lost",),
    ("stop",),
)


class RaceTrack:
    """Run the configurable ROUTE and publish direct wheel-speed requests."""

    WAIT = 0
    RUN = 1
    DONE = 2
    ERROR = 3

    def __init__(self, read_values, calibration, positions, imu, bump_sensor,
                 left_enc, right_enc, left_sp, right_sp, line_go, l_go, r_go,
                 race_start, race_done, race_error):
        self.read_values = read_values
        self.calibration = calibration
        self.positions = positions
        self.imu = imu
        self.bump_sensor = bump_sensor
        self.left_enc = left_enc
        self.right_enc = right_enc
        self.left_sp = left_sp
        self.right_sp = right_sp
        self.line_go = line_go
        self.l_go = l_go
        self.r_go = r_go
        self.race_start = race_start
        self.race_done = race_done
        self.race_error = race_error

        self.state = self.WAIT
        self.route_index = 0
        self.action = None
        self.action_started = False
        self.motion_armed = False
        self.action_start_us = 0
        self.left_start = 0
        self.right_start = 0
        self.heading_start = 0.0
        self.previous_heading = 0.0
        self.previous_time = 0
        self.lateral_m = 0.0
        self.white_samples = 0
        self.original_line_cleared = False
        self.line_seen_since = None
        self.lane_departing = False

    # --------------------------- sensor helpers --------------------------
    def get_weights(self):
        """Normalize ADC readings using the saved black/white calibration."""
        cal = self.calibration.value
        if cal is None:
            return None
        readings = self.read_values()
        if len(readings) != len(self.positions):
            return None

        weights = []
        for index in range(len(readings)):
            white = cal["white"][index]
            black = cal["black"][index]
            span = black - white
            if span <= 0:
                return None
            value = (readings[index] - white) / span
            weights.append(max(0.0, min(1.0, value)))
        return weights

    def centroid_mm(self, weights, total):
        value = 0.0
        for index in range(len(weights)):
            value += self.positions[index] * weights[index]
        return value / total

    # ---------------------------- driving helpers --------------------------
    def limit(self, speed):
        return max(-MAX_WHEEL_SPEED, min(MAX_WHEEL_SPEED, speed))

    def drive(self, left_speed, right_speed):
        """Publish live wheel commands and keep both motor-control tasks live."""
        self.left_sp.value = self.limit(left_speed)
        self.right_sp.value = self.limit(right_speed)
        self.line_go.value = True
        self.l_go.value = True
        self.r_go.value = True

    def stop_all(self):
        self.left_sp.value = 0.0
        self.right_sp.value = 0.0
        self.line_go.value = False
        self.l_go.value = False
        self.r_go.value = False

    def follow_line(self, weights, total):
        correction = LINE_KP * self.centroid_mm(weights, total)
        self.drive(BASE_SPEED - correction, BASE_SPEED + correction)

    def yaw_hold(self, yaw_rate_request):
        correction = LANE_YAW_KP * (yaw_rate_request - self.imu.yaw_rate_rad_s())
        self.drive(BASE_SPEED - correction, BASE_SPEED + correction)

    def travelled_m(self):
        left = self.left_enc.get_position() - self.left_start
        right = self.right_enc.get_position() - self.right_start
        average_counts = (abs(left) + abs(right)) / 2
        return average_counts * (2 * pi * WHEEL_RADIUS_M / COUNTS_PER_REV)

    def start_action(self, action):
        self.action = action
        self.action_started = True
        self.motion_armed = False
        self.action_start_us = ticks_us()
        self.heading_start = self.imu.heading_rad()
        self.previous_heading = self.heading_start
        self.previous_time = self.action_start_us
        self.lateral_m = 0.0
        self.white_samples = 0
        self.original_line_cleared = False
        self.line_seen_since = None
        self.lane_departing = False
        print("Race action {}: {}".format(self.route_index, action[0]))

    def arm_motion_measurement(self):
        """Capture encoders one task period after motors have zeroed them."""
        if not self.motion_armed:
            self.left_start = self.left_enc.get_position()
            self.right_start = self.right_enc.get_position()
            self.motion_armed = True
            return False
        return True

    def finish_action(self):
        self.stop_all()
        self.route_index += 1
        self.action_started = False

    def fail(self, message):
        print("RACE ERROR: " + message)
        self.stop_all()
        self.race_error.value = True
        self.state = self.ERROR

    def action_timed_out(self, timeout_s=DEFAULT_TIMEOUT_S):
        return ticks_diff(ticks_us(), self.action_start_us) >= timeout_s * 1_000_000

    # -------------------------- route action code ------------------------
    def do_follow_distance(self, action):
        weights = self.get_weights()
        if weights is None or sum(weights) < LINE_LOST_SUM:
            self.fail("line lost during follow_distance")
            return
        self.follow_line(weights, sum(weights))
        if self.arm_motion_measurement() and self.travelled_m() >= abs(action[1]):
            self.finish_action()
        elif self.action_timed_out():
            self.fail("follow_distance timed out")

    def do_follow_until_lost(self):
        weights = self.get_weights()
        if weights is None:
            self.fail("line calibration invalid")
        elif sum(weights) < LINE_LOST_SUM:
            print("Line end found")
            self.finish_action()
        else:
            self.follow_line(weights, sum(weights))
            if self.action_timed_out():
                self.fail("follow_until_lost timed out")

    def do_straight(self, action):
        distance = action[1]
        direction = 1.0 if distance >= 0 else -1.0
        self.drive(direction * BASE_SPEED, direction * BASE_SPEED)
        if self.arm_motion_measurement() and self.travelled_m() >= abs(distance):
            self.finish_action()
        elif self.action_timed_out():
            self.fail("straight timed out")

    def do_pivot(self, action):
        requested_rad = action[1] * pi / 180
        direction = 1.0 if requested_rad >= 0 else -1.0
        # Heading is wrapped before comparison, so pivots should remain under 180 deg.
        current = self.imu.heading_rad()
        turned = (current - self.heading_start + pi) % (2 * pi) - pi
        pivot_speed = BASE_SPEED * 0.65
        self.drive(-direction * pivot_speed, direction * pivot_speed)
        if direction * turned >= abs(requested_rad):
            self.finish_action()
        elif self.action_timed_out():
            self.fail("pivot timed out")

    def do_until_bump(self):
        if self.bump_sensor.pressed():
            print("Bumper contact detected")
            self.finish_action()
        else:
            self.drive(BASE_SPEED, BASE_SPEED)
            if self.action_timed_out():
                self.fail("bumper was not reached")

    def do_lane_change(self):
        """Self-contained version of the lane maneuver formerly in TaskLine."""
        elapsed = ticks_diff(ticks_us(), self.action_start_us) / 1_000_000
        weights = self.get_weights()
        if weights is None:
            self.fail("line calibration invalid during lane change")
            return

        total = sum(weights)
        if not self.motion_armed:
            # The first section stays on the original line before departure.
            if total < LINE_LOST_SUM:
                self.fail("starting line lost during lane change")
                return
            self.follow_line(weights, total)
            if elapsed >= LANE_FOLLOW_BEFORE_S:
                self.motion_armed = True
                self.lane_departing = True
                self.heading_start = self.imu.heading_rad()
                self.previous_heading = self.heading_start
                self.previous_time = ticks_us()
                print("Lane departure started")
            return

        now = ticks_us()
        dt = ticks_diff(now, self.previous_time) / 1_000_000
        self.previous_time = now
        heading = self.imu.heading_rad()
        psi = (heading - self.heading_start + pi) % (2 * pi) - pi
        counts_to_rad = 2 * pi / COUNTS_PER_REV
        left_omega = self.left_enc.get_velocity() * counts_to_rad * 1_000_000
        right_omega = self.right_enc.get_velocity() * counts_to_rad * 1_000_000
        forward_m_s = WHEEL_RADIUS_M * (left_omega + right_omega) / 2
        self.lateral_m += forward_m_s * sin(psi) * dt

        # Check for the white gap during BOTH the departure and return arcs.
        # The original line can be cleared after the return has already begun.
        if not self.original_line_cleared:
            if total <= WHITE_SUM_MAX:
                self.white_samples += 1
            else:
                self.white_samples = 0

            if self.white_samples >= WHITE_SAMPLES_REQUIRED:
                self.original_line_cleared = True
                print("Original line cleared")

        if self.lane_departing:
            self.yaw_hold(LANE_DIRECTION * LANE_YAW_RATE_RAD_S)

            if LANE_DIRECTION * self.lateral_m >= LANE_SPACING_M / 2:
                self.lane_departing = False
                print("Lane midpoint reached, turning back")

        else:
            self.yaw_hold(-LANE_DIRECTION * LANE_YAW_RATE_RAD_S)

            if self.original_line_cleared and total >= LINE_SEEN_SUM:
                if self.line_seen_since is None:
                    self.line_seen_since = now
                    print("Target line candidate")
                elif ticks_diff(now, self.line_seen_since) >= LINE_CONFIRM_S * 1_000_000:
                    print("Target line acquired")
                    self.finish_action()
                    return
            else:
                self.line_seen_since = None

        if elapsed >= LANE_TIMEOUT_S:
            self.fail("lane change timed out")

    def run_action(self):
        action = self.action
        name = action[0]
        if name == "follow_distance":
            self.do_follow_distance(action)
        elif name == "follow_until_lost":
            self.do_follow_until_lost()
        elif name == "lane_change":
            self.do_lane_change()
        elif name == "straight":
            self.do_straight(action)
        elif name == "pivot":
            self.do_pivot(action)
        elif name == "until_bump":
            self.do_until_bump()
        elif name == "stop":
            self.stop_all()
            self.race_done.value = True
            self.state = self.DONE
            print("Race complete")
        else:
            self.fail("unknown route action: " + name)

    def reset(self):
        self.route_index = 0
        self.action_started = False
        self.race_done.value = False
        self.race_error.value = False

    def run(self):
        while True:
            if self.state == self.WAIT:
                self.stop_all()
                if AUTO_START or self.race_start.value:
                    self.race_start.value = False
                    self.reset()
                    self.state = self.RUN
                    print("Race controller started")

            elif self.state == self.RUN:
                if self.route_index >= len(ROUTE):
                    self.stop_all()
                    self.race_done.value = True
                    self.state = self.DONE
                else:
                    if not self.action_started:
                        self.start_action(ROUTE[self.route_index])
                    self.run_action()

            elif self.state == self.DONE:
                self.stop_all()

            else:  # ERROR: remain stopped until a board reset.
                self.stop_all()

            yield self.state
