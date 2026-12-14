""" Race Track Task and Class """
from time import ticks_us, ticks_diff
from math import pi


# Outer FSM States
S0_WAIT = 0
S1_INITIAL_LINE = 1
S2_LANE_CHANGE = 2
S3_FOLLOW_AFTER_LANE = 3
S4_GARAGE = 4
S5_TO_CUP = 5
S6_CUP_DETOUR = 6
S7_TO_LOOP = 7
S8_ONE_LOOP = 8
S9_FIND_LINE = 9
S10_FOLLOW_TO_CP7 = 10
S11_REVERSE_TO_CP8 = 11
S12_DONE = 12
S13_ERROR = 13

# S1 constants
INITIAL_ACTIVE = 0
INITIAL_COMPLETE = 1
INITIAL_FAILED = 2

# S2 constants
LANE_ACTIVE = 0
LANE_COMPLETE = 1
LANE_FAILED = 2

# S2 substates
MAN_IDLE = 0
MAN_LANE_CHANGE = 1
MAN_PIVOT = 2
MAN_DRIVE_DISTANCE = 3
MAN_HEADING_HOLD = 4
MAN_SEARCH_ARC = 5

# Line detection FSM states
LINE_INVALID = 0
LINE_WHITE = 1
LINE_FOUND = 2
LINE_BLACK = 3

# S4 substates 
GARAGE_ENTER = 0
GARAGE_TURN_TO_WALL = 1
GARAGE_APPROACH_WALL = 2
GARAGE_BACK_AWAY = 3
GARAGE_TURN_TO_EXIT = 4
GARAGE_FIND_EXIT_LINE = 5
GARAGE_FOLLOW_EXIT_LINE = 6

TEST_STOP_AFTER_S2 = False                                   # Test value, delete later


""""""""""""""""""""""""""""""""""""""""""
""" Outer racetrack substate classes: """
# Each state in the reacetrack FSM is its own class. Each of these classes has internal functions and is built as an FSM,
# so each class (state) in this section has substates
""""""""""""""""""""""""""""""""""""""""""


class InitialLineSequence:
    def __init__(self, left_enc, right_enc, set_line_follow):

        self.left_enc = left_enc
        self.right_enc = right_enc
        self.set_line_follow = set_line_follow

        # Romi dimensions are roughly 16.5 cm long.
        # Use slightly more than one Romi-length to leave a visual margin.
        self.required_distance_m = 0.15

        # Safety exit if Romi does not get through this section.
        self.timeout_s = 6.0

        self.wheel_radius_m = 0.035
        self.counts_per_rev = 1440

        self.reset()


    def reset(self):
        """Prepare this sequence for a fresh demonstration run."""
        self.started = False
        self.start_time = 0
        self.left_start_count = 0
        self.right_start_count = 0


    def distance_traveled_m(self):
        """Return average forward wheel travel since this sequence began."""

        left_change = abs(
            self.left_enc.get_position() - self.left_start_count
        )
        right_change = abs(
            self.right_enc.get_position() - self.right_start_count
        )

        average_count_change = (left_change + right_change) / 2

        wheel_revolutions = average_count_change / self.counts_per_rev
        return wheel_revolutions * 2 * pi * self.wheel_radius_m


    def run(self):
        """
        Run one update of initial line following.

        Returns:
            INITIAL_ACTIVE while traveling straight from CP0
            INITIAL_COMPLETE after one Romi-length
            INITIAL_FAILED after timeout
        """

        # Give wheel-setpoint control to the normal line-following task.
        self.set_line_follow(True)

        if not self.started:
            self.left_start_count = self.left_enc.get_position()
            self.right_start_count = self.right_enc.get_position()
            self.start_time = ticks_us()
            self.started = True
            print("Initial line sequence started")
            return INITIAL_ACTIVE

        distance_m = self.distance_traveled_m()

        if distance_m >= self.required_distance_m:
            print("Initial line complete: {:.3f} m".format(distance_m))
            return INITIAL_COMPLETE

        elapsed_s = ticks_diff(ticks_us(), self.start_time) / 1_000_000

        if elapsed_s >= self.timeout_s:
            print("Initial line timeout")
            self.set_line_follow(False)
            return INITIAL_FAILED

        return INITIAL_ACTIVE


class LaneChangeSequence:
    def __init__(self, man_go, man_done):

        self.man_go = man_go
        self.man_done = man_done

        # Overall safety timeout for the complete maneuver.
        self.timeout_s = 15.0

        self.reset()


    def reset(self):
        """Prepare the existing TaskLine maneuver for a new request."""
        self.started = False
        self.start_time = 0
        self.man_go.value = False
        self.man_done.value = False

    def run(self):
        """
        Request the lane-change maneuver and wait for TaskLineC to finish.

        TaskLine performs the actual line following, IMU departure,
        return turn, target-line reacquisition, and stop-bar detection.
        """

        if not self.started:
            self.man_done.value = False
            self.man_go.value = True
            self.start_time = ticks_us()
            self.started = True

            print("Lane-change sequence requested")
            return LANE_ACTIVE

        # TaskLine sets this True in finish_maneuver().
        if self.man_done.value:
            self.man_go.value = False
            print("Lane-change sequence complete")
            return LANE_COMPLETE

        elapsed_s = ticks_diff(ticks_us(), self.start_time) / 1_000_000

        if elapsed_s >= self.timeout_s:
            self.man_go.value = False
            print("Lane-change sequence timeout")
            return LANE_FAILED

        return LANE_ACTIVE







class RaceTrack:
    def __init__(self, left_sp, right_sp, line_go, l_go, r_go,
             line_status, race_start, bump_sensor,
             race_done, race_error, man_go, man_done, left_enc, right_enc, line_lost):

        self.left_sp = left_sp
        self.right_sp = right_sp
        self.line_go = line_go
        self.l_go = l_go
        self.r_go = r_go
        self.line_status = line_status
        self.race_start = race_start
        self.bump_sensor = bump_sensor
        self.race_done = race_done
        self.race_error = race_error
        self.man_go = man_go
        self.man_done = man_done
        self.left_enc = left_enc
        self.right_enc = right_enc
        self.line_lost = line_lost


        self.initial_line_sequence = InitialLineSequence( self.left_enc, self.right_enc, self.set_line_follow)
        self.lane_change_sequence = LaneChangeSequence( self.man_go, self.man_done)


        self.state = S0_WAIT





    """ HELPER FUNCTIONS - Used in the larger state machine to move Romi """
    def drive(self, left_speed, right_speed):
        self.left_sp.value = left_speed
        self.right_sp.value = right_speed
        self.l_go.value = True
        self.r_go.value = True


    def stop_all(self):
        self.left_sp.value = 0
        self.right_sp.value = 0
        self.line_go.value = False
        self.l_go.value = False
        self.r_go.value = False    


    def set_line_follow(self, enabled):
        """Request that TaskLineC owns the shared wheel setpoints."""
        self.line_go.value = enabled







    """ Final racetrack run function """
    def run(self):
        while True:
    
            if self.state == S0_WAIT:
                self.stop_all()
    
                if self.race_start.value:
                    self.race_start.value = False   # Consume the one-time start request.
                
                    self.race_done.value = False
                    self.race_error.value = False
                
                    self.initial_line_sequence.reset()
                    self.lane_change_sequence.reset()
                    self.state = S1_INITIAL_LINE
    
            elif self.state == S1_INITIAL_LINE:
                # Request normal line following for a chosen encoder distance.
                # When distance is reached:
                result = self.initial_line_sequence.run()
            
                if result == INITIAL_COMPLETE:
                    self.set_line_follow(False)
                    self.lane_change_sequence.reset()
                    self.state = S2_LANE_CHANGE
            
                elif result == INITIAL_FAILED:
                    self.stop_all()
                    self.race_error.value = True
                    self.state = S13_ERROR
    
            elif self.state == S2_LANE_CHANGE:
                # Request MAN_LANE_CHANGE and wait for man_done.    
                result = self.lane_change_sequence.run()
            
                if result == LANE_COMPLETE:
                    if TEST_STOP_AFTER_S2:
                        print("S1 and S2 test complete; stopped at CP2")
                        self.stop_all()
                        self.state = S12_DONE

                    else:
                        self.state = S3_FOLLOW_AFTER_LANE
            
                elif result == LANE_FAILED:
                    self.stop_all()
                    self.race_error.value = True
                    self.state = S13_ERROR
    
            elif self.state == S3_FOLLOW_AFTER_LANE:
                # Normal line following after the lane change.
                # TaskLineC is now normally following the target line toward CP2.
                if self.line_lost.value:
                    print("CP2 line end detected; starting garage")
                    self.line_lost.value = False
                    self.state = S4_GARAGE
    
            elif self.state == S4_GARAGE:
                # Racer owns bump sensors; TaskLine provides heading hold.
                print("'State 4: Garage' reached. Ending Test...")
                self.stop_all()
                self.state = S5_TO_CUP
    
            elif self.state == S5_TO_CUP:
                # Follow line until all-black marker.
                if self.line_status.value == LINE_BLACK:
                    self.line_go.value = False
                    self.state = S6_CUP_DETOUR
    
            elif self.state == S6_CUP_DETOUR:
                # Run generator: +90 pivot, forward, reverse, -90 pivot.
                self.state = S7_TO_LOOP
    
            elif self.state == S7_TO_LOOP:
                # Follow line to the circle entry.
                self.state = S8_ONE_LOOP
    
            elif self.state == S8_ONE_LOOP:
                # Count one circle revolution, then leave circle.
                self.state = S9_FIND_LINE
    
            elif self.state == S9_FIND_LINE:
                # Search until TaskLine reports LINE_FOUND.
                if self.line_status.value == LINE_FOUND:
                    self.state = S10_FOLLOW_TO_CP7
    
            elif self.state == S10_FOLLOW_TO_CP7:
                # Keep line following through CP5 and the slalom.
                if self.line_status.value == LINE_WHITE:
                    self.line_go.value = False
                    self.state = S11_REVERSE_TO_CP8
    
            elif self.state == S11_REVERSE_TO_CP8:
                # Request reverse-distance maneuver.
                self.state = S12_DONE
    
            elif self.state == S12_DONE:
                self.stop_all()
                self.race_done.value = True
    
            else:
                self.stop_all()
                self.race_error.value = True
                self.state = S13_ERROR
    
            yield self.state

