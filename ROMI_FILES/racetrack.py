""" Race Track Task and Class """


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


MAN_IDLE = 0
MAN_LANE_CHANGE = 1
MAN_PIVOT = 2
MAN_DRIVE_DISTANCE = 3
MAN_HEADING_HOLD = 4
MAN_SEARCH_ARC = 5


LINE_INVALID = 0
LINE_WHITE = 1
LINE_FOUND = 2
LINE_BLACK = 3




class TaskLine:
    def __init__(self):
        
        
        self.state = 0

    def garage .....


def run(self):
    while True:

        if self.state == S0_WAIT:
            self.stop_all()

            if self.blue_button.value():
                self.race_done.value = False
                self.race_error.value = False
                self.state = S1_INITIAL_LINE

        elif self.state == S1_INITIAL_LINE:
            # Request normal line following for a chosen encoder distance.
            # When distance is reached:
            self.state = S2_LANE_CHANGE

        elif self.state == S2_LANE_CHANGE:
            # Request MAN_LANE_CHANGE and wait for man_done.
            self.state = S3_FOLLOW_AFTER_LANE

        elif self.state == S3_FOLLOW_AFTER_LANE:
            # Normal line following after the lane change.
            self.state = S4_GARAGE

        elif self.state == S4_GARAGE:
            # Racer owns bump sensors; TaskLine provides heading hold.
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

        
    