""" MECHA 15 - Harry """
""" Bump Sensor Class """

import pyb

# Driver
class Bump:
    def __init__(self):
        self.press = False
        self.left_bump = pyb.Pin(pyb.Pin.cpu.H1, pyb.Pin.IN, pyb.Pin.PULL_UP)
        self.right_bump = pyb.Pin(pyb.Pin.cpu.H0, pyb.Pin.IN, pyb.Pin.PULL_UP)

    # For testing sensor
    def show_press(self):
        while True:
            if(self.left_bump.value() == 0):
                self.press = True
                print(self.press)
            elif(self.right_bump.value() == 0):
                self.press = True
                print(self.press)
            else:
                self.press = False
                print(self.press)


    def pressed(self):
        """True if either normally-open bumper switch is currently pressed."""
        return (self.left_bump.value() == 0 or
                self.right_bump.value() == 0)