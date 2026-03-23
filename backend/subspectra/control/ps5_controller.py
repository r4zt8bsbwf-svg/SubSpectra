import pygame
import threading

class PS5Controller:
    def __init__(self):
        pygame.init()
        pygame.joystick.init()
        self.lock = threading.Lock()

        self.axes = {
            "forward": 0.0,
            "yaw": 0.0,
            "vertical": 0.0,
            "strafe": 0.0
        }
        
        self.buttons = {
            "cross": False,
            "circle": False,
            "triangle": False,
            "square": False,
            "l1": False,
            "r1": False
        }

        self.last_buttons = self.buttons.copy()
        
        self.hat = (0, 0) # D-pad
        self.last_hat = (0, 0)

        if pygame.joystick.get_count() > 0:
            self.joystick = pygame.joystick.Joystick(0)
            self.joystick.init()
            print(f"[Controller] Connected: {self.joystick.get_name()}")
        else:
            self.joystick = None
            print("[Controller] No controller detected")

    def poll(self):
        pygame.event.pump()

        if not self.joystick:
            return

        with self.lock:
            # -------- AXES --------
            self.axes["strafe"]   = self._deadzone(self.joystick.get_axis(0))
            self.axes["vertical"] = -self._deadzone(self.joystick.get_axis(1))  # invert
            self.axes["yaw"]      = self._deadzone(self.joystick.get_axis(2))
            self.axes["forward"]  = -self._deadzone(self.joystick.get_axis(3))  # invert

            # -------- TRIGGERS (optional use) --------
            self.axes["l2"] = self.joystick.get_axis(4)
            self.axes["r2"] = self.joystick.get_axis(5)

            # -------- BUTTONS --------
            self.buttons["cross"]    = self.joystick.get_button(0)
            self.buttons["circle"]   = self.joystick.get_button(1)
            self.buttons["square"]   = self.joystick.get_button(2)
            self.buttons["triangle"] = self.joystick.get_button(3)
            self.buttons["l1"] = self.joystick.get_button(9)
            self.buttons["r1"] = self.joystick.get_button(10)

            # -------- D-PAD (as buttons, NOT hat) --------
            self.hat = (
                self.joystick.get_button(14) - self.joystick.get_button(13),  # right - left
                self.joystick.get_button(11) - self.joystick.get_button(12)   # up - down
            )

    def get_axes(self):
        with self.lock:
            return self.axes.copy()

    def _deadzone(self, value, threshold=0.05):
        return 0.0 if abs(value) < threshold else value
        
    def get_button_presses(self):
        with self.lock:
            presses = {}
            for k in self.buttons:
                presses[k] = self.buttons[k] and not self.last_buttons[k]
            self.last_buttons = self.buttons.copy()
            return presses

    def get_hat_presses(self):
        presses = {
            "up":    self.hat[1] == 1 and self.last_hat[1] != 1,
            "down":  self.hat[1] == -1 and self.last_hat[1] != -1,
            "left":  self.hat[0] == -1 and self.last_hat[0] != -1,
            "right": self.hat[0] == 1 and self.last_hat[0] != 1,
        }
        self.last_hat = self.hat
        return presses
