class PID:
    def __init__(self, kp, ki, kd, output_limit=None):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = output_limit

        self.integral = 0.0
        self.prev_error = 0.0

    def update(self, target, measurement, dt):
        error = target - measurement

        self.integral += error * dt
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0

        output = (
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )

        self.prev_error = error

        if self.output_limit is not None:
            output = max(min(output, self.output_limit), -self.output_limit)

        return output

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0

import time

class ControlSystem:
    def __init__(self):

        # Mode flags
        self.stabilize_enabled = True
        self.angle_hold_enabled = False
        
        # Sensitivity scaling
        self.sensitivity = 1.0

        # Targets
        self.target_roll = 0.0
        self.target_pitch = 0.0
        self.target_depth = 0.0
        
        self.roll_offset = 0.0
        self.pitch_offset = 0.0

        # PID Controllers
        self.roll_pid  = PID(0.15, 0.0, 0.05, output_limit=0.4)
        self.pitch_pid = PID(0.15, 0.0, 0.05, output_limit=0.4)
        self.depth_pid = PID(1.0, 0.0, 0.2,  output_limit=0.8)

        self.last_time = time.time()
        
        # Motor smoothing
        self.prev_small = [0.0, 0.0, 0.0, 0.0]
        self.slew_rate = 0.1
        self.prev_large = [0.0, 0.0, 0.0, 0.0]
        self.large_slew = 0.2

    def update(self, imu_data, depth, pilot_input):
        """
        imu_data: dict with roll, pitch
        depth: current depth (float)
        pilot_input: dict with forward, yaw, vertical, strafe
        """

        now = time.time()
        dt = now - self.last_time
        dt = max(0.001, min(dt, 0.05))
        self.last_time = now

        current_roll  = imu_data.get("roll", 0.0)
        current_pitch = imu_data.get("pitch", 0.0)
        current_depth = depth

        # -------------------------
        # DEPTH TARGET ADJUSTMENT
        # -------------------------

        vertical_input = pilot_input.get("vertical", 0.0)

        deadzone = 0.05

        if self.stabilize_enabled:
            if abs(vertical_input) > deadzone:
                self.target_depth += vertical_input * 0.5 * dt  # 0.5 m/s scaling

        # -------------------------
        # STABILIZATION LOGIC
        # -------------------------

        if self.stabilize_enabled:

            self.target_roll = 0.0

            if not self.angle_hold_enabled:
                self.target_pitch = 0.0

            roll_output  = self.roll_pid.update(self.target_roll,  current_roll,  dt)
            pitch_output = self.pitch_pid.update(self.target_pitch, current_pitch, dt)
            
            def deadband(val, dz=0.02):
                return 0.0 if abs(val) < dz else val
        
            roll_output = deadband(roll_output)
            pitch_output = deadband(pitch_output)

        else:
            roll_output  = 0.0
            pitch_output = 0.0

        if self.stabilize_enabled:
            depth_output = self.depth_pid.update(self.target_depth, current_depth, dt)
        else:
            depth_output = pilot_input.get("vertical", 0.0)

        # -------------------------
        # MOTOR MIXING
        # -------------------------

        if not self.stabilize_enabled:
            motors = self.mix_motors(
                0.0,
                0.0,
                depth_output,
                pilot_input
            )
        else:
            motors = self.mix_motors(
                roll_output,
                pitch_output,
                depth_output,
                pilot_input
            )

        return motors

    def mix_motors(self, roll, pitch, depth, pilot_input):

        forward = pilot_input.get("forward", 0.0)
        yaw     = pilot_input.get("yaw", 0.0)
        strafe  = pilot_input.get("strafe", 0.0)
        
        forward *= self.sensitivity
        yaw     *= self.sensitivity
        strafe  *= self.sensitivity

        # -------------------------
        # SMALL CORNER MOTORS
        # Vertical only
        # -------------------------

        small = [0, 0, 0, 0]

        # Front Left
        small[0] = depth + pitch - roll

        # Front Right
        small[1] = depth + pitch + roll

        # Rear Left
        small[2] = depth - pitch - roll

        # Rear Right
        small[3] = depth - pitch + roll

        # -------------------------
        # LARGE ANGLED MOTORS
        # 30 degrees inward front, outward rear
        # -------------------------

        import math
        angle = math.radians(30)

        # Resolve forward + strafe into angled thrust

        large = [0, 0, 0, 0]

        # Front Left (angled inward)
        large[0] = forward * math.cos(angle) + strafe * math.sin(angle) - yaw

        # Front Right
        large[1] = forward * math.cos(angle) - strafe * math.sin(angle) + yaw

        # Rear Left (angled outward)
        large[2] = forward * math.cos(angle) - strafe * math.sin(angle) - yaw

        # Rear Right
        large[3] = forward * math.cos(angle) + strafe * math.sin(angle) + yaw
        
        # Clamp raw outputs
        small = [max(min(m, 1.0), -1.0) for m in small]
        large = [max(min(m, 1.0), -1.0) for m in large]
        
        if not self.stabilize_enabled:
            self.prev_small = small.copy()
            self.prev_large = large.copy()
            return {
                "small": small,
                "large": large
            }
        
        for i in range(4):
            delta = large[i] - self.prev_large[i]

            if delta > self.large_slew:
                delta = self.large_slew
            elif delta < -self.large_slew:
                delta = -self.large_slew

            large[i] = self.prev_large[i] + delta

        self.prev_large = large.copy()

        # ---- Slew rate limiting on small motors ----
        for i in range(4):
            delta = small[i] - self.prev_small[i]

            if delta > self.slew_rate:
                delta = self.slew_rate
            elif delta < -self.slew_rate:
                delta = -self.slew_rate

            small[i] = self.prev_small[i] + delta

        self.prev_small = small.copy()

        return {
            "small": small,
            "large": large
        }
