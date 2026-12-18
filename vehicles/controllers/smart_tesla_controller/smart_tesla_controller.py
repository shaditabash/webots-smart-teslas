"""
Smart Tesla Model 3 Controller for Webots (Upgraded from dersamy/Webots-ACC)
Implements 5 Pervasive Computing / Smart Vehicle Features:
  1. Adaptive Cruise Control (ACC) - PID with dynamic time-headway & clamping
  2. Obstacle Detection & Emergency Braking (AEB) - 3-zone DistanceSensor + TTC
  3. Lane Following - Front Camera ROI lane-center detection + PD steering
  4. Smart Lighting - LightSensor ambient beams + brake/hazard lights
  5. Context-Aware Speed - GPS zones + curve curvature + visibility speed limits
"""

import csv
import math
import os
from vehicle import Driver


def constrain(value: float, min_val: float, max_val: float) -> float:
    return max(min_val, min(max_val, value))


class SmartTeslaController:
    def __init__(self) -> None:
        self.driver = Driver()
        self.timestep = int(self.driver.getBasicTimeStep())

        # --- Sensors & Context Acquisition ---
        self.ds_front = self._init_device("ds_front")
        self.ds_left = self._init_device("ds_left")
        self.ds_right = self._init_device("ds_right")
        self.camera = self._init_device("camera")
        self.gps = self._init_device("gps")
        self.light_sensor = self._init_device("light_sensor")

        # Fallback for legacy single 'ds' sensor name from base Webots-ACC
        if self.ds_front is None:
            self.ds_front = self._init_device("ds")

        # --- ACC PID Parameters ---
        self.kp = 4.5
        self.ki = 0.08
        self.kd = 1.2
        self.err_sum = 0.0
        self.last_error = 0.0
        self.last_pid_time = 0.0
        self.sample_time = 0.1  # seconds

        # --- Safety & Context Parameters ---
        self.base_max_speed_kmh = 60.0
        self.min_gap_m = 4.5
        self.time_headway_s = 1.2
        self.aeb_critical_dist_m = 3.5
        self.aeb_ttc_threshold_s = 1.2
        self.low_light_threshold = 300.0

        # --- Lane Following PD Parameters ---
        self.steer_kp = 0.0085
        self.steer_kd = 0.0025
        self.last_lane_error = 0.0
        self.current_steering = 0.0

        # --- Telemetry ---
        self.prev_front_dist = 25.0
        self.log_path = os.path.join(os.path.dirname(__file__), "telemetry_log.csv")
        self._init_telemetry_log()

    def _init_device(self, name: str):
        try:
            dev = self.driver.getDevice(name)
            if dev is not None:
                dev.enable(self.timestep)
            return dev
        except Exception:
            return None

    def _init_telemetry_log(self) -> None:
        try:
            with open(self.log_path, mode="w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow([
                    "time_s",
                    "speed_kmh",
                    "target_max_kmh",
                    "front_dist_m",
                    "lane_error_px",
                    "steering_rad",
                    "light_level",
                    "aeb_active",
                    "beams_on",
                    "context_mode",
                ])
        except OSError:
            pass

    def _read_distance(self, sensor, default_max: float = 25.0) -> float:
        if sensor is None:
            return default_max
        val = sensor.getValue()
        if math.isnan(val) or val <= 0.0:
            return default_max
        return float(val)

    def detect_lane_offset(self) -> float:
        """
        Feature 3: Lane Following
        Processes the lower 40% ROI of the front camera image to locate bright
        lane markings on left and right and returns lateral pixel error.
        Positive error -> car is left of center -> steer right (+).
        """
        if self.camera is None:
            return 0.0

        width = self.camera.getWidth()
        height = self.camera.getHeight()
        raw = self.camera.getImage()
        if not raw:
            return 0.0

        # Webots camera image is BGRA (4 bytes per pixel)
        start_y = int(height * 0.60)
        mid_x = width // 2
        row_stride = width * 4

        left_sum = 0
        left_count = 0
        right_sum = 0
        right_count = 0

        for y in range(start_y, height):
            row_offset = y * row_stride
            for x in range(width):
                idx = row_offset + x * 4
                b = raw[idx]
                g = raw[idx + 1]
                r = raw[idx + 2]
                gray = 0.114 * b + 0.587 * g + 0.299 * r
                if gray > 195.0:
                    if x < mid_x:
                        left_sum += x
                        left_count += 1
                    else:
                        right_sum += x
                        right_count += 1

        if left_count > 5 and right_count > 5:
            left_edge = left_sum / left_count
            right_edge = right_sum / right_count
            lane_center = (left_edge + right_edge) / 2.0
            return lane_center - mid_x
        if left_count > 5:
            # Only left line visible: keep ~28 px offset to the right
            return (left_sum / left_count + 28.0) - mid_x
        if right_count > 5:
            # Only right line visible: keep ~28 px offset to the left
            return (right_sum / right_count - 28.0) - mid_x
        return 0.0

    def compute_context_speed_limit(self, light_val: float, steering_rad: float) -> tuple[float, str]:
        """
        Feature 5: Context-Aware Speed
        Adjusts maximum cruising speed based on GPS zone, road curvature, and visibility.
        """
        max_speed = self.base_max_speed_kmh
        mode = "HIGHWAY_NORMAL"

        # 1. GPS Urban / Slow Zone check (e.g., x in [120, 220])
        if self.gps is not None:
            pos = self.gps.getValues()
            if pos and not math.isnan(pos[0]):
                if 120.0 <= pos[0] <= 220.0:
                    max_speed = min(max_speed, 40.0)
                    mode = "URBAN_SLOW_ZONE"

        # 2. Sharp Curve check via steering angle
        if abs(steering_rad) > 0.12:
            max_speed = min(max_speed, 35.0)
            mode = "CURVE_REDUCTION"

        # 3. Low Visibility / Tunnel / Night check
        if light_val < self.low_light_threshold:
            max_speed = min(max_speed, 30.0)
            mode = "LOW_VISIBILITY"

        return max_speed, mode

    def update_smart_lighting(self, light_val: float, aeb_active: bool, braking: bool) -> bool:
        """
        Feature 4: Smart Lighting
        Controls dipped beams, antifog lights, brake lights, and hazard flashers.
        """
        beams_on = light_val < self.low_light_threshold
        self.driver.setDippedBeams(beams_on)
        self.driver.setAntifogLights(beams_on)
        self.driver.setBrakeLights(braking or aeb_active)
        self.driver.setHazardFlashers(aeb_active)
        return beams_on

    def compute_acc_speed(self, now: float, front_dist: float, current_speed_kmh: float, max_speed_kmh: float) -> float:
        """
        Feature 1: Adaptive Cruise Control (ACC)
        Dynamic safe distance based on current speed + anti-windup PID.
        """
        current_speed_ms = max(0.0, current_speed_kmh / 3.6)
        safe_distance = self.min_gap_m + self.time_headway_s * current_speed_ms

        dt = now - self.last_pid_time
        if dt < self.sample_time:
            return constrain(current_speed_kmh, 0.0, max_speed_kmh)

        # Positive error when front_dist > safe_distance (room to accelerate)
        error = front_dist - safe_distance
        self.err_sum = constrain(self.err_sum + error * dt, -15.0, 15.0)
        d_err = (error - self.last_error) / dt if dt > 0 else 0.0

        pid_delta = self.kp * error + self.ki * self.err_sum + self.kd * d_err
        target_speed = constrain(max_speed_kmh + pid_delta if error < 0 else max_speed_kmh, 0.0, max_speed_kmh)

        # Smooth proportional slowdown when approaching safe distance
        if error < 0:
            target_speed = constrain(current_speed_kmh + pid_delta, 0.0, max_speed_kmh)

        self.last_error = error
        self.last_pid_time = now
        return target_speed

    def run(self) -> None:
        step_counter = 0
        dt_s = self.timestep / 1000.0

        while self.driver.step() != -1:
            now = self.driver.getTime()
            current_speed_kmh = self.driver.getCurrentSpeed()
            if math.isnan(current_speed_kmh):
                current_speed_kmh = 0.0

            # 1. Read Sensors
            front_dist = self._read_distance(self.ds_front, 25.0)
            left_dist = self._read_distance(self.ds_left, 25.0)
            right_dist = self._read_distance(self.ds_right, 25.0)
            min_front_zone = min(front_dist, left_dist + 0.5, right_dist + 0.5)

            light_val = self.light_sensor.getValue() if self.light_sensor is not None else 800.0
            if math.isnan(light_val):
                light_val = 800.0

            # 2. Lane Following (PD Steering)
            lane_error = self.detect_lane_offset()
            d_lane = (lane_error - self.last_lane_error) / dt_s if dt_s > 0 else 0.0
            self.current_steering = constrain(
                self.steer_kp * lane_error + self.steer_kd * d_lane,
                -0.45,
                0.45,
            )
            self.last_lane_error = lane_error
            self.driver.setSteeringAngle(self.current_steering)

            # 3. Context-Aware Speed Limit
            max_speed_kmh, context_mode = self.compute_context_speed_limit(light_val, self.current_steering)

            # 4. Obstacle Detection & Automatic Emergency Braking (AEB)
            closing_speed_ms = max(0.0, (self.prev_front_dist - front_dist) / dt_s) if dt_s > 0 else 0.0
            ttc = (front_dist / closing_speed_ms) if closing_speed_ms > 0.5 else 99.0
            self.prev_front_dist = front_dist

            aeb_active = (min_front_zone < self.aeb_critical_dist_m) or (
                ttc < self.aeb_ttc_threshold_s and current_speed_kmh > 10.0
            )

            # 5. Actuation (AEB vs ACC)
            if aeb_active:
                target_speed = 0.0
                self.driver.setCruisingSpeed(0.0)
                self.driver.setBrakeIntensity(1.0)
                braking = True
            else:
                target_speed = self.compute_acc_speed(now, front_dist, current_speed_kmh, max_speed_kmh)
                braking = target_speed < (current_speed_kmh - 2.0)
                self.driver.setBrakeIntensity(0.4 if braking else 0.0)
                self.driver.setCruisingSpeed(target_speed)

            # 6. Smart Lighting
            beams_on = self.update_smart_lighting(light_val, aeb_active, braking)

            # 7. Telemetry Logging (every 10 steps)
            step_counter += 1
            if step_counter % 10 == 0:
                try:
                    with open(self.log_path, mode="a", newline="", encoding="utf-8") as f:
                        csv.writer(f).writerow([
                            round(now, 2),
                            round(current_speed_kmh, 2),
                            round(max_speed_kmh, 2),
                            round(front_dist, 2),
                            round(lane_error, 2),
                            round(self.current_steering, 4),
                            round(light_val, 1),
                            int(aeb_active),
                            int(beams_on),
                            context_mode,
                        ])
                except OSError:
                    pass


if __name__ == "__main__":
    controller = SmartTeslaController()
    controller.run()
