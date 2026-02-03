"""
PID Controller for Virtual Pilot Navigation

Since vehicles have no flight controllers, this module implements
a 10Hz local PID loop for autonomous mission execution.
"""

import time
import math
import logging
from dataclasses import dataclass
from typing import Tuple, Optional


logger = logging.getLogger(__name__)


@dataclass
class PIDGains:
    """PID controller gains."""
    kp: float = 1.0
    ki: float = 0.0
    kd: float = 0.0
    output_min: float = -1.0
    output_max: float = 1.0
    integral_max: float = 10.0  # Anti-windup


class PIDController:
    """
    Single-axis PID controller with anti-windup.
    
    Features:
    - Configurable P, I, D gains
    - Output saturation
    - Integral anti-windup
    - Derivative filtering (optional)
    """
    
    def __init__(self, gains: Optional[PIDGains] = None):
        """
        Initialize PID controller.
        
        Args:
            gains: PID gains, or use defaults
        """
        self.gains = gains or PIDGains()
        
        # State
        self._integral = 0.0
        self._last_error = 0.0
        self._last_time = 0.0
        self._first_run = True
    
    def reset(self) -> None:
        """Reset controller state."""
        self._integral = 0.0
        self._last_error = 0.0
        self._last_time = 0.0
        self._first_run = True
    
    def update(self, error: float, dt: Optional[float] = None) -> float:
        """
        Compute PID output.
        
        Args:
            error: Current error (setpoint - measured)
            dt: Time step in seconds. If None, computed from last call.
            
        Returns:
            Controller output
        """
        current_time = time.time()
        
        if self._first_run:
            self._last_time = current_time
            self._last_error = error
            self._first_run = False
            # Return proportional only on first run
            return self._saturate(self.gains.kp * error)
        
        # Compute dt if not provided
        if dt is None:
            dt = current_time - self._last_time
        
        if dt <= 0:
            dt = 0.001  # Prevent division by zero
        
        # Proportional
        p_term = self.gains.kp * error
        
        # Integral with anti-windup
        self._integral += error * dt
        self._integral = max(-self.gains.integral_max, 
                            min(self.gains.integral_max, self._integral))
        i_term = self.gains.ki * self._integral
        
        # Derivative
        d_term = self.gains.kd * (error - self._last_error) / dt
        
        # Total output
        output = p_term + i_term + d_term
        output = self._saturate(output)
        
        # Update state
        self._last_error = error
        self._last_time = current_time
        
        return output
    
    def _saturate(self, value: float) -> float:
        """Clamp output to configured limits."""
        return max(self.gains.output_min, min(self.gains.output_max, value))


class PositionController:
    """
    2D position controller for ground vehicles.
    
    Computes velocity commands to move to a target position.
    Uses separate PID controllers for distance and heading.
    """
    
    def __init__(
        self,
        position_gains: Optional[PIDGains] = None,
        heading_gains: Optional[PIDGains] = None,
        max_velocity: float = 1.0,
        max_yaw_rate: float = 0.785,  # 45 deg/s
        waypoint_tolerance: float = 1.0,  # meters
        heading_tolerance: float = 0.1,   # radians
    ):
        """
        Initialize position controller.
        
        Args:
            position_gains: Gains for distance PID
            heading_gains: Gains for heading PID
            max_velocity: Maximum output velocity (m/s)
            max_yaw_rate: Maximum output yaw rate (rad/s)
            waypoint_tolerance: Distance to consider waypoint reached (m)
            heading_tolerance: Heading error to consider aligned (rad)
        """
        # Default gains
        if position_gains is None:
            position_gains = PIDGains(kp=0.8, ki=0.05, kd=0.1)
        if heading_gains is None:
            heading_gains = PIDGains(kp=1.2, ki=0.02, kd=0.15)
        
        self.position_pid = PIDController(position_gains)
        self.heading_pid = PIDController(heading_gains)
        
        self.max_velocity = max_velocity
        self.max_yaw_rate = max_yaw_rate
        self.waypoint_tolerance = waypoint_tolerance
        self.heading_tolerance = heading_tolerance
        
        # Target
        self._target_x: float = 0.0
        self._target_y: float = 0.0
        self._target_reached = False
    
    def set_target(self, x: float, y: float) -> None:
        """
        Set target position.
        
        Args:
            x: Target X (North, meters)
            y: Target Y (East, meters)
        """
        self._target_x = x
        self._target_y = y
        self._target_reached = False
        
        # Reset controllers for new target
        self.position_pid.reset()
        self.heading_pid.reset()
        
        logger.debug(f"Position target set: ({x:.2f}, {y:.2f})")
    
    def update(
        self,
        current_x: float,
        current_y: float,
        current_yaw: float
    ) -> Tuple[float, float, float, bool]:
        """
        Compute velocity command to reach target.
        
        Args:
            current_x: Current X position (meters)
            current_y: Current Y position (meters)
            current_yaw: Current heading (radians, 0 = North)
            
        Returns:
            (vx, vy, yaw_rate, reached) - velocities and reached flag
        """
        # Calculate position error
        dx = self._target_x - current_x
        dy = self._target_y - current_y
        distance = math.sqrt(dx * dx + dy * dy)
        
        # Check if reached
        if distance < self.waypoint_tolerance:
            self._target_reached = True
            return (0.0, 0.0, 0.0, True)
        
        # Calculate desired heading (bearing to target)
        desired_yaw = math.atan2(dy, dx)
        
        # Calculate heading error
        yaw_error = self._normalize_angle(desired_yaw - current_yaw)
        
        # Get PID outputs
        # Distance error -> velocity magnitude
        velocity_magnitude = self.position_pid.update(distance)
        velocity_magnitude = abs(velocity_magnitude)  # Always positive
        velocity_magnitude = min(velocity_magnitude, self.max_velocity)
        
        # Yaw error -> yaw rate
        yaw_rate = self.heading_pid.update(yaw_error)
        yaw_rate = max(-self.max_yaw_rate, min(self.max_yaw_rate, yaw_rate))
        
        # If heading error is large, reduce forward velocity
        # This prevents driving away from target while turning
        heading_factor = max(0.2, math.cos(yaw_error))
        
        # Compute velocity components
        # For differential drive (cart): vx = forward, yaw_rate = turning
        # For omnidirectional (dog): can strafe, so use vx and vy
        
        # Assuming differential drive behavior:
        vx = velocity_magnitude * heading_factor
        vy = 0.0  # No strafing for basic controller
        
        return (vx, vy, yaw_rate, False)
    
    def update_omnidirectional(
        self,
        current_x: float,
        current_y: float,
        current_yaw: float
    ) -> Tuple[float, float, float, bool]:
        """
        Compute velocity for omnidirectional vehicle (can strafe).
        
        Uses body-frame velocities, allowing robot to move in any
        direction while maintaining heading.
        
        Args:
            current_x: Current X position (meters)
            current_y: Current Y position (meters)
            current_yaw: Current heading (radians)
            
        Returns:
            (vx, vy, yaw_rate, reached) - body frame velocities
        """
        # Calculate position error in world frame
        dx = self._target_x - current_x
        dy = self._target_y - current_y
        distance = math.sqrt(dx * dx + dy * dy)
        
        # Check if reached
        if distance < self.waypoint_tolerance:
            self._target_reached = True
            return (0.0, 0.0, 0.0, True)
        
        # Transform error to body frame
        cos_yaw = math.cos(current_yaw)
        sin_yaw = math.sin(current_yaw)
        
        # Body frame: x = forward, y = left
        body_dx = dx * cos_yaw + dy * sin_yaw
        body_dy = -dx * sin_yaw + dy * cos_yaw
        
        # Compute velocity command proportional to error
        # with magnitude scaling
        velocity_magnitude = self.position_pid.update(distance)
        velocity_magnitude = min(abs(velocity_magnitude), self.max_velocity)
        
        # Normalize direction and scale by magnitude
        if distance > 0.01:
            vx = (body_dx / distance) * velocity_magnitude
            vy = (body_dy / distance) * velocity_magnitude
        else:
            vx = 0.0
            vy = 0.0
        
        # Yaw control: optionally face direction of travel
        # For now, maintain current heading (yaw_rate = 0)
        yaw_rate = 0.0
        
        return (vx, vy, yaw_rate, False)
    
    @staticmethod
    def _normalize_angle(angle: float) -> float:
        """Normalize angle to -pi..pi range."""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    @property
    def target_reached(self) -> bool:
        """Check if current target has been reached."""
        return self._target_reached
    
    @property
    def target(self) -> Tuple[float, float]:
        """Get current target position."""
        return (self._target_x, self._target_y)


class JoystickProcessor:
    """
    Process joystick input with deadzone and magnitude scaling.
    
    Implements the joystick scaling requirements:
    - 5% software deadzone
    - Magnitude-based velocity scaling
    """
    
    def __init__(
        self,
        deadzone: float = 0.05,
        max_velocity: float = 1.0,
        max_yaw_rate: float = 0.785,
        expo: float = 0.0,
    ):
        """
        Initialize joystick processor.
        
        Args:
            deadzone: Deadzone as fraction (0.05 = 5%)
            max_velocity: Maximum output velocity (m/s)
            max_yaw_rate: Maximum yaw rate (rad/s)
            expo: Exponential curve factor (0 = linear)
        """
        self.deadzone = deadzone
        self.max_velocity = max_velocity
        self.max_yaw_rate = max_yaw_rate
        self.expo = expo
    
    def process(
        self,
        input_x: float,
        input_y: float,
        input_yaw: float
    ) -> Tuple[float, float, float]:
        """
        Process joystick inputs.
        
        Args:
            input_x: Forward/backward input (-1 to 1)
            input_y: Left/right strafe input (-1 to 1)
            input_yaw: Rotation input (-1 to 1)
            
        Returns:
            (vx, vy, yaw_rate) in physical units
        """
        # Apply deadzone to XY
        x, y = self._apply_deadzone_2d(input_x, input_y)
        
        # Apply deadzone to yaw
        yaw = self._apply_deadzone_1d(input_yaw)
        
        # Calculate magnitude for XY
        magnitude = math.sqrt(x * x + y * y)
        
        # Apply expo curve if configured
        if self.expo > 0 and magnitude > 0:
            scaled_magnitude = magnitude ** (1 + self.expo)
            x = x * scaled_magnitude / magnitude
            y = y * scaled_magnitude / magnitude
        
        # Scale to physical units
        vx = x * self.max_velocity
        vy = y * self.max_velocity
        yaw_rate = yaw * self.max_yaw_rate
        
        return (vx, vy, yaw_rate)
    
    def _apply_deadzone_1d(self, value: float) -> float:
        """Apply deadzone to single axis."""
        if abs(value) < self.deadzone:
            return 0.0
        
        # Scale remaining range to 0-1
        sign = 1.0 if value > 0 else -1.0
        return sign * (abs(value) - self.deadzone) / (1.0 - self.deadzone)
    
    def _apply_deadzone_2d(self, x: float, y: float) -> Tuple[float, float]:
        """
        Apply circular deadzone to 2D input.
        
        Uses circular deadzone which feels more natural for joysticks.
        """
        magnitude = math.sqrt(x * x + y * y)
        
        if magnitude < self.deadzone:
            return (0.0, 0.0)
        
        # Scale magnitude
        scaled_magnitude = (magnitude - self.deadzone) / (1.0 - self.deadzone)
        scaled_magnitude = min(1.0, scaled_magnitude)
        
        # Preserve direction
        if magnitude > 0:
            x = x / magnitude * scaled_magnitude
            y = y / magnitude * scaled_magnitude
        
        return (x, y)
