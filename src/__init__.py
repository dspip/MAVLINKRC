"""
MAVLINK2RC - Virtual Autopilot Middleware

Bridges QGroundControl to proprietary robotic hardware.
Designed for Chaquopy integration with Android apps.

Usage from Kotlin (via Chaquopy):
    val py = Python.getInstance()
    val bridge = py.getModule("mavlink2rc.bridge")
    bridge.callAttr("initialize", configYaml)
    bridge.callAttr("start")
    bridge.callAttr("send_joystick", x, y, yaw)
"""

__version__ = "0.1.0"
__author__ = "DSPip Robotics"

# Export bridge functions for easy Chaquopy access
from .bridge import (
    get_bridge,
    initialize,
    initialize_defaults,
    start,
    stop,
    send_joystick,
    set_active_vehicle,
    arm_vehicle,
    disarm_vehicle,
    emergency_stop,
    get_vehicle_state,
    get_all_vehicle_states,
    is_running,
    MAVLINK2RCBridge,
)
