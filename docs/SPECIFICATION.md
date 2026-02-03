# MAVLINK2RC - Virtual Autopilot Middleware Specification

## Project Overview

**MAVLINK2RC** is a Python-based middleware that acts as a "Virtual Autopilot", bridging QGroundControl (QGC) to proprietary robotic hardware (Zsibot quadrupeds and Skydroid-controlled carts) that lack standard flight controllers.

The middleware runs on an **Android Tablet** using **Chaquopy** to embed Python within the Android application, providing:
- Native Android UI (Kotlin) for user interaction
- Python backend for MAVLink processing and vehicle control
- Seamless integration with Android lifecycle and permissions

---

## Architecture Overview

```
┌─────────────────────────────────────────────────────────────────────────┐
│                        ANDROID TABLET (192.168.10.100)                  │
│  ┌───────────────────────────────────────────────────────────────────┐  │
│  │                      KOTLIN/ANDROID LAYER                         │  │
│  │  ┌─────────────┐  ┌─────────────┐  ┌─────────────┐               │  │
│  │  │  UI/Views   │  │  Services   │  │ Permissions │               │  │
│  │  │ (Jetpack    │  │ (Foreground │  │ (Network,   │               │  │
│  │  │  Compose)   │  │  Service)   │  │  Location)  │               │  │
│  │  └──────┬──────┘  └──────┬──────┘  └─────────────┘               │  │
│  │         │                │                                        │  │
│  │         └────────┬───────┘                                        │  │
│  │                  ▼                                                │  │
│  │  ┌───────────────────────────────────────────────────────────┐   │  │
│  │  │                 CHAQUOPY BRIDGE                            │   │  │
│  │  │   Python.getInstance().getModule("mavlink2rc")             │   │  │
│  │  └───────────────────────────────────────────────────────────┘   │  │
│  └───────────────────────────────────────────────────────────────────┘  │
│                                  │                                      │
│  ┌───────────────────────────────▼───────────────────────────────────┐  │
│  │                      PYTHON LAYER (Chaquopy)                      │  │
│  │  ┌─────────────┐  ┌─────────────┐  ┌─────────────┐               │  │
│  │  │  MAVLink    │  │  Vehicle    │  │  Navigation │               │  │
│  │  │  Server     │  │  Manager    │  │  PID Engine │               │  │
│  │  └──────┬──────┘  └──────┬──────┘  └──────┬──────┘               │  │
│  │         │                │                │                       │  │
│  │         └────────────────┼────────────────┘                       │  │
│  │                          ▼                                        │  │
│  │  ┌─────────────────────────────────────────────────────────────┐ │  │
│  │  │                    DRIVER LAYER                              │ │  │
│  │  │   ┌───────────────┐              ┌───────────────┐          │ │  │
│  │  │   │ ZsibotDriver  │              │ SkydroidDriver│          │ │  │
│  │  │   │ (UDP Hex)     │              │ (UDP PWM)     │          │ │  │
│  │  │   └───────────────┘              └───────────────┘          │ │  │
│  │  └─────────────────────────────────────────────────────────────┘ │  │
│  └───────────────────────────────────────────────────────────────────┘  │
└─────────────────────────────────────────────────────────────────────────┘
           │                    │                    │
           ▼                    ▼                    ▼
    ┌────────────┐       ┌────────────┐       ┌────────────┐
    │ Roabox Cart│       │ Zsibot Dog │       │ Zsibot Dog │
    │ 192.168.10 │       │    #1-3    │       │  (Future)  │
    │    .50     │       │ .11-.13    │       │            │
    └────────────┘       └────────────┘       └────────────┘
```

---

## Fleet Topology

| Device | IP Address | System ID | Protocol | Role |
|--------|------------|-----------|----------|------|
| Android Tablet | 192.168.10.100 | - | MAVLink UDP:14550 | Master Controller |
| Roabox Cart | 192.168.10.50 | 1 | Skydroid RCSDK (UDP PWM) | GCS/Carrier |
| Zsibot Dog #1 | 192.168.10.11 | 11 | Zsibot SDI (UDP Hex) | Scout |
| Zsibot Dog #2 | 192.168.10.12 | 12 | Zsibot SDI (UDP Hex) | Scout |
| Zsibot Dog #3 | 192.168.10.13 | 13 | Zsibot SDI (UDP Hex) | Scout |

**All vehicles report as `MAV_TYPE_GROUND_ROVER` (10) to QGroundControl.**

---

## Chaquopy Integration Strategy

### 1. Gradle Configuration

```kotlin
// app/build.gradle.kts
plugins {
    id("com.chaquo.python") version "15.0.1"
}

android {
    defaultConfig {
        python {
            version = "3.11"
            
            pip {
                install("pymavlink")
                install("pyyaml")
                install("numpy")
            }
        }
    }
    
    sourceSets {
        getByName("main") {
            python.srcDir("src/main/python")
        }
    }
}
```

### 2. Python Module Structure (src/main/python/)

```
src/main/python/
├── mavlink2rc/
│   ├── __init__.py           # Package init with version
│   ├── bridge.py             # Chaquopy bridge interface
│   ├── core/
│   │   ├── virtual_vehicle.py
│   │   ├── vehicle_manager.py
│   │   └── config.py
│   ├── drivers/
│   │   ├── zsibot_driver.py
│   │   └── skydroid_driver.py
│   ├── navigation/
│   │   ├── pid_controller.py
│   │   ├── mission_executor.py
│   │   └── coordinate_transform.py
│   ├── mavlink_handler/
│   │   ├── mavlink_server.py
│   │   ├── message_handler.py
│   │   └── telemetry_publisher.py
│   ├── safety/
│   │   ├── estop.py
│   │   └── watchdog.py
│   └── video/
│       └── stream_controller.py
```

### 3. Bridge Interface (bridge.py)

The bridge module provides the interface between Kotlin and Python:

```python
"""
Chaquopy Bridge Interface

This module provides the entry points called from Kotlin/Android.
All public functions here are callable from the Android layer.
"""

import asyncio
import threading
from typing import Optional, Callable, Dict, Any, List

from .core.config import Config
from .core.vehicle_manager import VehicleManager
from .core.virtual_vehicle import VehicleState, VehicleMode
from .drivers.zsibot_driver import ZsibotDriver
from .drivers.skydroid_driver import SkydroidDriver
from .mavlink_handler.mavlink_server import MAVLinkServer
from .mavlink_handler.message_handler import MessageHandler
from .mavlink_handler.telemetry_publisher import TelemetryPublisher
from .navigation.pid_controller import JoystickProcessor
from .safety.estop import EmergencyStop
from .safety.watchdog import Watchdog


class MAVLINK2RCBridge:
    """
    Bridge class for Chaquopy integration.
    
    Kotlin code interacts with this class to control the middleware.
    """
    
    _instance: Optional['MAVLINK2RCBridge'] = None
    
    def __init__(self):
        self._config: Optional[Config] = None
        self._vehicle_manager: Optional[VehicleManager] = None
        self._mavlink_server: Optional[MAVLinkServer] = None
        self._estop: Optional[EmergencyStop] = None
        self._running = False
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._thread: Optional[threading.Thread] = None
        
        # Callbacks to Kotlin
        self._on_vehicle_state_changed: Optional[Callable] = None
        self._on_connection_changed: Optional[Callable] = None
        self._on_error: Optional[Callable] = None
    
    @classmethod
    def get_instance(cls) -> 'MAVLINK2RCBridge':
        """Get singleton instance."""
        if cls._instance is None:
            cls._instance = cls()
        return cls._instance
    
    # ============ Lifecycle Methods (Called from Kotlin) ============
    
    def initialize(self, config_yaml: str) -> bool:
        """
        Initialize the middleware with YAML configuration.
        
        Args:
            config_yaml: YAML configuration string
            
        Returns:
            True if initialization successful
        """
        try:
            import yaml
            config_dict = yaml.safe_load(config_yaml)
            self._config = Config.from_dict(config_dict)
            
            # Create vehicle manager
            self._vehicle_manager = VehicleManager()
            
            # Create vehicles from config
            for vehicle_cfg in self._config.vehicles:
                if vehicle_cfg.vehicle_type == "zsibot":
                    vehicle = ZsibotDriver(
                        system_id=vehicle_cfg.system_id,
                        ip_address=vehicle_cfg.ip_address,
                        name=vehicle_cfg.name,
                        max_velocity=vehicle_cfg.max_velocity,
                    )
                elif vehicle_cfg.vehicle_type == "skydroid":
                    vehicle = SkydroidDriver(
                        system_id=vehicle_cfg.system_id,
                        ip_address=vehicle_cfg.ip_address,
                        name=vehicle_cfg.name,
                        max_velocity=vehicle_cfg.max_velocity,
                    )
                else:
                    continue
                    
                self._vehicle_manager.register_vehicle(vehicle)
            
            # Create safety systems
            self._estop = EmergencyStop(self._vehicle_manager)
            
            return True
            
        except Exception as e:
            self._notify_error(f"Initialization failed: {e}")
            return False
    
    def start(self) -> bool:
        """
        Start the middleware in a background thread.
        
        Returns:
            True if started successfully
        """
        if self._running:
            return True
        
        try:
            self._running = True
            self._thread = threading.Thread(target=self._run_async_loop, daemon=True)
            self._thread.start()
            return True
        except Exception as e:
            self._notify_error(f"Start failed: {e}")
            return False
    
    def stop(self) -> None:
        """Stop the middleware."""
        self._running = False
        if self._loop:
            self._loop.call_soon_threadsafe(self._loop.stop)
        if self._thread:
            self._thread.join(timeout=5.0)
    
    def _run_async_loop(self) -> None:
        """Run the asyncio event loop in background thread."""
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        
        try:
            self._loop.run_until_complete(self._async_main())
        except Exception as e:
            self._notify_error(f"Async loop error: {e}")
        finally:
            self._loop.close()
    
    async def _async_main(self) -> None:
        """Main async entry point."""
        # Create MAVLink server
        self._mavlink_server = MAVLinkServer(
            listen_port=self._config.mavlink.listen_port
        )
        
        # Start all components
        await self._mavlink_server.start()
        await self._vehicle_manager.connect_all()
        
        # Run until stopped
        while self._running:
            await asyncio.sleep(0.1)
        
        # Cleanup
        await self._vehicle_manager.disconnect_all()
        await self._mavlink_server.stop()
    
    # ============ Control Methods (Called from Kotlin) ============
    
    def send_joystick(self, x: float, y: float, yaw: float) -> bool:
        """
        Send joystick input to active vehicle.
        
        Args:
            x: Forward/backward (-1 to 1)
            y: Left/right strafe (-1 to 1)
            yaw: Rotation (-1 to 1)
            
        Returns:
            True if sent successfully
        """
        if not self._running or not self._vehicle_manager:
            return False
        
        # Process through joystick handler
        processor = JoystickProcessor(deadzone=0.05)
        vx, vy, yaw_rate = processor.process(x, y, yaw)
        
        # Send to active vehicle (run in event loop)
        if self._loop:
            from .core.virtual_vehicle import VelocityCommand
            cmd = VelocityCommand(vx=vx, vy=vy, yaw_rate=yaw_rate)
            asyncio.run_coroutine_threadsafe(
                self._vehicle_manager.send_velocity_to_active(cmd),
                self._loop
            )
            return True
        return False
    
    def set_active_vehicle(self, system_id: int) -> bool:
        """
        Set the active/focused vehicle.
        
        Args:
            system_id: Vehicle system ID to make active
            
        Returns:
            True if vehicle exists and was made active
        """
        if self._vehicle_manager:
            return self._vehicle_manager.set_active_vehicle(system_id)
        return False
    
    def arm_vehicle(self, system_id: int) -> bool:
        """
        Arm a vehicle (also captures RTS origin).
        
        Args:
            system_id: Vehicle to arm
            
        Returns:
            True if armed successfully
        """
        vehicle = self._vehicle_manager.get_vehicle(system_id) if self._vehicle_manager else None
        if vehicle:
            return vehicle.arm()
        return False
    
    def disarm_vehicle(self, system_id: int) -> bool:
        """Disarm a vehicle."""
        vehicle = self._vehicle_manager.get_vehicle(system_id) if self._vehicle_manager else None
        if vehicle:
            return vehicle.disarm()
        return False
    
    def emergency_stop(self) -> bool:
        """
        Trigger global emergency stop on ALL vehicles.
        
        Returns:
            True if E-Stop activated
        """
        if self._estop and self._loop:
            asyncio.run_coroutine_threadsafe(
                self._estop.activate(),
                self._loop
            )
            return True
        return False
    
    def set_gimbal(self, pan: float, tilt: float) -> bool:
        """
        Set gimbal position on active vehicle (if supported).
        
        Args:
            pan: Pan angle (-1 to 1)
            tilt: Tilt angle (-1 to 1)
        """
        vehicle = self._vehicle_manager.get_active_vehicle() if self._vehicle_manager else None
        if vehicle and hasattr(vehicle, 'set_gimbal') and self._loop:
            asyncio.run_coroutine_threadsafe(
                vehicle.set_gimbal(pan, tilt),
                self._loop
            )
            return True
        return False
    
    def set_zoom(self, zoom: float) -> bool:
        """Set zoom level (0 to 1)."""
        vehicle = self._vehicle_manager.get_active_vehicle() if self._vehicle_manager else None
        if vehicle and hasattr(vehicle, 'set_zoom') and self._loop:
            asyncio.run_coroutine_threadsafe(
                vehicle.set_zoom(zoom),
                self._loop
            )
            return True
        return False
    
    # ============ State Query Methods (Called from Kotlin) ============
    
    def get_vehicle_state(self, system_id: int) -> Optional[Dict[str, Any]]:
        """
        Get current state of a vehicle as a dictionary.
        
        Args:
            system_id: Vehicle to query
            
        Returns:
            Dict with vehicle state, or None if not found
        """
        vehicle = self._vehicle_manager.get_vehicle(system_id) if self._vehicle_manager else None
        if vehicle:
            state = vehicle.get_state()
            return {
                'system_id': state.system_id,
                'x': state.x,
                'y': state.y,
                'yaw': state.yaw,
                'vx': state.vx,
                'vy': state.vy,
                'latitude': state.latitude,
                'longitude': state.longitude,
                'altitude': state.altitude,
                'armed': state.armed,
                'mode': state.mode.name,
                'battery_percent': state.battery_percent,
                'gps_fix': state.gps_fix,
            }
        return None
    
    def get_all_vehicle_ids(self) -> List[int]:
        """Get list of all registered vehicle system IDs."""
        if self._vehicle_manager:
            return [v.system_id for v in self._vehicle_manager.get_all_vehicles()]
        return []
    
    def get_active_vehicle_id(self) -> Optional[int]:
        """Get system ID of currently active vehicle."""
        vehicle = self._vehicle_manager.get_active_vehicle() if self._vehicle_manager else None
        return vehicle.system_id if vehicle else None
    
    def is_running(self) -> bool:
        """Check if middleware is running."""
        return self._running
    
    # ============ Callback Registration (Called from Kotlin) ============
    
    def set_on_vehicle_state_changed(self, callback: Callable) -> None:
        """Register callback for vehicle state changes."""
        self._on_vehicle_state_changed = callback
    
    def set_on_connection_changed(self, callback: Callable) -> None:
        """Register callback for connection state changes."""
        self._on_connection_changed = callback
    
    def set_on_error(self, callback: Callable) -> None:
        """Register callback for errors."""
        self._on_error = callback
    
    def _notify_error(self, message: str) -> None:
        """Notify error callback."""
        if self._on_error:
            try:
                self._on_error(message)
            except:
                pass


# ============ Module-level functions for simple Chaquopy access ============

_bridge: Optional[MAVLINK2RCBridge] = None

def get_bridge() -> MAVLINK2RCBridge:
    """Get the bridge singleton instance."""
    global _bridge
    if _bridge is None:
        _bridge = MAVLINK2RCBridge.get_instance()
    return _bridge

def initialize(config_yaml: str) -> bool:
    """Initialize the middleware."""
    return get_bridge().initialize(config_yaml)

def start() -> bool:
    """Start the middleware."""
    return get_bridge().start()

def stop() -> None:
    """Stop the middleware."""
    get_bridge().stop()

def send_joystick(x: float, y: float, yaw: float) -> bool:
    """Send joystick input."""
    return get_bridge().send_joystick(x, y, yaw)

def emergency_stop() -> bool:
    """Trigger emergency stop."""
    return get_bridge().emergency_stop()

def get_vehicle_state(system_id: int) -> Optional[Dict[str, Any]]:
    """Get vehicle state."""
    return get_bridge().get_vehicle_state(system_id)
```

### 4. Kotlin Usage Example

```kotlin
// MainActivity.kt
import com.chaquo.python.Python
import com.chaquo.python.PyObject

class MainActivity : ComponentActivity() {
    
    private lateinit var mavlink2rc: PyObject
    
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        
        // Start Python
        if (!Python.isStarted()) {
            Python.start(AndroidPlatform(this))
        }
        
        val py = Python.getInstance()
        mavlink2rc = py.getModule("mavlink2rc.bridge")
        
        // Initialize with config
        val configYaml = assets.open("config.yaml").bufferedReader().readText()
        val success = mavlink2rc.callAttr("initialize", configYaml).toBoolean()
        
        if (success) {
            mavlink2rc.callAttr("start")
        }
    }
    
    // Called from joystick view
    fun onJoystickMove(x: Float, y: Float, yaw: Float) {
        mavlink2rc.callAttr("send_joystick", x, y, yaw)
    }
    
    // Emergency stop button
    fun onEmergencyStop() {
        mavlink2rc.callAttr("emergency_stop")
    }
    
    // Get vehicle state for UI update
    fun getVehicleState(systemId: Int): Map<String, Any>? {
        val state = mavlink2rc.callAttr("get_vehicle_state", systemId)
        return state?.asMap()?.mapKeys { it.key.toString() }
    }
    
    override fun onDestroy() {
        mavlink2rc.callAttr("stop")
        super.onDestroy()
    }
}
```

---

## Core Components Specification

### 1. Strategy Pattern Virtualization

**Abstract Base Class: `VirtualVehicle`**

```python
class VirtualVehicle(ABC):
    """Abstract base class for all vehicle types."""
    
    MAV_TYPE_GROUND_ROVER = 10
    
    def __init__(self, system_id: int, ip_address: str, name: str, max_velocity: float):
        self.system_id = system_id
        self.ip_address = ip_address
        self.name = name
        self.max_velocity = max_velocity
        self.state = VehicleState(system_id=system_id)
    
    @abstractmethod
    async def connect(self) -> bool: ...
    
    @abstractmethod
    async def disconnect(self) -> None: ...
    
    @abstractmethod
    async def send_velocity(self, cmd: VelocityCommand) -> bool: ...
    
    @abstractmethod
    async def send_stop(self) -> bool: ...
    
    def arm(self) -> bool:
        """Arm and capture RTS origin."""
        self.state.origin_lat = self.state.latitude
        self.state.origin_lon = self.state.longitude
        self.state.origin_yaw = self.state.yaw
        self.state.armed = True
        return True
```

**Concrete Implementations:**

| Driver | Protocol | Velocity Mapping |
|--------|----------|------------------|
| `ZsibotDriver` | UDP Hex (55 AA 03 ...) | `move(vx, vy, yaw)` → `[VX_mm][VY_mm][YAW_deg]` |
| `SkydroidDriver` | UDP PWM Channels | `move(throttle, steer)` → CH1, CH3 (1000-2000 μs) |

### 2. Zsibot SDI Hex Protocol

**Packet Structure:**
```
[HEADER: 55 AA] [CMD: 1B] [LEN: 1B] [PAYLOAD: N bytes] [CHECKSUM: 1B]
```

**Velocity Command (CMD 0x03):**
```python
def build_velocity_packet(vx_ms: float, vy_ms: float, yaw_rate_rads: float) -> bytes:
    """
    Build velocity command packet.
    
    Args:
        vx_ms: Forward velocity in m/s
        vy_ms: Lateral velocity in m/s  
        yaw_rate_rads: Yaw rate in rad/s
        
    Returns:
        Complete packet: 55 AA 03 06 [VX_H VX_L] [VY_H VY_L] [YAW_H YAW_L] [CHECKSUM]
    """
    vx_mm = int(vx_ms * 1000)  # Convert m/s to mm/s
    vy_mm = int(vy_ms * 1000)
    yaw_deg = int(math.degrees(yaw_rate_rads))
    
    # Clamp to limits
    vx_mm = max(-1000, min(1000, vx_mm))
    vy_mm = max(-1000, min(1000, vy_mm))
    yaw_deg = max(-180, min(180, yaw_deg))
    
    # Build payload (signed 16-bit big-endian)
    payload = struct.pack('>hhh', vx_mm, vy_mm, yaw_deg)
    
    # Build packet
    packet_data = bytes([0x03, len(payload)]) + payload
    checksum = 0
    for b in packet_data:
        checksum ^= b
    
    return bytes([0x55, 0xAA]) + packet_data + bytes([checksum])
```

### 3. Skydroid PWM Protocol

**Channel Mapping:**
| Channel | Function | PWM Range | Center |
|---------|----------|-----------|--------|
| CH1 | Throttle (Forward/Reverse) | 1000-2000 μs | 1500 |
| CH3 | Steering (Left/Right) | 1000-2000 μs | 1500 |
| CH6 | Gimbal Pan | 1000-2000 μs | 1500 |
| CH7 | Gimbal Tilt | 1000-2000 μs | 1500 |
| CH8 | Zoom Control | 1000-2000 μs | 1500 |

**PWM Conversion:**
```python
def normalize_to_pwm(value: float, reverse: bool = False) -> int:
    """
    Convert normalized value (-1 to 1) to PWM (1000-2000).
    
    Args:
        value: Normalized value (-1 to 1)
        reverse: If True, invert direction
        
    Returns:
        PWM value (1000-2000 μs)
    """
    if reverse:
        value = -value
    value = max(-1.0, min(1.0, value))
    return 1500 + int(value * 500)
```

### 4. Virtual Pilot Navigation (PID Engine)

**10Hz Control Loop for Autonomous Missions**

```python
class PositionController:
    """2D position controller for ground vehicles."""
    
    def __init__(self, max_velocity: float = 1.0, max_yaw_rate: float = 0.785):
        self.position_pid = PIDController(PIDGains(kp=0.8, ki=0.05, kd=0.1))
        self.heading_pid = PIDController(PIDGains(kp=1.2, ki=0.02, kd=0.15))
        self.max_velocity = max_velocity
        self.max_yaw_rate = max_yaw_rate
        self.waypoint_tolerance = 1.0  # meters
    
    def update(self, current_x: float, current_y: float, current_yaw: float) -> Tuple[float, float, float, bool]:
        """
        Compute velocity to reach target.
        
        Returns:
            (vx, vy, yaw_rate, reached)
        """
        # Position error
        dx = self._target_x - current_x
        dy = self._target_y - current_y
        distance = math.sqrt(dx*dx + dy*dy)
        
        if distance < self.waypoint_tolerance:
            return (0.0, 0.0, 0.0, True)
        
        # Desired heading
        desired_yaw = math.atan2(dy, dx)
        yaw_error = self._normalize_angle(desired_yaw - current_yaw)
        
        # PID outputs
        velocity = min(self.position_pid.update(distance), self.max_velocity)
        yaw_rate = max(-self.max_yaw_rate, min(self.max_yaw_rate, 
                       self.heading_pid.update(yaw_error)))
        
        # Reduce forward velocity when turning
        heading_factor = max(0.2, math.cos(yaw_error))
        vx = velocity * heading_factor
        
        return (vx, 0.0, yaw_rate, False)
```

### 5. Relative-to-Start (RTS) Mission Logic

**Origin Capture on ARM:**
```python
def arm(self) -> bool:
    """Arm vehicle and capture RTS origin."""
    # Snapshot current position as origin (0, 0)
    self.state.origin_lat = self.state.latitude
    self.state.origin_lon = self.state.longitude
    self.state.origin_yaw = self.state.yaw
    self.state.armed = True
    return True
```

**Coordinate Transformation:**
```python
def gps_to_local(self, latitude: float, longitude: float) -> Tuple[float, float]:
    """
    Convert GPS to local NED coordinates relative to RTS origin.
    
    Returns:
        (x, y) in meters from origin
    """
    lat_diff = latitude - self._origin.latitude
    lon_diff = longitude - self._origin.longitude
    
    x = lat_diff * 111320.0  # meters per degree latitude
    y = lon_diff * 111320.0 * math.cos(math.radians(self._origin.latitude))
    
    return (x, y)
```

### 6. Joystick Magnitude Scaling

```python
class JoystickProcessor:
    """Process joystick with deadzone and magnitude scaling."""
    
    def __init__(self, deadzone: float = 0.05, max_velocity: float = 1.0):
        self.deadzone = deadzone  # 5% deadzone
        self.max_velocity = max_velocity
    
    def process(self, input_x: float, input_y: float, input_yaw: float) -> Tuple[float, float, float]:
        """
        Process joystick inputs.
        
        Args:
            input_x: Forward/backward (-1 to 1)
            input_y: Left/right strafe (-1 to 1)
            input_yaw: Rotation (-1 to 1)
            
        Returns:
            (vx, vy, yaw_rate) in physical units
        """
        # Apply circular deadzone to XY
        magnitude = math.sqrt(input_x**2 + input_y**2)
        
        if magnitude < self.deadzone:
            x, y = 0.0, 0.0
        else:
            scaled_mag = (magnitude - self.deadzone) / (1.0 - self.deadzone)
            x = input_x / magnitude * scaled_mag
            y = input_y / magnitude * scaled_mag
        
        # Apply deadzone to yaw
        if abs(input_yaw) < self.deadzone:
            yaw = 0.0
        else:
            sign = 1.0 if input_yaw > 0 else -1.0
            yaw = sign * (abs(input_yaw) - self.deadzone) / (1.0 - self.deadzone)
        
        # Scale to physical units
        return (x * self.max_velocity, y * self.max_velocity, yaw * 0.785)
```

### 7. Gimbal/PTZ Control

**MAVLink Command Mapping:**

| MAVLink Command | Action | Skydroid Mapping |
|-----------------|--------|------------------|
| `MAV_CMD_DO_MOUNT_CONTROL` | Set gimbal angles | CH6 (pan), CH7 (tilt) |
| `MAV_CMD_SET_CAMERA_ZOOM` | Set zoom level | CH8 |
| `MAV_CMD_DO_SET_ROI` | Point at target | Calculate pan/tilt from position |

**ROI Calculation (Roabox Cart only):**
```python
async def point_at_target(self, target_x: float, target_y: float) -> bool:
    """Point gimbal at target position."""
    pos = self.get_local_position()
    current_x, current_y, current_yaw = pos
    
    # Calculate bearing to target
    dx = target_x - current_x
    dy = target_y - current_y
    target_bearing = math.atan2(dy, dx)
    
    # Pan relative to current heading
    pan_rad = target_bearing - current_yaw
    pan_normalized = max(-1.0, min(1.0, pan_rad / (math.pi / 2)))
    
    return await self.set_gimbal(pan_normalized, 0.0)  # Tilt = 0 for ground targets
```

---

## Safety Protocols

### 1. Global Emergency Stop

**Triggers:**
- Button B on controller
- `MAV_CMD_DO_TERMINATE` MAVLink command
- Kotlin `emergency_stop()` call

**Action:**
```python
async def emergency_stop(self) -> Dict[int, bool]:
    """Broadcast zero velocity to ALL vehicles simultaneously."""
    tasks = []
    for vehicle in self._vehicles.values():
        vehicle.set_mode(VehicleMode.EMERGENCY)
        tasks.append(vehicle.send_stop())
    
    results = await asyncio.gather(*tasks, return_exceptions=True)
    return {vid: not isinstance(r, Exception) for vid, r in zip(self._vehicles.keys(), results)}
```

### 2. Watchdog Timeouts

| Condition | Timeout | Action |
|-----------|---------|--------|
| No command received (manual mode) | 500ms | Stop vehicle |
| No heartbeat received | 2000ms | Stop vehicle, set HOLD mode |

### 3. Latency Guard

| RTT Threshold | Action |
|---------------|--------|
| < 100ms | Normal operation |
| 100-200ms | Reduce video bitrate |
| > 200ms | Pause video, alert GCS |

---

## Video Control

**Focus-Linked Streaming:**
- Only the active/selected vehicle streams video
- When vehicle selection changes, previous stream closes, new stream opens

**Stream URLs:**
```
Roabox Cart:   rtsp://192.168.10.50:554/live
Zsibot Dog #1: rtsp://192.168.10.11:554/live
Zsibot Dog #2: rtsp://192.168.10.12:554/live
Zsibot Dog #3: rtsp://192.168.10.13:554/live
```

**Codecs:** H.264 and H.265 supported (control encoding device, not decode)

---

## Configuration (YAML)

```yaml
mavlink:
  listen_ip: "0.0.0.0"
  listen_port: 14550
  heartbeat_rate_hz: 1.0
  telemetry_rate_hz: 4.0

navigation:
  loop_rate_hz: 10.0
  waypoint_tolerance_m: 1.0
  position_pid:
    kp: 0.8
    ki: 0.05
    kd: 0.1
  heading_pid:
    kp: 1.2
    ki: 0.02
    kd: 0.15

safety:
  watchdog_timeout_ms: 500
  heartbeat_timeout_ms: 2000
  latency_warning_ms: 100
  latency_critical_ms: 200

joystick:
  deadzone: 0.05

vehicles:
  - system_id: 1
    ip_address: "192.168.10.50"
    name: "Roabox Cart"
    vehicle_type: "skydroid"
    max_velocity: 2.0
    max_yaw_rate: 0.524

  - system_id: 11
    ip_address: "192.168.10.11"
    name: "Zsibot Dog 1"
    vehicle_type: "zsibot"
    max_velocity: 1.0
    max_yaw_rate: 0.785

  - system_id: 12
    ip_address: "192.168.10.12"
    name: "Zsibot Dog 2"
    vehicle_type: "zsibot"
    max_velocity: 1.0
    max_yaw_rate: 0.785

  - system_id: 13
    ip_address: "192.168.10.13"
    name: "Zsibot Dog 3"
    vehicle_type: "zsibot"
    max_velocity: 1.0
    max_yaw_rate: 0.785
```

---

## Summary

This specification defines a **Python backend** (via Chaquopy) with a **Kotlin/Android frontend**, providing:

1. **Strategy Pattern** for pluggable vehicle drivers
2. **10Hz PID control loop** for autonomous navigation
3. **RTS mission logic** with GPS-to-local coordinate transformation
4. **Joystick processing** with 5% deadzone and magnitude scaling
5. **Gimbal/PTZ control** mapped to Skydroid PWM channels
6. **Safety systems** including global E-Stop and watchdog timeouts
7. **Chaquopy bridge** for seamless Kotlin ↔ Python communication

The implementation is complete in the `src/` directory and ready for Chaquopy integration.
