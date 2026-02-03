# MAVLINK2RC - Virtual Autopilot Middleware

**MAVLINK2RC** is a Python-based middleware that acts as a "Virtual Autopilot", bridging QGroundControl (QGC) to proprietary robotic hardware that lacks standard flight controllers.

## Overview

```
┌─────────────────┐      MAVLink UDP      ┌──────────────────┐
│  QGroundControl │◄────────────────────►│    MAVLINK2RC    │
│   (GCS App)     │      Port 14550       │  (This Software) │
└─────────────────┘                       └────────┬─────────┘
                                                   │
                    ┌──────────────────────────────┼──────────────────────────────┐
                    │                              │                              │
                    ▼                              ▼                              ▼
           ┌────────────────┐            ┌────────────────┐            ┌────────────────┐
           │  Skydroid SDK  │            │   Zsibot SDI   │            │   Zsibot SDI   │
           │  (Roabox Cart) │            │   (Dog #1-3)   │            │    (Future)    │
           │  192.168.10.50 │            │ 192.168.10.11+ │            │                │
           └────────────────┘            └────────────────┘            └────────────────┘
```

## Features

- **Strategy Pattern Virtualization**: Pluggable vehicle drivers for different hardware
- **Virtual PID Navigation**: 10Hz control loop for autonomous missions on vehicles without flight controllers
- **Relative-to-Start (RTS) Missions**: Waypoints treated as offsets from ARM position
- **Multi-Vehicle Support**: Control 1 cart + 3 dogs simultaneously
- **Gimbal/PTZ Control**: MAVLink gimbal commands mapped to Skydroid channels
- **Safety Systems**: Global E-Stop, watchdog timeouts, bandwidth monitoring

## Fleet Topology

| Vehicle | IP Address | Protocol | Role |
|---------|------------|----------|------|
| Roabox Cart | 192.168.10.50 | Skydroid RCSDK | GCS/Carrier |
| Zsibot Dog #1 | 192.168.10.11 | Zsibot SDI | Scout |
| Zsibot Dog #2 | 192.168.10.12 | Zsibot SDI | Scout |
| Zsibot Dog #3 | 192.168.10.13 | Zsibot SDI | Scout |
| Android Tablet | 192.168.10.100 | MAVLink UDP | Master Controller |

## Architecture

```
src/
├── core/
│   ├── virtual_vehicle.py      # Abstract base class (Strategy Pattern)
│   ├── vehicle_manager.py      # Multi-vehicle orchestration
│   └── config.py               # Configuration management
├── drivers/
│   ├── zsibot_driver.py        # Zsibot SDI protocol driver
│   └── skydroid_driver.py      # Skydroid RCSDK driver
├── navigation/
│   ├── pid_controller.py       # PID engine for autonomous navigation
│   ├── mission_executor.py     # MAVLink mission execution
│   └── coordinate_transform.py # RTS coordinate transformations
├── mavlink_handler/
│   ├── mavlink_server.py       # MAVLink UDP server
│   ├── message_handler.py      # Command routing and processing
│   └── telemetry_publisher.py  # Vehicle state → MAVLink telemetry
├── safety/
│   ├── estop.py                # Emergency stop system
│   ├── watchdog.py             # Connection timeout monitoring
│   └── geofence.py             # Software geofence (optional)
└── video/
    └── stream_controller.py    # RTSP stream selection/encoding control
```

## Installation

```bash
# Clone repository
git clone https://github.com/dspip/MAVLINK-RC.git
cd MAVLINK-RC

# Create virtual environment
python3 -m venv venv
source venv/bin/activate

# Install dependencies
pip install -r requirements.txt
```

## Usage

```bash
# Start the middleware
python -m src.main

# With custom config
python -m src.main --config config/production.yaml
```

## Configuration

See `config/default.yaml` for all configuration options:

```yaml
mavlink:
  port: 14550
  system_id: 1

vehicles:
  cart:
    ip: 192.168.10.50
    type: skydroid
  dogs:
    - ip: 192.168.10.11
      system_id: 11
    - ip: 192.168.10.12
      system_id: 12
    - ip: 192.168.10.13
      system_id: 13

navigation:
  pid:
    position_kp: 0.8
    position_ki: 0.05
    position_kd: 0.1
```

## MAVLink Commands Supported

| Command | Description |
|---------|-------------|
| `HEARTBEAT` | Vehicle presence and mode |
| `MANUAL_CONTROL` | Joystick input |
| `MISSION_ITEM_INT` | Waypoint missions |
| `MAV_CMD_COMPONENT_ARM_DISARM` | Arm/disarm, captures RTS origin |
| `MAV_CMD_DO_SET_MODE` | Change flight mode |
| `MAV_CMD_DO_MOUNT_CONTROL` | Gimbal control |
| `MAV_CMD_SET_CAMERA_ZOOM` | Zoom control |
| `MAV_CMD_DO_SET_ROI` | Region of interest |
| `MAV_CMD_DO_TERMINATE` | Emergency stop |

## Safety Features

1. **Global E-Stop**: Button B or `MAV_CMD_DO_TERMINATE` broadcasts zero velocity to all vehicles
2. **Watchdog Timeout**: Vehicles stop if no commands received for 500ms
3. **Latency Guard**: Video bitrate reduced or paused if RTT > 200ms
4. **Software Geofence**: Configurable boundary constraints

## Testing

```bash
# Run unit tests
pytest tests/

# Run with coverage
pytest tests/ --cov=src --cov-report=html
```

## Documentation

- [ASSUMPTIONS.md](ASSUMPTIONS.md) - All implementation assumptions
- [docs/protocol_zsibot.md](docs/protocol_zsibot.md) - Zsibot SDI protocol details
- [docs/protocol_skydroid.md](docs/protocol_skydroid.md) - Skydroid integration

## License

Proprietary - DSPip

## Contributing

Internal development only. Contact the robotics team for access.
