# MAVLINK2RC - Assumptions Document

This document captures all assumptions made during the implementation of the MAVLINK2RC Virtual Autopilot middleware. These assumptions should be validated against actual hardware specifications before deployment.

---

## 1. Network Topology

| Device | IP Address | Role |
|--------|------------|------|
| Android Tablet (Master) | 192.168.10.100 | MAVLink endpoint, runs MAVLINK2RC |
| Roabox Cart (GCS/Carrier) | 192.168.10.50 | Ground vehicle via Skydroid RCSDK |
| Zsibot Dog #1 | 192.168.10.11 | Quadruped scout |
| Zsibot Dog #2 | 192.168.10.12 | Quadruped scout |
| Zsibot Dog #3 | 192.168.10.13 | Quadruped scout |

**Assumption:** All devices are on the same WiFi subnet (192.168.10.0/24) with reliable connectivity.

---

## 2. MAVLink Configuration

| Parameter | Value | Rationale |
|-----------|-------|-----------|
| MAVLink Version | 2.0 | Standard for modern GCS |
| UDP Port | 14550 | QGroundControl default |
| Heartbeat Rate | 1 Hz | MAVLink standard |
| MAV_TYPE | `MAV_TYPE_GROUND_ROVER` (10) | All vehicles are ground-based |
| MAV_AUTOPILOT | `MAV_AUTOPILOT_GENERIC` (0) | Custom implementation |

### System ID Mapping
| Vehicle | SYSID | COMPID |
|---------|-------|--------|
| Roabox Cart | 1 | 1 |
| Zsibot Dog #1 | 11 | 1 |
| Zsibot Dog #2 | 12 | 1 |
| Zsibot Dog #3 | 13 | 1 |

---

## 3. Zsibot SDI Protocol Assumptions

**WARNING:** These are assumed values. Replace with actual SDK documentation.

### Packet Structure (Assumed)
```
[HEADER] [CMD] [LEN] [PAYLOAD...] [CHECKSUM]
  55 AA   XX    XX    ...           XX
```

| Field | Bytes | Description |
|-------|-------|-------------|
| Header | 2 | Fixed: `0x55 0xAA` |
| Command | 1 | Command type (0x03 = velocity) |
| Length | 1 | Payload length |
| Payload | N | Command-specific data |
| Checksum | 1 | XOR of all bytes after header |

### Velocity Command (CMD 0x03)
```
Payload: [VX_H] [VX_L] [VY_H] [VY_L] [YAW_H] [YAW_L]
```

| Parameter | Range | Unit | Notes |
|-----------|-------|------|-------|
| VX | -1000 to +1000 | mm/s | Forward/backward |
| VY | -1000 to +1000 | mm/s | Left/right strafe |
| YAW | -180 to +180 | degrees | Rotation rate |

**Assumption:** Values are signed 16-bit integers, big-endian.

### Communication
| Parameter | Value |
|-----------|-------|
| Protocol | UDP |
| Command Port | 5000 |
| Telemetry Port | 5001 |
| Command Rate | 10 Hz |

### Telemetry Response (Assumed)
```
[HEADER] [TYPE] [LEN] [BATTERY] [GPS_LAT] [GPS_LON] [HEADING] [CHECKSUM]
```

**Assumption:** Zsibot returns GPS position and battery status. If not available, dead-reckoning from velocity commands will be used.

---

## 4. Skydroid RCSDK Assumptions

### Channel Configuration
| Channel | Function | PWM Range | Center |
|---------|----------|-----------|--------|
| CH1 | Throttle (Forward/Reverse) | 1000-2000 μs | 1500 |
| CH2 | (Reserved) | 1000-2000 μs | 1500 |
| CH3 | Steering (Left/Right) | 1000-2000 μs | 1500 |
| CH4 | (Reserved) | 1000-2000 μs | 1500 |
| CH5 | Mode Switch | 1000-2000 μs | - |
| CH6 | Gimbal Pan | 1000-2000 μs | 1500 |
| CH7 | Gimbal Tilt | 1000-2000 μs | 1500 |
| CH8 | Zoom Control | 1000-2000 μs | 1500 |

**Assumption:** Skydroid SDK provides a `setChannelValue(channel, value)` method or UDP interface.

### Communication
| Parameter | Value |
|-----------|-------|
| Protocol | SDK API or UDP |
| Command Port | 5500 (if UDP) |
| Telemetry Port | 5501 (if UDP) |

---

## 5. Navigation & PID Assumptions

### Control Loop
| Parameter | Value | Notes |
|-----------|-------|-------|
| Loop Rate | 10 Hz | As specified |
| Position Source | GPS | Tablet estimation + SDK telemetry |
| Coordinate Frame | NED | North-East-Down |

### PID Default Gains (TUNING REQUIRED)
| Controller | Kp | Ki | Kd | Notes |
|------------|----|----|----|----- |
| Position | 0.8 | 0.05 | 0.1 | Distance error → velocity |
| Heading | 1.2 | 0.02 | 0.15 | Yaw error → rotation |

**Assumption:** These are starting values. Field tuning will be required.

### Velocity Limits
| Vehicle | Max Linear | Max Angular |
|---------|------------|-------------|
| Zsibot Dog | 1.0 m/s | 45°/s |
| Roabox Cart | 2.0 m/s | 30°/s |

---

## 6. Mission & Coordinate Assumptions

### Relative-to-Start (RTS) Origin
- **Trigger:** Origin captured on `MAV_CMD_COMPONENT_ARM_DISARM` (ARM command)
- **Storage:** Snapshot of GPS position at ARM time becomes (0, 0)
- **Waypoints:** All `MISSION_ITEM_INT` coordinates treated as NED offsets from origin

### Coordinate Transformations
```
Local_X = (WP_Lat - Origin_Lat) * 111320  # meters
Local_Y = (WP_Lon - Origin_Lon) * 111320 * cos(Origin_Lat)  # meters
```

**Assumption:** Flat-earth approximation valid for operational distances < 1km.

---

## 7. Safety System Assumptions

### Emergency Stop (E-Stop)
| Trigger | Action |
|---------|--------|
| MAV_CMD_DO_TERMINATE | Broadcast zero velocity to all vehicles |
| Button B on controller | Same as above |
| Heartbeat timeout > 2s | Individual vehicle stops |
| Command timeout > 500ms | Individual vehicle stops |

### Failsafe Behavior
| Condition | Response |
|-----------|----------|
| GPS loss | Hold last position (dead reckoning) |
| Connection loss | Stop after 500ms timeout |
| Low battery | Return to origin (if mission active) |
| Geofence breach | Stop and hold |

**Assumption:** No hardware geofence. Software-only implementation.

---

## 8. Video Control Assumptions

### Stream Configuration
| Vehicle | RTSP URL (Assumed) | Codec |
|---------|-------------------|-------|
| Roabox Cart | rtsp://192.168.10.50:554/live | H.264/H.265 |
| Zsibot Dog #1 | rtsp://192.168.10.11:554/live | H.264/H.265 |
| Zsibot Dog #2 | rtsp://192.168.10.12:554/live | H.264/H.265 |
| Zsibot Dog #3 | rtsp://192.168.10.13:554/live | H.264/H.265 |

### Bandwidth Management
| RTT Threshold | Action |
|---------------|--------|
| < 100ms | Full quality |
| 100-200ms | Reduce bitrate |
| > 200ms | Pause video, alert GCS |

**Assumption:** Video encoding control available via RTSP DESCRIBE/SETUP or separate API.

---

## 9. Joystick Input Assumptions

### Deadzone & Scaling
| Parameter | Value |
|-----------|-------|
| Deadzone | 5% (±0.05 normalized) |
| Input Range | -1.0 to +1.0 |
| Magnitude Calculation | sqrt(x² + y²) |
| Max Output | Scaled by vehicle max velocity |

### MAVLink Joystick Mapping
| MAVLink Field | Function |
|---------------|----------|
| `MANUAL_CONTROL.x` | Forward/backward |
| `MANUAL_CONTROL.y` | Left/right strafe |
| `MANUAL_CONTROL.r` | Yaw rotation |
| `MANUAL_CONTROL.z` | (Unused for ground vehicles) |

---

## 10. Operational Modes

| Mode | MAV_MODE | Behavior |
|------|----------|----------|
| MANUAL | MANUAL_ARMED | Direct joystick control |
| MISSION | AUTO_ARMED | Execute waypoint mission |
| HOLD | GUIDED_ARMED | Stop and hold position |
| RTL | RTL | Return to snapshot origin |
| DISARMED | DISARMED | Ignore motion commands |

---

## 11. Logging & Diagnostics

**Assumption:** All telemetry and commands logged locally for post-analysis.

| Log Type | Format | Location |
|----------|--------|----------|
| MAVLink messages | Binary (.mavlink) | ./logs/mavlink/ |
| Vehicle telemetry | JSON | ./logs/telemetry/ |
| System events | Text | ./logs/events/ |

---

## Document History

| Version | Date | Author | Changes |
|---------|------|--------|---------|
| 1.0 | 2026-02-03 | MAVLINK2RC Agent | Initial assumptions document |

---

## Validation Checklist

Before deployment, validate these critical assumptions:

- [ ] Zsibot SDI packet format confirmed
- [ ] Zsibot telemetry format confirmed
- [ ] Skydroid SDK integration method confirmed
- [ ] GPS accuracy verified for PID requirements
- [ ] PID gains tuned for each vehicle type
- [ ] RTSP URLs confirmed for all vehicles
- [ ] Network latency acceptable (< 100ms typical)
- [ ] E-Stop tested on all vehicles
