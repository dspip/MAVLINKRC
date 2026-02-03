# Skydroid RCSDK Protocol Specification

> **WARNING:** This document contains ASSUMED protocol details.
> These must be validated against actual Skydroid SDK documentation.

## Overview

The Skydroid RC system controls the Roabox Cart via PWM channel commands,
similar to traditional RC transmitters.

## Network Configuration

| Parameter | Value |
|-----------|-------|
| Protocol | UDP or SDK API |
| Command Port | 5500 |
| Telemetry Port | 5501 |
| Command Rate | 50 Hz (20ms) typical |

## PWM Channel Specification

### Standard PWM Range

| Parameter | Value |
|-----------|-------|
| Minimum | 1000 μs |
| Center | 1500 μs |
| Maximum | 2000 μs |
| Resolution | 1 μs |

### Channel Assignments

| Channel | Function | Notes |
|---------|----------|-------|
| CH1 | Throttle | Forward/Reverse |
| CH2 | Reserved | - |
| CH3 | Steering | Left/Right |
| CH4 | Reserved | - |
| CH5 | Mode Switch | Flight mode selection |
| CH6 | Gimbal Pan | Horizontal rotation |
| CH7 | Gimbal Tilt | Vertical rotation |
| CH8 | Zoom | Camera zoom control |
| CH9-16 | Auxiliary | User-defined |

### Value Mapping

```
PWM 1000 ──────────── PWM 1500 ──────────── PWM 2000
   │                     │                     │
   ▼                     ▼                     ▼
Full Reverse         Neutral/Center        Full Forward
Left                 Center                Right
```

## Packet Structure (Assumed UDP)

```
[HEADER] [LEN] [CH1_H CH1_L] [CH2_H CH2_L] ... [CH16_H CH16_L] [CHECKSUM]
```

| Field | Bytes | Description |
|-------|-------|-------------|
| Header | 2 | Fixed: `0x5A 0xA5` |
| Length | 1 | Payload length (32 for 16 channels) |
| Channels | 32 | 16 × uint16 big-endian PWM values |
| Checksum | 1 | (Length + sum(payload)) & 0xFF |

## Python Implementation

```python
import struct

class SkydroidProtocol:
    HEADER = bytes([0x5A, 0xA5])
    NUM_CHANNELS = 16
    
    PWM_MIN = 1000
    PWM_MAX = 2000
    PWM_CENTER = 1500
    
    @classmethod
    def normalize_to_pwm(cls, value: float) -> int:
        """Convert -1..1 to PWM value."""
        value = max(-1.0, min(1.0, value))
        return cls.PWM_CENTER + int(value * 500)
    
    @classmethod
    def build_channel_packet(cls, channels: dict) -> bytes:
        """Build channel command packet.
        
        Args:
            channels: Dict mapping channel (1-16) to PWM value
        """
        # Initialize all to center
        values = [cls.PWM_CENTER] * cls.NUM_CHANNELS
        
        # Override specified channels
        for ch, pwm in channels.items():
            if 1 <= ch <= cls.NUM_CHANNELS:
                values[ch - 1] = pwm
        
        # Pack payload
        payload = b''
        for pwm in values:
            payload += struct.pack('>H', pwm)
        
        # Calculate checksum
        length = len(payload)
        checksum = (length + sum(payload)) & 0xFF
        
        return cls.HEADER + bytes([length]) + payload + bytes([checksum])
```

## Gimbal Control

### Pan (CH6)

| PWM | Position |
|-----|----------|
| 1000 | Full Left (-90°) |
| 1500 | Center (0°) |
| 2000 | Full Right (+90°) |

### Tilt (CH7)

| PWM | Position |
|-----|----------|
| 1000 | Full Down (-45°) |
| 1500 | Level (0°) |
| 2000 | Full Up (+45°) |

### Zoom (CH8)

| PWM | Level |
|-----|-------|
| 1000 | Wide (1x) |
| 2000 | Tele (maximum zoom) |

## MAVLink to Skydroid Mapping

### MAV_CMD_DO_MOUNT_CONTROL (205)

```
param1 (pitch) → CH7 (tilt)
param2 (roll)  → ignored
param3 (yaw)   → CH6 (pan)

Conversion: PWM = 1500 + (angle_deg / 90) × 500
```

### MAV_CMD_SET_CAMERA_ZOOM (531)

```
param2 (zoom_value) → CH8

Conversion: PWM = 1000 + (zoom_value / 100) × 1000
```

### MAV_CMD_DO_SET_ROI (201)

Calculate bearing from current position to ROI target:
```python
bearing = atan2(target_y - current_y, target_x - current_x)
pan_angle = bearing - current_heading
PWM_CH6 = 1500 + (pan_angle / π) × 500
```

## Timing

| Parameter | Value | Notes |
|-----------|-------|-------|
| Update rate | 50 Hz | Standard RC timing |
| Failsafe timeout | 1000 ms | Returns to neutral |
| Latency | < 20 ms | Typical response |

## Failsafe Behavior

If no commands received for 1 second:
1. All channels return to center (1500)
2. Throttle goes to minimum (1000) if configured
3. Vehicle stops

## Notes

- The Skydroid SDK may provide higher-level APIs
- This protocol assumes direct UDP control is available
- Verify actual implementation with Skydroid documentation
