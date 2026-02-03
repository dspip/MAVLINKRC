# Zsibot SDI Protocol Specification

> **WARNING:** This document contains ASSUMED protocol details.
> These must be validated against actual Zsibot SDK documentation.

## Overview

The Zsibot quadruped robot communicates via UDP using a custom binary protocol.

## Network Configuration

| Parameter | Value |
|-----------|-------|
| Protocol | UDP |
| Command Port | 5000 |
| Telemetry Port | 5001 |
| Command Rate | 10 Hz (100ms) |

## Packet Structure

All packets follow this general structure:

```
[HEADER] [CMD] [LEN] [PAYLOAD...] [CHECKSUM]
```

| Field | Bytes | Description |
|-------|-------|-------------|
| Header | 2 | Fixed: `0x55 0xAA` |
| Command | 1 | Command type ID |
| Length | 1 | Payload length in bytes |
| Payload | N | Command-specific data |
| Checksum | 1 | XOR of bytes 2 to N+3 (after header) |

### Checksum Calculation

```python
def calculate_checksum(data: bytes) -> int:
    """XOR all bytes after header."""
    checksum = 0
    for byte in data:
        checksum ^= byte
    return checksum
```

## Commands

### Velocity Command (0x03)

Sets robot velocity in body frame.

**Request:**
```
55 AA 03 06 [VX_H][VX_L] [VY_H][VY_L] [YAW_H][YAW_L] [CHK]
```

| Field | Type | Range | Unit | Description |
|-------|------|-------|------|-------------|
| VX | int16 BE | -1000 to 1000 | mm/s | Forward velocity |
| VY | int16 BE | -1000 to 1000 | mm/s | Lateral velocity |
| YAW | int16 BE | -180 to 180 | deg/s | Rotation rate |

**Example - Move forward at 0.5 m/s:**
```
55 AA 03 06 01 F4 00 00 00 00 F7
              └─── 500 mm/s (0x01F4)
```

### Stop Command (0x04)

Emergency stop - equivalent to velocity (0, 0, 0).

**Request:**
```
55 AA 04 00 04
```

### Status Request (0x10)

Request telemetry data from robot.

**Request:**
```
55 AA 10 00 10
```

**Response (0x20):**
```
55 AA 20 10 [BATT] [LAT x4] [LON x4] [HDG x2] [VX x2] [VY x2] [CHK]
```

| Field | Type | Description |
|-------|------|-------------|
| BATT | uint8 | Battery percentage (0-100) |
| LAT | int32 BE | Latitude × 10^7 |
| LON | int32 BE | Longitude × 10^7 |
| HDG | int16 BE | Heading × 100 (degrees) |
| VX | int16 BE | Forward velocity (mm/s) |
| VY | int16 BE | Lateral velocity (mm/s) |

## Python Implementation

```python
import struct

class ZsibotProtocol:
    HEADER = bytes([0x55, 0xAA])
    CMD_VELOCITY = 0x03
    CMD_STOP = 0x04
    CMD_STATUS_REQUEST = 0x10
    
    @classmethod
    def build_velocity_packet(cls, vx_ms: float, vy_ms: float, yaw_rads: float) -> bytes:
        """Build velocity command packet.
        
        Args:
            vx_ms: Forward velocity in m/s
            vy_ms: Lateral velocity in m/s  
            yaw_rads: Yaw rate in rad/s
        """
        import math
        
        # Convert to protocol units
        vx_mm = int(vx_ms * 1000)
        vy_mm = int(vy_ms * 1000)
        yaw_deg = int(math.degrees(yaw_rads))
        
        # Clamp
        vx_mm = max(-1000, min(1000, vx_mm))
        vy_mm = max(-1000, min(1000, vy_mm))
        yaw_deg = max(-180, min(180, yaw_deg))
        
        # Build payload (big-endian signed 16-bit)
        payload = struct.pack('>hhh', vx_mm, vy_mm, yaw_deg)
        
        # Build packet
        packet_data = bytes([cls.CMD_VELOCITY, len(payload)]) + payload
        checksum = 0
        for b in packet_data:
            checksum ^= b
        
        return cls.HEADER + packet_data + bytes([checksum])
```

## Timing Requirements

| Parameter | Value | Notes |
|-----------|-------|-------|
| Min command interval | 50 ms | Don't send faster than 20 Hz |
| Command timeout | 500 ms | Robot stops if no commands |
| Telemetry update | 100 ms | Expected response rate |

## Error Handling

- If checksum fails, packet is silently dropped
- No acknowledgment for velocity commands
- Status request may be retried if no response within 200ms
