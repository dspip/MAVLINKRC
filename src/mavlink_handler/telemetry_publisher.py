"""
Telemetry Publisher

Publishes vehicle state as MAVLink telemetry messages to QGC.
"""

import asyncio
import logging
import time
import math
from typing import Optional

from pymavlink.dialects.v20 import common as mavlink2

from ..core.vehicle_manager import VehicleManager
from ..core.virtual_vehicle import VehicleState, VehicleMode
from .mavlink_server import MAVLinkServer


logger = logging.getLogger(__name__)


class TelemetryPublisher:
    """
    Publishes vehicle telemetry via MAVLink.
    
    Messages published:
    - HEARTBEAT (1 Hz)
    - GLOBAL_POSITION_INT (4 Hz)
    - ATTITUDE (10 Hz)
    - VFR_HUD (4 Hz)
    - SYS_STATUS (1 Hz)
    - GPS_RAW_INT (1 Hz)
    """
    
    def __init__(
        self,
        server: MAVLinkServer,
        vehicle_manager: VehicleManager,
        heartbeat_rate_hz: float = 1.0,
        telemetry_rate_hz: float = 4.0,
    ):
        """
        Initialize telemetry publisher.
        
        Args:
            server: MAVLink server
            vehicle_manager: Vehicle manager
            heartbeat_rate_hz: Heartbeat publish rate
            telemetry_rate_hz: Telemetry publish rate
        """
        self.server = server
        self.vehicles = vehicle_manager
        self.heartbeat_rate = heartbeat_rate_hz
        self.telemetry_rate = telemetry_rate_hz
        
        # Publishing tasks
        self._running = False
        self._heartbeat_task: Optional[asyncio.Task] = None
        self._telemetry_task: Optional[asyncio.Task] = None
    
    async def start(self) -> None:
        """Start telemetry publishing."""
        self._running = True
        
        self._heartbeat_task = asyncio.create_task(self._heartbeat_loop())
        self._telemetry_task = asyncio.create_task(self._telemetry_loop())
        
        logger.info("Telemetry publisher started")
    
    async def stop(self) -> None:
        """Stop telemetry publishing."""
        self._running = False
        
        for task in [self._heartbeat_task, self._telemetry_task]:
            if task:
                task.cancel()
                try:
                    await task
                except asyncio.CancelledError:
                    pass
        
        logger.info("Telemetry publisher stopped")
    
    async def _heartbeat_loop(self) -> None:
        """Publish heartbeats for all vehicles."""
        period = 1.0 / self.heartbeat_rate
        
        while self._running:
            try:
                for vehicle in self.vehicles.get_all_vehicles():
                    await self._publish_heartbeat(vehicle.get_state())
                
                await asyncio.sleep(period)
                
            except Exception as e:
                logger.error(f"Heartbeat loop error: {e}")
                await asyncio.sleep(1.0)
    
    async def _telemetry_loop(self) -> None:
        """Publish telemetry for all vehicles."""
        period = 1.0 / self.telemetry_rate
        
        while self._running:
            try:
                for vehicle in self.vehicles.get_all_vehicles():
                    state = vehicle.get_state()
                    
                    await self._publish_global_position(state)
                    await self._publish_attitude(state)
                    await self._publish_vfr_hud(state)
                    await self._publish_sys_status(state)
                
                await asyncio.sleep(period)
                
            except Exception as e:
                logger.error(f"Telemetry loop error: {e}")
                await asyncio.sleep(0.5)
    
    async def _publish_heartbeat(self, state: VehicleState) -> None:
        """Publish HEARTBEAT message."""
        if not self.server.mav:
            return
        
        # Map mode to MAVLink base_mode flags
        base_mode = 0
        if state.armed:
            base_mode |= mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
        
        if state.mode == VehicleMode.MANUAL:
            base_mode |= mavlink2.MAV_MODE_FLAG_MANUAL_INPUT_ENABLED
        elif state.mode == VehicleMode.MISSION:
            base_mode |= mavlink2.MAV_MODE_FLAG_AUTO_ENABLED
        elif state.mode == VehicleMode.HOLD:
            base_mode |= mavlink2.MAV_MODE_FLAG_GUIDED_ENABLED
        
        # Custom mode
        custom_mode = state.mode.value
        
        # System status
        if state.mode == VehicleMode.EMERGENCY:
            system_status = mavlink2.MAV_STATE_EMERGENCY
        elif state.armed:
            system_status = mavlink2.MAV_STATE_ACTIVE
        else:
            system_status = mavlink2.MAV_STATE_STANDBY
        
        msg = self.server.mav.heartbeat_encode(
            type=mavlink2.MAV_TYPE_GROUND_ROVER,
            autopilot=mavlink2.MAV_AUTOPILOT_GENERIC,
            base_mode=base_mode,
            custom_mode=custom_mode,
            system_status=system_status,
        )
        
        # Override system ID for this vehicle
        msg._header.srcSystem = state.system_id
        msg._header.srcComponent = state.component_id
        
        self.server.send_message_sync(msg)
    
    async def _publish_global_position(self, state: VehicleState) -> None:
        """Publish GLOBAL_POSITION_INT message."""
        if not self.server.mav:
            return
        
        msg = self.server.mav.global_position_int_encode(
            time_boot_ms=int((time.time() % 1000000) * 1000),
            lat=int(state.latitude * 1e7),
            lon=int(state.longitude * 1e7),
            alt=int(state.altitude * 1000),
            relative_alt=int(state.altitude * 1000),  # Same as alt for ground
            vx=int(state.vx * 100),    # cm/s
            vy=int(state.vy * 100),
            vz=int(state.vz * 100),
            hdg=int(math.degrees(state.yaw) * 100) % 36000,  # cdeg
        )
        
        msg._header.srcSystem = state.system_id
        self.server.send_message_sync(msg)
    
    async def _publish_attitude(self, state: VehicleState) -> None:
        """Publish ATTITUDE message."""
        if not self.server.mav:
            return
        
        msg = self.server.mav.attitude_encode(
            time_boot_ms=int((time.time() % 1000000) * 1000),
            roll=state.roll,
            pitch=state.pitch,
            yaw=state.yaw,
            rollspeed=0.0,
            pitchspeed=0.0,
            yawspeed=state.yaw_rate,
        )
        
        msg._header.srcSystem = state.system_id
        self.server.send_message_sync(msg)
    
    async def _publish_vfr_hud(self, state: VehicleState) -> None:
        """Publish VFR_HUD message."""
        if not self.server.mav:
            return
        
        # Calculate ground speed
        groundspeed = math.sqrt(state.vx ** 2 + state.vy ** 2)
        
        msg = self.server.mav.vfr_hud_encode(
            airspeed=groundspeed,
            groundspeed=groundspeed,
            heading=int(math.degrees(state.yaw)) % 360,
            throttle=0,  # Not applicable for this use
            alt=state.altitude,
            climb=0.0,
        )
        
        msg._header.srcSystem = state.system_id
        self.server.send_message_sync(msg)
    
    async def _publish_sys_status(self, state: VehicleState) -> None:
        """Publish SYS_STATUS message."""
        if not self.server.mav:
            return
        
        # Convert battery percent to voltage estimate (assuming 4S LiPo)
        voltage_mv = int(14000 + (state.battery_percent / 100.0) * 2800)
        
        msg = self.server.mav.sys_status_encode(
            onboard_control_sensors_present=0,
            onboard_control_sensors_enabled=0,
            onboard_control_sensors_health=0,
            load=0,
            voltage_battery=voltage_mv,
            current_battery=-1,
            battery_remaining=state.battery_percent,
            drop_rate_comm=0,
            errors_comm=0,
            errors_count1=0,
            errors_count2=0,
            errors_count3=0,
            errors_count4=0,
        )
        
        msg._header.srcSystem = state.system_id
        self.server.send_message_sync(msg)
    
    async def _publish_gps_raw(self, state: VehicleState) -> None:
        """Publish GPS_RAW_INT message."""
        if not self.server.mav:
            return
        
        # Map our GPS fix to MAVLink fix type
        fix_type = mavlink2.GPS_FIX_TYPE_NO_FIX
        if state.gps_fix >= 3:
            fix_type = mavlink2.GPS_FIX_TYPE_3D_FIX
        elif state.gps_fix >= 2:
            fix_type = mavlink2.GPS_FIX_TYPE_2D_FIX
        
        msg = self.server.mav.gps_raw_int_encode(
            time_usec=int(time.time() * 1e6),
            fix_type=fix_type,
            lat=int(state.latitude * 1e7),
            lon=int(state.longitude * 1e7),
            alt=int(state.altitude * 1000),
            eph=100,  # HDOP * 100
            epv=100,  # VDOP * 100
            vel=int(math.sqrt(state.vx**2 + state.vy**2) * 100),  # cm/s
            cog=int(math.degrees(math.atan2(state.vy, state.vx)) * 100) % 36000,
            satellites_visible=state.satellites,
            alt_ellipsoid=int(state.altitude * 1000),
            h_acc=1000,  # mm
            v_acc=1000,
            vel_acc=100,
            hdg_acc=10000,
            yaw=int(math.degrees(state.yaw) * 100),
        )
        
        msg._header.srcSystem = state.system_id
        self.server.send_message_sync(msg)
