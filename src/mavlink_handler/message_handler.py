"""
MAVLink Message Handler

Routes incoming MAVLink commands to appropriate vehicle actions.
"""

import asyncio
import logging
import math
from typing import Dict, Any, Optional

from pymavlink.dialects.v20 import common as mavlink2

from ..core.vehicle_manager import VehicleManager
from ..core.virtual_vehicle import VehicleMode, VelocityCommand
from ..navigation.pid_controller import JoystickProcessor
from ..navigation.mission_executor import MissionExecutor, Waypoint
from ..navigation.coordinate_transform import RTSOrigin
from .mavlink_server import MAVLinkServer


logger = logging.getLogger(__name__)


class MessageHandler:
    """
    Handles incoming MAVLink messages and routes to vehicles.
    
    Supported commands:
    - HEARTBEAT
    - MANUAL_CONTROL (joystick)
    - SET_MODE
    - COMMAND_LONG (ARM, DISARM, MODE, MOUNT, etc.)
    - MISSION_* (waypoint missions)
    """
    
    def __init__(
        self,
        server: MAVLinkServer,
        vehicle_manager: VehicleManager,
        joystick: Optional[JoystickProcessor] = None,
    ):
        """
        Initialize message handler.
        
        Args:
            server: MAVLink server instance
            vehicle_manager: Vehicle manager instance
            joystick: Joystick processor (created with defaults if None)
        """
        self.server = server
        self.vehicles = vehicle_manager
        self.joystick = joystick or JoystickProcessor()
        
        # Mission executors per vehicle
        self._mission_executors: Dict[int, MissionExecutor] = {}
        
        # Pending mission upload
        self._mission_items: Dict[int, list] = {}  # system_id -> items
        self._mission_count: Dict[int, int] = {}   # system_id -> expected count
        
        # Register handlers
        self._register_handlers()
    
    def _register_handlers(self) -> None:
        """Register message handlers with server."""
        handlers = {
            'HEARTBEAT': self._handle_heartbeat,
            'MANUAL_CONTROL': self._handle_manual_control,
            'SET_MODE': self._handle_set_mode,
            'COMMAND_LONG': self._handle_command_long,
            'COMMAND_INT': self._handle_command_int,
            'MISSION_COUNT': self._handle_mission_count,
            'MISSION_ITEM_INT': self._handle_mission_item,
            'MISSION_REQUEST_LIST': self._handle_mission_request_list,
            'MISSION_REQUEST_INT': self._handle_mission_request_int,
            'MISSION_ACK': self._handle_mission_ack,
            'MISSION_SET_CURRENT': self._handle_mission_set_current,
            'PARAM_REQUEST_LIST': self._handle_param_request_list,
            'PARAM_REQUEST_READ': self._handle_param_request_read,
        }
        
        for msg_type, handler in handlers.items():
            self.server.register_handler(msg_type, handler)
        
        # Default handler for unknown messages
        self.server.set_default_handler(self._handle_unknown)
    
    async def _handle_heartbeat(self, msg: Any, addr: tuple) -> None:
        """Handle incoming heartbeat from GCS."""
        # Log connection if new
        logger.debug(f"GCS heartbeat from {addr}")
    
    async def _handle_manual_control(self, msg: Any, addr: tuple) -> None:
        """
        Handle joystick input via MANUAL_CONTROL.
        
        Fields:
        - x: Pitch/forward (-1000 to 1000)
        - y: Roll/lateral (-1000 to 1000)
        - z: Thrust (0 to 1000)
        - r: Yaw (-1000 to 1000)
        """
        vehicle = self.vehicles.get_vehicle(msg.target)
        if vehicle is None:
            vehicle = self.vehicles.get_active_vehicle()
        
        if vehicle is None or not vehicle.state.armed:
            return
        
        if vehicle.state.mode not in (VehicleMode.MANUAL, VehicleMode.HOLD):
            return
        
        # Normalize inputs (-1000..1000 to -1..1)
        input_x = msg.x / 1000.0  # Forward/backward
        input_y = msg.y / 1000.0  # Left/right
        input_yaw = msg.r / 1000.0  # Rotation
        
        # Process through joystick handler (deadzone, scaling)
        vx, vy, yaw_rate = self.joystick.process(input_x, input_y, input_yaw)
        
        # Send to vehicle
        cmd = VelocityCommand(vx=vx, vy=vy, yaw_rate=yaw_rate)
        await vehicle.send_velocity(cmd)
    
    async def _handle_set_mode(self, msg: Any, addr: tuple) -> None:
        """Handle SET_MODE command."""
        vehicle = self.vehicles.get_vehicle(msg.target_system)
        if vehicle is None:
            return
        
        # Map MAVLink mode to our modes
        base_mode = msg.base_mode
        custom_mode = msg.custom_mode
        
        # Check armed flag
        if base_mode & mavlink2.MAV_MODE_FLAG_SAFETY_ARMED:
            if not vehicle.state.armed:
                vehicle.arm()
        else:
            if vehicle.state.armed:
                vehicle.disarm()
        
        # Map custom mode
        mode_map = {
            0: VehicleMode.MANUAL,
            1: VehicleMode.HOLD,
            2: VehicleMode.MISSION,
            3: VehicleMode.RTL,
        }
        
        if custom_mode in mode_map:
            vehicle.set_mode(mode_map[custom_mode])
        
        logger.info(f"Mode set for vehicle {msg.target_system}: {vehicle.state.mode}")
    
    async def _handle_command_long(self, msg: Any, addr: tuple) -> None:
        """
        Handle COMMAND_LONG messages.
        
        Supports:
        - MAV_CMD_COMPONENT_ARM_DISARM (400)
        - MAV_CMD_DO_SET_MODE (176)
        - MAV_CMD_DO_MOUNT_CONTROL (205)
        - MAV_CMD_SET_CAMERA_ZOOM (531)
        - MAV_CMD_DO_SET_ROI (201)
        - MAV_CMD_NAV_RETURN_TO_LAUNCH (20)
        - MAV_CMD_DO_PAUSE_CONTINUE (193)
        - MAV_CMD_DO_TERMINATE (0, custom for E-Stop)
        """
        command = msg.command
        target_system = msg.target_system
        
        vehicle = self.vehicles.get_vehicle(target_system)
        if vehicle is None and target_system == 0:
            vehicle = self.vehicles.get_active_vehicle()
        
        result = mavlink2.MAV_RESULT_UNSUPPORTED
        
        if command == mavlink2.MAV_CMD_COMPONENT_ARM_DISARM:
            # param1: 1=arm, 0=disarm
            result = await self._cmd_arm_disarm(vehicle, msg.param1)
        
        elif command == mavlink2.MAV_CMD_DO_SET_MODE:
            result = await self._cmd_set_mode(vehicle, int(msg.param1), int(msg.param2))
        
        elif command == mavlink2.MAV_CMD_DO_MOUNT_CONTROL:
            result = await self._cmd_mount_control(vehicle, msg.param1, msg.param2, msg.param3)
        
        elif command == 531:  # MAV_CMD_SET_CAMERA_ZOOM
            result = await self._cmd_set_zoom(vehicle, msg.param1, msg.param2)
        
        elif command == mavlink2.MAV_CMD_DO_SET_ROI:
            result = await self._cmd_set_roi(vehicle, msg.param5, msg.param6, msg.param7)
        
        elif command == mavlink2.MAV_CMD_NAV_RETURN_TO_LAUNCH:
            result = await self._cmd_rtl(vehicle)
        
        elif command == mavlink2.MAV_CMD_DO_PAUSE_CONTINUE:
            result = await self._cmd_pause_continue(vehicle, msg.param1)
        
        elif command == 0 or msg.param7 == 21196:  # Custom E-Stop trigger
            result = await self._cmd_emergency_stop()
        
        elif command == mavlink2.MAV_CMD_MISSION_START:
            result = await self._cmd_mission_start(vehicle)
        
        # Send acknowledgment
        await self._send_command_ack(command, result, target_system)
    
    async def _handle_command_int(self, msg: Any, addr: tuple) -> None:
        """Handle COMMAND_INT (coordinate commands)."""
        # Similar to COMMAND_LONG but with integer coordinates
        # Delegate to COMMAND_LONG handler for now
        pass
    
    async def _cmd_arm_disarm(self, vehicle: Any, arm: float) -> int:
        """Process ARM/DISARM command."""
        if vehicle is None:
            return mavlink2.MAV_RESULT_FAILED
        
        if arm == 1:
            # ARM - capture RTS origin
            if vehicle.arm():
                # Initialize mission executor with origin
                origin = RTSOrigin.from_gps(
                    vehicle.state.latitude,
                    vehicle.state.longitude,
                    vehicle.state.altitude,
                    vehicle.state.yaw
                )
                
                if vehicle.system_id not in self._mission_executors:
                    self._mission_executors[vehicle.system_id] = MissionExecutor(vehicle)
                
                self._mission_executors[vehicle.system_id].set_origin(origin)
                
                logger.info(f"Vehicle {vehicle.system_id} armed, origin captured")
                return mavlink2.MAV_RESULT_ACCEPTED
            return mavlink2.MAV_RESULT_FAILED
        else:
            # DISARM
            if vehicle.disarm():
                logger.info(f"Vehicle {vehicle.system_id} disarmed")
                return mavlink2.MAV_RESULT_ACCEPTED
            return mavlink2.MAV_RESULT_FAILED
    
    async def _cmd_set_mode(self, vehicle: Any, base_mode: int, custom_mode: int) -> int:
        """Process mode change command."""
        if vehicle is None:
            return mavlink2.MAV_RESULT_FAILED
        
        mode_map = {
            0: VehicleMode.MANUAL,
            1: VehicleMode.HOLD,
            2: VehicleMode.MISSION,
            3: VehicleMode.RTL,
        }
        
        if custom_mode in mode_map:
            if vehicle.set_mode(mode_map[custom_mode]):
                return mavlink2.MAV_RESULT_ACCEPTED
        
        return mavlink2.MAV_RESULT_FAILED
    
    async def _cmd_mount_control(
        self,
        vehicle: Any,
        pitch: float,
        roll: float,
        yaw: float
    ) -> int:
        """
        Process gimbal mount control.
        
        Maps to Skydroid channels 6 (pan) and 7 (tilt).
        """
        if vehicle is None:
            return mavlink2.MAV_RESULT_FAILED
        
        # Check if vehicle supports gimbal (Skydroid cart)
        if not hasattr(vehicle, 'set_gimbal'):
            return mavlink2.MAV_RESULT_UNSUPPORTED
        
        # Convert degrees to normalized (-1 to 1)
        # Assuming gimbal range of +/- 90 degrees
        pan_normalized = yaw / 90.0
        tilt_normalized = pitch / 90.0
        
        pan_normalized = max(-1.0, min(1.0, pan_normalized))
        tilt_normalized = max(-1.0, min(1.0, tilt_normalized))
        
        if await vehicle.set_gimbal(pan_normalized, tilt_normalized):
            return mavlink2.MAV_RESULT_ACCEPTED
        
        return mavlink2.MAV_RESULT_FAILED
    
    async def _cmd_set_zoom(self, vehicle: Any, zoom_type: float, zoom_value: float) -> int:
        """Process camera zoom command."""
        if vehicle is None or not hasattr(vehicle, 'set_zoom'):
            return mavlink2.MAV_RESULT_UNSUPPORTED
        
        # Normalize zoom value (0-100 to 0-1)
        zoom_normalized = zoom_value / 100.0
        
        if await vehicle.set_zoom(zoom_normalized):
            return mavlink2.MAV_RESULT_ACCEPTED
        
        return mavlink2.MAV_RESULT_FAILED
    
    async def _cmd_set_roi(self, vehicle: Any, lat: float, lon: float, alt: float) -> int:
        """
        Process Region of Interest command.
        
        Points gimbal at specified location.
        """
        if vehicle is None or not hasattr(vehicle, 'point_at_target'):
            return mavlink2.MAV_RESULT_UNSUPPORTED
        
        # Convert GPS to local coordinates
        executor = self._mission_executors.get(vehicle.system_id)
        if executor and executor.transform.origin:
            x, y, _ = executor.transform.gps_to_local(lat, lon, alt)
            
            if await vehicle.point_at_target(x, y):
                return mavlink2.MAV_RESULT_ACCEPTED
        
        return mavlink2.MAV_RESULT_FAILED
    
    async def _cmd_rtl(self, vehicle: Any) -> int:
        """Process Return to Launch command."""
        if vehicle is None:
            return mavlink2.MAV_RESULT_FAILED
        
        vehicle.set_mode(VehicleMode.RTL)
        
        # Set target to origin
        executor = self._mission_executors.get(vehicle.system_id)
        if executor:
            executor.controller.set_target(0, 0)  # Origin
        
        return mavlink2.MAV_RESULT_ACCEPTED
    
    async def _cmd_pause_continue(self, vehicle: Any, param: float) -> int:
        """Process pause/continue command."""
        executor = self._mission_executors.get(vehicle.system_id) if vehicle else None
        
        if executor is None:
            return mavlink2.MAV_RESULT_FAILED
        
        if param == 0:
            await executor.pause()
        else:
            await executor.resume()
        
        return mavlink2.MAV_RESULT_ACCEPTED
    
    async def _cmd_emergency_stop(self) -> int:
        """Process emergency stop - stops ALL vehicles."""
        logger.warning("EMERGENCY STOP COMMANDED")
        await self.vehicles.emergency_stop()
        return mavlink2.MAV_RESULT_ACCEPTED
    
    async def _cmd_mission_start(self, vehicle: Any) -> int:
        """Start mission execution."""
        if vehicle is None:
            return mavlink2.MAV_RESULT_FAILED
        
        executor = self._mission_executors.get(vehicle.system_id)
        if executor and executor.mission:
            if await executor.start():
                return mavlink2.MAV_RESULT_ACCEPTED
        
        return mavlink2.MAV_RESULT_FAILED
    
    async def _handle_mission_count(self, msg: Any, addr: tuple) -> None:
        """Handle MISSION_COUNT - start of mission upload."""
        system_id = msg.target_system or self.server.system_id
        count = msg.count
        
        logger.info(f"Mission upload started: {count} items for system {system_id}")
        
        self._mission_items[system_id] = []
        self._mission_count[system_id] = count
        
        # Request first item
        await self._request_mission_item(system_id, 0)
    
    async def _handle_mission_item(self, msg: Any, addr: tuple) -> None:
        """Handle MISSION_ITEM_INT."""
        system_id = msg.target_system or self.server.system_id
        seq = msg.seq
        
        # Store item
        if system_id not in self._mission_items:
            self._mission_items[system_id] = []
        
        item = {
            'seq': seq,
            'frame': msg.frame,
            'command': msg.command,
            'current': msg.current,
            'autocontinue': msg.autocontinue,
            'param1': msg.param1,
            'param2': msg.param2,
            'param3': msg.param3,
            'param4': msg.param4,
            'x': msg.x,
            'y': msg.y,
            'z': msg.z,
        }
        
        self._mission_items[system_id].append(item)
        
        # Request next item or finalize
        expected = self._mission_count.get(system_id, 0)
        received = len(self._mission_items[system_id])
        
        if received < expected:
            await self._request_mission_item(system_id, received)
        else:
            await self._finalize_mission_upload(system_id)
    
    async def _request_mission_item(self, system_id: int, seq: int) -> None:
        """Request a mission item from GCS."""
        if self.server.mav:
            msg = self.server.mav.mission_request_int_encode(
                target_system=255,  # GCS
                target_component=0,
                seq=seq,
                mission_type=0,  # MAV_MISSION_TYPE_MISSION
            )
            await self.server.send_message(msg)
    
    async def _finalize_mission_upload(self, system_id: int) -> None:
        """Finalize mission upload and send ACK."""
        items = self._mission_items.get(system_id, [])
        
        vehicle = self.vehicles.get_vehicle(system_id)
        if vehicle is None:
            vehicle = self.vehicles.get_active_vehicle()
        
        if vehicle:
            # Get or create executor
            if vehicle.system_id not in self._mission_executors:
                self._mission_executors[vehicle.system_id] = MissionExecutor(vehicle)
            
            executor = self._mission_executors[vehicle.system_id]
            
            if executor.load_mission_from_mavlink(items):
                logger.info(f"Mission loaded: {len(items)} waypoints")
                result = mavlink2.MAV_MISSION_ACCEPTED
            else:
                logger.error("Failed to load mission")
                result = mavlink2.MAV_MISSION_ERROR
        else:
            result = mavlink2.MAV_MISSION_ERROR
        
        # Send ACK
        if self.server.mav:
            msg = self.server.mav.mission_ack_encode(
                target_system=255,
                target_component=0,
                type=result,
                mission_type=0,
            )
            await self.server.send_message(msg)
        
        # Clear pending data
        self._mission_items.pop(system_id, None)
        self._mission_count.pop(system_id, None)
    
    async def _handle_mission_request_list(self, msg: Any, addr: tuple) -> None:
        """Handle request for mission list."""
        # Send count of current mission
        system_id = msg.target_system or self.server.system_id
        vehicle = self.vehicles.get_vehicle(system_id)
        executor = self._mission_executors.get(vehicle.system_id) if vehicle else None
        
        count = 0
        if executor and executor.mission:
            count = len(executor.mission.waypoints)
        
        if self.server.mav:
            msg = self.server.mav.mission_count_encode(
                target_system=255,
                target_component=0,
                count=count,
                mission_type=0,
            )
            await self.server.send_message(msg)
    
    async def _handle_mission_request_int(self, msg: Any, addr: tuple) -> None:
        """Handle request for specific mission item."""
        # Not implemented - would send stored mission back
        pass
    
    async def _handle_mission_ack(self, msg: Any, addr: tuple) -> None:
        """Handle mission acknowledgment."""
        logger.debug(f"Mission ACK received: {msg.type}")
    
    async def _handle_mission_set_current(self, msg: Any, addr: tuple) -> None:
        """Handle request to set current waypoint."""
        # Jump to specific waypoint
        system_id = msg.target_system
        seq = msg.seq
        
        executor = self._mission_executors.get(system_id)
        if executor and executor.mission:
            if 0 <= seq < len(executor.mission.waypoints):
                executor.mission.current_index = seq
                wp = executor.mission.waypoints[seq]
                executor.controller.set_target(wp.x, wp.y)
                logger.info(f"Mission current set to waypoint {seq}")
    
    async def _handle_param_request_list(self, msg: Any, addr: tuple) -> None:
        """Handle parameter list request."""
        # Send minimal parameter set
        # This is needed for QGC to consider the vehicle valid
        pass
    
    async def _handle_param_request_read(self, msg: Any, addr: tuple) -> None:
        """Handle single parameter read request."""
        pass
    
    async def _handle_unknown(self, msg: Any, addr: tuple) -> None:
        """Handle unknown message types."""
        logger.debug(f"Unknown message type: {msg.get_type()}")
    
    async def _send_command_ack(self, command: int, result: int, target: int) -> None:
        """Send command acknowledgment."""
        if self.server.mav:
            msg = self.server.mav.command_ack_encode(
                command=command,
                result=result,
                progress=0,
                result_param2=0,
                target_system=255,
                target_component=0,
            )
            await self.server.send_message(msg)
