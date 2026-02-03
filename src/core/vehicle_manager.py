"""
Vehicle Manager - Multi-vehicle orchestration and control.

Manages the fleet of virtual vehicles and coordinates operations.
"""

import asyncio
import logging
from typing import Dict, List, Optional, Callable
from dataclasses import dataclass

from .virtual_vehicle import VirtualVehicle, VehicleState, VehicleMode, VelocityCommand


logger = logging.getLogger(__name__)


@dataclass
class FleetStatus:
    """Status of the entire fleet."""
    total_vehicles: int = 0
    connected_vehicles: int = 0
    armed_vehicles: int = 0
    active_vehicle_id: Optional[int] = None


class VehicleManager:
    """
    Manages multiple virtual vehicles.
    
    Provides:
    - Vehicle registration and lifecycle
    - Focus vehicle selection
    - Global operations (E-Stop)
    - Fleet-wide status monitoring
    """
    
    def __init__(self):
        """Initialize vehicle manager."""
        self._vehicles: Dict[int, VirtualVehicle] = {}
        self._active_vehicle_id: Optional[int] = None
        self._lock = asyncio.Lock()
        
        # Callbacks for state changes
        self._on_vehicle_connected: List[Callable[[int], None]] = []
        self._on_vehicle_disconnected: List[Callable[[int], None]] = []
        self._on_active_changed: List[Callable[[Optional[int]], None]] = []
    
    def register_vehicle(self, vehicle: VirtualVehicle) -> None:
        """
        Register a vehicle with the manager.
        
        Args:
            vehicle: Virtual vehicle instance
        """
        self._vehicles[vehicle.system_id] = vehicle
        logger.info(f"Registered vehicle: {vehicle}")
        
        # Set as active if first vehicle
        if self._active_vehicle_id is None:
            self._active_vehicle_id = vehicle.system_id
    
    def unregister_vehicle(self, system_id: int) -> Optional[VirtualVehicle]:
        """
        Remove a vehicle from the manager.
        
        Args:
            system_id: Vehicle system ID
            
        Returns:
            Removed vehicle, or None if not found
        """
        vehicle = self._vehicles.pop(system_id, None)
        if vehicle:
            logger.info(f"Unregistered vehicle: {vehicle}")
            
            # Update active vehicle if needed
            if self._active_vehicle_id == system_id:
                self._active_vehicle_id = next(iter(self._vehicles.keys()), None)
        
        return vehicle
    
    def get_vehicle(self, system_id: int) -> Optional[VirtualVehicle]:
        """Get vehicle by system ID."""
        return self._vehicles.get(system_id)
    
    def get_all_vehicles(self) -> List[VirtualVehicle]:
        """Get list of all registered vehicles."""
        return list(self._vehicles.values())
    
    def get_active_vehicle(self) -> Optional[VirtualVehicle]:
        """Get the currently focused/active vehicle."""
        if self._active_vehicle_id is not None:
            return self._vehicles.get(self._active_vehicle_id)
        return None
    
    def set_active_vehicle(self, system_id: int) -> bool:
        """
        Set the active/focused vehicle.
        
        Args:
            system_id: Vehicle to make active
            
        Returns:
            True if vehicle exists and was made active
        """
        if system_id in self._vehicles:
            old_id = self._active_vehicle_id
            self._active_vehicle_id = system_id
            
            if old_id != system_id:
                logger.info(f"Active vehicle changed: {old_id} -> {system_id}")
                for callback in self._on_active_changed:
                    try:
                        callback(system_id)
                    except Exception as e:
                        logger.error(f"Callback error: {e}")
            
            return True
        return False
    
    async def connect_all(self) -> Dict[int, bool]:
        """
        Connect to all registered vehicles.
        
        Returns:
            Dict mapping system_id to connection success
        """
        results = {}
        tasks = []
        
        for system_id, vehicle in self._vehicles.items():
            tasks.append(self._connect_vehicle(system_id, vehicle))
        
        if tasks:
            task_results = await asyncio.gather(*tasks, return_exceptions=True)
            for (system_id, _), result in zip(self._vehicles.items(), task_results):
                if isinstance(result, Exception):
                    logger.error(f"Connection error for {system_id}: {result}")
                    results[system_id] = False
                else:
                    results[system_id] = result
        
        return results
    
    async def _connect_vehicle(self, system_id: int, vehicle: VirtualVehicle) -> bool:
        """Connect to a single vehicle."""
        try:
            success = await vehicle.connect()
            if success:
                for callback in self._on_vehicle_connected:
                    callback(system_id)
            return success
        except Exception as e:
            logger.error(f"Failed to connect vehicle {system_id}: {e}")
            return False
    
    async def disconnect_all(self) -> None:
        """Disconnect from all vehicles."""
        tasks = [v.disconnect() for v in self._vehicles.values()]
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)
    
    async def emergency_stop(self) -> Dict[int, bool]:
        """
        Send emergency stop to ALL vehicles simultaneously.
        
        This bypasses the normal command queue for fastest response.
        
        Returns:
            Dict mapping system_id to stop success
        """
        logger.warning("EMERGENCY STOP - Broadcasting to all vehicles")
        
        results = {}
        tasks = []
        
        for system_id, vehicle in self._vehicles.items():
            tasks.append(self._stop_vehicle(system_id, vehicle))
        
        if tasks:
            task_results = await asyncio.gather(*tasks, return_exceptions=True)
            for (system_id, _), result in zip(self._vehicles.items(), task_results):
                if isinstance(result, Exception):
                    logger.error(f"E-Stop error for {system_id}: {result}")
                    results[system_id] = False
                else:
                    results[system_id] = result
        
        return results
    
    async def _stop_vehicle(self, system_id: int, vehicle: VirtualVehicle) -> bool:
        """Send stop command to a single vehicle."""
        try:
            # Set mode to emergency
            vehicle.set_mode(VehicleMode.EMERGENCY)
            # Send stop command
            return await vehicle.send_stop()
        except Exception as e:
            logger.error(f"Failed to stop vehicle {system_id}: {e}")
            return False
    
    async def send_velocity_to_active(self, cmd: VelocityCommand) -> bool:
        """
        Send velocity command to the active vehicle.
        
        Args:
            cmd: Velocity command
            
        Returns:
            True if command sent successfully
        """
        vehicle = self.get_active_vehicle()
        if vehicle is None:
            logger.warning("No active vehicle to send velocity command")
            return False
        
        if not vehicle.state.armed:
            logger.warning(f"Vehicle {vehicle.system_id} not armed, ignoring velocity command")
            return False
        
        if vehicle.state.mode == VehicleMode.EMERGENCY:
            logger.warning(f"Vehicle {vehicle.system_id} in emergency mode, ignoring command")
            return False
        
        return await vehicle.send_velocity(cmd)
    
    async def send_velocity_to(self, system_id: int, cmd: VelocityCommand) -> bool:
        """
        Send velocity command to a specific vehicle.
        
        Args:
            system_id: Target vehicle
            cmd: Velocity command
            
        Returns:
            True if command sent successfully
        """
        vehicle = self.get_vehicle(system_id)
        if vehicle is None:
            logger.warning(f"Vehicle {system_id} not found")
            return False
        
        if not vehicle.state.armed:
            logger.warning(f"Vehicle {system_id} not armed")
            return False
        
        return await vehicle.send_velocity(cmd)
    
    def get_fleet_status(self) -> FleetStatus:
        """Get overall fleet status."""
        status = FleetStatus(
            total_vehicles=len(self._vehicles),
            active_vehicle_id=self._active_vehicle_id
        )
        
        for vehicle in self._vehicles.values():
            if vehicle.connected:
                status.connected_vehicles += 1
            if vehicle.state.armed:
                status.armed_vehicles += 1
        
        return status
    
    def get_all_states(self) -> Dict[int, VehicleState]:
        """Get current state of all vehicles."""
        return {
            system_id: vehicle.get_state()
            for system_id, vehicle in self._vehicles.items()
        }
    
    # Event registration
    def on_vehicle_connected(self, callback: Callable[[int], None]) -> None:
        """Register callback for vehicle connection events."""
        self._on_vehicle_connected.append(callback)
    
    def on_vehicle_disconnected(self, callback: Callable[[int], None]) -> None:
        """Register callback for vehicle disconnection events."""
        self._on_vehicle_disconnected.append(callback)
    
    def on_active_changed(self, callback: Callable[[Optional[int]], None]) -> None:
        """Register callback for active vehicle change events."""
        self._on_active_changed.append(callback)
