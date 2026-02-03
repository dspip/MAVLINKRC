"""
Emergency Stop System

Global emergency stop that broadcasts zero velocity to all vehicles.
"""

import asyncio
import logging
from typing import Callable, List

from ..core.vehicle_manager import VehicleManager


logger = logging.getLogger(__name__)


class EmergencyStop:
    """
    Global emergency stop controller.
    
    Features:
    - Broadcasts stop to all vehicles simultaneously
    - Bypasses normal command queues for fastest response
    - Maintains stopped state until explicitly cleared
    """
    
    def __init__(self, vehicle_manager: VehicleManager):
        """
        Initialize emergency stop system.
        
        Args:
            vehicle_manager: Vehicle manager instance
        """
        self.vehicles = vehicle_manager
        self._active = False
        self._callbacks: List[Callable[[bool], None]] = []
    
    @property
    def active(self) -> bool:
        """Check if E-Stop is currently active."""
        return self._active
    
    async def activate(self) -> bool:
        """
        Activate emergency stop - stop all vehicles.
        
        Returns:
            True if all vehicles stopped successfully
        """
        logger.warning("!!! EMERGENCY STOP ACTIVATED !!!")
        
        self._active = True
        
        # Stop all vehicles
        results = await self.vehicles.emergency_stop()
        
        # Notify callbacks
        for callback in self._callbacks:
            try:
                callback(True)
            except Exception as e:
                logger.error(f"E-Stop callback error: {e}")
        
        # Check results
        all_stopped = all(results.values()) if results else False
        
        if not all_stopped:
            logger.error("Some vehicles failed to stop!")
            for system_id, success in results.items():
                if not success:
                    logger.error(f"  Vehicle {system_id}: FAILED TO STOP")
        
        return all_stopped
    
    async def deactivate(self) -> None:
        """
        Deactivate emergency stop.
        
        Vehicles will remain in HOLD mode until explicitly commanded.
        """
        if not self._active:
            return
        
        logger.info("Emergency stop deactivated")
        self._active = False
        
        # Notify callbacks
        for callback in self._callbacks:
            try:
                callback(False)
            except Exception as e:
                logger.error(f"E-Stop callback error: {e}")
    
    def on_estop_changed(self, callback: Callable[[bool], None]) -> None:
        """
        Register callback for E-Stop state changes.
        
        Args:
            callback: Function called with (active: bool)
        """
        self._callbacks.append(callback)
    
    async def pulse(self) -> None:
        """
        Send a single stop pulse to all vehicles.
        
        Does not change E-Stop state, just sends stop commands.
        """
        await self.vehicles.emergency_stop()


class EmergencyStopButton:
    """
    Simulates hardware E-Stop button behavior.
    
    - Press to activate (latch)
    - Must explicitly release to deactivate
    """
    
    def __init__(self, estop: EmergencyStop):
        """
        Initialize E-Stop button.
        
        Args:
            estop: Emergency stop controller
        """
        self.estop = estop
        self._pressed = False
    
    async def press(self) -> None:
        """Press the E-Stop button."""
        if not self._pressed:
            self._pressed = True
            await self.estop.activate()
    
    async def release(self) -> None:
        """
        Release the E-Stop button.
        
        In a real system, this might require a key or deliberate action.
        """
        if self._pressed:
            self._pressed = False
            await self.estop.deactivate()
    
    @property
    def pressed(self) -> bool:
        """Check if button is pressed."""
        return self._pressed
