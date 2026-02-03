"""Core module - Virtual vehicle abstraction and management."""

from .virtual_vehicle import VirtualVehicle, VehicleState, VehicleMode
from .vehicle_manager import VehicleManager
from .config import Config

__all__ = [
    "VirtualVehicle",
    "VehicleState", 
    "VehicleMode",
    "VehicleManager",
    "Config",
]
