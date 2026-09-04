from dataclasses import dataclass
from enum import Enum, auto

from CAN_Dictionary import MotorErrorType, MotorState

@dataclass
class Motor:
    current_position: float
    current_velocity: float
    current_torque: float
    min_pos: float
    max_pos: float
    motor_status: MotorState
    last_error: MotorErrorType

class MotorData():
    def __init__(self, num_motors: int):
        self.data = [Motor(0,0,0,0,0,MotorState.STATE_IDLE, MotorErrorType.ERROR_GENERAL) for i in range(num_motors + 1)]

    def get_position(self, id:int) -> float:
        return self.data[id].current_position

    def get_velocity(self, id:int) -> float:
        return self.data[id].current_velocity
    
    def get_torque(self, id:int) -> float:
        return self.data[id].current_torque
    
    def get_min_pos(self, id:int) -> float:
        return self.data[id].min_pos
    
    def get_max_pos(self, id:int) -> float:
        return self.data[id].max_pos
    
    def get_status(self, id:int) -> MotorState:
        return self.data[id].motor_status
    
    def get_error(self, id:int) -> MotorErrorType:
        return self.data[id].last_error