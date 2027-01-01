# Winch status
#
# Status reported by an external winch over MAVLink (WINCH_STATUS).
# The topic stops updating when the winch goes silent.

uint64 timestamp # [us] Time since system start, when the message was received
uint64 time_unit_usec # [us] Time reported by the winch. Jumps back if the winch restarts

float32 line_length # [m] [@invalid NaN] Length of line released
float32 speed # [m/s] [@invalid NaN] Line speed. Positive when released, negative when retracted
float32 tension # [kg] [@invalid NaN] Tension on the line
float32 voltage # [V] [@invalid NaN] Voltage of the supply of the winch
float32 current # [A] [@invalid NaN] Current draw of the winch
int16 temperature # [degC] [@invalid INT16_MAX] Temperature of the motor

uint32 status # [@enum STATUS_FLAG] Status flags (bitmask, same values as MAV_WINCH_STATUS_FLAG)
uint32 STATUS_FLAG_HEALTHY = 1 # Winch is healthy
uint32 STATUS_FLAG_FULLY_RETRACTED = 2 # Winch line is fully retracted
uint32 STATUS_FLAG_MOVING = 4 # Winch motor is moving
uint32 STATUS_FLAG_CLUTCH_ENGAGED = 8 # Winch clutch is engaged, allowing the motor to move freely
uint32 STATUS_FLAG_LOCKED = 16 # Winch is locked by its locking mechanism
uint32 STATUS_FLAG_DROPPING = 32 # Winch is gravity dropping the payload
uint32 STATUS_FLAG_ARRESTING = 64 # Winch is arresting the payload descent
uint32 STATUS_FLAG_GROUND_SENSE = 128 # Winch is using torque measurements to sense the ground
uint32 STATUS_FLAG_RETRACTING = 256 # Winch is returning to the fully retracted position
uint32 STATUS_FLAG_REDELIVER = 512 # Winch is redelivering the payload
uint32 STATUS_FLAG_ABANDON_LINE = 1024 # Winch is abandoning the line and possibly the payload
uint32 STATUS_FLAG_LOCKING = 2048 # Winch is engaging the locking mechanism
uint32 STATUS_FLAG_LOAD_LINE = 4096 # Winch is spooling on line
uint32 STATUS_FLAG_LOAD_PAYLOAD = 8192 # Winch is loading a payload
