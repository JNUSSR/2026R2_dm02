#ifndef SSR_COMMUNICATION_CONFIG_H
#define SSR_COMMUNICATION_CONFIG_H

// CMake must select exactly one owner of UART7.
#if (defined(ROBOT_COMM_PROTOCOL_IBUS) + defined(ROBOT_COMM_PROTOCOL_MAVLINK)) != 1
#error "Select exactly one ROBOT_COMM_PROTOCOL using CMake: IBUS or MAVLINK"
#endif

// The current iBUS firmware is dedicated to the chassis on CAN2. MAVLink keeps
// the legacy whole-robot configuration for explicit rollback only.
#if defined(ROBOT_COMM_PROTOCOL_IBUS)
#define ROBOT_CHASSIS_ONLY 1
#else
#define ROBOT_CHASSIS_ONLY 0
#endif

#endif
