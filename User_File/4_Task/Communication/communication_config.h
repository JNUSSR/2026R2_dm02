#ifndef SSR_COMMUNICATION_CONFIG_H
#define SSR_COMMUNICATION_CONFIG_H

// CMake must select exactly one owner of UART7.
#if (defined(ROBOT_COMM_PROTOCOL_IBUS) + defined(ROBOT_COMM_PROTOCOL_MAVLINK)) != 1
#error "Select exactly one ROBOT_COMM_PROTOCOL using CMake: IBUS or MAVLINK"
#endif

#endif
