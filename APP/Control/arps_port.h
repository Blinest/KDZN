#ifndef APP_CONTROL_ARPS_PORT_H
#define APP_CONTROL_ARPS_PORT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool ARPS_Start(uint8_t first_idx, float gain);

void ARPS_StopAll(void);

bool ARPS_IsActive(uint8_t first_idx);

void control_arps_tick(void);

void control_arps_service(void);

#ifdef __cplusplus
}
#endif

#endif
