#ifndef __LINKAGE_H
#define __LINKAGE_H

#include <stdint.h>
#include <stdbool.h>
#include "Relay/relay.h"

#ifdef __cplusplus
extern "C" {
#endif

bool Linkage_Start(uint8_t relay_ch, uint8_t first_idx, uint8_t count,
                   const float dist_mm[]);

void Linkage_Tick(uint32_t now_ms);

bool Linkage_IsBusy(void);

void Linkage_Abort(void);

#ifdef __cplusplus
}
#endif

#endif
