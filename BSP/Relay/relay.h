#ifndef __RELAY_H
#define __RELAY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RELAY_1 = 0,
    RELAY_2 = 1,
    RELAY_NUM
} RelayChannel_t;

void Relay_Init(void);

bool Relay_Set(RelayChannel_t ch, bool on);

bool Relay_Get(RelayChannel_t ch);

void Relay_SetBoth(bool on1, bool on2);

void Relay_AllOff(void);

#ifdef __cplusplus
}
#endif

#endif
