#include "relay.h"
#include "main.h"

#define RELAY_ACTIVE_LEVEL   1

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} RelayPin_t;

static const RelayPin_t s_relay_pin[RELAY_NUM] = {
    { GPIOE, GPIO_PIN_4 },
    { GPIOE, GPIO_PIN_5 },
};

static bool s_relay_state[RELAY_NUM];

static bool _ch_valid(RelayChannel_t ch)
{
    return (ch >= RELAY_1) && (ch < RELAY_NUM);
}

static GPIO_PinState _level_from_state(bool on)
{
#if RELAY_ACTIVE_LEVEL
    return on ? GPIO_PIN_SET : GPIO_PIN_RESET;
#else
    return on ? GPIO_PIN_RESET : GPIO_PIN_SET;
#endif
}

void Relay_Init(void)
{
    GPIO_InitTypeDef init = {0};

    __HAL_RCC_GPIOE_CLK_ENABLE();

    for (uint8_t i = 0; i < RELAY_NUM; i++) {
        HAL_GPIO_WritePin(s_relay_pin[i].port, s_relay_pin[i].pin,
                          _level_from_state(false));
        s_relay_state[i] = false;
    }

    init.Mode  = GPIO_MODE_OUTPUT_PP;
    init.Pull  = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;

    for (uint8_t i = 0; i < RELAY_NUM; i++) {
        init.Pin = s_relay_pin[i].pin;
        HAL_GPIO_Init(s_relay_pin[i].port, &init);
    }
}

bool Relay_Set(RelayChannel_t ch, bool on)
{
    if (!_ch_valid(ch)) return false;

    HAL_GPIO_WritePin(s_relay_pin[ch].port, s_relay_pin[ch].pin,
                      _level_from_state(on));
    s_relay_state[ch] = on;
    return true;
}

bool Relay_Get(RelayChannel_t ch)
{
    if (!_ch_valid(ch)) return false;
    return s_relay_state[ch];
}

void Relay_SetBoth(bool on1, bool on2)
{
    (void)Relay_Set(RELAY_1, on1);
    (void)Relay_Set(RELAY_2, on2);
}

void Relay_AllOff(void)
{
    Relay_SetBoth(false, false);
}
