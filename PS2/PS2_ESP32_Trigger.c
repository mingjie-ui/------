#include "PS2_ESP32_Trigger.h"

#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_gpio_ex.h"

#define PS2_CLK_PIN GPIO_PIN_11
#define PS2_ATT_PIN GPIO_PIN_12
#define PS2_CMD_PIN GPIO_PIN_13
#define PS2_DAT_PIN GPIO_PIN_14

#define PS2_R1_BYTE 4U
#define PS2_R1_MASK 0x08U
#define PS2_CLOCK_DELAY_US 10U

static uint32_t s_cycles_per_us;
static bool s_r1_was_pressed;

static void delay_us(uint32_t us)
{
    const uint32_t cycles = s_cycles_per_us * us;
    const uint32_t start = DWT->CYCCNT;

    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
    }
}

static uint8_t ps2_transfer(uint8_t value)
{
    uint8_t received = 0U;

    for (uint8_t bit = 0U; bit < 8U; ++bit) {
        HAL_GPIO_WritePin(GPIOA, PS2_CMD_PIN,
                          (value & (1U << bit)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, PS2_CLK_PIN, GPIO_PIN_SET);
        delay_us(PS2_CLOCK_DELAY_US);
        HAL_GPIO_WritePin(GPIOA, PS2_CLK_PIN, GPIO_PIN_RESET);
        delay_us(PS2_CLOCK_DELAY_US);
        HAL_GPIO_WritePin(GPIOA, PS2_CLK_PIN, GPIO_PIN_SET);

        if (HAL_GPIO_ReadPin(GPIOA, PS2_DAT_PIN) == GPIO_PIN_SET) {
            received |= (uint8_t)(1U << bit);
        }
    }

    return received;
}

static void ps2_read_packet(uint8_t packet[9])
{
    HAL_GPIO_WritePin(GPIOA, PS2_ATT_PIN, GPIO_PIN_RESET);
    packet[0] = ps2_transfer(0x01U);
    packet[1] = ps2_transfer(0x42U);

    for (uint8_t i = 2U; i < 9U; ++i) {
        packet[i] = ps2_transfer(0x00U);
    }

    HAL_GPIO_WritePin(GPIOA, PS2_ATT_PIN, GPIO_PIN_SET);
}

static bool ps2_packet_is_valid(const uint8_t packet[9])
{
    const bool known_mode = packet[1] == 0x41U ||
                            packet[1] == 0x73U ||
                            packet[1] == 0x79U;

    return known_mode && packet[2] == 0x5AU;
}

bool PS2_ESP32_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    s_cycles_per_us = HAL_RCC_GetHCLKFreq() / 1000000U;
    if (s_cycles_per_us == 0U) {
        return false;
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
        return false;
    }

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /* PA13/PA14 are SWD pins; this matches the supplied PS2 example wiring. */
    __HAL_AFIO_REMAP_SWJ_DISABLE();

    HAL_GPIO_WritePin(GPIOA, PS2_CLK_PIN | PS2_ATT_PIN | PS2_CMD_PIN, GPIO_PIN_SET);

    gpio.Pin = PS2_CLK_PIN | PS2_ATT_PIN | PS2_CMD_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = PS2_DAT_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOA, &gpio);

    s_r1_was_pressed = false;
    return true;
}

bool PS2_ESP32_PollR1(void)
{
    uint8_t packet[9];
    bool r1_is_pressed;

    ps2_read_packet(packet);
    if (!ps2_packet_is_valid(packet)) {
        return false;
    }

    r1_is_pressed = (packet[PS2_R1_BYTE] & PS2_R1_MASK) == 0U;
    if (r1_is_pressed && !s_r1_was_pressed) {
        s_r1_was_pressed = true;
        return true;
    }

    s_r1_was_pressed = r1_is_pressed;
    return false;
}
