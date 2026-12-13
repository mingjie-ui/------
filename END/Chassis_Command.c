#include "Chassis_Command.h"

#include "chassis.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define END_UART_POLL_TIMEOUT_MS 1U
#define END_COMMAND_TIMEOUT_MS 300U
#define END_MOTION_DUTY_PERCENT 40U

typedef enum
{
  END_MOTION_STOP = 0,
  END_MOTION_LEFT,
  END_MOTION_RIGHT,
  END_MOTION_FORWARD
} END_Motion;

static UART_HandleTypeDef *s_uart;
static END_Motion s_motion;
static uint32_t s_last_command_ms;
static char s_line_command;
static bool s_line_has_command;
static bool s_line_invalid;

static void END_ResetLine(void)
{
  s_line_command = '\0';
  s_line_has_command = false;
  s_line_invalid = false;
}

static void END_Stop(uint32_t now)
{
  s_motion = END_MOTION_STOP;
  Chassis_Stop(now);
}

static void END_ExecuteLine(uint32_t now)
{
  if (!s_line_has_command)
  {
    return;
  }

  if (s_line_invalid)
  {
    END_Stop(now);
    return;
  }

  switch (s_line_command)
  {
    case 'L':
      s_motion = END_MOTION_LEFT;
      s_last_command_ms = now;
      break;
    case 'R':
      s_motion = END_MOTION_RIGHT;
      s_last_command_ms = now;
      break;
    case 'F':
      s_motion = END_MOTION_FORWARD;
      s_last_command_ms = now;
      break;
    default:
      END_Stop(now);
      break;
  }
}

static void END_ProcessByte(uint8_t byte, uint32_t now)
{
  if (byte == (uint8_t)'\r')
  {
    return;
  }

  if (byte == (uint8_t)'\n')
  {
    END_ExecuteLine(now);
    END_ResetLine();
    return;
  }

  if (!s_line_has_command && !s_line_invalid)
  {
    s_line_command = (char)byte;
    s_line_has_command = true;
  }
  else
  {
    s_line_invalid = true;
  }
}

static void END_UpdateChassis(uint32_t now)
{
  if ((s_motion != END_MOTION_STOP) &&
      ((uint32_t)(now - s_last_command_ms) >= END_COMMAND_TIMEOUT_MS))
  {
    s_motion = END_MOTION_STOP;
  }

  switch (s_motion)
  {
    case END_MOTION_LEFT:
      /* Chassis_Drive uses positive right_turn for clockwise rotation. */
      Chassis_Drive(0, 0, -CHASSIS_AXIS_MAX, END_MOTION_DUTY_PERCENT, now);
      break;
    case END_MOTION_RIGHT:
      Chassis_Drive(0, 0, CHASSIS_AXIS_MAX, END_MOTION_DUTY_PERCENT, now);
      break;
    case END_MOTION_FORWARD:
      Chassis_Drive(CHASSIS_AXIS_MAX, 0, 0, END_MOTION_DUTY_PERCENT, now);
      break;
    case END_MOTION_STOP:
    default:
      Chassis_Stop(now);
      break;
  }
}

HAL_StatusTypeDef END_ChassisCommand_Init(UART_HandleTypeDef *uart)
{
  if ((uart == NULL) || (uart->Instance != USART2))
  {
    return HAL_ERROR;
  }

  s_uart = uart;
  s_motion = END_MOTION_STOP;
  s_last_command_ms = HAL_GetTick();
  END_ResetLine();
  Chassis_Stop(s_last_command_ms);

  return HAL_OK;
}

HAL_StatusTypeDef END_ChassisCommand_Poll(void)
{
  uint8_t byte;
  uint32_t now;
  HAL_StatusTypeDef status;

  if (s_uart == NULL)
  {
    return HAL_ERROR;
  }

  status = HAL_UART_Receive(s_uart, &byte, 1U, END_UART_POLL_TIMEOUT_MS);
  now = HAL_GetTick();

  if (status == HAL_OK)
  {
    END_ProcessByte(byte, now);
  }
  else if (status != HAL_TIMEOUT)
  {
    END_Stop(now);
    return status;
  }

  END_UpdateChassis(now);
  return status;
}
