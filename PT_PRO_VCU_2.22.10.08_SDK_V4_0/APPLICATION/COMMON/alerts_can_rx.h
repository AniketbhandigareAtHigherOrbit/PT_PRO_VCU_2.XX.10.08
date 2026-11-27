#ifndef ALERTS_CAN_RX_H
#define ALERTS_CAN_RX_H

#include "app_typedef.h"

/* 0x7AF payload: one active-high alert per byte, byte 0 through byte 7. */
#define ALERT_CAN_ID                 (0x7AFU)
#define ALERT_CONFIRM_TIME_MS        (15000U)
#define ALERT_TASK_PERIOD_MS         (100U)

typedef enum
{
    ALERT_BATTERY_MISSING = 0U,
    ALERT_CURRENT_SHARING_IMBALANCE,
    ALERT_SOC_MISMATCH,
    ALERT_VOLTAGE_MISMATCH,
    ALERT_FUSE_CUTOFF_EVENT,
    ALERT_SUSTAINED_HIGH_CURRENT,
    ALERT_MOTOR_CONTROLLER_HIGH_TEMP,
    ALERT_BATTERY_MOSFET_HIGH_TEMP,
    ALERT_COUNT
} AlertIndex_t;

void Alerts_Init(void);
void Alerts_Task_100ms(void);
uint8_t Alerts_GetStatus(AlertIndex_t alert);

#endif /* ALERTS_CAN_RX_H */
