#include "alerts_can_rx.h"
#include "vehicle_state.h"
#include "vehicle_config.h"
#include "error_code.h"
#include <stdint.h>
#include <string.h>

/* Telemetry only. No motor or protection writes. */
#ifndef VC_EXPECTED_BATTERY_COUNT
#define VC_EXPECTED_BATTERY_COUNT 1U /* Set to 2 for dual-pack builds. */
#endif
#if (VC_EXPECTED_BATTERY_COUNT != 1U) && (VC_EXPECTED_BATTERY_COUNT != 2U)
#error Invalid VC_EXPECTED_BATTERY_COUNT
#endif

#define AL_TICK_MS             100U
#define AL_STARTUP_MS          3000U
#define AL_SHARE_TRIP_DA       100U  /* 10 A */
#define AL_SHARE_CLEAR_DA       150U  /* 7 A */
/* Verify signed Current_dA decoding and pack rating before use. */
#define AL_HIGH_TRIP_DA        660U  /* 65 A, charge or discharge magnitude */
#define AL_HIGH_CLEAR_DA       600U  /* 60 A */
#define AL_CONFIRM_MS       10000U /* All eight alerts: 100 consecutive 100 ms samples. */

/* UNKNOWN never confirms a new alert or clears a confirmed one. */
typedef enum { AL_CLEAR = 0, AL_TRIP, AL_UNKNOWN } AlCondition_t;
static uint32_t s_startup_ms;
static uint32_t s_confirm_ms[ALERT_COUNT];
static uint8_t s_alert_status[ALERT_COUNT];

static uint32_t AddTick(uint32_t value, uint32_t limit)
{
    if (value >= limit) return limit;
    return ((limit - value) <= AL_TICK_MS) ? limit : value + AL_TICK_MS;
}

static uint32_t Magnitude(int32_t value)
{
    /* Also handles INT32_MIN without signed overflow. */
    return (value < 0) ? (uint32_t)(-(value + 1)) + 1U : (uint32_t)value;
}

static uint8_t BatteryOnline(const BatteryState_t *b)
{
    /* Assumes RxTimeoutMs is elapsed time since a valid BMS frame. */
    return (uint8_t)((b->Alive != 0U) &&
                     (b->RxTimeoutMs < VC_BATT_FUSE_RX_TIMEOUT_MS));
}

static AlCondition_t Combine(AlCondition_t a, AlCondition_t b)
{
    if ((a == AL_TRIP) || (b == AL_TRIP)) return AL_TRIP;
    if ((a == AL_UNKNOWN) || (b == AL_UNKNOWN)) return AL_UNKNOWN;
    return AL_CLEAR;
}

#if (VC_EXPECTED_BATTERY_COUNT == 2U)
static AlCondition_t OverDiff(uint32_t diff, uint32_t trip,
                              uint32_t clear, uint8_t active)
{
    return ((active != 0U) ? (diff > clear) : (diff > trip)) ? AL_TRIP : AL_CLEAR;
}

#endif

static AlCondition_t ControllerTemp(ControllerIndex_t c, uint8_t active)
{
    int32_t ctrl_limit = (int32_t)EC_CTRL_OT_THRESHOLD_C;
    int32_t motor_limit = (int32_t)EC_MOTOR_OT_THRESHOLD_C;
    int32_t ctrl = (int32_t)VS_Controller[c].controller_temp_C;
    int32_t motor = (int32_t)VS_Controller[c].motor_temp_C;
    if (VS_Controller[c].alive == 0U) return AL_UNKNOWN;
    if (active != 0U)
        return ((ctrl > ctrl_limit - 5) || (motor > motor_limit - 5)) ? AL_TRIP : AL_CLEAR;
    return ((ctrl >= ctrl_limit) || (motor >= motor_limit)) ? AL_TRIP : AL_CLEAR;
}

static AlCondition_t BatteryTemp(const BatteryState_t *b, uint8_t active)
{
    if (!BatteryOnline(b)) return AL_UNKNOWN;
    if (active != 0U)
        return (((int32_t)b->BatteryTemp_C > (int32_t)EC_BATT_OT_THRESHOLD_C - 5) ||
                ((int32_t)b->MOSFET_Temp_C > (int32_t)VC_PSM_MOSFET_CLEAR_TEMP_C)) ? AL_TRIP : AL_CLEAR;
    return (((int32_t)b->BatteryTemp_C >= (int32_t)EC_BATT_OT_THRESHOLD_C) ||
            ((int32_t)b->MOSFET_Temp_C >= (int32_t)VC_PSM_MOSFET_TRIP_TEMP_C)) ? AL_TRIP : AL_CLEAR;
}

/* Evaluate actual current on every tick. Repeated short events do not qualify. */
static AlCondition_t HighCurrent(const BatteryState_t *b, uint8_t active)
{
    uint32_t current;
    if (!BatteryOnline(b)) return AL_UNKNOWN;
    current = Magnitude((int32_t)b->Current_dA);
    if (active != 0U)
        return (current > AL_HIGH_CLEAR_DA) ? AL_TRIP : AL_CLEAR;
    return (current >= AL_HIGH_TRIP_DA) ? AL_TRIP : AL_CLEAR;
}

static AlCondition_t Condition(AlertIndex_t alert)
{
    uint8_t active = s_alert_status[alert];
    AlCondition_t a;
    switch (alert) {
    case ALERT_BATTERY_MISSING:
        if (s_startup_ms < AL_STARTUP_MS) return AL_UNKNOWN;
        if (!BatteryOnline(&VS_Battery1)) return AL_TRIP;
#if (VC_EXPECTED_BATTERY_COUNT == 2U)
        if (!BatteryOnline(&VS_Battery2)) return AL_TRIP;
#endif
        return AL_CLEAR;

    case ALERT_CURRENT_SHARING_IMBALANCE:
    case ALERT_SOC_MISMATCH:
    case ALERT_VOLTAGE_MISMATCH:
#if (VC_EXPECTED_BATTERY_COUNT == 1U)
        return AL_CLEAR;
#else
        if (!BatteryOnline(&VS_Battery1) || !BatteryOnline(&VS_Battery2)) return AL_UNKNOWN;
        if (alert == ALERT_CURRENT_SHARING_IMBALANCE)
            return OverDiff(Magnitude((int32_t)VS_Battery1.Current_dA - (int32_t)VS_Battery2.Current_dA),
                            AL_SHARE_TRIP_DA, AL_SHARE_CLEAR_DA, active);
        if (alert == ALERT_SOC_MISMATCH) {
            if ((VS_Battery1.SOC > 100U) || (VS_Battery2.SOC > 100U)) return AL_UNKNOWN;
            return OverDiff(Magnitude((int32_t)VS_Battery1.SOC - (int32_t)VS_Battery2.SOC),
                            EC_BATT_MISMATCH_SOC_DIFF_PERCENT, 7U, active);
        }
        return OverDiff(Magnitude((int32_t)VS_Battery1.Voltage_dV - (int32_t)VS_Battery2.Voltage_dV),
                        EC_BATT_MISMATCH_VOLT_DIFF_DV, 20U, active);
#endif

    case ALERT_FUSE_CUTOFF_EVENT:
        return ((VS_BatteryCutoffRotorLock != 0U) ||
                (EC_IsActive(EV030_BATTERY_FUSE_LATCHED) != 0U)) ? AL_TRIP : AL_CLEAR;

    case ALERT_SUSTAINED_HIGH_CURRENT:
        a = HighCurrent(&VS_Battery1, active);
#if (VC_EXPECTED_BATTERY_COUNT == 2U)
        a = Combine(a, HighCurrent(&VS_Battery2, active));
#endif
        return a;

    case ALERT_MOTOR_CONTROLLER_HIGH_TEMP:
        a = Combine(ControllerTemp(CTRL_WHEEL_LEFT, active), ControllerTemp(CTRL_WHEEL_RIGHT, active));
        return Combine(a, ControllerTemp(CTRL_ROTOR, active));

    case ALERT_BATTERY_MOSFET_HIGH_TEMP:
        a = BatteryTemp(&VS_Battery1, active);
#if (VC_EXPECTED_BATTERY_COUNT == 2U)
        a = Combine(a, BatteryTemp(&VS_Battery2, active));
#endif
        return a;

    default: return AL_UNKNOWN;
    }
}

void Alerts_Init(void)
{
    s_startup_ms = 0U;
    memset(s_confirm_ms, 0, sizeof(s_confirm_ms));
    memset(s_alert_status, 0, sizeof(s_alert_status));
}

void Alerts_Task_100ms(void)
{
    unsigned int i;
    for (i = 0U; i < ALERT_COUNT; ++i) {
        AlertIndex_t alert = (AlertIndex_t)i;
        AlCondition_t condition = Condition(alert);
        if (condition == AL_TRIP) {
            s_confirm_ms[i] = AddTick(s_confirm_ms[i], AL_CONFIRM_MS);
            if (s_confirm_ms[i] >= AL_CONFIRM_MS) s_alert_status[i] = 1U;
        } else {
            /* Any interruption breaks the continuous confirmation interval. */
            s_confirm_ms[i] = 0U;
            /* Unknown data must not clear an already confirmed alert. */
            if (condition == AL_CLEAR) s_alert_status[i] = 0U;
        }
    }
    s_startup_ms = AddTick(s_startup_ms, AL_STARTUP_MS);
}

uint8_t Alerts_GetStatus(AlertIndex_t alert)
{
    return ((unsigned int)alert < ALERT_COUNT) ? s_alert_status[alert] : 0U;
}
