#include "error_code.h"
#include "Can_Broadcast.h"
#include <stddef.h>
#include "vehicle_state.h"
#include "vehicle_config.h"
#include "machine_drive_logic.h"

/* Diagnostic qualification only; does not delay machine protection. */
#define EV_CONFIRM_MS             (10000U)
#define EV_STARTUP_GRACE_MS       (3000U)
#define EV_SOC_LOW_MASK           (0x03U)
#define EV_SOC_DIFF_MASK          (0x04U)
#define EV_PENDING_ACTIVE         (0x01U)
#define EV_PENDING_REPEAT         (0x04U)

EV_State_t g_ev_state = { {0U} };
static uint8_t s_ev_pending_tx[EV_MAX];
static uint8_t s_ev_detected[EV_MAX];
static uint16_t s_ev_confirm_ms[EV_MAX];
static uint16_t s_startup_grace_ms;
static uint8_t s_event_seq;
static uint8_t s_ev_next;
/* Round-robin cursors enumerate individual fault bits, not just nodes. */
static uint8_t s_ctrl_next;
static uint8_t s_batt_next;
#define EC_CTRL_FAULT_BITS        (16U)
#define EC_BATT_FAULT_FIELDS      (10U)
#define EC_BATT_FAULT_BITS        (8U)

#define EV_SET(code) do { s_ev_detected[(code)] = 1U; } while (0)

/* Explicit TX allow-list: keep the originally commented EVs silent.
 * When enabling a new diagnostic, update this list as well. */
static uint8_t ec_event_enabled(EV_Code_t code)
{
    switch (code)
    {
        case EV003_INVALID_DUAL_TURN_CMD:
        case EV004_INVALID_ROTOR_DIRECTION_STATE:
        case EV005_INVALID_ROTOR_MODE_STATE:
        case EV006_LEFT_CTRL_CAN_LOST:
        case EV007_RIGHT_CTRL_CAN_LOST:
        case EV008_ROTOR_CTRL_CAN_LOST:
        case EV009_BATTERY1_CAN_LOST:
        case EV010_BATTERY2_CAN_LOST:
        case EV011_LOW_SOC_ROTOR_LOCK_ACTIVE:
        case EV012_LOW_SOC_CONFIRMED:
        case EV013_BATTERY1_UNDERVOLTAGE:
        case EV017_BATTERY1_BMS_ALARM_ACTIVE:
        case EV018_BATTERY2_BMS_ALARM_ACTIVE:
        case EV020_LEFT_CTRL_FAULT_ACTIVE:
        case EV021_RIGHT_CTRL_FAULT_ACTIVE:
        case EV022_ROTOR_CTRL_FAULT_ACTIVE:
        case EV023_CONTROLLER_OVERTEMP:
        case EV024_MOTOR_OVERTEMP:
        case EV025_CTRL_FEEDBACK_DIR_MISMATCH:
        case EV026_WHEEL_RPM_NOT_RESPONDING:
        case EV027_LEFT_RIGHT_WHEEL_RPM_IMBALANCE:
        case EV028_ONLY_ONE_BATTERY_ALIVE:
        case EV029_SOC_DIFF_PSM_ROTORLOCK:
            return 1U;
        default:
            return 0U;
    }
}

static uint16_t ec_add_ms(uint16_t value, uint16_t increment, uint16_t limit)
{
    uint32_t next = (uint32_t)value + (uint32_t)increment;
    return (next >= (uint32_t)limit) ? limit : (uint16_t)next;
}

static uint16_t ec_abs_u16_diff(uint16_t a, uint16_t b)
{
    return (a > b) ? (a - b) : (b - a);
}

static uint16_t ec_battery_voltage_dv(const BatteryState_t *bat)
{
    if (bat->Voltage_dV != 0U)
    {
        return bat->Voltage_dV;
    }

    return (uint16_t)(bat->BatteryVoltage_raw / 10U);
}

static uint8_t ec_is_valid_rotor_dir(uint8_t dir)
{
    return (uint8_t)((dir == DIR_STOP) || (dir == DIR_FORWARD) || (dir == DIR_REVERSE));
}

/* This branch exposes the node alive flag, not per-message freshness. */
static uint8_t ec_battery_alive(const BatteryState_t *bat)
{
    return (uint8_t)(bat->Alive != 0U);
}

static void ec_reset_events(void)
{
    uint8_t i;
    for (i = 0U; i < (uint8_t)EV_MAX; i++)
    {
        g_ev_state.active[i] = 0U;
        s_ev_pending_tx[i] = 0U;
        s_ev_detected[i] = 0U;
        s_ev_confirm_ms[i] = 0U;
    }
    s_ev_next = 1U;
}

void EC_Init(void)
{
    ec_reset_events();
    s_startup_grace_ms = 0U;
    s_event_seq = 0U;
    s_ctrl_next = 0U;
    s_batt_next = 0U;
}

void EC_ClearAll(void)
{
    uint8_t i;
    /* IoT treats receipt of an EV CAN ID as an error, regardless of data.
     * Clearing a condition must cancel TX, not emit a clear frame. */
    for (i = 1U; i < (uint8_t)EV_MAX; i++)
    {
        s_ev_pending_tx[i] = 0U;
        g_ev_state.active[i] = 0U;
        s_ev_detected[i] = 0U;
        s_ev_confirm_ms[i] = 0U;
    }
}

static void ec_qualify_events(uint16_t period_ms)
{
    uint8_t i;
    uint8_t active;
    for (i = 1U; i < (uint8_t)EV_MAX; i++)
    {
        if ((ec_event_enabled((EV_Code_t)i) != 0U) &&
            (s_ev_detected[i] != 0U))
        {
            s_ev_confirm_ms[i] = ec_add_ms(s_ev_confirm_ms[i], period_ms,
                                          EV_CONFIRM_MS);
        }
        else
        {
            s_ev_confirm_ms[i] = 0U;
        }
        active = (uint8_t)(s_ev_confirm_ms[i] >= EV_CONFIRM_MS);
        if (active != g_ev_state.active[i])
        {
            g_ev_state.active[i] = active;
            if (active != 0U)
            {
                s_ev_pending_tx[i] |= EV_PENDING_ACTIVE;
            }
            else
            {
                s_ev_pending_tx[i] = 0U;
            }
        }
    }
}

void EC_Update(uint16_t period_ms)
{
    uint8_t i;
    uint8_t lock_cause;
    uint8_t wheel_cmd_present;
    uint8_t left_alive;
    uint8_t right_alive;
    uint8_t rotor_alive;
    uint8_t bms1_alive;
    uint8_t bms2_alive;
    uint8_t startup_done;
    uint8_t any_ctrl_ot;
    uint8_t any_motor_ot;
    uint8_t dir_mismatch;
    uint16_t fb_left_rpm;
    uint16_t fb_right_rpm;
    uint16_t bms1_voltage_dv;
    //uint16_t bms2_voltage_dv;

    if (period_ms == 0U)
    {
        period_ms = EC_TASK_PERIOD_DEFAULT_MS;
    }

    s_startup_grace_ms = ec_add_ms(s_startup_grace_ms, period_ms, EV_STARTUP_GRACE_MS);
    startup_done = (uint8_t)(s_startup_grace_ms >= EV_STARTUP_GRACE_MS);
    for (i = 0U; i < (uint8_t)EV_MAX; i++)
    {
        s_ev_detected[i] = 0U;
    }
    lock_cause = s_psm_soc_lock_cause;

    left_alive  = VS_Controller[CTRL_WHEEL_LEFT].alive;
    right_alive = VS_Controller[CTRL_WHEEL_RIGHT].alive;
    rotor_alive = VS_Controller[CTRL_ROTOR].alive;
    bms1_alive = VS_Battery1.Alive;
    bms2_alive = VS_Battery2.Alive;
    bms1_voltage_dv = ec_battery_voltage_dv(&VS_Battery1);
    //bms2_voltage_dv = ec_battery_voltage_dv(&VS_Battery2);
    fb_left_rpm  = VS_Controller[CTRL_WHEEL_LEFT].speed_rpm;
    fb_right_rpm = VS_Controller[CTRL_WHEEL_RIGHT].speed_rpm;

    wheel_cmd_present = (uint8_t)(
        (VS_RPM_Left > EC_WHEEL_ACTUAL_MIN_RPM) ||
        (VS_RPM_Right > EC_WHEEL_ACTUAL_MIN_RPM) 
    );

    /*
    rotor_cmd_present = (uint8_t)(
        (VS_RPM_Rotor > EC_ROTOR_ACTUAL_MIN_RPM) ||
        (VS_RotorEnable != 0U) ||
        (VS_Rotormodestate > 0U)
    );

     EV001 
    if (VS_KillSwitch == 0U)
    {
        EV_SET(EV001_KILL_SWITCH_OFF);
    }

     EV002 
    if (VS_KillRecoveryActive != 0U)
    {
        EV_SET(EV002_KILL_RECOVERY_ACTIVE);
    }
*/
    /* EV003 
    if ((startup_done != 0U) &&
        (wheel_cmd_present != 0U) &&
        //(VS_MotorEnable == 0U) &&
        (VS_KillSwitch != 0U))
    {
        if (s_motor_enable_mismatch_ms < 60000U)
        {
            s_motor_enable_mismatch_ms = (uint16_t)(s_motor_enable_mismatch_ms + period_ms);
        }
    }
    else
    {
        s_motor_enable_mismatch_ms = 0U;
    }

    if (s_motor_enable_mismatch_ms >= 500U)
    {
        EV_SET(EV003_MOTOR_ENABLE_MISMATCH);
    }
        */

    /* EV005 */
    if ((VS_TurnLeft != 0U) && (VS_TurnRight != 0U))
    {
        EV_SET(EV003_INVALID_DUAL_TURN_CMD);
    }

    /* EV006 
    if ((ec_is_valid_wheel_dir(VS_Direction) == 0U) ||
        (ec_is_valid_wheel_dir(VS_CurrentDirection) == 0U) ||
        (ec_is_valid_wheel_dir(VS_RequestedDirection) == 0U) ||
        (ec_is_valid_dir_state((uint8_t)VS_DirState) == 0U))
    {
        EC_SET(EV006_INVALID_INTERNAL_DIRECTION_STATE);
    } */

    /* EV007 / EV036 */
    if (ec_is_valid_rotor_dir(VS_RotorDirection) == 0U)
    {
        EV_SET(EV004_INVALID_ROTOR_DIRECTION_STATE);
    }

    if (VS_Rotormodestate > 3U)
    {
        EV_SET(EV005_INVALID_ROTOR_MODE_STATE);
    }

    /* EV009 / EV010 / EV011 after startup grace */
    if (startup_done != 0U)
    {
        if (left_alive == 0U)
        {
            EV_SET(EV006_LEFT_CTRL_CAN_LOST);
        }

        if (right_alive == 0U)
        {
            EV_SET(EV007_RIGHT_CTRL_CAN_LOST);
        }

        if (rotor_alive == 0U)
        {
            EV_SET(EV008_ROTOR_CTRL_CAN_LOST);
        }
    }

    /* EV009 / EV010: use the RX layer alive flag after startup grace. */
    if (startup_done != 0U)
    {
        if (bms1_alive == 0U)
        {
            EV_SET(EV009_BATTERY1_CAN_LOST);
        }

        if (bms2_alive == 0U)
        {
            EV_SET(EV010_BATTERY2_CAN_LOST);
        }
    }

    /* EV014 
    any_node_offline = 0U;

    if ((g_ec_state.active[EV009_LEFT_CTRL_CAN_LOST] != 0U) ||
        (g_ec_state.active[EV010_RIGHT_CTRL_CAN_LOST] != 0U) ||
        (g_ec_state.active[EV011_ROTOR_CTRL_CAN_LOST] != 0U) ||
        (g_ec_state.active[EV012_BATTERY1_CAN_LOST] != 0U) ||
        (g_ec_state.active[EV013_BATTERY2_CAN_LOST] != 0U))
    {
        any_node_offline = 1U;
    }

    if (any_node_offline != 0U)
    {
        EV_SET(EV014_REQUIRED_NODE_OFFLINE);
    }
        */

    /* EV015 / EV016 */
    if (VS_PsmRotorLock != 0U)
    {
        EV_SET(EV011_LOW_SOC_ROTOR_LOCK_ACTIVE);
    }

    /* Confirmed PSM low-SOC bit, not the shared trip/recovery timer.
     * The separate SOC RX validity / stale-cause investigation is deferred. */
    if ((VS_PsmRotorLock != 0U) && ((lock_cause & EV_SOC_LOW_MASK) != 0U))
    {
        EV_SET(EV012_LOW_SOC_CONFIRMED);
    }

    /* EV017 / EV018 only when BMS alive and voltage valid */
    if ((bms1_alive != 0U) &&
        (bms1_voltage_dv > 0U) &&
        (bms1_voltage_dv < EC_BATT_UV_THRESHOLD_DV))
    {
        EV_SET(EV013_BATTERY1_UNDERVOLTAGE);
    }

    /*if ((bms2_alive != 0U) &&
        (bms2_voltage_dv > 0U) &&
        (bms2_voltage_dv < EC_BATT_UV_THRESHOLD_DV))
    {
        EV_SET(EV014_BATTERY2_UNDERVOLTAGE);
    }

     EV019 / EV020 only when BMS alive 
    if ((bms1_alive != 0U) &&
        (
           // (VS_Battery1.BatteryTemp_C >= EC_BATT_OT_THRESHOLD_C) ||
         (VS_Battery1.Ambient_Temp_C >= EC_BATT_OT_THRESHOLD_C) ||
         (VS_Battery1.MOSFET_Temp_C >= EC_BATT_OT_THRESHOLD_C)))
    {
        EV_SET(EV015_BATTERY1_OVERTEMP);
    }

    if ((bms2_alive != 0U) &&
        (
            //(VS_Battery2.BatteryTemp_C >= EC_BATT_OT_THRESHOLD_C) ||
         (VS_Battery2.Ambient_Temp_C >= EC_BATT_OT_THRESHOLD_C) ||
         (VS_Battery2.MOSFET_Temp_C >= EC_BATT_OT_THRESHOLD_C)))
    {
        EV_SET(EV016_BATTERY2_OVERTEMP);
    }
    
    
    if ((bms1_alive != 0U) || (bms2_alive != 0U))
    {
        ec_check_battery_cell_temps();
    }*/

    /* EV021 / EV022 only when BMS alive */
    if ((bms1_alive != 0U) &&
        ((VS_Battery1.AlarmBits_1 != 0U) ||
         (VS_Battery1.AlarmBits_2 != 0U) ||
         (VS_Battery1.ProtBits_1  != 0U) ||
         (VS_Battery1.ProtBits_2  != 0U) ||
         (VS_Battery1.FaultBits_1 != 0U)))
    {
        EV_SET(EV017_BATTERY1_BMS_ALARM_ACTIVE);
    }

    if ((bms2_alive != 0U) &&
        ((VS_Battery2.AlarmBits_1 != 0U) ||
         (VS_Battery2.AlarmBits_2 != 0U) ||
         (VS_Battery2.ProtBits_1  != 0U) ||
         (VS_Battery2.ProtBits_2  != 0U) ||
         (VS_Battery2.FaultBits_1 != 0U)))
    {
        EV_SET(EV018_BATTERY2_BMS_ALARM_ACTIVE);
    }

    /* EV023 only when both batteries are alive and valid 
    if ((bms1_alive != 0U) &&
        (bms2_alive != 0U) &&
        (VS_Battery1.SOC > 0U) &&
        (VS_Battery2.SOC > 0U))
    {
        if ((VS_Battery1.SOC, VS_Battery2.SOC) >= EC_BATT_MISMATCH_SOC_DIFF_PERCENT))
        {
            EV_SET(EV019_BATTERY_PACK_MISMATCH);
        }
    }
        */
    
    /* EV024 / EV025 / EV026 only when controller alive */
    if ((left_alive != 0U) && (VS_Controller[CTRL_WHEEL_LEFT].error_code != 0U))
    {
        EV_SET(EV020_LEFT_CTRL_FAULT_ACTIVE);
    }

    if ((right_alive != 0U) && (VS_Controller[CTRL_WHEEL_RIGHT].error_code != 0U))
    {
        EV_SET(EV021_RIGHT_CTRL_FAULT_ACTIVE);
    }

    if ((rotor_alive != 0U) && (VS_Controller[CTRL_ROTOR].error_code != 0U))
    {
        EV_SET(EV022_ROTOR_CTRL_FAULT_ACTIVE);
    }

    /* EV027 */
    any_ctrl_ot = 0U;

    if (((left_alive != 0U)  && (VS_Controller[CTRL_WHEEL_LEFT].controller_temp_C >= (int16_t)EC_CTRL_OT_THRESHOLD_C)) ||
        ((right_alive != 0U) && (VS_Controller[CTRL_WHEEL_RIGHT].controller_temp_C >= (int16_t)EC_CTRL_OT_THRESHOLD_C)) ||
        ((rotor_alive != 0U) && (VS_Controller[CTRL_ROTOR].controller_temp_C >= (int16_t)EC_CTRL_OT_THRESHOLD_C)))
    {
        any_ctrl_ot = 1U;
    }

    if (any_ctrl_ot != 0U)
    {
        EV_SET(EV023_CONTROLLER_OVERTEMP);
    }

    /* EV024 */
    any_motor_ot = 0U;

    if (((left_alive != 0U)  && (VS_Controller[CTRL_WHEEL_LEFT].motor_temp_C >= (int16_t)EC_MOTOR_OT_THRESHOLD_C)) ||
        ((right_alive != 0U) && (VS_Controller[CTRL_WHEEL_RIGHT].motor_temp_C >= (int16_t)EC_MOTOR_OT_THRESHOLD_C)) ||
        ((rotor_alive != 0U) && (VS_Controller[CTRL_ROTOR].motor_temp_C >= (int16_t)EC_MOTOR_OT_THRESHOLD_C)))
    {
        any_motor_ot = 1U;
    }

    if (any_motor_ot != 0U)
    {
        EV_SET(EV024_MOTOR_OVERTEMP);
    }

    /* EV025 only while command exists */
    dir_mismatch = 0U;

    if ((left_alive != 0U) &&
        (VS_Controller[CTRL_WHEEL_LEFT].command_dir != DIR_STOP) &&
        (VS_Controller[CTRL_WHEEL_LEFT].feedback_dir != DIR_STOP) &&
        (VS_Controller[CTRL_WHEEL_LEFT].feedback_dir != VS_Controller[CTRL_WHEEL_LEFT].command_dir))
    {
        dir_mismatch = 1U;
    }

    if ((right_alive != 0U) &&
        (VS_Controller[CTRL_WHEEL_RIGHT].command_dir != DIR_STOP) &&
        (VS_Controller[CTRL_WHEEL_RIGHT].feedback_dir != DIR_STOP) &&
        (VS_Controller[CTRL_WHEEL_RIGHT].feedback_dir != VS_Controller[CTRL_WHEEL_RIGHT].command_dir))
    {
        dir_mismatch = 1U;
    }

    if ((rotor_alive != 0U) &&
        (VS_Controller[CTRL_ROTOR].command_dir != DIR_STOP) &&
        (VS_Controller[CTRL_ROTOR].feedback_dir != DIR_STOP) &&
        (VS_Controller[CTRL_ROTOR].feedback_dir != VS_Controller[CTRL_ROTOR].command_dir))
    {
        dir_mismatch = 1U;
    }

    if (dir_mismatch != 0U)
    {
        EV_SET(EV025_CTRL_FEEDBACK_DIR_MISMATCH);
    }

    /* EV026 */
    if ((startup_done != 0U) &&
        (wheel_cmd_present != 0U) &&
        (VS_MotorEnable != 0U) &&
        (VS_KillSwitch != 0U) &&
        (left_alive != 0U) &&
        (right_alive != 0U) &&
        (fb_left_rpm < EC_WHEEL_ACTUAL_MIN_RPM) &&
        (fb_right_rpm < EC_WHEEL_ACTUAL_MIN_RPM))
    {
        /* The common EV qualifier requires 10 seconds continuously. */
        EV_SET(EV026_WHEEL_RPM_NOT_RESPONDING);
    }

    /* EV027 */
    if ((startup_done != 0U) &&
        (wheel_cmd_present != 0U) &&
        (VS_TurnLeft == 0U) &&
        (VS_TurnRight == 0U) &&
        (left_alive != 0U) &&
        (right_alive != 0U) &&
        (fb_left_rpm > EC_WHEEL_ACTUAL_MIN_RPM) &&
        (fb_right_rpm > EC_WHEEL_ACTUAL_MIN_RPM) &&
        (ec_abs_u16_diff(fb_left_rpm, fb_right_rpm) >= EC_WHEEL_IMBALANCE_RPM))
    {
        EV_SET(EV027_LEFT_RIGHT_WHEEL_RPM_IMBALANCE);
    }

    /* EV032 
    if ((startup_done != 0U) &&
        (rotor_cmd_present != 0U) &&
        (VS_KillSwitch != 0U) &&
        (rotor_alive != 0U) &&
        (fb_rotor_rpm < EC_ROTOR_ACTUAL_MIN_RPM))
    {
        if (s_rotor_no_response_ms < 60000U)
        {
            s_rotor_no_response_ms = (uint16_t)(s_rotor_no_response_ms + period_ms);
        }
    }
    else
    {
        s_rotor_no_response_ms = 0U;
    }

    if (s_rotor_no_response_ms >= EC_ROTOR_NO_RESPONSE_MS)
    {
        EC_SET(EV032_ROTOR_RPM_NOT_RESPONDING);
    } */

    /* EV034 
    if ((VS_Throttle_Wheel > EC_WHEEL_THROTTLE_ACTIVE_THRESHOLD) &&
        (VS_DirState != DIR_STATE_IDLE))
    {
        EC_SET(EV034_THROTTLE_IGNORED_DURING_DIR_TRANSITION);
    }*/

    /* EV028 */
    if ((startup_done != 0U) &&
        (((bms1_alive != 0U) && (bms2_alive == 0U)) ||
         ((bms1_alive == 0U) && (bms2_alive != 0U))))
    {
        EV_SET(EV028_ONLY_ONE_BATTERY_ALIVE);
    }

    /* EV029 */
    if ((VS_PsmRotorLock != 0U) &&
        ((lock_cause & EV_SOC_DIFF_MASK) != 0U))
    {
        EV_SET(EV029_SOC_DIFF_PSM_ROTORLOCK);
    }

    /* EV038 
    any_overcurrent = 0U;

    if ((VS_Battery1.BatteryCurrent_raw >= EC_OVERCURRENT_THRESHOLD_A) ||
        (VS_Battery2.BatteryCurrent_raw >= EC_OVERCURRENT_THRESHOLD_A)  )
    {
        any_overcurrent = 1U;
    }

    if (any_overcurrent != 0U)
    {
        if (s_overcurrent_ms < 60000U)
        {
            s_overcurrent_ms = (uint16_t)(s_overcurrent_ms + period_ms);
        }
    }
    else
    {
        s_overcurrent_ms = 0U;
    }

    if (s_overcurrent_ms >= EC_OVERCURRENT_DEBOUNCE_MS)
    {
        EC_SET(EV038_OVERCURRENT_EVENT);
    } 
    */
    /* EV039 
    if (MachineDrive_IsBatteryFuseLatched() != 0U)
    {
        EV_SET(EV030_BATTERY_FUSE_LATCHED);
    }*/

    /* EV040 / EV041 summary only 
    if (ec_drive_inhibited_now() != 0U)
    {
        EC_SET(EV040_DRIVE_INHIBITED);
    }

    if (ec_rotor_inhibited_now() != 0U)
    {
        EC_SET(EV041_ROTOR_INHIBITED);
    } */
    
    
    ec_qualify_events(period_ms);
}

uint8_t EC_IsActive(EV_Code_t code)
{
    if (ec_event_enabled(code) == 0U) { return 0U; }
    return g_ev_state.active[code];
}

uint32_t EV_GetCanIdForError(EV_Code_t code)
{
    if ((code <= EV_NONE) || (code >= EV_MAX)) { return 0U; }
    /* IoT EV_CODE_MAP uses decimal tag digits in the hexadecimal ID:
     * EV009=0x769, EV010=0x770, EV020=0x780, EV030=0x790.
     * Do not add the binary enum directly to 0x760. */
    if (EC_CAN_USE_EXTENDED_ID != 0U)
    { return EC_CAN_EXT_ID_BASE + (uint32_t)code; }
    return (uint32_t)EV_CAN_STD_ID_BASE +
           (((uint32_t)code / 10UL) * 0x10UL) +
           ((uint32_t)code % 10UL);
}

uint8_t EV_HasPendingCanEvent(void)
{
    uint8_t i;
    for (i = 1U; i < (uint8_t)EV_MAX; i++)
    { if ((EC_IsActive((EV_Code_t)i) != 0U) && (s_ev_pending_tx[i] != 0U)) { return 1U; } }
    return 0U;
}

static void ec_init_frame(EV_CanFrame_t *frame, uint32_t id)
{
    uint8_t i;
    frame->id = id;
    frame->dlc = 8U;
    frame->is_extended = 0U;
    for (i = 0U; i < 8U; i++) { frame->data[i] = 0U; }
}

uint8_t EV_GetNextPendingCanFrame(EV_CanFrame_t *frame)
{
    uint8_t i;
    uint8_t code;
    if (frame == NULL) { return 0U; }
    for (i = 1U; i < (uint8_t)EV_MAX; i++)
    {
        code = s_ev_next++;
        if (s_ev_next >= (uint8_t)EV_MAX) { s_ev_next = 1U; }
        if (EC_IsActive((EV_Code_t)code) == 0U)
        {
            s_ev_pending_tx[code] = 0U;
            continue;
        }
        if (s_ev_pending_tx[code] != 0U)
        {
            ec_init_frame(frame, EV_GetCanIdForError((EV_Code_t)code));
            frame->is_extended = (uint8_t)EC_CAN_USE_EXTENDED_ID;
            frame->data[0] = code;
            frame->data[2] = 1U;
            s_ev_pending_tx[code] = 0U;
            frame->data[3] = s_event_seq++;
            frame->data[4] = VS_FaultFlag;
            frame->data[5] = (uint8_t)VS_DriveMode;
            frame->data[6] = VS_CurrentDirection;
            return 1U;
        }
    }
    return 0U;
}

uint8_t EC_GetNextPendingCanFrame(EV_CanFrame_t *frame)
{
    static const uint8_t nodes[3U] = {CTRL_WHEEL_LEFT, CTRL_WHEEL_RIGHT, CTRL_ROTOR};
    static const uint32_t ids[3U] = {EC_LEFT_CAN_ID, EC_RIGHT_CAN_ID, EC_ROTOR_CAN_ID};
    uint16_t errors[3U] = {0U};
    uint16_t mask;
    uint8_t i;
    uint8_t slot;
    uint8_t index;
    uint8_t bit;
    if (frame == NULL) { return 0U; }

    /* Use this branch's existing controller data and alive flags.
     * One active bit per frame matches the server's exact payload keys. */
    for (i = 0U; i < 3U; i++)
    {
        if (VS_Controller[nodes[i]].alive != 0U)
        {
            errors[i] = VS_Controller[nodes[i]].error_code;
        }
    }
    for (i = 0U; i < (uint8_t)(3U * EC_CTRL_FAULT_BITS); i++)
    {
        slot = s_ctrl_next++;
        if (s_ctrl_next >= (uint8_t)(3U * EC_CTRL_FAULT_BITS))
        { s_ctrl_next = 0U; }
        /* Interleave controllers to avoid delaying another node behind
         * multiple active bits on one controller. */
        index = (uint8_t)(slot % 3U);
        bit = (uint8_t)(slot / 3U);
        mask = (uint16_t)(1UL << bit);
        if ((errors[index] & mask) != 0U)
        {
            ec_init_frame(frame, ids[index]);
            frame->data[0] = (uint8_t)(mask & 0xFFU);
            frame->data[1] = (uint8_t)(mask >> 8U);
            return 1U;
        }
    }
    return 0U;
}

static uint8_t ec_battery_error_byte(const BatteryState_t *bat, uint8_t index)
{
    switch (index)
    {
        case 0U: return bat->AlarmBits_1;
        case 1U: return bat->AlarmBits_2;
        case 2U: return bat->ProtBits_1;
        case 3U: return bat->ProtBits_2;
        case 4U: return bat->FaultBits_1;
        default: return 0U;
    }
}

uint8_t EB_GetNextPendingCanFrame(EV_CanFrame_t *frame)
{
    static const uint32_t ids[EC_BATT_FAULT_FIELDS] = {
        EB1_ALARM1_CAN_ID, EB1_ALARM2_CAN_ID, EB1_PROT1_CAN_ID,
        EB1_PROT2_CAN_ID, EB1_FAULT1_CAN_ID, EB2_ALARM1_CAN_ID,
        EB2_ALARM2_CAN_ID, EB2_PROT1_CAN_ID, EB2_PROT2_CAN_ID, EB2_FAULT1_CAN_ID
    };
    /* Exactly the bits defined by the server's CLASSIFIED_ERROR_MAP.
     * Reserved/unmapped bits must not produce UNKNOWN_NULL events. */
    static const uint8_t valid_masks[5U] = {0xFFU, 0x1FU, 0x7FU, 0xFFU, 0x0FU};
    const BatteryState_t *bat;
    uint8_t errors[EC_BATT_FAULT_FIELDS] = {0U};
    uint8_t i;
    uint8_t index;
    uint8_t field;
    uint8_t slot;
    uint8_t bit;
    uint8_t mask;
    if (frame == NULL) { return 0U; }

    for (i = 0U; i < EC_BATT_FAULT_FIELDS; i++)
    {
        bat = (i < 5U) ? &VS_Battery1 : &VS_Battery2;
        if (ec_battery_alive(bat) != 0U)
        {
            field = (uint8_t)(i % 5U);
            errors[i] = (uint8_t)(ec_battery_error_byte(bat, field) & valid_masks[field]);
        }
    }
    for (i = 0U; i < (EC_BATT_FAULT_FIELDS * EC_BATT_FAULT_BITS); i++)
    {
        slot = s_batt_next++;
        if (s_batt_next >= (EC_BATT_FAULT_FIELDS * EC_BATT_FAULT_BITS))
        { s_batt_next = 0U; }
        index = (uint8_t)(slot % EC_BATT_FAULT_FIELDS);
        bit = (uint8_t)(slot / EC_BATT_FAULT_FIELDS);
        mask = (uint8_t)(1UL << bit);
        if ((errors[index] & mask) != 0U)
        {
            ec_init_frame(frame, ids[index]);
            frame->data[0] = mask;
            return 1U;
        }
    }
    return 0U;
}

void EC_QueueAllActiveErrors(void)
{
    uint8_t i;
    for (i = 1U; i < (uint8_t)EV_MAX; i++)
    { if (EC_IsActive((EV_Code_t)i) != 0U) { s_ev_pending_tx[i] |= EV_PENDING_REPEAT; } }
}

void Send_CanFrame(const EV_CanFrame_t *frame)
{
    uint8_t tx_data[8];
    uint8_t i;
    if ((frame == NULL) || (frame->dlc > 8U)) { return; }
    for (i = 0U; i < frame->dlc; i++) { tx_data[i] = frame->data[i]; }
    CanMsgTransmit(CAN_0, tx_data, frame->dlc, 0U, frame->is_extended, frame->id);
}
