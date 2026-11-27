#include "databank.h"
#include "vehicle_state.h"


/* =========================================================
 *  GPIO SERVICE
 *  Reads all GPIO inputs continuously
 *  Updates global vehicle state variables
 * ========================================================= */
void GPIO_Service_Run(void)
{

    uint8_t DataBuff_1[8] = {1, 1, 1, 1, 1, 1, 1, 1};
    Set_GPO_State(A2_GPOUTPUT1_HS1_E, DataBuff_1[0]);
    Set_GPO_State(A3_GPOUTPUT2_HS2_E, DataBuff_1[1]);
    Set_GPO_State(B4_GPOUTPUT3_HS3_E, DataBuff_1[2]);
    Set_GPO_State(C4_GPOUTPUT4_HS4_E, DataBuff_1[3]);


    VS_KillSwitch        = Get_GPInput_State(B2_GPINUPUT1_E);
    VS_TurnLeft          = Get_GPInput_State(C2_GPINUPUT2_E);
    VS_TurnRight         = Get_GPInput_State(D2_GPINUPUT3_E);

    /* Direction toggle switch (level-based) */
    VS_Direction_Request = Get_GPInput_State(E2_GPINUPUT4_E);
    VS_RotorEnable       = Get_GPInput_State(F2_GPINUPUT5_E);
    VS_GPIO6             = Get_GPInput_State(B3_GPINUPUT6_E);
    VS_GPIO7             = Get_GPInput_State(C3_GPINUPUT7_E);
    VS_GPIO8             = Get_GPInput_State(D3_GPINUPUT8_E);
    
}  