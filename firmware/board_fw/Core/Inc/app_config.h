/*
 * app_config.h
 *
 *  Created on: Dec 19, 2026
 *      Author: jonny
 */

#ifndef INC_APP_CONFIG_H_
#define INC_APP_CONFIG_H_

#include <stdint.h>

//CAN protocol
static constexpr uint32_t CAN_ID_HEARTBEAT = 0x701;
static constexpr uint32_t CAN_ID_CMD = 0x201;   // laptop -> board command (mode, velocity or angle, max speed)
static constexpr uint32_t CAN_ID_ANGLE = 0x702;
static constexpr uint8_t MODE_STOP = 0;
static constexpr uint8_t MODE_RUN = 1;
static constexpr float CMD_VEL_SCALE = 0.01f;   // rad/s per count in the 0x201 frame
static constexpr uint8_t STATE_STOPPED = 0;   // stop command received
static constexpr uint8_t STATE_RUNNING = 1;
static constexpr uint8_t STATE_TIMEOUT = 2;   // no valid command for 250 ms
static constexpr uint8_t MODE_POSITION = 2;
static constexpr uint8_t MODE_TORQUE = 3;
static constexpr uint8_t MODE_IMPEDANCE = 4;
static constexpr float CMD_IQ_SCALE = 0.001f;
static constexpr float CMD_ANGLE_SCALE = 0.01f;
static constexpr float CMD_K_SCALE = 0.001;
static constexpr float CMD_D_SCALE = 0.0001;


//Units and mechanics
static constexpr float DEG_TO_RAD = 0.017453293f;
static constexpr float GEAR_RATIO = 10.0f;
static constexpr float OUTPUT_DIR = -1.0f;
static constexpr float PI_F = 3.14159265f;

//Hardware facts
static constexpr float ADC_MAX_COUNTS = 4095.0f;  // 12-bit
static constexpr float VDDA_VOLTS = 3.24f;        // ADC reference = 3V3 rail, measured on board A
static constexpr float VM_DIVIDER = 11.0f;        // R2 100k / R3 10k
static constexpr float CSA_GAIN = 0.6f;
static constexpr float KT_OUT = 0.49f; //N·m per A at the output, measured

//Gains
static constexpr float POS_KP = 10.0f;
static constexpr float CURRENT_KP = 0.45f;
static constexpr float CURRENT_KI = 5300.0f;
static constexpr float CURRENT_DT = 0.00005f;
static constexpr float VEL_KP = 0.03f;
static constexpr float VEL_KI = 0.6f;
static constexpr float VEL_IQ_LIMIT = 0.6f;
static constexpr float FRICTION_COMP_IQ = 0.08f;
static constexpr float FRICTION_BAND_DEG = 0.5f;

//Limits
static constexpr float MAX_TARGET_VEL = 30.0f;  // rad/s, clamp for a bad command
static constexpr float MAX_TARGET_ANGLE = 180.0f;
static constexpr float MAX_TARGET_IQ = 0.6f;
static constexpr float MAX_STIFFNESS = 5.0;
static constexpr float MAX_DAMPING = 0.15;
static constexpr float MAX_PHASE_CURRENT = 1.5f;  // A, software over-current trip (sense range is +-2.7 A)
static constexpr float CURRENT_LIMIT_V = 3.0f;
static constexpr float VBUS_MIN = 8.0f;
static constexpr float VBUS_MAX = 20.0f;
static constexpr uint8_t MAX_FAILED_READS = 20;
static constexpr float CAL_OFFSET_EXPECTED = 3.49f; // electrical rad, board A, Dec 21
static constexpr float CAL_OFFSET_TOL = 0.5f;
static constexpr float RUNAWAY_MARGIN = 10.0f;// rad/s
static constexpr uint32_t RUNAWAY_MS = 100;

//Timing    
static constexpr uint32_t CMD_TIMEOUT_MS = 250;
static constexpr uint32_t HEARTBEAT_INTERVAL_MS = 100;
static constexpr uint32_t ANGLE_INTERVAL_MS = 20;
static constexpr uint32_t BLINK_INTERVAL_MS = 500;

//Mode and test flags
static constexpr bool RUN_MOTOR = true;
static constexpr bool USE_CURRENT_LOOP = true;
static constexpr bool USE_VELOCITY_LOOP = true;
static constexpr float VQ = 1.0f;	
static constexpr float IQ_TEST = 0.05f;
static constexpr float STEP_VEL = 10.0f;
static constexpr uint32_t STEP_DELAY_MS = 3000;
static constexpr bool USE_CAN_TARGET = true; // false = old hard-coded step (for captures)
static constexpr bool L_TEST = false;
static constexpr bool SCOPE_TEST = false;
static constexpr float L_TEST_VD = 1.0f;
static constexpr uint32_t L_TEST_START_CALLS = 40000;
static constexpr uint32_t L_TEST_STEP_CALLS = 20;

//Capture
static constexpr int CAPTURE_LEN = 200;
static constexpr uint32_t CAPTURE_START_CALLS = 59000;
static constexpr float VQ_AVG_ALPHA = 0.0001f;


#endif /* INC_APP_CONFIG_H_ */
