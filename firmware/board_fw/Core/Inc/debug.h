/*
 * debug.h
 *
 *  Created on: Dec 20, 2026
 *      Author: jonny
 */

#ifndef INC_DEBUG_H_
#define INC_DEBUG_H_

#include <stdint.h>
#include "app_config.h"   // for CAPTURE_LEN

extern volatile float dbgVd;
extern volatile float dbgVq;
extern volatile float dbgVqAvg;
extern volatile float dbgIqAvg;
extern volatile float dbgTripCurrent;  // the phase current that tripped it
extern volatile uint32_t isrCount; //counts interrupt calls, for the every-20th capture
extern volatile uint32_t dbgIsrMaxCycles;
extern volatile uint32_t dbgIsrCycles;
extern volatile uint32_t dbgEncCycles;   // encoder read
extern volatile uint32_t dbgCurCycles;   // thetaE + currents + Clarke/Park
extern volatile uint32_t dbgDutyCycles;  // computeDuties + setDuty
extern volatile float capture[CAPTURE_LEN][6]; //column 1 = Ia, column 2 = Ib, column 3 = Ic, column 4 = mechanical angle, column 5 = id, column 6 = iq
extern volatile int captureIndex;
extern volatile bool captureDone;
//phase currents (A) and their sum
extern volatile float dbgIa;
extern volatile float dbgIb;
extern volatile float dbgIc;
extern volatile float dbgIsum;
extern volatile float dbgIcommon;
extern volatile float dbgId;
extern volatile float dbgIq;
extern volatile float dbgOutAngle; // output angle (deg) from the zero
extern volatile int dbgStopCode; // which stop the board ended in (0 = still running), see stopForever()
extern volatile uint32_t dbgResetFlags;// RCC->CSR copied at boot: why the chip last reset
extern volatile float dbgVbus;
extern volatile int dbgEncStatus;
extern volatile int dbgCanRxStatus;   // last pollCanRx() result: 0 = OK, 1 = ERROR
extern volatile uint16_t dbgEncRaw;
extern volatile uint8_t  dbgEncMag;
extern volatile uint8_t dbgFaults;
// Debug values for CubeIDE Live Expressions (only globals show up there)
// dbgStage: 1 = drv ready, 2 = cal ok, 3 = running,
//          -1 = cal failed (encoder read), -2 = cal failed (magnet status), -3 = encoder failed while running
extern volatile int dbgStage;
extern volatile float dbgCalOffset;  // electrical offset found by calibrate()
extern volatile float dbgAngle;      // mechanical angle (rad)
extern volatile float dbgVel;        // velocity (rad/s)


#endif /* INC_DEBUG_H_ */
