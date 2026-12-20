/*
 * debug.cpp
 *
 *  Created on: Dec 20, 2026
 *      Author: jonny
 */

 #include "debug.h"

volatile float dbgVd = 0.0f;
volatile float dbgVq = 0.0f;
volatile float dbgVqAvg = 0.0f;
volatile float dbgIqAvg = 0.0f;
volatile float dbgTripCurrent = 0.0f;  // the phase current that tripped it
volatile uint32_t isrCount = 0; //counts interrupt calls, for the every-20th capture
volatile uint32_t dbgIsrMaxCycles = 0;
volatile uint32_t dbgIsrCycles = 0;
volatile uint32_t dbgEncCycles = 0;   // encoder read
volatile uint32_t dbgCurCycles = 0;   // thetaE + currents + Clarke/Park
volatile uint32_t dbgDutyCycles = 0;  // computeDuties + setDuty
volatile float capture[CAPTURE_LEN][6]; //column 1 = Ia, column 2 = Ib, column 3 = Ic, column 4 = mechanical angle, column 5 = id, column 6 = iq
volatile int captureIndex = 0;
volatile bool captureDone = false;
//phase currents (A) and their sum
volatile float dbgIa = 0.0f;
volatile float dbgIb = 0.0f;
volatile float dbgIc = 0.0f;
volatile float dbgIsum = 0.0f;
volatile float dbgIcommon = 0.0f;
volatile float dbgId = 0.0f;
volatile float dbgIq = 0.0f;
volatile float dbgOutAngle = 0.0f; // output angle (deg) from the zero
volatile int dbgStopCode = 0; // which stop the board ended in (0 = still running), see stopForever()
volatile uint32_t dbgResetFlags = 0;// RCC->CSR copied at boot: why the chip last reset
volatile float dbgVbus = 0.0f;
volatile int dbgEncStatus = -1;
volatile int dbgCanRxStatus = -1;   // last pollCanRx() result: 0 = OK, 1 = ERROR
volatile uint16_t dbgEncRaw = 0;
volatile uint8_t  dbgEncMag = 0;
volatile uint8_t dbgFaults = 0;
// Debug values for CubeIDE Live Expressions (only globals show up there)
// dbgStage: 1 = drv ready, 2 = cal ok, 3 = running,
//          -1 = cal failed (encoder read), -2 = cal failed (magnet status), -3 = encoder failed while running
volatile int dbgStage = 0;
volatile float dbgCalOffset = 0.0f;   // electrical offset found by calibrate()
volatile float dbgAngle = 0.0f;       // mechanical angle (rad)
volatile float dbgVel = 0.0f;         // velocity (rad/s)
