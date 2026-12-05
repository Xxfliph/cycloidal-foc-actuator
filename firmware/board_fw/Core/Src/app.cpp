#include "tim.h"
#include "app.h"
#include "main.h"
#include <cstdio>
#include "foc_controller.h"
#include "motor_driver.h"
#include "encoder.h"
#include "PIController.h"
#include "usart.h"
#include "Drv8316.h"
#include "spi.h"
#include "iwdg.h"
#include "adc.h"
#include "fdcan.h"

/*
 * Two flags shared between the nFAULT interrupt and the main code.
 *
 * | flag         | set to true by                         | read by           | meaning when true                |
 * |--------------|----------------------------------------|-------------------|----------------------------------|
 * | faultArmed   | app_main, after bootDriver() succeeds  | the callback      | real faults may now shut down    |
 * | faultLatched | the callback, or the level check       | the blink loop    | a fault happened, driver is off  |
 *
 * volatile = an interrupt can change these, so the compiler must read them
 * from RAM every time instead of reusing an old copy kept in a CPU register.
 * Nothing ever sets them back to false: only a reset clears a fault ("latched").
 */
volatile bool faultArmed = false;    // set by app_main after "drv ready"; read by the callback
volatile bool faultLatched = false;  // set by the callback (or the level check); read by the loop

// Debug values for CubeIDE Live Expressions (only globals show up there)
// dbgStage: 1 = drv ready, 2 = cal ok, 3 = running,
//          -1 = cal failed (encoder read), -2 = cal failed (magnet status), -3 = encoder failed while running
volatile int dbgStage = 0;
volatile float dbgCalOffset = 0.0f;   // electrical offset found by calibrate()
volatile float dbgAngle = 0.0f;       // mechanical angle (rad)
volatile float dbgVel = 0.0f;         // velocity (rad/s)

static constexpr uint32_t CAN_ID_HEARTBEAT = 0x701;
static constexpr uint32_t CAN_ID_CMD = 0x201;   // NEW: laptop -> board test frame
static constexpr uint8_t MODE_STOP = 0;
static constexpr uint8_t MODE_RUN = 1;
static constexpr float CMD_VEL_SCALE = 0.01f;   // rad/s per count in the 0x201 frame
static constexpr float MAX_TARGET_VEL = 30.0f;  // rad/s, clamp for a bad command
static constexpr uint8_t STATE_STOPPED = 0;   // stop command received
static constexpr uint8_t STATE_RUNNING = 1;
static constexpr uint8_t STATE_TIMEOUT = 2;   // no valid command for 250 ms

static constexpr uint8_t MODE_POSITION = 2;
static constexpr float CMD_ANGLE_SCALE = 0.01f;
static constexpr float MAX_TARGET_ANGLE = 180.0f;
static constexpr float DEG_TO_RAD = 0.017453293f;
static constexpr float GEAR_RATIO = 10.0f;
static constexpr float OUTPUT_DIR = -1.0f;
static constexpr float POS_KP = 10.0f;

/*
 * Runs automatically when PB11 (DRV_FAULT = DRV8316 nFAULT) goes from high to low.
 * Chain: PB11 falls -> EXTI15_10_IRQHandler (stm32g4xx_it.c) -> HAL_GPIO_EXTI_IRQHandler
 *        (clears the pending bit) -> this function.
 * ST's copy of this function is "weak" (empty), so the linker uses this one instead.
 * extern "C" keeps the plain C name so ST's C code can find it.
 *
 * Steps:
 * 1. pins 10-15 share one interrupt -> leave if it wasn't the fault pin
 * 2. not armed yet -> leave (at boot, DRV_OFF high can pull nFAULT low: not a real fault)
 * 3. driver off right now: DRV_OFF high (all 6 FETs off), PHASE_EN low (phases Hi-Z)
 *    -> direct register writes, same as HardFault_Handler. myMotorDriver lives inside
 *       app_main, so this function can't see it.
 * 4. leave a note for the main loop
 *
 * No SPI here: the HAL timeout counts with HAL_GetTick(), which only goes up in the TIM6
 * interrupt. TIM6 has the same priority (0), so it can't run while this one is running
 * -> a timeout could never run out. The main loop reads the fault registers instead.
 */
extern "C" void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
	if (pin != DRV_FAULT_Pin) {
		return;
	}
	if (faultArmed == false) {
		return;
	}

	DRV_OFF_GPIO_Port->BSRR = DRV_OFF_Pin;
	PHASE_EN_GPIO_Port->BSRR = PHASE_EN_Pin << 16;
	faultLatched = true;
}

/*
 * This function prints the fault fault flags in words.
 * Note that NPOR is opposite from other flags. For every other flag, 1 means there's a problem. For NPOR, 1 means
 * there's no problem. (the N before it stands for not).
 * printFaults() takes in 8 boxes from readFaults() and sends one line over UART that shows each flag by name with 0 or 1
 * Each value is extracted by shifting its position to 0, then "and"ing it with 1 (0b1) to keep only that box
 */
void printFaults(uint8_t faults) {
	char msg[128];

	uint8_t fault = (faults >> 0) & 0b1;
	uint8_t ot = (faults >> 1) & 0b1;
	uint8_t ovp	= (faults >> 2) & 0b1;
	//NPOR is inverted: 1 = normal, 0 = power-on reset not cleared yet
	uint8_t npor = (faults >> 3) & 0b1;
	uint8_t ocp = (faults >> 4) & 0b1;
	uint8_t spi	= (faults >> 5) & 0b1;
	uint8_t bk = (faults >> 6) & 0b1;

	int len = snprintf(msg, sizeof(msg), "FAULT=%d OT=%d OVP=%d NPOR=%d OCP=%d SPI=%d BK=%d\r\n", fault, ot, ovp, npor, ocp, spi, bk);
	HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
}

//used to print each bit in a register (address is the register number, value is the value of a bit
void printRegister(uint8_t address, uint8_t value) {
	char msg[128];
	int len = snprintf(msg, sizeof(msg), "reg %d = %d%d%d%d%d%d%d%d\r\n", address, (
			value >> 7) & 0b1, (value >> 6) & 0b1, (value >> 5) & 0b1, (value >> 4) & 0b1,
			(value >> 3) & 0b1, (value >> 2) & 0b1, (value >> 1) & 0b1, (value >> 0) & 0b1);
	HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
}

HAL_StatusTypeDef bootDriver(Drv8316& drv, MotorDriver& motor) {
	char msg[128];
	int len = 0;

	if (drv.init() != HAL_OK) {
		len = snprintf(msg, sizeof(msg), "drv init failed\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		return HAL_ERROR;
	}
	len =snprintf(msg, sizeof(msg), "drv init ok\r\n");
	HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);

	//outputs the entire state (8 bits) of registers 3 - 8.
	for(uint8_t address = 3; address <= 8; address++) {
		uint8_t value = 0;
		if (drv.readRegister(address, value) != HAL_OK) {
			len = snprintf(msg, sizeof(msg), "read register failed\r\n");
			HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
			return HAL_ERROR;
		}
		printRegister(address, value);
	}

	motor.start();
	motor.enable();
	//let the driver settle before the next steps
	HAL_Delay(1);

	//read the current flags
	uint8_t faults = 0;
	if (drv.readFaults(faults) != HAL_OK) {
		len =snprintf(msg, sizeof(msg), "read faults failed\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		return HAL_ERROR;
	}
	len =snprintf(msg, sizeof(msg), "before clear: \r\n");
	HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
	printFaults(faults);

	//resets all latched flags, then the chip re-checks everything. Any problem that still happening gets flagged again.
	//flags whose cause is gone stay cleared
	if (drv.clearFaults() != HAL_OK) {
		len =snprintf(msg, sizeof(msg), "clear faults failed\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		return HAL_ERROR;
	}

	//read the persisting flags that remained after clearFaults. The remaining flags are real issues.
	if (drv.readFaults(faults) != HAL_OK) {
		len =snprintf(msg, sizeof(msg), "read faults failed\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		return HAL_ERROR;
	}
	len = snprintf(msg, sizeof(msg), "after clear: \r\n");
	HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
	printFaults(faults);

	if (((faults >> 0) & (0b1)) == 1) {
		len =snprintf(msg, sizeof(msg), "fault still present, driver off\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		return HAL_ERROR;
	}
	len =snprintf(msg, sizeof(msg), "drv ready\r\n");
	HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);

	return HAL_OK;
}

/*
 * Finds the encoder reading that lines up with electrical angle 0, so the FOC math
 * knows where the motor's magnetic field really is.
 * Called once in app_main, after the nFAULT alarm is armed (first time current flows).
 * Returns HAL_OK, or HAL_ERROR after printing which step failed. No shutdown inside:
 * app_main turns the driver off (same pattern as bootDriver).
 *
 * Steps:
 * 1. hold vd = 2.5 V at thetaE = 0 for 1 s -> rotor snaps to a real electrical-0 spot
 * 2. read the encoder (up to 3 tries)
 * 3. check the magnet field strength
 * 4. offset = electrical angle measured there -> save it with setCalibration
 * 5. 0 V on the motor until the control loop starts
 */
volatile float dbgVbus = 0.0f;
volatile int dbgEncStatus = -1;
volatile int dbgCanRxStatus = -1;   // last pollCanRx() result: 0 = OK, 1 = ERROR
volatile uint16_t dbgEncRaw = 0;
volatile uint8_t  dbgEncMag = 0;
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

static constexpr int CAPTURE_LEN = 200;
volatile float capture[CAPTURE_LEN][6]; //column 1 = Ia, column 2 = Ib, column 3 = Ic, column 4 = mechanical angle, column 5 = id, column 6 = iq
volatile int captureIndex = 0;
volatile bool captureDone = false;

MotorDriver* driverPtr = nullptr;
Encoder* encPtr = nullptr;
FocController* focPtr = nullptr;
float currentOffsets[3] = {0.0f, 0.0f, 0.0f};
volatile bool focRunning = false;
volatile float vqCommand = 0.0f;
volatile bool encoderFailed = false;
uint8_t failedReads = 0;
static constexpr uint32_t CAPTURE_START_CALLS = 59000;
static constexpr uint8_t MAX_FAILED_READS = 20;
volatile uint32_t isrCount = 0; //counts interrupt calls, for the every-20th capture
volatile uint32_t dbgIsrMaxCycles = 0;
volatile uint32_t dbgIsrCycles = 0;
volatile uint32_t dbgEncCycles = 0;   // encoder read
volatile uint32_t dbgCurCycles = 0;   // thetaE + currents + Clarke/Park
volatile uint32_t dbgDutyCycles = 0;  // computeDuties + setDuty
static constexpr float MAX_PHASE_CURRENT = 1.5f;  // A, software over-current trip (sense range is +-2.17 A)
volatile bool overCurrent = false;
volatile float dbgTripCurrent = 0.0f;  // the phase current that tripped it

static constexpr bool L_TEST = false;
static constexpr bool SCOPE_TEST = false;
static constexpr float L_TEST_VD = 1.0f;
static constexpr uint32_t L_TEST_START_CALLS = 40000;
static constexpr uint32_t L_TEST_STEP_CALLS = 20;
volatile float lockedThetaE = 0.0f;

static constexpr bool USE_CURRENT_LOOP = true;
static constexpr float CURRENT_KP = 0.45f;
static constexpr float CURRENT_KI = 5300.0f;
static constexpr float CURRENT_DT = 0.00005f;
static constexpr float CURRENT_LIMIT_V = 3.0f;
volatile float iqTarget = 0.0f;
volatile float dbgVd = 0.0f;
volatile float dbgVq = 0.0f;
static constexpr float VQ_AVG_ALPHA = 0.0001f;
volatile float dbgVqAvg = 0.0f;
volatile float dbgIqAvg = 0.0f;

PIController idController(CURRENT_KP, CURRENT_KI, CURRENT_LIMIT_V);
PIController iqController(CURRENT_KP, CURRENT_KI, CURRENT_LIMIT_V);

HAL_StatusTypeDef calibrate(FocController& foc, MotorDriver& motor, Encoder& enc) {
	int len = 0;
	char msg[128];

	static constexpr float HOLD_VD = 2.5f;
	float duty[3];

	// Step 1: all voltage on the d axis (vd = 2.5 V, vq = 0) at thetaE = 0.
	// d = "direct": pulls the rotor to line up, makes no turning force once it's there.
	// 2.5 V because 1.5 V left the rotor ~50 deg electrical off on the dev rig.
	// (FocController's vLimit is 3.0 V, so 2.5 V isn't clamped.)
	foc.computeDuties(HOLD_VD, 0.0f, 0.0f, duty);
	motor.setDuty(duty);

	// Refresh first so the 1 s hold starts with the full 2 s watchdog timeout.
	// 1 s gives the rotor time to swing to the spot and stop.
	HAL_IWDG_Refresh(&hiwdg);
	HAL_Delay(1000);

	/*
	 * Step 2: read the encoder, up to 3 tries.
	 * Why retry: SPI2 is only turned on inside its first transfer, so the clock line moves
	 * from low to idle-high while CS is already low -> the first read after power-up may
	 * fail its CRC. One bad read shouldn't fail calibration.
	 * The loop stops early as soon as readOk becomes true (the "&& !readOk" part).
	 */
	bool readOk = false;
	for (int i = 0; i < 3 && !readOk; i++) {
		if (enc.update() == HAL_OK) {
			readOk = true;
		}
	}

	// All 3 tries failed -> the stored angle is not a real reading -> don't calibrate with it.
	// Checked before the magnet status, because a failed read leaves that stale too.
	if (readOk == false) {
		len = snprintf(msg, sizeof(msg), "cal failed: encoder read\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		dbgStage = -1;
		return HAL_ERROR;
	}

	/*
	 * Step 3: field strength = magnet status bits 1-0 (Mg1 Mg0).
	 * | Mg1 Mg0 | meaning        |
	 * |   0 0   | normal  -> OK  |
	 * |   0 1   | too strong     |
	 * |   1 0   | too weak (gap) |
	 * Shift down by 0, then & 0b11 keeps only bits 1-0 (bit 3 loss-of-track, bit 2 button ignored).
	 * Anything but 0 -> the angle can't be trusted.
	 */
	if (((enc.getMagStatus() >> 0) & 0b11) != 0) {
		len = snprintf(msg, sizeof(msg), "cal failed: magnet status\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		dbgStage = -2;
		return HAL_ERROR;
	}

	/*
	 * Step 4: offset_ is still 0 here, so electricalAngle() gives mech * 11 * direction, wrapped to 0..2pi.
	 * That value IS the offset: after setCalibration, this same rotor position gives thetaE = 0.
	 * Example: mech 1.0 rad -> 11.0 - 6.2832 = 4.7168 -> later 11.0 - 4.7168 = 6.2832 -> wraps to 0.
	 * direction = 1 is a guess for the board (dev rig measured +1).
	 * If the first spin jerks or runs away -> try -1.
	 */
	float offset = foc.electricalAngle(enc.getAngle());
	foc.setCalibration(offset, 1);
	dbgCalOffset = offset;

	// Step 5: vd = vq = 0 -> all three duties equal (0.5) -> no voltage across the windings
	// -> rotor is free and no current flows until the control loop takes over.
	foc.computeDuties(0.0f, 0.0f, 0.0f, duty);
	motor.setDuty(duty);

	len = snprintf(msg, sizeof(msg), "cal ok offset=%d\r\n", static_cast<int>(offset * 1000.0f));
	HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);

	return HAL_OK;
}

/*
 * Waits until the UART has finished sending a background (interrupt-driven) print.
 *
 * Why: HAL sends ONE line at a time, with no queue. HAL_UART_Transmit (blocking) first
 * checks huart1.gState. If a background line is still going out, it returns HAL_BUSY
 * right away and sends NOTHING -> the message is lost, not delayed.
 * The messages that matter most (why the motor stopped) are blocking prints,
 * so they wait here first.
 *
 * | huart1.gState           | meaning                             |
 * |-------------------------|-------------------------------------|
 * | HAL_UART_STATE_READY    | nothing being sent -> safe to print |
 * | anything else (BUSY_TX) | a line is still going out           |
 *
 * Longest wait: one plot line, ~32 chars x 87 us = ~2.8 ms (well under the 2 s watchdog).
 * Only called on the way to a stop, never in the normal control path.
 */
void waitForUart() {
	while (huart1.gState != HAL_UART_STATE_READY) {
	}
}

/*
 * Every "stop forever" ends here. The caller already turned the driver off.
 * No UART anymore, so D4 blinks the stop code: N short blinks, 1 s pause, repeat.
 * 1 adc cal, 2 vbus read, 3 boot, 4 current offsets, 5 vbus out of range,
 * 6 calibration, 7 encoder in the loop, 8 nFAULT, 9 over-current
 * HAL_Delay is fine here (no duties to freeze), longest gap between refreshes is 1 s.
 */
void stopForever(int code) {
	dbgStopCode = code;
	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
	while (true) {
		for (int i = 0; i < code; i++) {
			HAL_IWDG_Refresh(&hiwdg);
			HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
			HAL_Delay(200);
			HAL_IWDG_Refresh(&hiwdg);
			HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
			HAL_Delay(200);
		}
		HAL_IWDG_Refresh(&hiwdg);
		HAL_Delay(1000);
	}
}

/*
* Checked at the start of every pass. The callback already turned the driver off;
* this part does the slow work the interrupt can't do:
* 1. disable() -> sets the same pins through the class, so the object matches the hardware
* 2. print that a fault happened
* 3. read IC Status (register 0) over SPI3 and print each flag (OT, OVP, OCP, ...)
*    -> tells us WHICH fault. NPOR is inverted (1 = normal).
* 4. stop forever. The driver stays off until a reset.
*/
void stopOnFault(Drv8316& drv, MotorDriver& motor) {
	waitForUart();   // a plot line may still be sending -> wait, or the fault message is refused and lost
	char msg[128];
	motor.disable();
	int len = snprintf(msg, sizeof(msg), "nFAULT: driver off (latched)\r\n");
	HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
	uint8_t faults = 0;
	if (drv.readFaults(faults) == HAL_OK) {
		printFaults(faults);
	}
	else {
		len = snprintf(msg, sizeof(msg), "read faults failed\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
	}
	stopForever(8);
}

/*
 * Measures the motor supply voltage (VM) through the ADC. (Voltage, not current.)
 * Why: computeDuties() divides by vbus. Wrong vbus = wrong motor voltage
 *   (code says 12 V, real 15 V -> ask 1.0 V, get 1.25 V).
 * PA3 sees VM / 11 (100k/10k divider). ADC: 0..4095 counts = 0..3.24 V (measured 3V3).
 *   vbus = counts / 4095 x 3.24 x 11   (12 V -> ~1379 counts)
 * Run HAL_ADCEx_Calibration_Start() once at boot first.
 */
HAL_StatusTypeDef readVbus(float& vbus) {
	static constexpr float ADC_MAX_COUNTS = 4095.0f;  // 12-bit
	static constexpr float VDDA_VOLTS = 3.24f;        // ADC reference = 3V3 rail, measured on board A
	static constexpr float VM_DIVIDER = 11.0f;        // R2 100k / R3 10k

	if (HAL_ADC_Start(&hadc1) != HAL_OK) {
		return HAL_ERROR;
	}
	if (HAL_ADC_PollForConversion(&hadc1, 5) != HAL_OK) {
		return HAL_ERROR;
	}

	uint32_t counts = HAL_ADC_GetValue(&hadc1);
	vbus = counts / ADC_MAX_COUNTS * VDDA_VOLTS * VM_DIVIDER;

	return HAL_OK;
}

/*
 * Waits for VM to settle before the one boot reading.
 * Why: a USB-PD trigger gives ~5 V first, then 15 V after negotiating.
 * One early reading caught the 5 V and the 8-20 V check stopped the boot.
 * Reads every 10 ms until VM stays above minVolts for 200 ms (timeout 3 s).
 */
HAL_StatusTypeDef waitForVbus(float minVolts, float& vbus) {
	static constexpr uint32_t SETTLE_MS = 200;
	static constexpr uint32_t TIMEOUT_MS = 3000;
	uint32_t startMs = HAL_GetTick();
	uint32_t aboveSinceMs = startMs;

	while (true) {
		HAL_IWDG_Refresh(&hiwdg);
		if (readVbus(vbus) != HAL_OK) {
			return HAL_ERROR;
		}

		uint32_t now = HAL_GetTick();
		if (vbus < minVolts) {
			aboveSinceMs = now;
		}
		else if (now - aboveSinceMs >= SETTLE_MS) {
			return HAL_OK;
		}

		if (now-startMs >= TIMEOUT_MS) {
			return HAL_TIMEOUT;
		}

		HAL_Delay(10);

	}
}

/*
 * Measures each phase's current-sense reading at ZERO current, so later:
 *   real current = (reading - offset) x ~1.3 mA per count
 * Why: zero isn't exactly 2085 counts (amp error, AVDD 3.30 V vs ADC ref 3.24 V).
 *   A 15-count error would show 20 mA that isn't there.
 * SOx = AVDD/2 + 0.6 V/A x I  ->  0 A = 1.65 V = ~2085 counts.
 * Call after bootDriver(): duty 0 + PHASE_EN high = all low-side FETs on = zero current.
 * Averages 64 readings (3.2 ms). Fails if any phase is more than 200 counts (~0.26 A) off.
 * offsets[3] is filled in directly (an array parameter writes into the caller's array).
 */
HAL_StatusTypeDef measureCurrentOffsets(float offsets[3]) {
	static constexpr int NUM_SAMPLES = 64;
	static constexpr float EXPECTED_ZERO = 2085.0f;   // 1.65 V (AVDD/2) / 3.24 V x 4095
	static constexpr float MAX_ERROR = 200.0f;         // counts, ~0.26 A

	// TIM1 channel 4 (no pin) fires the ADC at count 4249, near the PWM peak,
	// where all low-side FETs are on. Keeps firing every 50 us from now on.
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, __HAL_TIM_GET_AUTORELOAD(&htim1) - 1);

	// ADC: convert SOA, SOB, SOC (injected ranks 1-3) every time TIM1 triggers.
	if (HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK) {
		return HAL_ERROR;
	}
	if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK) {
		return HAL_ERROR;
	}

	uint32_t sums[3] = {0,0,0};

	// Add up 64 fresh sets. Poll waits for all 3 (needs "End of sequence" in CubeMX).
	for(int i = 0; i < NUM_SAMPLES; i++) {
		if (HAL_ADCEx_InjectedPollForConversion(&hadc1, 5) != HAL_OK) {
			return HAL_ERROR;
		}
		sums[0] += HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
		sums[1] += HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
		sums[2] += HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_3);
	}

	// Average AFTER all samples, then check each phase is near 2085.
	for(int j = 0; j < 3; j++) {
		offsets[j] = sums[j] / static_cast<float>(NUM_SAMPLES);
		if (offsets[j] < EXPECTED_ZERO - MAX_ERROR || offsets[j] > EXPECTED_ZERO + MAX_ERROR) {
			return HAL_ERROR;
		}
	}

	return HAL_OK;
}

/*
 * The conversion: The DRV8316 outputs V_SOx = V_REF/2 + 0.6 V/A × I. Since we already measured
 * the zero point (the offset), we only need the slope: amps per count = 3.24V/4095 / 0.6 V/A = 0.001319A
 * I = (reading - offset) * 0.001319A. Example: reading 2130, offset 2075. 55 * 0.001319 A = 0.0725A
 * 
 * Wait for a complete set without blocking. The ADC converts rank 1, then 2 , then 3. If the code reads
 * at random moments, it can catch the set updating halfway through (one value may be old) which would show errors
 * that aren't real. To fix this, when all three are done the ADC sets a flag called JEOS (end of injected sequence)
 * It returns HAL_BUSY if there isn't a new complete set yet (not an error)
 */
HAL_StatusTypeDef readPhaseCurrents(const float offsets[3], float currents[3], float& commonMode) {
	static constexpr float ADC_MAX_COUNTS = 4095.0f;
	static constexpr float VDDA_VOLTS = 3.24f;
	static constexpr float CSA_GAIN = 0.6f;

	if (__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOS) == 0) {
		return HAL_BUSY;
	}

	uint32_t counts[3] = {0, 0, 0};
	counts[0] = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
	counts[1] = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
	counts[2] = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_3);

	__HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JEOS);

	for (int j = 0; j < 3; j++) {
		currents[j] = (counts[j] - offsets[j]) /  ADC_MAX_COUNTS * VDDA_VOLTS / CSA_GAIN;
	}

	//removes the common-mode (the average of the three) from each current. This is because 
	//real currents in a 3-wire motor always add to 0, so subtracting the average of the three
	//only removes error
	commonMode = (currents[0] + currents[1] + currents[2]) / 3.0f;
	for (int j = 0; j < 3; j++) {
		currents[j] -= commonMode;
	}
	return HAL_OK;
}

/*
 * Runs every 50 us when the ADC finishes SOA/SOB/SOC (TIM1 CC4 trigger).
 * encoder -> thetaE -> currents -> Id/Iq -> duties. Capture every 20th call.
 * No delays/prints here. Encoder failure: driver off + flag, main stops.
 */
extern "C" void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef* hadc) {
	uint32_t startCycles = DWT -> CYCCNT; //start the stopwatch

	if (hadc != &hadc1) {
		return;
	}

	if (focRunning == false) {
		return;
	}

	if(SCOPE_TEST) {
		LED_GPIO_Port->BSRR = LED_Pin;
	}
	if(encPtr->update() == HAL_OK) {
		failedReads = 0;
		dbgAngle = encPtr->getAngle();
		dbgVel = encPtr->getVelocity();
	}
	else {
		failedReads ++;
		if (failedReads > MAX_FAILED_READS) {
			driverPtr->disable();
			focRunning = false;
			encoderFailed = true;
		}
		return;
	}
	uint32_t t1 = DWT->CYCCNT;
	dbgEncCycles = t1 - startCycles;

	float thetaE = focPtr->electricalAngle(encPtr->getAngle());
	float vd = 0.0f;
	float vq = vqCommand;

	if(L_TEST) {
		vq = 0.0f;
		if(isrCount < L_TEST_START_CALLS) {
			lockedThetaE = thetaE;
		}
		else {
			thetaE = lockedThetaE;
		}
		if(isrCount >= L_TEST_START_CALLS + L_TEST_STEP_CALLS && !captureDone) {
			vd = L_TEST_VD;
		}
	}



	float currents[3] = {0.0f, 0.0f, 0.0f};
	float commonMode = 0.0f;
	float id = 0.0f;
	float iq= 0.0f;

	if (readPhaseCurrents(currentOffsets, currents, commonMode) == HAL_OK) {
		focPtr->currentsToDq(currents, thetaE, id, iq);
		dbgIa = currents[0];
		dbgIb = currents[1];
		dbgIc = currents[2];
		dbgId = id;
		dbgIq = iq;
		dbgIcommon = commonMode;
		dbgIsum = dbgIa + dbgIb + dbgIc;
		// any phase over the limit -> driver off now, main stops with code 9
		for (int j = 0; j < 3; j++) {
			if (currents[j] > MAX_PHASE_CURRENT || currents[j] < -MAX_PHASE_CURRENT) {
				driverPtr->disable();
				focRunning = false;
				dbgTripCurrent = currents[j];
				overCurrent = true;
				return;
			}
		}

		if (USE_CURRENT_LOOP && !L_TEST) {
			vd = idController.update(0.0f - id, CURRENT_DT);
			vq = iqController.update(iqTarget - iq, CURRENT_DT);
			dbgVd = vd;
			dbgVq = vq;
			dbgVqAvg += VQ_AVG_ALPHA * (vq - dbgVqAvg);
			dbgIqAvg += VQ_AVG_ALPHA * (iq - dbgIqAvg);
		} 
	}
	uint32_t t2 = DWT->CYCCNT;
	dbgCurCycles = t2 - t1;

	float duty[3] = {0.0f, 0.0f, 0.0f};
	focPtr->computeDuties(vd, vq, thetaE, duty);
	driverPtr->setDuty(duty);
	uint32_t t3 = DWT->CYCCNT;
	dbgDutyCycles = t3 - t2;

	isrCount++;

	// L test: every call (50 us rows). Normal runs: every 20th call (1 ms rows).
	bool takeSample = false;
	if (L_TEST == true) {
		if (isrCount >= L_TEST_START_CALLS && captureDone == false) {
			takeSample = true;
		}
	}
	else {
		if (isrCount >= CAPTURE_START_CALLS && isrCount % 20 == 0 && captureDone == false) {
			takeSample = true;
		}
	}

	if (takeSample == true) {
		capture[captureIndex][0] = currents[0];
		capture[captureIndex][1] = currents[1];
		capture[captureIndex][2] = currents[2];
		capture[captureIndex][3] = encPtr->getAngle();
		capture[captureIndex][4] = id;
		capture[captureIndex][5] = iq;

		captureIndex ++;

		if (captureIndex >= CAPTURE_LEN) {
			captureDone = true;
		}
	}

	dbgIsrCycles = DWT->CYCCNT - startCycles;
	if(dbgIsrCycles > dbgIsrMaxCycles) {
		dbgIsrMaxCycles = dbgIsrCycles;
	}

	if (SCOPE_TEST) {
		LED_GPIO_Port->BSRR = LED_Pin << 16; //the << 16 means set the pin to low
	}
}

HAL_StatusTypeDef startCan() {
	char msg[128];
	int len = 0;

	if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
		len = snprintf(msg, sizeof(msg), "can filter failed\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		return HAL_ERROR;
	}
	if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
		len = snprintf(msg, sizeof(msg), "can start failed\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		return HAL_ERROR;	
	}
	
	len = snprintf(msg, sizeof(msg), "can started\r\n");
	HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
	
	return HAL_OK;
}

HAL_StatusTypeDef sendHeartBeat(uint8_t counter, float vbus, Encoder& enc, uint8_t lastCmd) {
	if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) {
		return HAL_BUSY;
	}

	//9 member struct type for FDCAN1. It is essentially a description of the frame
	//alongside the data
	/*
	* there are two types of CAN, classic CAN and CAN-FD. CAN-FD is never but the ESP32's CAN
	* controller only understands classic CAN. So we gotta configure FDCAN so that it isn't used
	*/
	FDCAN_TxHeaderTypeDef header;
	header.Identifier = CAN_ID_HEARTBEAT; // the frame's ID (0x701)
	header.IdType = FDCAN_STANDARD_ID; //11-bit ID
	header.DataLength = FDCAN_DLC_BYTES_8; //the 8 data bytes
	header.ErrorStateIndicator = FDCAN_ESI_ACTIVE; //CAN-FD only; this is the normal value
	header.BitRateSwitch = FDCAN_BRS_OFF; //CAN-FD only; off
	header.FDFormat = FDCAN_CLASSIC_CAN; //classic frame
	header.TxEventFifoControl = FDCAN_NO_TX_EVENTS; //doesn't log sent frames
	header.TxFrameType = FDCAN_DATA_FRAME;
	header.MessageMarker = 0;

	uint8_t data[8] = {0,0,0,0,0,0,0,0};

	uint16_t vbusMv = static_cast<uint16_t>(vbus * 1000.0f);

	//need to split uint16_t into two bytes since CAN transmits in bytes?
	data[0] = counter; //blink counter
	data[1] = ((vbusMv >> 0) & 0b11111111); //vbus low byte
	data[2] = ((vbusMv >> 8) & 0b11111111); //vbus high byte
	data[3] = ((enc.getRawCount() >> 0) & 0b11111111); //encoder count low byte
	data[4] = ((enc.getRawCount() >> 8) & 0b11111111); //encoder count high byte
	data[5] = enc.getMagStatus();
	data[7] = lastCmd;
	if (faultLatched) {
		data[6] = 1;
	}
	else {
		data[6] = 0;
	}

	//HAL_FDCAN_AddMessageToTxFifoQ returns a HAL_StatusTypeDef. The lien does two things at once,
	return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data);
}

/*
*  Recieved frames wait in RX FIFO 0, a queue in FDCAN1 with 3 slots. Nothing leaves the
* queue until the code takes it out. If you don't take them out, it fills up and new frames
* are dropped.
*/
HAL_StatusTypeDef pollCanRx(uint8_t& lastCmd) {
	/*
	* repeat as long as at least one frame is waiting. Each pass takes out on frame, the oldest first
	*/
	while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0) {
		//Empty variables the HAL fills in. Header (ID, length..) and the data bytes
		FDCAN_RxHeaderTypeDef rxHeader;	
		uint8_t rxData[8];

		if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rxHeader, rxData) != HAL_OK) {
			return HAL_ERROR;
		} 
		
		//only frames with the test ID count
		if (rxHeader.Identifier == CAN_ID_CMD) {
			lastCmd = rxData[0];
		}
	}

	return HAL_OK;
}



HAL_StatusTypeDef readCanCommand(uint8_t& mode, float& targetVel, float& targetAngle, float& maxSpeed, uint32_t& lastCmdMs) {
	while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0) {
		FDCAN_RxHeaderTypeDef rxHeader;	
		uint8_t rxData[8];

		if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rxHeader, rxData) != HAL_OK) {
			return HAL_ERROR;
		} 
		
		//only frames with the command ID count
		if (rxHeader.Identifier != CAN_ID_CMD) {
			continue;
		}

		if(rxHeader.DataLength != FDCAN_DLC_BYTES_8) {
			continue;
		}

		if(rxData[0] != MODE_STOP && rxData[0] != MODE_RUN && rxData[0] != MODE_POSITION) {
			continue;
		}

		uint16_t joined = static_cast<uint16_t>(rxData[2] << 8) | static_cast<uint16_t>(rxData[1] << 0);

		int16_t raw = static_cast<int16_t>(joined);


		if (rxData[0] == MODE_POSITION) {
			float angle = raw * CMD_ANGLE_SCALE;
			if (angle > MAX_TARGET_ANGLE) {
				angle = MAX_TARGET_ANGLE;
			}
			else if (angle < -MAX_TARGET_ANGLE) {
				angle  = - MAX_TARGET_ANGLE;
			}
			joined = static_cast<uint16_t>(rxData[4] << 8) | static_cast<uint16_t>(rxData[3] << 0);

			int16_t rawSpeed = static_cast<int16_t>(joined);
			float speed = rawSpeed * CMD_VEL_SCALE;

			if (speed > MAX_TARGET_VEL) {
				speed = MAX_TARGET_VEL;
			}

			if (speed <= 0.0f) {
				continue;
			}

			targetAngle = angle;

			maxSpeed = speed;
		}
		else {
			float vel = raw * CMD_VEL_SCALE;
			//clamp the velocity
			if (vel > MAX_TARGET_VEL) {
				vel = MAX_TARGET_VEL;
			}
			else if (vel < -MAX_TARGET_VEL) {
				vel = -MAX_TARGET_VEL;
			}
			targetVel = vel;
		}

		mode = rxData[0];
		lastCmdMs = HAL_GetTick();
	}

	return HAL_OK;

}

/*
* In motor mode the board secnds 0x701 every 100ms so the laptopt can see its state
* (speed, speed it's aiming for, and the current)
*/
HAL_StatusTypeDef sendMotorHeartBeat(uint8_t counter, uint8_t state, float velocity, float targetVel, float iq) {
	if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) {
		return HAL_BUSY;
	}

	FDCAN_TxHeaderTypeDef header;
	header.Identifier = CAN_ID_HEARTBEAT; // the frame's ID (0x701)
	header.IdType = FDCAN_STANDARD_ID; //11-bit ID
	header.DataLength = FDCAN_DLC_BYTES_8; //the 8 data bytes
	header.ErrorStateIndicator = FDCAN_ESI_ACTIVE; //CAN-FD only; this is the normal value
	header.BitRateSwitch = FDCAN_BRS_OFF; //CAN-FD only; off
	header.FDFormat = FDCAN_CLASSIC_CAN; //classic frame
	header.TxEventFifoControl = FDCAN_NO_TX_EVENTS; //doesn't log sent frames
	header.TxFrameType = FDCAN_DATA_FRAME;
	header.MessageMarker = 0;

	uint8_t data[8] = {0,0,0,0,0,0,0,0};

	int16_t velCounts = static_cast<int16_t>(velocity / CMD_VEL_SCALE);
	int16_t targetCounts = static_cast<int16_t>(targetVel / CMD_VEL_SCALE);
	int16_t iqMa = static_cast<int16_t>(iq * 1000.0f);

	uint16_t velBits = static_cast<uint16_t>(velCounts);
	uint16_t targetBits = static_cast<uint16_t>(targetCounts);
	uint16_t iqBits = static_cast<uint16_t>(iqMa);

	data[0] = counter; //blink counter
	data[1] = state; //vbus low byte
	data[2] = ((velBits >> 0) & 0b11111111); //velocity low byte
	data[3] = ((velBits >> 8) & 0b11111111); //velocity high byte
	data[4] = ((targetBits >> 0) & 0b11111111); //target low byte
	data[5] = ((targetBits >> 8) & 0b11111111); //target high byte
	data[6] = ((iqBits >> 0) & 0b11111111); //current low byte
	data[7] = ((iqBits >> 8) & 0b11111111); //current high byte

	return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data);
}

void app_main() {

	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   // turn on the debug/trace block DWT lives in
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;              // start the cycle counter
	dbgResetFlags = RCC->CSR;          // why the chip last reset
	RCC->CSR |= RCC_CSR_RMVF;          // clear the flags so the next reset is recorded fresh

	static constexpr bool RUN_MOTOR = true;
	static constexpr float VBUS_MIN = 8.0f;
	static constexpr float VBUS_MAX = 20.0f;

	char msg[128];

	// ADC self-calibration: measures the ADC's own small zero error (a few counts) and
	// corrects every later reading. Must run once, before the ADC is first started.
	// Covers all channels: vbus (regular) and SOA/SOB/SOC (injected).
	if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) {
		int len = snprintf(msg, sizeof(msg), "adc cal failed\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		stopForever(1);
	}

	float vbus = 0.0f;
	HAL_StatusTypeDef bootVbusStatus = waitForVbus(VBUS_MIN, vbus);
	if (bootVbusStatus == HAL_ERROR) {
		//HAL_TIMEOUT continues on purpose. The 8-20V check before calibration stops motor mode if VM
		//never got above 8V
		int len = snprintf(msg, sizeof(msg), "vbus read failed\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		stopForever(2);
	}
	int len = snprintf(msg, sizeof(msg), "vbus mV=%d\r\n", static_cast<int>(vbus * 1000.0f));
	HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);

	/*
	* Drv8316 class configures the chip and reads its status. It talks through SPI
	* MotorDriver class runs the power stage: PWM duties + on/off. It talks through TIM1 and the GPIO pins
	* Encoder class reads the MT6701 angle + magnet status and checks the CRC. It talks through SPI2.
	* FocController class is pure math (park/Clarke/SVPWM to create duties). No hardware. (vbus, vlimit, polePairs), vbus matches the real supply
	*/
	Drv8316 myDrv8316(&hspi3, DRV_CS_GPIO_Port, DRV_CS_Pin);
	MotorDriver myMotorDriver(&htim1, DRV_OFF_GPIO_Port, DRV_OFF_Pin, PHASE_EN_GPIO_Port, PHASE_EN_Pin);
	

	Encoder myEncoder(&hspi2, ENC_CS_GPIO_Port, ENC_CS_Pin);
	
	__HAL_SPI_ENABLE(&hspi2);

	FocController myFocController(vbus, 3.0f, 11);

	PIController myPIController(0.3f, 3.0f, 2.0f);   // (kp, ki, outLimit) = your tuned dev-rig gains
	
	float VEL_KP = 0.03f;
	float VEL_KI = 0.6f;
	float VEL_IQ_LIMIT = 0.6f;
	PIController myVelocityIqPI(VEL_KP, VEL_KI, VEL_IQ_LIMIT); //spped loop that uses current loop
	

	if(bootDriver(myDrv8316, myMotorDriver) != HAL_OK) {
		myMotorDriver.disable();
		int len =snprintf(msg, sizeof(msg), "boot failed, driver off\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		stopForever(3);
	}

	dbgStage = 1;
	/*
	 * Arm the fault alarm. bootDriver() has finished: DRV_OFF is low and CLR_FLT has
	 * cleared the boot faults, so from here on nFAULT low means a real fault.
	 *
	 * Level check: the interrupt only runs on a falling EDGE. If nFAULT was already low
	 * before arming, it won't fall again, so no interrupt would ever come.
	 * -> read the pin once now. GPIO_PIN_RESET = pin reads low = fault.
	 */
	faultArmed = true;
	if (HAL_GPIO_ReadPin(DRV_FAULT_GPIO_Port, DRV_FAULT_Pin) == GPIO_PIN_RESET) {
		faultLatched = true;
	}

	if (measureCurrentOffsets(currentOffsets) != HAL_OK) {
		myMotorDriver.disable();
		int len = snprintf(msg, sizeof(msg), "current offsets failed, driver off\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		stopForever(4);
	}
	len = snprintf(msg, sizeof(msg), "offsets A=%d B=%d C=%d\r\n", static_cast<int>(currentOffsets[0]), static_cast<int>(currentOffsets[1]), static_cast<int>(currentOffsets[2]));
	HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);

	if (startCan() != HAL_OK) {
		//startCan() already prints the failure and the blink loop carries on
	}

	focPtr = &myFocController;
	driverPtr = &myMotorDriver;
	encPtr = &myEncoder;

	if (RUN_MOTOR == false) {
		int counter = 0;
		uint8_t lastCmd = 0;
		while (true) {
			if (faultLatched == true) {
				stopOnFault(myDrv8316, myMotorDriver);
			}
			HAL_IWDG_Refresh(&hiwdg);

			HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
			HAL_Delay(1000);

			int len = snprintf(msg, sizeof(msg), "blink %d\r\n", counter);
			HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
			counter++;

			HAL_StatusTypeDef encStatus = myEncoder.update();
			dbgEncStatus = static_cast<int>(encStatus);
			dbgEncRaw = myEncoder.getRawCount();
			dbgEncMag = myEncoder.getMagStatus();

			float currents[3] = {0.0f, 0.0f, 0.0f};
			float commonMode = 0.0f;
			if (readPhaseCurrents(currentOffsets, currents, commonMode) == HAL_OK) {
				dbgIa = currents[0];
				dbgIb = currents[1];
				dbgIc = currents[2];
				dbgIcommon = commonMode;
				dbgIsum = dbgIa + dbgIb + dbgIc;
			}

			len = snprintf(msg, sizeof(msg), "enc status=%d count=%d mag=%d\r\n", static_cast<int>(encStatus), myEncoder.getRawCount(), myEncoder.getMagStatus());
			HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);

			float vbusNow = 0.0f;
			HAL_StatusTypeDef vbusStatus = readVbus(vbusNow);
			dbgVbus = vbusNow;
			len = snprintf(msg, sizeof(msg), "vbus status=%d mV=%d\r\n", static_cast<int>(vbusStatus), static_cast<int>(vbusNow * 1000.0f));
			HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);

			HAL_StatusTypeDef rxStatus = pollCanRx(lastCmd); //a failure will show up as the echo freezing in python
			dbgCanRxStatus = static_cast<int>(rxStatus);

			HAL_StatusTypeDef canStatus = sendHeartBeat((counter >> 0) & 0b11111111, vbusNow, myEncoder, lastCmd);
			len = snprintf(msg, sizeof(msg), "can tx status=%d\r\n", static_cast<int>(canStatus));
			HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		}
	}

	if (vbus < VBUS_MIN || vbus > VBUS_MAX ) {
		myMotorDriver.disable();
		int len = snprintf(msg, sizeof(msg), "vbus out of range, driver off\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		stopForever(5);
	}

	// Calibrate after arming: if the DRV8316 faults during the 1 s hold, the nFAULT
	// interrupt already shuts it down. On failure: driver off, stop forever, keep the
	// watchdog fed so the chip doesn't reset and try again on its own.
	if (calibrate(myFocController, myMotorDriver, myEncoder) != HAL_OK) {
		myMotorDriver.disable();
		int len = snprintf(msg, sizeof(msg), "cal failed, driver off\r\n");
		HAL_UART_Transmit(&huart1, reinterpret_cast<uint8_t*>(msg), len, 10);
		stopForever(6);
	}
	dbgStage = 2;
	//variable declarations for FOC control
	myPIController.reset();
	myVelocityIqPI.reset();


	static constexpr bool USE_VELOCITY_LOOP = true;
	static constexpr float VQ = 1.0f;	
	static constexpr float IQ_TEST = 0.05f;
	static constexpr float STEP_VEL = 10.0f;
	static constexpr uint32_t STEP_DELAY_MS = 3000;
	static constexpr bool USE_CAN_TARGET = true; // false = old hard-coded step (for captures)
	static constexpr uint32_t CMD_TIMEOUT_MS = 250;
	static constexpr uint32_t HEARTBEAT_INTERVAL_MS = 100;
	
	float vq = 0.0f;

	//timer variable declaration
	uint32_t newTime = 0;
	uint32_t oldTime = DWT->CYCCNT;
	uint32_t startMs = HAL_GetTick();
	static constexpr uint32_t CYCLES_PER_MS = 170000;
	static constexpr float CYCLES_PER_SECOND = 170000000.0f;
	float target = 0.0f;

	/*
	* Serial Plotter output without freezing the control loop.
	*
	* Blocking print (HAL_UART_Transmit): CPU waits for every char -> 32 chars = 2.8 ms frozen.
	* Background print (HAL_UART_Transmit_IT): CPU hands over char 1 and returns at once.
	*   UART sends it (87 us) -> interrupt -> HAL's handler hands over the next char (~1 us)
	*   -> ... until the line is done -> gState goes back to READY.
	*   Loop loses ~32 us total, spread out, instead of 2.8 ms in one go.
	*
	* Rules:
	* 1. plotMsg is used ONLY by this print. HAL reads from it in the background while sending,
	*    so writing a new line into it early would mix old and new characters.
	* 2. Only start a print when gState == READY (previous line finished).
	* 3. Every 20 ms: 2.8 ms to send << 20 ms, so the UART is always free by the next one.
	*/
	char plotMsg[64];                                  // only used by the background print
	static constexpr uint32_t PRINT_INTERVAL_MS = 20;  // 50 lines per second
	uint32_t lastPrintMs = HAL_GetTick();

	static constexpr uint32_t BLINK_INTERVAL_MS = 500;
	uint32_t lastBlinkMs = HAL_GetTick();

	uint8_t cmdMode = MODE_STOP;
	float cmdVel = 0.0f;
	float cmdAngle = 0.0f;
	float cmdMaxSpeed = 0.0f;
	uint32_t lastCmdMs = HAL_GetTick();
	uint8_t state = STATE_STOPPED;
	uint8_t prevState = STATE_STOPPED;
	uint8_t heartbeatCounter = 0;
	uint32_t lastHeartbeatMs = HAL_GetTick();

	idController.reset();
	iqController.reset();

	float zeroAngle = myEncoder.getMultiTurnAngle();

	dbgStage = 3;
	focRunning = true;
	__HAL_ADC_ENABLE_IT(&hadc1, ADC_IT_JEOS);

	while (true)
	{
		if (faultLatched == true) {
			stopOnFault(myDrv8316, myMotorDriver);
		}

		if (encoderFailed == true) {
			myMotorDriver.disable();
			dbgStage = -3;
			myPIController.reset();
			myVelocityIqPI.reset();
			stopForever(7);
		}

		if (overCurrent == true) {
			myMotorDriver.disable();
			myPIController.reset();
			myVelocityIqPI.reset();
			stopForever(9);
		}

		HAL_IWDG_Refresh(&hiwdg);

		dbgCanRxStatus = readCanCommand(cmdMode, cmdVel, cmdAngle, cmdMaxSpeed, lastCmdMs);

		if (HAL_GetTick() - lastCmdMs > CMD_TIMEOUT_MS) {
			state = STATE_TIMEOUT;
		}
		else if (cmdMode == MODE_RUN || cmdMode == MODE_POSITION) {
			state = STATE_RUNNING;
		}
		else {
			state = STATE_STOPPED;
		}

		if(state == STATE_RUNNING && prevState != STATE_RUNNING) {
			myPIController.reset();
			myVelocityIqPI.reset();
		}

		prevState = state;

		// Heartbeat: toggle D4 every BLINK_INTERVAL_MS without stopping the loop.
		// (500 ms here vs 1000 ms in the blink loop. Fast blink = motor mode.)
		uint32_t currentTime = HAL_GetTick();
		if (!SCOPE_TEST) {
			if ((currentTime - lastBlinkMs) >= BLINK_INTERVAL_MS) {
				lastBlinkMs = currentTime;
				HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
			}
		}


		newTime = DWT->CYCCNT;
		uint32_t elapsed = newTime-oldTime;
		if (elapsed > CYCLES_PER_MS) {
			oldTime = newTime;

			float motorAngle = myEncoder.getMultiTurnAngle() - zeroAngle;
			dbgOutAngle = OUTPUT_DIR * motorAngle / GEAR_RATIO / DEG_TO_RAD;

			if (USE_CAN_TARGET) {
				if (state == STATE_RUNNING) {
					if (cmdMode == MODE_POSITION) {
						float motorTarget = OUTPUT_DIR * GEAR_RATIO * cmdAngle * DEG_TO_RAD;
						target = POS_KP * (motorTarget - motorAngle);
						if (target > cmdMaxSpeed) {
							target = cmdMaxSpeed;
						}
						else if (target < -cmdMaxSpeed) {
							target = -cmdMaxSpeed;
						}
					}
					else {
						target = cmdVel;
					}
				}
				else {
					target = 0.0f;
				}
			}
			else {
				if (HAL_GetTick()-startMs <	STEP_DELAY_MS) {
					target = 0.0f;
				}
				else {
					target = STEP_VEL;
				}
			}

			if (USE_CAN_TARGET && state != STATE_RUNNING) {
				iqTarget = 0.0f;
				vqCommand = 0.0f;
			}
			else {
				float dt = elapsed/CYCLES_PER_SECOND;
				float error = target - myEncoder.getVelocity();
				vq = myPIController.update(error, dt);
				if (USE_CURRENT_LOOP) {
					if(USE_VELOCITY_LOOP) {
						iqTarget = myVelocityIqPI.update(error, dt);
					}
					else {
						iqTarget = IQ_TEST;
					}
				}
				else {
					if (USE_VELOCITY_LOOP == true) {
						vqCommand = vq;
					}
					else {
						vqCommand = VQ;
					}
				}

			}
		}

		if (HAL_GetTick() - lastHeartbeatMs >= HEARTBEAT_INTERVAL_MS) {
			lastHeartbeatMs = HAL_GetTick();
			sendMotorHeartBeat(heartbeatCounter, state, myEncoder.getVelocity(), target, dbgIq);
			heartbeatCounter++;
		}

		// Every 20 ms, if the previous line has finished: write a new line into plotMsg,
		// start sending it in the background, and carry on with the loop straight away.
		// With USE_VELOCITY_LOOP = false, vq is the PI's output, not the applied VQ -> ignore it.
		if (HAL_GetTick() - lastPrintMs >= PRINT_INTERVAL_MS) {
			if (huart1.gState == HAL_UART_STATE_READY) {
				lastPrintMs = HAL_GetTick();
				int len = snprintf(plotMsg, sizeof(plotMsg), "target:%d vel:%d vq:%d\r\n",
						static_cast<int>(target * 1000.0f),
						static_cast<int>(myEncoder.getVelocity() * 1000.0f),
						static_cast<int>(vq * 1000.0f));
				HAL_UART_Transmit_IT(&huart1, reinterpret_cast<uint8_t*>(plotMsg), len);
			}
		}
	}
}

