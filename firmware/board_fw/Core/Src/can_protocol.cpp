/*
 * can_protocol.cpp
 *
 *  Created on: Dec 19, 2026
 *      Author: jonny
 */


#include "can_protocol.h"
#include "fdcan.h"
#include "app_config.h"

extern volatile bool faultLatched;   // defined in app.cpp, read by sendHeartBeat

HAL_StatusTypeDef startCan() {
	if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
		return HAL_ERROR;
	}
	if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
		return HAL_ERROR;	
	}
	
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
*  Received frames wait in RX FIFO 0, a queue in FDCAN1 with 3 slots. Nothing leaves the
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

HAL_StatusTypeDef readCanCommand(uint8_t& mode, float& targetVel, float& targetAngle, float& targetIq, float& maxSpeed, float& stiffness, float& damping, uint32_t& lastCmdMs) {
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

		if(rxData[0] != MODE_STOP && rxData[0] != MODE_RUN && rxData[0] != MODE_POSITION && rxData[0] != MODE_TORQUE && rxData[0] != MODE_IMPEDANCE) {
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
        else if (rxData[0] == MODE_TORQUE) {
            float iq = raw*CMD_IQ_SCALE;
            if (iq > MAX_TARGET_IQ) {
                iq = MAX_TARGET_IQ;
            }
            else if (iq < -MAX_TARGET_IQ) {
                iq = -MAX_TARGET_IQ;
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

            targetIq = iq;
            maxSpeed = speed;


        }
		else if (rxData[0] == MODE_IMPEDANCE) {
			float angle = raw * CMD_ANGLE_SCALE;
			if (angle > MAX_TARGET_ANGLE) {
				angle = MAX_TARGET_ANGLE;
			}
			else if (angle < -MAX_TARGET_ANGLE) {
				angle  = - MAX_TARGET_ANGLE;
			}

			joined = static_cast<uint16_t>(rxData[4] << 8) | static_cast<uint16_t>(rxData[3] << 0);

            int16_t rawK = static_cast<int16_t>(joined);
            float k = rawK * CMD_K_SCALE;

			joined = static_cast<uint16_t>(rxData[6] << 8 | static_cast<uint16_t>(rxData[5]));

			int16_t rawD = static_cast<int16_t>(joined);
			float d = rawD * CMD_D_SCALE;

			if (k < 0 || d < 0) {
				continue;
			}
			if(k > MAX_STIFFNESS) {
				k = MAX_STIFFNESS;
			}
			if(d > MAX_DAMPING) {
				d = MAX_DAMPING;
			}

			targetAngle = angle;
			stiffness = k;
			damping = d;
			maxSpeed = MAX_TARGET_VEL;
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
* In motor mode the board sends 0x701 every 100ms so the laptop can see its state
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
	data[1] = state; //state
	data[2] = ((velBits >> 0) & 0b11111111); //velocity low byte
	data[3] = ((velBits >> 8) & 0b11111111); //velocity high byte
	data[4] = ((targetBits >> 0) & 0b11111111); //target low byte
	data[5] = ((targetBits >> 8) & 0b11111111); //target high byte
	data[6] = ((iqBits >> 0) & 0b11111111); //current low byte
	data[7] = ((iqBits >> 8) & 0b11111111); //current high byte

	return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data);
}

HAL_StatusTypeDef sendAngle(uint8_t counter, uint8_t mode, float angleDeg, float iq) {
	if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) {
		return HAL_BUSY;
	}

	FDCAN_TxHeaderTypeDef header;
	header.Identifier = CAN_ID_ANGLE; // the frame's ID (0x702)
	header.IdType = FDCAN_STANDARD_ID; //11-bit ID
	header.DataLength = FDCAN_DLC_BYTES_8; //the 8 data bytes
	header.ErrorStateIndicator = FDCAN_ESI_ACTIVE; //CAN-FD only; this is the normal value
	header.BitRateSwitch = FDCAN_BRS_OFF; //CAN-FD only; off
	header.FDFormat = FDCAN_CLASSIC_CAN; //classic frame
	header.TxEventFifoControl = FDCAN_NO_TX_EVENTS; //doesn't log sent frames
	header.TxFrameType = FDCAN_DATA_FRAME;
	header.MessageMarker = 0;

	uint8_t data[8] = {0,0,0,0,0,0,0,0};

	int32_t angleCounts = static_cast<int32_t>(angleDeg / CMD_ANGLE_SCALE);
	int16_t iqMa = static_cast<int16_t>(iq * 1000.0f);

	uint32_t angleBits = static_cast<uint32_t>(angleCounts);
	uint16_t iqBits = static_cast<uint16_t>(iqMa);

	data[0] = counter; //blink counter
	data[1] = mode; //mode
	data[2] = ((angleBits >> 0) & 0b11111111); //angle byte 0 (lowest)
	data[3] = ((angleBits >> 8) & 0b11111111); //angle byte 1
	data[4] = ((angleBits >> 16) & 0b11111111); //angle byte 2
	data[5] = ((angleBits >> 24) & 0b11111111); //angle byte 3 (highest)
	data[6] = ((iqBits >> 0) & 0b11111111); //current low byte
	data[7] = ((iqBits >> 8) & 0b11111111); //current high byte

	return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data);
}