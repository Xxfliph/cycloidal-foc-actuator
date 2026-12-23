/*
 * can_protocol.h
 *
 *  Created on: Dec 19, 2026
 *      Author: jonny
 */

#ifndef INC_CAN_PROTOCOL_H_
#define INC_CAN_PROTOCOL_H_

#include "main.h"
#include "encoder.h"

HAL_StatusTypeDef startCan();

HAL_StatusTypeDef sendHeartBeat(uint8_t counter, float vbus, Encoder& enc, uint8_t lastCmd);

HAL_StatusTypeDef pollCanRx(uint8_t& lastCmd);

HAL_StatusTypeDef readCanCommand(uint8_t& mode, float& targetVel, float& targetAngle, float& targetIq, float& maxSpeed, float& stiffness, float& damping, uint32_t& lastCmdMs);

HAL_StatusTypeDef sendMotorHeartBeat(uint8_t counter, uint8_t state, float velocity, float targetVel, float iq);

HAL_StatusTypeDef sendAngle(uint8_t counter, uint8_t mode, float angleDeg, float iq);

#endif /* INC_CAN_PROTOCOL_H_ */
