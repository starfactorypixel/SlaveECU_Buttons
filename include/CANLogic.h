#pragma once
#include <CANLibrary.h>
#include <CanObj/CanBlockInfo.hpp>
#include <CanObj/CanBlockCfg.hpp>
#include "CanObj/CanButton.hpp"
#include <CanObj/CanInfoParamFunc.hpp>
#include "CANFunc.h"
#include <DrakePinD.hpp>

extern CAN_HandleTypeDef hcan;
extern bool HAL_CAN_Send(can_object_id_t id, uint8_t *data, uint8_t length);

namespace CANLib
{
	static constexpr uint8_t CFG_CANObjectsCount = 9;
	
	DrakePinD can_rs({GPIOA, GPIO_PIN_15}, DrakePin::OutputOpenDrain, DrakePin::High);
	
	CANManager<CFG_CANObjectsCount> can_manager(&HAL_CAN_Send, &HAL_GetTick, &OnInterruptCtrl);
	
	CanBlockInfo obj_block_info(OnStaticInfoReq, OnDynamicInfoReq);
	CanBlockCfg obj_block_cfg(OnCfgSaveReset, block_cfg_table, block_cfg_table_count);

	CanButton obj_buttonled_1(ButtonsLeds::OnButtonSet);
	CanButton obj_buttonled_2(ButtonsLeds::OnButtonSet);
	CanButton obj_buttonled_3(ButtonsLeds::OnButtonSet);

	template <Analog::port_regular_t port> 
	uint16_t GetPortMv()
	{
		uint16_t adc = Analog::GetRegularValue(port);
		uint16_t mv = Analog::VoltCalcInput.GetmV(adc);
		return mv;
	}

	CanInfoParamFunc<uint16_t> obj_input_1(125, GetPortMv<Analog::PORT_IN1>);
	CanInfoParamFunc<uint16_t> obj_input_2(125, GetPortMv<Analog::PORT_IN2>);
	CanInfoParamFunc<uint16_t> obj_input_3(125, GetPortMv<Analog::PORT_IN3>);
	CanInfoParamFunc<uint16_t> obj_input_4(125, GetPortMv<Analog::PORT_IN4>);
	
	
	void CAN_Enable()
	{
		HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_ERROR | CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE);
		HAL_CAN_Start(&hcan);
		
		can_rs.Off();
		
		return;
	}
	
	void CAN_Disable()
	{
		HAL_CAN_DeactivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_ERROR | CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE);
		HAL_CAN_Stop(&hcan);
		
		can_rs.On();
		
		return;
	}
	
	inline void Setup()
	{
		can_rs.Init();

		uint16_t CAN_BASE_ID = 0x0220;

		can_manager.AddObject(CAN_BASE_ID +  0, obj_block_info);
		can_manager.AddObject(CAN_BASE_ID +  1, obj_block_cfg);
		can_manager.AddObject(CAN_BASE_ID +  4, obj_buttonled_1);
		can_manager.AddObject(CAN_BASE_ID +  5, obj_buttonled_2);
		can_manager.AddObject(CAN_BASE_ID +  6, obj_buttonled_3);
		can_manager.AddObject(CAN_BASE_ID +  7, obj_input_1);
		can_manager.AddObject(CAN_BASE_ID +  8, obj_input_2);
		can_manager.AddObject(CAN_BASE_ID +  9, obj_input_3);
		can_manager.AddObject(CAN_BASE_ID + 10, obj_input_4);

		CAN_Enable();
		
		return;
	}
	
	inline void Loop(uint32_t &current_time)
	{
		can_manager.Processing();
		
		current_time = HAL_GetTick();
		return;
	}
}

ICanBlockInfo &ICanBlockInfoObj = CANLib::obj_block_info;
ICanButton &ICanButton1Obj = CANLib::obj_buttonled_1;
ICanButton &ICanButton2Obj = CANLib::obj_buttonled_2;
ICanButton &ICanButton3Obj = CANLib::obj_buttonled_3;
