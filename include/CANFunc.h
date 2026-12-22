#pragma once
#include <inttypes.h>
#include <CUtils.h>

extern CAN_HandleTypeDef hcan;

namespace CANLib
{

	void OnInterruptCtrl(bool enable)
	{
		if(enable)
			__HAL_CAN_ENABLE_IT(&hcan, CAN_IT_TX_MAILBOX_EMPTY);
		else
			__HAL_CAN_DISABLE_IT(&hcan, CAN_IT_TX_MAILBOX_EMPTY);
	}

	void OnStaticInfoReq(CanBlockInfo::block_info_static_t &data)
	{
		data.hw_ver = About::board_ver;
		data.hw_type = About::board_type;
		data.can_ver = About::can_ver;
		data.sw_ver = About::soft_ver;
		memcpy(data.sn, About::sn, sizeof(data.sn));
		memcpy(data.features, (const uint8_t *)&About::features, sizeof(data.features));

		return;
	}

	void OnDynamicInfoReq(CanBlockInfo::block_info_dynamic_t &data)
	{
		data.uptime = HAL_GetTick();
		data.voltage = Analog::GetInsideVoltage();
		data.current = Analog::GetInsideCurrent();
		data.temperature = Analog::GetInsideTemperature();

		return;
	}

	uint8_t tmp_dummy = 1;
	static const CanBlockCfg::cfg_item_t block_cfg_table[] =
	{
		{1, &tmp_dummy},
	};

	static const CanBlockCfg::cmd_item_t block_cmd_table[] = 
	{
		{1, [](uint8_t cmd_id){ /*Config::Commit();*/ } },
	};

};