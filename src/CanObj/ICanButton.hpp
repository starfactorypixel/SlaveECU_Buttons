#pragma once
#include <inttypes.h>

class ICanButton
{
	public:
		virtual ~ICanButton() = default;

		virtual void EventOk(uint8_t btn, uint8_t state) = 0;
};
