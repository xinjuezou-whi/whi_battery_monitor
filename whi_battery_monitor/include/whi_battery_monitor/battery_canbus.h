/******************************************************************
battery with canbus if driver instance for xxx brand

Features:
- battery operation logic for canbus hardware
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

GNU General Public License, check LICENSE for more information.
All text above must be included in any redistribution.

Changelog:
2022-08-01: Initial version
2022-xx-xx: xxx
******************************************************************/
#pragma once
#include "battery_base.h"
#include "canbus.h"

#include <thread>

class BatteryCanbus : public BetteryBase
{
public:
	BatteryCanbus() = delete;
	BatteryCanbus(std::shared_ptr<ros::NodeHandle>& NodeHandle,
		const std::string& BusAddr, uint16_t DeviceAddr, 
		int LowIndex, int HighIndex, std::string Module = "unknown");
	~BatteryCanbus() override;

public:
	// override
	void request() override;
	void publish(void* Data) override;

protected:
	void threadReadCan();

protected:
	std::string module_;
	std::unique_ptr<CanBus> bus_;
	std::uint16_t device_addr_{ 0x01 };
	int low_index_{ 5 };
	int high_index_{ 4 };
	std::thread th_read_;
	std::atomic_bool terminated_{ false };
};
