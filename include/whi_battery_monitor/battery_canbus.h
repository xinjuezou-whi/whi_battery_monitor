/******************************************************************
battery with CAN bus IF driver instance for xxx brand

Features:
- battery operation logic for canbus hardware
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

Apache License Version 2.0, check LICENSE for more information.
All text above must be included in any redistribution.

Changelog:
2022-08-01: Initial version
2025-07-25: Migrate from ROS 1 by Yuhang Su
2025-xx-xx: xxx
******************************************************************/
#pragma once
#include "battery_base.h"
#include "canbus.h"
#include <whi_motion_hw_interface/protocol_def.h>

#include <thread>

class BatteryCanbus : public BetteryBase
{
public:
	BatteryCanbus() = delete;
	BatteryCanbus(std::shared_ptr<rclcpp::Node>& NodeHandle,
		const std::string& BusAddr, uint32_t DeviceAddr, std::string Module = "unknown");
	~BatteryCanbus() override;

public:
	// override
	void request() override;
	void publish(void* Data) override;
	void parseProtocol(const std::string& ProtocolConfig) override;
	int16_t readSoc() override;
	int16_t readSoh() override;
	int16_t readState() override;

protected:
	void threadRead();

protected:
	std::string module_;
	std::unique_ptr<CanBus> bus_;
	uint32_t device_addr_{ 0x01 };
	std::thread th_read_;
	std::atomic_bool terminated_{ false };
	std::unique_ptr<Protocol> protocol_{ nullptr };
	OperatingParams params_;
};
