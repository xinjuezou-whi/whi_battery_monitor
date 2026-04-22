/******************************************************************
battery with modbus IF driver instance for xxx brand

Features:
- battery operation logic for modbus hardware
- xxx

Dependencies:
- sudo apt install ros-<ros distro>-serial
- sudo usermod -a -G dialout <user name>, then reboot

Written by Xinjue Zou, xinjue.zou@outlook.com

Apache License Version 2.0, check LICENSE for more information.
All text above must be included in any redistribution.

Changelog:
2023-10-25: Initial version
2025-07-25: Migrate from ROS 1 by Yuhang Su
2025-xx-xx: xxx
******************************************************************/
#pragma once
#include "battery_base.h"
#include <whi_motion_hw_interface/protocol_def.h>
#include <whi_interfaces/srv/whi_srv_mod_bus.hpp>

#include <serial/serial.h>

#include <thread>

class BatteryModbus : public BetteryBase
{
public:
	BatteryModbus() = delete;
	BatteryModbus(std::shared_ptr<rclcpp::Node>& NodeHandle,
		uint32_t DeviceAddr, const std::string& Service, const std::string& Module = "unknown");
	BatteryModbus(std::shared_ptr<rclcpp::Node>& NodeHandle,
		const std::string& BusAddr, uint32_t DeviceAddr, int Baudrate, const std::string& Module = "unknown");
	~BatteryModbus() override;

public:
	// override
	void request() override;
	void publish(void* Data) override;
	void parseProtocol(const std::string& ProtocolConfig) override;
	int16_t readSoc() override;
	int16_t readSoh() override;
	int16_t readState() override;

protected:
	bool stand_alone_{ false };
	std::string module_;
	uint32_t device_addr_{ 0x01 };
	int baudrate_{ 9600 };
	std::unique_ptr<serial::Serial> serial_inst_{ nullptr };
	rclcpp::Client<whi_interfaces::srv::WhiSrvModBus>::SharedPtr modbus_client_{ nullptr };
	std::unique_ptr<Protocol> protocol_{ nullptr };
	OperatingParams params_;
};
