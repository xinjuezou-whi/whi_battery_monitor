/******************************************************************
battery with modbus IF driver instance for xxx brand

Features:
- battery operation logic for modbus hardware
- xxx

Dependencies:
- sudo apt install ros-<ros distro>-serial
- sudo usermod -a -G dialout <user name>, the reboot

Written by Xinjue Zou, xinjue.zou@outlook.com

Apache License Version 2.0, check LICENSE for more information.
All text above must be included in any redistribution.

******************************************************************/
#include "whi_battery_monitor/battery_modbus.h"

static uint8_t checksum(const uint8_t* Data, size_t Length)
{
	uint8_t checksum = 0;
	for (size_t i = 0; i < Length; ++i)
	{
		checksum += Data[i];
	}

	return checksum;
}

BatteryModbus::BatteryModbus(std::shared_ptr<ros::NodeHandle>& NodeHandle, 
	const std::string& BusAddr, uint32_t DeviceAddr, int Baudrate, std::string Module/* = "unknown"*/)
	: BetteryBase(NodeHandle), module_(Module)
	, device_addr_(DeviceAddr), baudrate_(Baudrate)
{
	// serial
	try
	{
		serial_inst_ = std::make_unique<serial::Serial>(BusAddr, baudrate_, serial::Timeout::simpleTimeout(500));
	}
	catch (serial::IOException& e)
	{
		ROS_FATAL_STREAM_NAMED("failed to open serial %s", BusAddr.c_str());
	}
}

BatteryModbus::~BatteryModbus()
{
	terminated_.store(true);
	if (th_read_.joinable())
	{
		th_read_.join();
	}

	if (serial_inst_)
	{
		serial_inst_->close();
	}
}

void BatteryModbus::request()
{
	// if (bus_)
	{
		uint32_t baseAddr = 0;
        std::vector<uint8_t> data;
		int frameType = protocol_->composeCommand("request", params_, baseAddr, data);
		if (frameType != Protocol::FRAME_NONE)
		{
			uint32_t addr = baseAddr + device_addr_;
			size_t len = sizeof(data);
			if (frameType == Protocol::FRAME_REMOTE)
			{
				len = 1;
			}
			// bus_->write(addr, len, data.data());
		}

		if (protocol_->static_commands_map_)
		{
			for (const auto& param : *(protocol_->static_commands_map_))
			{
				uint32_t addr = param.second.is_absolute_base_ ?
					param.second.base_addr_ : param.second.base_addr_ + device_addr_;
				// bus_->write(addr, param.second.data_.size(), param.second.data_.data());
			}
		}
	}
}

void BatteryModbus::publish(void* Data)
{
	whi_interfaces::WhiBattery batData;
	batData.header.stamp = ros::Time::now();
	batData.header.frame_id = frame_id_;
	batData.header.seq = seq_++;

	auto params = (OperatingParams*)Data;
	if (auto search = params->params_map_.find("read_state"); search != params->params_map_.end())
	{
		batData.state = search->second > 0 ?
			whi_interfaces::WhiBattery::STA_CHARGING : whi_interfaces::WhiBattery::STA_NORMAL;
	}
	if (auto search = params->params_map_.find("read_soc"); search != params->params_map_.end())
	{
		batData.soc = uint16_t(search->second);
		batData.soc = batData.soc > 110 ? 110 : batData.soc;
		batData.state = batData.soc < charge_thresh_ ?
			whi_interfaces::WhiBattery::STA_NEED_CHARGING : batData.state;
	}
	pub_data_->publish(batData);
}

void BatteryModbus::parseProtocol(const std::string& ProtocolConfig)
{
	// if (bus_)
	// {
	// 	protocol_->parseProtocol(ProtocolConfig);
	// }
}

int16_t BatteryModbus::readSoc()
{
	std::lock_guard<std::mutex> lock(soc_mtx_);
	if (auto search = params_.params_map_.find("read_soc"); search != params_.params_map_.end())
	{
		return search->second;
	}
	else
	{
		return -1;
	}
}

void BatteryModbus::threadRead()
{
	const int DATA_LEN = 8;
	const int DATA_LEN_MIN = 4;

	while (!terminated_.load())
	{
		uint32_t id = 0;
		uint8_t read[DATA_LEN] = { 0 };
// 		if (/*bus_ &&*/ protocol_->feedback_map_ /*&& bus_->eventTriggered(id, read) >= DATA_LEN_MIN*/)
// 		{
// 			for (const auto& param : *(protocol_->feedback_map_))
// 			{
// 				uint32_t addr = param.second.is_absolute_base_ ?
// 					param.second.base_addr_ : param.second.base_addr_ + device_addr_;
// 				if (id == addr)
// 				{
// 					int16_t value = 0;
// 					size_t count = param.second.bytes_.size();
// 					for (size_t i = 0; i < count - 1; ++i)
// 					{
// 						value |= uint8_t(read[param.second.bytes_[i].index_]) <<
// 							param.second.bytes_[i].shift_.bits_;
// 					}
// 					value |= int8_t(read[param.second.bytes_[count - 1].index_]) <<
// 						param.second.bytes_[count - 1].shift_.bits_;

// 					value = value * param.second.multiplier_ + param.second.additioner_;
// 					{
// 						std::lock_guard<std::mutex> lock(soc_mtx_);
// 						params_.params_map_[param.first] = value;
// 					}
					
// 				}
// 			}

// 			if (pub_data_ && tf_broadcaster_)
// 			{
// 				// publish the data
// 				publish(&params_);
// 			}

// #ifdef DEBUG
// 			std::cout << "val " << val << " raw " << int(read[5]) << " " << int(read[4]) << std::endl;
// #endif
// 		}
	}
}
