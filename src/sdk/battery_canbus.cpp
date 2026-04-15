/******************************************************************
battery with CAN bus IF driver instance for xxx brand

Features:
- battery operation logic for canbus hardware
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

Apache License Version 2.0, check LICENSE for more information.
All text above must be included in any redistribution.

******************************************************************/
#include "whi_battery_monitor/battery_canbus.h"

BatteryCanbus::BatteryCanbus(std::shared_ptr<rclcpp::Node>& NodeHandle, 
	const std::string& BusAddr, uint32_t DeviceAddr, std::string Module/* = "unknown"*/)
	: BetteryBase(NodeHandle), module_(Module)
	, bus_(std::make_unique<CanBus>(BusAddr)), device_addr_(DeviceAddr)
{
	if (bus_)
	{
		bus_->open();
		protocol_ = std::make_unique<Protocol>();

		// spawn the read thread
		th_read_ = std::thread(std::bind(&BatteryCanbus::threadRead, this));
	}
}

BatteryCanbus::~BatteryCanbus()
{
	terminated_.store(true);
	if (th_read_.joinable())
	{
		th_read_.join();
	}

	if (bus_ && bus_->isOpen())
	{
		bus_->close();
	}
}

void BatteryCanbus::request()
{
	if (bus_ && protocol_)
	{
		std::vector<std::string> family;
		Protocol::ComposedCommandsList dataList;
		int count = protocol_->composeCommand(family, params_, dataList);
		for (const auto& it : dataList)
		{
			bus_->write(it.first + device_addr_, it.second.size(), it.second.data());
		}

		if (protocol_->static_commands_map_)
		{
			for (const auto& param : *(protocol_->static_commands_map_))
			{
				uint32_t addr = param.second.is_absolute_base_ ?
					param.second.base_addr_ : param.second.base_addr_ + device_addr_;
				bus_->write(addr, param.second.data_.size(), param.second.data_.data());
			}
		}
	}
}

void BatteryCanbus::publish(void* Data)
{
	whi_interfaces::msg::WhiBattery batData;
	batData.header.stamp = node_handle_->get_clock()->now();
	batData.header.frame_id = frame_id_;

	auto params = (OperatingParams*)Data;
	if (auto search = params->params_map_.find("read_state"); search != params->params_map_.end())
	{
		batData.state = search->second > 0 ?
			whi_interfaces::msg::WhiBattery::STA_CHARGING : whi_interfaces::msg::WhiBattery::STA_NORMAL;
	}
	if (auto search = params->params_map_.find("read_soc"); search != params->params_map_.end())
	{
		batData.soc = uint16_t(search->second);
		batData.soc = batData.soc > 110 ? 110 : batData.soc;
		batData.state = batData.soc < charge_thresh_ ?
			whi_interfaces::msg::WhiBattery::STA_NEED_CHARGING : batData.state;
	}

	pub_data_->publish(batData);
}

void BatteryCanbus::parseProtocol(const std::string& ProtocolConfig)
{
	if (bus_)
	{
		protocol_->parseProtocol(ProtocolConfig);
	}
}

int16_t BatteryCanbus::readSoc()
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

int16_t BatteryCanbus::readSoh()
{
	std::lock_guard<std::mutex> lock(soc_mtx_);
	if (auto search = params_.params_map_.find("read_soh"); search != params_.params_map_.end())
	{
		return search->second;
	}
	else
	{
		return -1;
	}
}

int16_t BatteryCanbus::readState()
{
	std::lock_guard<std::mutex> lock(soc_mtx_);
	if (auto search = params_.params_map_.find("read_state"); search != params_.params_map_.end())
	{
		return search->second;
	}
	else
	{
		return whi_interfaces::msg::WhiBattery::STA_NORMAL;
	}
}

void BatteryCanbus::threadRead()
{
	const int DATA_LEN = 8;
	const int DATA_LEN_MIN = 4;

	while (!terminated_.load())
	{
		uint32_t id = 0;
		uint8_t read[DATA_LEN] = { 0 };
		if (protocol_ && protocol_->feedbacks_map_ && bus_ && bus_->eventTriggered(id, read) >= DATA_LEN_MIN)
		{
			for (const auto& param : *(protocol_->feedbacks_map_))
			{
				uint32_t addr = param.second.is_absolute_base_ ?
					param.second.base_addr_ : param.second.base_addr_ + device_addr_;
				if (id == addr)
				{
					int16_t value = 0;
					size_t count = param.second.bytes_.size();
					for (size_t i = 0; i < count - 1; ++i)
					{
						value |= uint8_t(read[param.second.bytes_[i].index_]) <<
							param.second.bytes_[i].shift_.bits_;
					}
					value |= int8_t(read[param.second.bytes_[count - 1].index_]) <<
						param.second.bytes_[count - 1].shift_.bits_;

					value = value * param.second.multiplier_ + param.second.additioner_;
					{
						std::lock_guard<std::mutex> lock(soc_mtx_);
						params_.params_map_[param.first] = value;
					}
					
				}
			}

			if (pub_data_ && tf_broadcaster_)
			{
				// publish the data
				publish(&params_);
			}

#ifdef DEBUG
			std::cout << "val " << val << " raw " << int(read[5]) << " " << int(read[4]) << std::endl;
#endif
		}
	}
}
