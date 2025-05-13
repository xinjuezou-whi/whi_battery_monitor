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

static uint16_t crc16(const uint8_t* Data, size_t Length)
{
	uint16_t crc = 0xffff;
	uint16_t polynomial = 0xa001;

	for (size_t i = 0; i < Length; ++i)
	{
		crc ^= Data[i];
		for (int j = 0; j < 8; ++j)
		{
			if ((crc & 0x0001))
			{
				crc = (crc >> 1) ^ polynomial;
			}
			else
			{
				crc >>= 1;
			}
		}
	}

	return crc;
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
		ROS_FATAL_STREAM("failed to open serial " << BusAddr);
	}
}

BatteryModbus::~BatteryModbus()
{
	if (serial_inst_)
	{
		serial_inst_->close();
	}
}

void BatteryModbus::request()
{
	if (serial_inst_)
	{
		if (protocol_ && protocol_->static_commands_map_)
		{
			for (const auto& param : *(protocol_->static_commands_map_))
			{
				if (param.second.variables_map_.empty())
				{
					serial_inst_->write(param.second.data_.data(), param.second.data_.size());
					usleep(param.second.delay_);
				}
				else
				{
					std::vector<uint8_t> data = param.second.data_;
					for (const auto& variable : param.second.variables_map_)
					{
						if (variable.first == "device_addr")
						{
							data[variable.second] = device_addr_;
						}
					}
					uint16_t crc = crc16(data.data(), data.size());
					data.push_back(crc);
					data.push_back(uint8_t(crc >> 8));					
#ifdef DEBUG
					std::cout << "write ";
					for (const auto& it : data)
					{
						std::cout << int(it) << ",";
					}
					std::cout << std::endl;
#endif
					serial_inst_->write(data.data(), data.size());
					usleep(param.second.delay_);
				}
			}

			int tryCount = 0;
			const int MAX_TRY_COUNT = 3;
			size_t count = 0;
			while ((count = serial_inst_->available()) <= 0 && tryCount++ < MAX_TRY_COUNT)
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(50));
			}
			if (tryCount < MAX_TRY_COUNT)
			{
				unsigned char rbuff[count];
				size_t readNum = serial_inst_->read(rbuff, count);
				for (const auto& param : *(protocol_->feedbacks_map_))
				{
#ifdef DEBUG
					std::cout << "read " << readNum << std::endl;
					for (int i = 0; i < readNum; ++i)
					{
						std::cout << int(rbuff[i]) << ",";
					}
					std::cout << std::endl;
#endif
					if (rbuff[0] == param.second.base_addr_)
					{
						uint8_t maxIndex = 0;
						for (const auto& byte : param.second.bytes_)
						{
							if (byte.index_ > maxIndex)
							{
								maxIndex = byte.index_;
							}
						}

						uint16_t value = 0;
						size_t count = param.second.bytes_.size();
						/*
						for (size_t i = 0; i < count - 1; ++i)
						{
							value |= uint8_t(rbuff[param.second.bytes_[i].index_]) <<
								param.second.bytes_[i].shift_.bits_;
						}
						value |= int8_t(rbuff[param.second.bytes_[count - 1].index_]) <<
							param.second.bytes_[count - 1].shift_.bits_;
						value = uint16_t(rbuff[param.second.bytes_[i].index_]);
						*/
						//params_.params_map_[param.first] = value;
						params_.params_map_[param.first] = rbuff[maxIndex];

						if (pub_data_ && tf_broadcaster_)
						{
							// publish the data
							publish(&params_);
						}
					}
				}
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

	if (auto search = params->params_map_.find("read_soc"); search != params->params_map_.end())
	{
		batData.soc = uint16_t(search->second);
		batData.soc = batData.soc > 100 ? 100 : batData.soc;
		batData.state = batData.soc < charge_thresh_ ?
			whi_interfaces::WhiBattery::STA_NEED_CHARGING : batData.state;
	}
	pub_data_->publish(batData);
}

void BatteryModbus::parseProtocol(const std::string& ProtocolConfig)
{
	if (serial_inst_)
	{
		protocol_ = std::make_unique<Protocol>();
		protocol_->parseProtocol(ProtocolConfig);
	}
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

int16_t BatteryModbus::readSoh()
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
