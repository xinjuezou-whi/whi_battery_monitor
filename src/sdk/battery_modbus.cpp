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

#include <unistd.h>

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

BatteryModbus::BatteryModbus(std::shared_ptr<rclcpp::Node>& NodeHandle,
	uint32_t DeviceAddr,const std::string& Service,
	const std::string& Module/* = "unknown"*/)
	: BetteryBase(NodeHandle), module_(Module)
	, stand_alone_(false), device_addr_(DeviceAddr)
{
	modbus_client_ = node_handle_->create_client<whi_interfaces::srv::WhiSrvModBus>(Service);
}

BatteryModbus::BatteryModbus(std::shared_ptr<rclcpp::Node>& NodeHandle, 
	const std::string& BusAddr, uint32_t DeviceAddr, int Baudrate,
	const std::string& Module/* = "unknown"*/)
	: BetteryBase(NodeHandle), module_(Module)
	, stand_alone_(true), device_addr_(DeviceAddr), baudrate_(Baudrate)
{
	// serial
	try
	{
		serial_inst_ = std::make_unique<serial::Serial>(BusAddr, baudrate_, serial::Timeout::simpleTimeout(3000));
	}
	catch (serial::IOException& e)
	{
		RCLCPP_FATAL(node_handle_->get_logger(), "\033[1;31mfailed to open serial %d\033[0m", BusAddr);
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
		try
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
		std::cout << std::dec << int(it) << ",";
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
					std::this_thread::sleep_for(std::chrono::milliseconds(200));
				}
				if (tryCount < MAX_TRY_COUNT)
				{
					unsigned char rbuff[count];
					size_t readNum = serial_inst_->read(rbuff, count);
					for (const auto& param : *(protocol_->feedbacks_map_))
					{
#ifndef DEBUG
	std::cout << "read " << readNum << std::endl;
	for (int i = 0; i < readNum; ++i)
	{
		std::cout << std::hex << int(rbuff[i]) << ",";
	}
	std::cout << std::endl;
#endif
						uint8_t addr = param.second.is_absolute_base_ ?
							uint8_t(param.second.base_addr_) : uint8_t(device_addr_ + param.second.base_addr_);
						if (rbuff[0] == addr)
						{
							int value = 0;
							for (const auto& byte : param.second.bytes_)
							{
								if (byte.index_ < count)
								{
									value |= int8_t(rbuff[byte.index_] << byte.shift_.bits_);
								}
							}
							{
								std::unique_lock lk(soc_mtx_);
							}
							params_.params_map_[param.first] = value;

							publish(&params_);
						}
					}
				}
			}
		}
		catch (const serial::IOException& e) 
		{
			RCLCPP_FATAL_STREAM(node_handle_->get_logger(), "\033[1;31" << "battery IO Exception: " <<
				e.what() << "\033[0m");
		}
		catch (const serial::SerialException& e) 
		{
			RCLCPP_FATAL_STREAM(node_handle_->get_logger(), "\033[1;31" << "battery Serial Exception: " <<
				e.what() << "\033[0m");
		}
	}
	else
	{
        if (modbus_client_)
        {
			if (protocol_ && protocol_->static_commands_map_)
			{
				auto request = std::make_shared<whi_interfaces::srv::WhiSrvModBus::Request>();

				for (const auto& param : *(protocol_->static_commands_map_))
				{
					request->instance.device = param.second.data_[0];
					request->instance.func = param.second.data_[1];

					if (param.second.variables_map_.empty())
					{
						request->instance.data = std::vector<uint8_t>(param.second.data_.begin() + 2, param.second.data_.end());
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

						request->instance.crc_size = 0;
						request->instance.data = std::vector<uint8_t>(data.begin() + 2, data.end());
					}

					modbus_client_->async_send_request(
						request,
						[this, request](rclcpp::Client<whi_interfaces::srv::WhiSrvModBus>::SharedFuture future)
						{
							if (future.get()->result)
							{
								for (const auto& param : *(protocol_->feedbacks_map_))
								{
									int value = 0;
									for (const auto& byte : param.second.bytes_)
									{
										if (byte.index_ < future.get()->data.size())
										{
											value |= int8_t(future.get()->data[byte.index_] << byte.shift_.bits_);
										}
									}

									{
										std::unique_lock lk(soc_mtx_);
									}
									params_.params_map_[param.first] = value;

									publish(&params_);
								}
							}
							else
							{
								RCLCPP_ERROR(node_handle_->get_logger(), "ModBUS service failed");
							}
						});

					usleep(param.second.delay_);
				}
			}
        }
        else
        {
            RCLCPP_ERROR(node_handle_->get_logger(), "modbus service is not initialized");
        }
	}
}

void BatteryModbus::publish(void* Data)
{
	if (pub_data_)
	{
		whi_interfaces::msg::WhiBattery batData;
		batData.header.stamp = node_handle_->get_clock()->now();
		batData.header.frame_id = frame_id_;

		auto params = (OperatingParams*)Data;
		if (auto search = params->params_map_.find("read_state"); search != params->params_map_.end())
		{
			uint8_t state = uint8_t(search->second);
			if ((state & 0x01) != 0)
			{
				batData.state = whi_interfaces::msg::WhiBattery::STA_CHARGING;
			}
			else if ((state & 0x02) != 0)
			{
				batData.state = whi_interfaces::msg::WhiBattery::STA_NORMAL;
			}
		}
		if (auto search = params->params_map_.find("read_soc"); search != params->params_map_.end())
		{
			batData.soc = uint16_t(search->second);
			batData.soc = batData.soc > 100 ? 100 : batData.soc;
			batData.state = batData.soc < charge_thresh_ ?
				whi_interfaces::msg::WhiBattery::STA_NEED_CHARGING : batData.state;
		}

		pub_data_->publish(batData);
	}
}

void BatteryModbus::parseProtocol(const std::string& ProtocolConfig)
{
	protocol_ = std::make_unique<Protocol>();
	protocol_->parseProtocol(ProtocolConfig);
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

int16_t BatteryModbus::readState()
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
