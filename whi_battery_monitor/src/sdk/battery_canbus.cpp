/******************************************************************
battery with canbus if driver instance for xxx brand

Features:
- battery operation logic for canbus hardware
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

GNU General Public License, check LICENSE for more information.
All text above must be included in any redistribution.

******************************************************************/
#include "whi_battery_monitor/battery_canbus.h"

BatteryCanbus::BatteryCanbus(std::shared_ptr<ros::NodeHandle>& NodeHandle, 
	const std::string& BusAddr, uint32_t DeviceAddr, std::string Module/* = "unknown"*/)
	: BetteryBase(NodeHandle), module_(Module)
	, bus_(std::make_unique<CanBus>(BusAddr)), device_addr_(DeviceAddr)
{
	if (bus_)
	{
		bus_->open();
		protocol_ = std::make_unique<Protocol>();

		// spawn the read thread
		th_read_ = std::thread(std::bind(&BatteryCanbus::threadReadCan, this));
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
	if (bus_)
	{
        std::array<uint8_t, 8> data;
		int frameType = protocol_->composeCommand(params_, data);
		if (frameType != Protocol::FRAME_NONE)
		{
			uint32_t addr = protocol_->command_pair_->first + device_addr_;
			size_t len = sizeof(data);
			if (frameType == Protocol::FRAME_REMOTE)
			{
				addr = protocol_->command_pair_->first;
				len = 1;
			}
			bus_->write(addr, len, data.data());
		}
        // uint8_t data[1] = { 'R' }; // leave for on-site test
		// bus_->write(device_addr_, sizeof(data), data);
		// bus_->write(0x101, sizeof(data), data);
	}
}

void BatteryCanbus::publish(void* Data)
{
	whi_interfaces::WhiBattery batData;
	batData.header.stamp = ros::Time::now();
	batData.header.frame_id = frame_id_;
	batData.header.seq = seq_++;

	int percent = *((int*)Data);
	batData.percent = (uint16_t)percent;
	batData.need_charge = percent < charge_thresh_ ? true : false;
	pub_data_->publish(batData);
}

void BatteryCanbus::parseProtocol(const std::string& ProtocolConfig)
{
	if (bus_)
	{
		protocol_->parseProtocol(ProtocolConfig);
	}
}

void BatteryCanbus::threadReadCan()
{
	const int DATA_LEN = 8;
	const int DATA_LEN_MIN = 4;

	while (!terminated_.load())
	{
		uint32_t id = 0;
		uint8_t read[DATA_LEN] = { 0 };
		if (bus_ && protocol_->feedback_pair_ &&
			bus_->eventTriggered(id, read) >= DATA_LEN_MIN && (id - protocol_->feedback_pair_->first) == device_addr_)
		{
			for (const auto& param : protocol_->feedback_pair_->second)
			{
				int value = 0;
				for (const auto& bit : param.second.bits_)
				{
					value |= bit.shift_.dir_ == Protocol::Shift::SHIFT_LEFT ?
						uint8_t(read[bit.index_] << bit.shift_.bits_) : uint8_t(read[bit.index_] >> bit.shift_.bits_);
				}
				params_.params_map_[param.first] = param.second.multiplier_ * value;
			}

			//uint16_t val = (uint16_t)((read[high_index_] << 8) | read[low_index_]); // leave for on-site test
			if (pub_data_ && tf_broadcaster_)
			{
				// publish the data
				publish(&params_.params_map_["read_soc"]);
			}

#ifdef DEBUG
			std::cout << "val " << val << " raw " << int(read[5]) << " " << int(read[4]) << std::endl;
#endif
		}
	}
}
