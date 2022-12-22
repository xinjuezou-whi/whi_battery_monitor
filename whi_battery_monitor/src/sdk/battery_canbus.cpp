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
	const std::string& BusAddr, uint16_t DeviceAddr,
		int LowIndex, int HighIndex, std::string Module/* = "unknown"*/)
	: BetteryBase(NodeHandle), module_(Module)
	, bus_(std::make_unique<CanBus>(BusAddr)), device_addr_(DeviceAddr)
	, low_index_(LowIndex), high_index_(HighIndex)
{
	if (bus_)
	{
		bus_->open();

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
		uint8_t data[1] = { 'R' };
		bus_->write(device_addr_, sizeof(data), data);
		bus_->write(0x101, sizeof(data), data);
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

void BatteryCanbus::threadReadCan()
{
	const int DATA_LEN = 8;
	const int DATA_LEN_MIN = 4;

	while (!terminated_.load())
	{
		unsigned int id = 0;
		uint8_t read[DATA_LEN] = { 0 };
		if (bus_ && bus_->eventTriggered(id, read) >= DATA_LEN_MIN && id == device_addr_)
		{
			uint16_t val = (uint16_t)((read[high_index_] << 8) | read[low_index_]);
			if (pub_data_ && tf_broadcaster_)
			{
				// publish the data
				publish(&val);
			}

#ifdef DEBUG
			std::cout << "val " << val << " raw " << int(read[5]) << " " << int(read[4]) << std::endl;
#endif
		}
	}
}
