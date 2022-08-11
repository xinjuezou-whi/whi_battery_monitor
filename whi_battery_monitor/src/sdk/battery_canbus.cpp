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
	const std::string& BusAddr, uint16_t DeviceAddr, std::string Module/* = "unknown"*/)
	: BetteryBase(NodeHandle), module_(Module)
	, bus_(std::make_unique<CanBus>(BusAddr)), device_addr_(DeviceAddr)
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

	// transform header
	geometry_msgs::TransformStamped dataTf;
	dataTf.header.frame_id = frame_id_;
	dataTf.child_frame_id = "map";
	dataTf.header.stamp = batData.header.stamp;
	// transform
	dataTf.transform.translation.x = 0.0;
	dataTf.transform.translation.y = 0.0;
	dataTf.transform.translation.z = 0.0;
	dataTf.transform.rotation = tf::createQuaternionMsgFromRollPitchYaw(0.0, 0.0, 0.0);

	pub_data_->publish(batData);
	tf_broadcaster_->sendTransform(dataTf);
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
			uint16_t val = (uint16_t)((read[4] << 8) | read[5]);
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
