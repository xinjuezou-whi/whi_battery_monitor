/******************************************************************
node to get the info of battery

Features:
- communication resource setup
- publish message on whi_interfaces/WhiBattery
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

Apache License Version 2.0, check LICENSE for more information.
All text above must be included in any redistribution.

Changelog:
2022-08-01: Initial version
2025-07-25: Migrate from ROS 1 by Yuhang Su
2025-xx-xx: xxx
******************************************************************/
#include <iostream>
#include <functional>
#include <signal.h>

#include <rclcpp/rclcpp.hpp>

#include "whi_battery_monitor/whi_battery_monitor.h"

#define ASYNC 1

// since ctrl-c break cannot trigger descontructor, override the signal interruption
std::function<void(int)> functionWrapper;
void signalHandler(int Signal)
{
	functionWrapper(Signal);
}

int main(int argc, char** argv)
{
	/// node version and copyright announcement
	std::cout << "\nWHI battery monitor VERSION 02.23.9" << std::endl;
	std::cout << "Copyright © 2022-2026 Wheel Hub Intelligent Co.,Ltd. All rights reserved\n" << std::endl;

	/// ros infrastructure
	std::string nodeName("whi_battery_monitor");
	rclcpp::init(argc, argv);
	auto nodeHandle = std::make_shared<rclcpp::Node>(nodeName);

	/// node logic
	auto monitor = std::make_unique<whi_motion_interface::BatteryMonitor>(nodeHandle);

	// override the default ros sigint handler, with this override the shutdown will be gracefull
	// NOTE: this must be set after the NodeHandle is created
	signal(SIGINT, signalHandler);
	functionWrapper = [&](int)
	{
		monitor = nullptr;

		// all the default sigint handler does is call shutdown()
		rclcpp::shutdown();
	};

	/// ros spinner
	// NOTE: We run the ROS loop in a separate thread as external calls such as
	// service callbacks to load controllers can block the (main) control loop
#if ASYNC
	rclcpp::executors::MultiThreadedExecutor executor;
	executor.add_node(nodeHandle);
	executor.spin();
#else
	rclcpp::executors::SingleThreadedExecutor executor;
	executor.add_node(nodeHandle);
	executor.spin();
#endif

	std::cout << nodeName << " exited" << std::endl;

	return 0;
}
