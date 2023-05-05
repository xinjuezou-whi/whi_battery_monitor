/******************************************************************
battery monitor interface under ROS 1

Features:
- abstract battery monitor interfaces
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

GNU General Public License, check LICENSE for more information.
All text above must be included in any redistribution.

Changelog:
2022-08-01: Initial version
2022-xx-xx: xxx
******************************************************************/
#pragma once
#include "battery_base.h"
#include <geometry_msgs/PoseStamped.h>

namespace whi_motion_interface
{
    class BatteryMonitor
    {
    public:
        enum Hardware { ON_BOARD = 0, I2C, CAN_BUS, SERIAL, USBCAN, HARDWARE_SUM };
        static const char* hardware[HARDWARE_SUM];

    public:
        BatteryMonitor(std::shared_ptr<ros::NodeHandle>& NodeHandle);
        ~BatteryMonitor() = default;

    protected:
        void init();
        void update(const ros::TimerEvent& Event);

    protected:
        std::shared_ptr<ros::NodeHandle> node_handle_{ nullptr };
        std::unique_ptr<ros::Timer> non_realtime_loop_{ nullptr };
        ros::Duration elapsed_time_;
        double loop_hz_{ 10.0 };
        std::unique_ptr<BetteryBase> battery_inst_{ nullptr };
        bool charger_handshake_{ true };
        geometry_msgs::Pose coarse_goal_;
        geometry_msgs::Pose buffer_goal_;
    };
}
