/******************************************************************
battery monitor interface under ROS 1

Features:
- abstract battery monitor interfaces
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

GNU General Public License, check LICENSE for more information.
All text above must be included in any redistribution.

******************************************************************/
#include "whi_battery_monitor/whi_battery_monitor.h"
#include "whi_battery_monitor/battery_canbus.h"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <angles/angles.h>

namespace whi_motion_interface
{
    const char* BatteryMonitor::hardware[HARDWARE_SUM] = { "onboard", "i2c", "canbus", "serial", "usbcan" };

    BatteryMonitor::BatteryMonitor(std::shared_ptr<ros::NodeHandle>& NodeHandle)
        : node_handle_(NodeHandle)
    {
        init();
    }

    void BatteryMonitor::init()
    {
        // drivers
        std::string frameId;
        std::string dataTopic;
        int chargeThresh;
        int readyThresh;
        int fullThresh;
        node_handle_->param("whi_battery_monitor/frame_id", frameId, std::string("base_link"));
        node_handle_->param("whi_battery_monitor/data_topic", dataTopic, std::string("battery_data"));
        node_handle_->param("whi_battery_monitor/charge_thresh", chargeThresh, 20);
        node_handle_->param("whi_battery_monitor/ready_thresh", readyThresh, 80);
        node_handle_->param("whi_battery_monitor/full_thresh", fullThresh, 100);

        std::string hardwareStr;
        node_handle_->param("whi_battery_monitor/hardware", hardwareStr, std::string(hardware[ON_BOARD]));
        if (hardwareStr == hardware[CAN_BUS])
        {
            std::string busAddr;
            int deviceAddr = 0;
            std::string protocolConfig;
            node_handle_->param("whi_battery_monitor/canbus/bus_addr", busAddr, std::string("can0"));
            node_handle_->param("whi_battery_monitor/canbus/device_addr", deviceAddr, 0);
            node_handle_->param("whi_battery_monitor/canbus/protocol_config", protocolConfig, std::string());

            battery_inst_ = std::make_unique<BatteryCanbus>(node_handle_, busAddr, deviceAddr);
            battery_inst_->parseProtocol(protocolConfig);
            battery_inst_->setChargeThresh((uint16_t)(chargeThresh), (uint16_t)(readyThresh), (uint16_t)(fullThresh));
        }
        else
        {
            ROS_FATAL_STREAM_NAMED("failed to init driver of %s", hardwareStr.c_str());
        }
        battery_inst_->setPublishParams(frameId, dataTopic);

        // auto charge mechanism
        std::vector<double> coarseList;
        std::vector<double> bufferList;
        if (!node_handle_->getParam("whi_battery_monitor/coarse_pose", coarseList))
        {
            coarseList.resize(3);
        }
        else
        {
            if (coarseList.size() < 3)
            {
                coarseList.resize(3);
            }
        }
        if (!node_handle_->getParam("whi_battery_monitor/buffer_pose", bufferList))
        {
            for (size_t i = 0; i < 2; ++i)
            {
                bufferList.push_back(0.5 + coarseList[i]); // offet 0.5m
            }
            bufferList.push_back(coarseList[2]);
        }
        else
        {
            if (bufferList.size() < 2)
            {
                bufferList.push_back(0.5 + coarseList[1]);
                bufferList.push_back(coarseList[2]);
            }
            else
            {
                bufferList.push_back(coarseList[2]);
            }
        }
        coarse_goal_.position.x = coarseList[0];
        coarse_goal_.position.y = coarseList[1];
        coarse_goal_.position.z = 1.0;
        buffer_goal_.position.x = bufferList[0];
        buffer_goal_.position.y = bufferList[1];
        buffer_goal_.position.z = 1.0;
        tf2::Quaternion orientation;
		orientation.setRPY(0.0, 0.0, angles::from_degrees(coarseList[2]));
        coarse_goal_.orientation = tf2::toMsg(orientation);
        orientation.setRPY(0.0, 0.0, angles::from_degrees(bufferList[2]));
        buffer_goal_.orientation = tf2::toMsg(orientation);

        // spinner
        node_handle_->param("whi_battery_monitor/loop_hz", loop_hz_, 10.0);
        ros::Duration updateFreq = ros::Duration(1.0 / loop_hz_);
        non_realtime_loop_ = std::make_unique<ros::Timer>(node_handle_->createTimer(updateFreq, std::bind(&BatteryMonitor::update, this, std::placeholders::_1)));
    }

    void BatteryMonitor::update(const ros::TimerEvent& Event)
    {
        elapsed_time_ = ros::Duration(Event.current_real - Event.last_real);
        battery_inst_->request();
    }
}
