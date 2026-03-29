/******************************************************************
battery base for abstract interface

Features:
- abstract battery operation interfaces
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

GNU General Public License, check LICENSE for more information.
All text above must be included in any redistribution.

Changelog:
2022-08-01: Initial version
2025-07-25: Migrate from ROS 1 by Yuhang Su
2025-xx-xx: xxx
******************************************************************/
#pragma once
#include <whi_interfaces/msg/whi_battery.hpp>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <string>
#include <memory>
#include <mutex>

class BetteryBase
{
public:
    BetteryBase() = delete;

    BetteryBase(std::shared_ptr<rclcpp::Node>& NodeHandle, const std::string FrameId = "", const std::string& DataTopic = "")
        : node_handle_(NodeHandle), frame_id_(FrameId), data_topic_(DataTopic) {}

    virtual ~BetteryBase() = default;

public:
    void setChargeThresh(uint16_t Charge, uint16_t Ready, uint16_t Full)
    {
        charge_thresh_ = Charge;
        ready_thresh_ = Ready;
        full_thresh_ = Full;
    }

    void setPublishParams(const std::string& FrameId, const std::string& DataTopic)
    {
        frame_id_ = FrameId;
        data_topic_ = DataTopic;

        pub_data_ = node_handle_->create_publisher<whi_interfaces::msg::WhiBattery>(data_topic_, 10);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node_handle_);
    }

    std::string getFrameId() const { return frame_id_; }

    virtual void request() = 0;
    virtual void publish(void* Data) = 0;
    virtual void parseProtocol(const std::string& ProtocolConfig) = 0;
    virtual int16_t readSoc() = 0;
    virtual int16_t readSoh() = 0;
    virtual int16_t readState() = 0;

protected:
    std::shared_ptr<rclcpp::Node> node_handle_{ nullptr };
    std::string frame_id_{ "base_link" };
    std::string data_topic_{ "battery_data" };
    uint16_t charge_thresh_{ 20 };
    uint16_t ready_thresh_{ 80 };
    uint16_t full_thresh_{ 100 };
    rclcpp::Publisher<whi_interfaces::msg::WhiBattery>::SharedPtr pub_data_{ nullptr };
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_{ nullptr };
    uint32_t seq_{ 0 };
    std::mutex soc_mtx_;
};
