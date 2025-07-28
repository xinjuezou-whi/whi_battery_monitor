/******************************************************************
battery monitor interface under ROS 1

Features:
- abstract battery monitor interfaces
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

Apache License Version 2.0, check LICENSE for more information.
All text above must be included in any redistribution.

Changelog:
2022-08-01: Initial version
2025-07-25: Migrate from ROS 1 by Yuhang Su
2025-xx-xx: xxx
******************************************************************/
#pragma once
#include "battery_base.h"
#include <whi_motion_hw_interface/event_queue.h>
#include <whi_interfaces/action/pose_registration.hpp>
#include <whi_interfaces/msg/whi_eng.hpp>
#include <whi_interfaces/msg/whi_motion_state.hpp>

#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <thread>
#include <atomic>

#define DEBUG_INTERACTION 0

namespace whi_motion_interface
{
    class BatteryMonitor
    {
    public:
        enum Hardware { ON_BOARD = 0, I2C, CAN_BUS, USBCAN, MODBUS, HARDWARE_SUM };
        static constexpr char* hardware[HARDWARE_SUM] = { "onboard", "i2c", "canbus", "usbcan", "modbus" };
        enum Intertype { BLOCK = 0, UNBLOCK , WAITBLOCK };

    public:
        BatteryMonitor(std::shared_ptr<rclcpp::Node>& NodeHandle);
        ~BatteryMonitor();

    protected:
        void init();
        void update();
        void handleAutoCharge(int16_t Soc);
        bool setMoveBaseGoal(const geometry_msgs::msg::Pose* Goal, Intertype Blocktype);
        void cancelMovebaseGoal();
        void callbackMoveBaseGoalResponse(std::shared_future<rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr> GoalHandle);
        void callbackMoveBaseGoalResult(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult& Result);
        void callbackMoveBaseGoalFeedback(rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr,
            const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> Feedback);
        bool setPoseRegGoal();
        void callbackPoseRegGoalResponse(std::shared_future<rclcpp_action::ClientGoalHandle<whi_interfaces::action::PoseRegistration>::SharedPtr> GoalHandle);
        void callbackPoseRegGoalResult(const rclcpp_action::ClientGoalHandle<whi_interfaces::action::PoseRegistration>::WrappedResult& Result);
        void callbackPoseRegGoalFeedback(rclcpp_action::ClientGoalHandle<whi_interfaces::action::PoseRegistration>::SharedPtr,
            const std::shared_ptr<const whi_interfaces::action::PoseRegistration::Feedback> Feedback);
        void subCallbackCurrentGoal(const geometry_msgs::msg::PoseStamped::SharedPtr Goal);
        void threadEventQueue();
        void setFailedRetry();
        bool exceedMaxTryTime(const geometry_msgs::msg::Pose& SrcPose, const geometry_msgs::msg::Pose& DstPose,
            const geometry_msgs::msg::Pose& PrePose, double TimeSpan);
        void pubStateMsg(const std::string& Msg);
        void isNewGoalArrived();
        void subCallbackMotionState(const whi_interfaces::msg::WhiMotionState::SharedPtr MotionState);

    protected:
        std::shared_ptr<rclcpp::Node> node_handle_{ nullptr };
        rclcpp::TimerBase::SharedPtr non_realtime_loop_{ nullptr };
        rclcpp::Duration elapsed_time_{ 0, 0 };
        double loop_hz_{ 10.0 };
        std::unique_ptr<BetteryBase> battery_inst_{ nullptr };
        int state_{ whi_interfaces::msg::WhiBattery::STA_NORMAL };
        bool auto_charge_active_{ true };
        bool charger_handshake_{ true };
        double failed_retry_delay_{ 10.0 };
        double movebase_try_max_time_{ 10.0 };
        double movebase_try_time_{ 0.0 };
        double movebase_stuck_time_{ 0.0 };
        std::pair<bool, double> failed_retry_{ false, failed_retry_delay_ };
        int charge_thresh_{ 20 };
        int ready_thresh_{ 80 };
        int full_thresh_{ 100 };
        geometry_msgs::msg::Pose coarse_goal_;
        geometry_msgs::msg::Pose buffer_goal_;
        double xy_tolerance_{ 0.05 };
        using MoveBaseClient = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>;
        MoveBaseClient::SharedPtr movebase_client_{ nullptr };
        using PoseRegClient = rclcpp_action::Client<whi_interfaces::action::PoseRegistration>;
        PoseRegClient::SharedPtr pose_reg_client_{ nullptr };
        int pose_registration_tried_count_{ 0 };
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_current_goal_{ nullptr };
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_{ nullptr };
        EventQueue::UniquePtr queue_move_base_{ nullptr };
        std::thread th_queue_;
        std::atomic_bool terminated_{ false };
        rclcpp::TimerBase::SharedPtr non_realtime_new_arrived_{ nullptr };
        rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr new_arrived_client_;
        int motion_state_{ whi_interfaces::msg::WhiMotionState::STA_STANDBY };
        rclcpp::Subscription<whi_interfaces::msg::WhiMotionState>::SharedPtr sub_motion_state_{ nullptr };
#if DEBUG_INTERACTION
        int16_t debug_soc_{ 100 };
        rclcpp::Subscription<whi_interfaces::msg::WhiEng>::SharedPtr sub_eng_{ nullptr };
        void subCallbackEngMsg(const whi_interfaces::msg::WhiEng::SharedPtr Msg);
#endif
    };
}
