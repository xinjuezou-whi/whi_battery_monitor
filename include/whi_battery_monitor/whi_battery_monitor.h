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
#include <whi_interfaces/msg/whi_eng.hpp>
#include <whi_interfaces/msg/whi_state.hpp>
#include <whi_interfaces/msg/whi_indicator.hpp>
#include <whi_interfaces/srv/whi_srv_battery_state.hpp>
#include <whi_interfaces/srv/whi_srv_io.hpp>

#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <thread>
#include <mutex>
#include <atomic>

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
        bool setNavToPoseGoal(const geometry_msgs::msg::Pose& Goal);
        void cancelNavToPoseGoal();
        using NavToGoalHandle = rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>;
        void callbackNavToPoseGoalResponse(const NavToGoalHandle::SharedPtr& GoalHandle);
        void callbackNavToPoseGoalResult(const NavToGoalHandle::WrappedResult& Result);
        void callbackNavToPoseGoalFeedback(NavToGoalHandle::SharedPtr GoalHandle,
            const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> Feedback);
        bool setBackupGoal();
        using BackupHandle = rclcpp_action::ClientGoalHandle<nav2_msgs::action::BackUp>;
        void callbackBackupGoalResponse(const BackupHandle::SharedPtr& GoalHandle);
        void callbackBackupGoalResult(const BackupHandle::WrappedResult& Result);
        void callbackBackupGoalFeedback(BackupHandle::SharedPtr GoalHandle,
            const std::shared_ptr<const nav2_msgs::action::BackUp::Feedback> Feedback);
        void threadEventQueue();
        void setFailedRetry();
        void publishState(int State);
        void publishState(int Level, const std::string& Key, const std::string& Value,
		    const std::string& Description = std::string(""));
        void onServiceState(const std::shared_ptr<whi_interfaces::srv::WhiSrvBatteryState::Request> Request,
            std::shared_ptr<whi_interfaces::srv::WhiSrvBatteryState::Response> Response);
        void onServiceForcedDocking(const std::shared_ptr<std_srvs::srv::Trigger::Request> Request,
            std::shared_ptr<std_srvs::srv::Trigger::Response> Response);
        void onServiceForcedUndocking(const std::shared_ptr<std_srvs::srv::Trigger::Request> Request,
            std::shared_ptr<std_srvs::srv::Trigger::Response> Response);
        void activateCharge(bool Activate);
        void chargeRelayState();
        void callbackDockPose(const geometry_msgs::msg::PoseStamped::SharedPtr Msg);
        bool isInDockingPose(double Tolerance = 0.2);
        void stateUpdate(int State);

    protected:
        std::shared_ptr<rclcpp::Node> node_handle_{ nullptr };
        rclcpp::TimerBase::SharedPtr non_realtime_loop_{ nullptr };
        rclcpp::Duration elapsed_time_{ 0, 0 };
        double publish_duration_{ 2.0 };
        std::unique_ptr<BetteryBase> battery_inst_{ nullptr };
        int state_{ whi_interfaces::msg::WhiBattery::STA_NORMAL };
        bool auto_charge_active_{ true };
        bool charger_handshake_{ true };
        double failed_retry_delay_{ 10.0 };
        std::pair<bool, double> failed_retry_{ false, failed_retry_delay_ };
        int charge_thresh_{ 20 };
        int ready_thresh_{ 80 };
        int full_thresh_{ 100 };
        geometry_msgs::msg::Pose prestage_goal_;
        std::shared_ptr<geometry_msgs::msg::Pose> buffer_goal_{ nullptr };
        double backup_dist_{ 1.0 };
        double backup_velocity_{ 0.15 };
        double backup_time_allowance_{ 10.0 };
        using NavToPoseClient = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>;
        NavToPoseClient::SharedPtr nav_client_{ nullptr };
        using BackupClient = rclcpp_action::Client<nav2_msgs::action::BackUp>;
        BackupClient::SharedPtr backup_client_{ nullptr };
        rclcpp::Publisher<whi_interfaces::msg::WhiState>::SharedPtr pub_state_{ nullptr };
        EventQueue::UniquePtr queue_move_base_{ nullptr };
        std::thread th_queue_;
        std::atomic_bool terminated_{ false };
        rclcpp::Service<whi_interfaces::srv::WhiSrvBatteryState>::SharedPtr service_state_{ nullptr};
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_forced_docking_{ nullptr };
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_forced_undocking_{ nullptr };
        rclcpp::Client<whi_interfaces::srv::WhiSrvIo>::SharedPtr io_client_{ nullptr };
        int io_addr_{ 0 };
        bool charge_relay_{ false };
        rclcpp::Publisher<whi_interfaces::msg::WhiIndicator>::SharedPtr pub_indicator_state_{ nullptr };
        int16_t soc_{ 100 };
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_dock_pose_{ nullptr };
        geometry_msgs::msg::PoseStamped dock_pose_in_global_;
        std::shared_ptr<tf2_ros::Buffer> tf_;
        std::unique_ptr<tf2_ros::TransformListener> tf_listener_{ nullptr };
        std::string global_frame_{ "odom" };
        std::string base_frame_{ "base_link" };
        double in_dock_dist_{ 0.7 };
        std::mutex mtx_;
        bool forced_docking_{ false };

        bool debug_simulate_charge_{ false };
        bool debug_print_state_{ false };
        rclcpp::Subscription<whi_interfaces::msg::WhiEng>::SharedPtr sub_eng_{ nullptr };
        void subCallbackEngMsg(const whi_interfaces::msg::WhiEng::SharedPtr Msg);
    };
}
