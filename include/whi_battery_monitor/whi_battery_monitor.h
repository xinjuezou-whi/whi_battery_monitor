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
2022-xx-xx: xxx
******************************************************************/
#pragma once
#include "battery_base.h"
#include <whi_motion_interface/event_queue.h>
#include <whi_interfaces/PoseRegistrationAction.h>
#include <whi_interfaces/WhiEng.h>
#include <whi_interfaces/WhiMotionState.h>

#include <geometry_msgs/PoseStamped.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include "std_srvs/SetBool.h"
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
        BatteryMonitor(std::shared_ptr<ros::NodeHandle>& NodeHandle);
        ~BatteryMonitor();

    protected:
        void init();
        void update(const ros::TimerEvent& Event);
        void handleAutoCharge(int16_t Soc);
        bool setMoveBaseGoal(const geometry_msgs::Pose* Goal, Intertype Blocktype);
        void cancelMovebaseGoal();
        void callbackMoveBaseGoalDone(const actionlib::SimpleClientGoalState& State,
            const move_base_msgs::MoveBaseResultConstPtr& Result);
	    void callbackMoveBaseGoalActive();
	    void callbackMoveBaseGoalFeedback(const move_base_msgs::MoveBaseFeedbackConstPtr& Feedback);
        bool setPoseRegGoal();
        void callbackPoseRegGoalDone(const actionlib::SimpleClientGoalState& State,
            const whi_interfaces::PoseRegistrationResultConstPtr& Result);
	    void callbackPoseRegGoalActive();
	    void callbackPoseRegGoalFeedback(const whi_interfaces::PoseRegistrationFeedbackConstPtr& Feedback);
        void subCallbackCurrentGoal(const geometry_msgs::PoseStamped::ConstPtr& Goal);
        void threadEventQueue();
        void setFailedRetry();
        bool exceedMaxTryTime(const geometry_msgs::Pose& SrcPose, const geometry_msgs::Pose& DstPose,
            const geometry_msgs::Pose& PrePose, double TimeSpan);
        void pubStateMsg(const std::string& Msg);
        void isNewGoalArrived(const ros::TimerEvent& Event);
        void subCallbackMotionState(const whi_interfaces::WhiMotionState::ConstPtr& MotionState);

    protected:
        std::shared_ptr<ros::NodeHandle> node_handle_{ nullptr };
        std::unique_ptr<ros::Timer> non_realtime_loop_{ nullptr };
        ros::Duration elapsed_time_;
        double loop_hz_{ 10.0 };
        std::unique_ptr<BetteryBase> battery_inst_{ nullptr };
        int state_{ whi_interfaces::WhiBattery::STA_NORMAL };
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
        geometry_msgs::Pose coarse_goal_;
        geometry_msgs::Pose buffer_goal_;
        double xy_tolerance_{ 0.05 };
        using MoveBaseClient = actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>;
	    std::unique_ptr<MoveBaseClient> movebase_client_{ nullptr };
        using PoseRegClient = actionlib::SimpleActionClient<whi_interfaces::PoseRegistrationAction>;
        std::unique_ptr<PoseRegClient> pose_reg_client_{ nullptr };
        int pose_registration_tried_count_{ 0 };
        std::unique_ptr<ros::Subscriber> sub_current_goal_{ nullptr };
        std::unique_ptr<ros::Publisher> pub_state_{ nullptr };
        EventQueue::UniquePtr queue_move_base_{ nullptr };
        std::thread th_queue_;
        std::atomic_bool terminated_{ false };
        std::unique_ptr<ros::Timer> non_realtime_new_arrived_{ nullptr };
        ros::ServiceClient new_arrived_client_;
        int motion_state_{ whi_interfaces::WhiMotionState::STA_STANDBY };
        std::unique_ptr<ros::Subscriber> sub_motion_state_{ nullptr };
#if DEBUG_INTERACTION
        int16_t debug_soc_{ 100 };
        std::unique_ptr<ros::Subscriber> sub_eng_{ nullptr };
        void subCallbackEngMsg(const whi_interfaces::WhiEng::ConstPtr& Msg);
#endif
    };
}
