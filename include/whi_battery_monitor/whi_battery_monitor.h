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
#include <move_base_msgs/MoveBaseAction.h>
#include <whi_interfaces/PoseRegistrationAction.h>
#include <actionlib/client/simple_action_client.h>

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
        void handleAutoCharge(int16_t Soc);
        void setMoveBaseGoal(const geometry_msgs::Pose* Goal, bool Block);
        void callbackMoveBaseGoalDone(const actionlib::SimpleClientGoalState& State,
            const move_base_msgs::MoveBaseResultConstPtr& Result);
	    void callbackMoveBaseGoalActive();
	    void callbackMoveBaseGoalFeedback(const move_base_msgs::MoveBaseFeedbackConstPtr& Feedback);
        void setPoseRegGoal();
        void callbackPoseRegGoalDone(const actionlib::SimpleClientGoalState& State,
            const whi_interfaces::PoseRegistrationResultConstPtr& Result);
	    void callbackPoseRegGoalActive();
	    void callbackPoseRegGoalFeedback(const whi_interfaces::PoseRegistrationFeedbackConstPtr& Feedback);
        void subCallbackCurrentGoal(const geometry_msgs::PoseStamped::ConstPtr& Goal);

    protected:
        std::shared_ptr<ros::NodeHandle> node_handle_{ nullptr };
        std::unique_ptr<ros::Timer> non_realtime_loop_{ nullptr };
        ros::Duration elapsed_time_;
        double loop_hz_{ 10.0 };
        std::unique_ptr<BetteryBase> battery_inst_{ nullptr };
        std::string owner_;
        int state_{ whi_interfaces::WhiBattery::STA_NORMAL };
        bool auto_charge_active_{ true };
        bool charger_handshake_{ true };
        int charge_thresh_{ 20 };
        int ready_thresh_{ 80 };
        int full_thresh_{ 100 };
        geometry_msgs::Pose coarse_goal_;
        geometry_msgs::Pose buffer_goal_;
        using MoveBaseClient = actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>;
	    std::unique_ptr<MoveBaseClient> movebase_client_{ nullptr };
        using PoseRegClient = actionlib::SimpleActionClient<whi_interfaces::PoseRegistrationAction>;
        std::unique_ptr<PoseRegClient> pose_reg_client_{ nullptr };
        int pose_registration_count_{ 0 };
        std::unique_ptr<ros::Subscriber> sub_current_goal_{ nullptr };
    };
}
