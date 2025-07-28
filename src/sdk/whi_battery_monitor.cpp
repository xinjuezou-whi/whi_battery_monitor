/******************************************************************
battery monitor interface under ROS 1

Features:
- abstract battery monitor interfaces
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

Apache License Version 2.0, check LICENSE for more information.
All text above must be included in any redistribution.

******************************************************************/
#include "whi_battery_monitor/whi_battery_monitor.h"
#include "whi_battery_monitor/battery_canbus.h"
#include "whi_battery_monitor/battery_modbus.h"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <angles/angles.h>
#include <std_msgs/msg/string.hpp>


namespace whi_motion_interface
{
    BatteryMonitor::BatteryMonitor(std::shared_ptr<rclcpp::Node>& NodeHandle)
        : node_handle_(NodeHandle), queue_move_base_(std::make_unique<EventQueue>(false))
    {
        init();
        // spawn the event queue thread
		th_queue_ = std::thread(std::bind(&BatteryMonitor::threadEventQueue, this));
    }

    BatteryMonitor::~BatteryMonitor()
    {
        non_realtime_loop_->cancel();

        terminated_.store(true);
        th_queue_.join();
    }

    void BatteryMonitor::init()
    {
        // drivers
        std::string frameId;
        node_handle_->declare_parameter("frame_id", "base_link");
        node_handle_->declare_parameter("charge_thresh", 20);
        node_handle_->declare_parameter("ready_thresh", 80);
        node_handle_->declare_parameter("full_thresh", 100);
        
        frameId = node_handle_->get_parameter("frame_id").as_string();
        charge_thresh_ = node_handle_->get_parameter("charge_thresh").as_int();
        ready_thresh_ = node_handle_->get_parameter("ready_thresh").as_int();
        full_thresh_ = node_handle_->get_parameter("full_thresh").as_int();

        std::string hardwareStr;
        node_handle_->declare_parameter("hardware", std::string(hardware[ON_BOARD]));
        hardwareStr = node_handle_->get_parameter("hardware").as_string();
        
        if (hardwareStr == hardware[CAN_BUS])
        {
            std::string busAddr;
            int deviceAddr = 0;
            std::string protocolConfig;
            node_handle_->declare_parameter("canbus.bus_addr", "can0");
            node_handle_->declare_parameter("canbus.device_addr", 0);
            node_handle_->declare_parameter("canbus.protocol_config", std::string());
            
            busAddr = node_handle_->get_parameter("canbus.bus_addr").as_string();
            deviceAddr = node_handle_->get_parameter("canbus.device_addr").as_int();
            protocolConfig = node_handle_->get_parameter("canbus.protocol_config").as_string();

            battery_inst_ = std::make_unique<BatteryCanbus>(node_handle_, busAddr, deviceAddr);
            battery_inst_->parseProtocol(protocolConfig);
            battery_inst_->setChargeThresh((uint16_t)(charge_thresh_), (uint16_t)(ready_thresh_),
                (uint16_t)(full_thresh_));
        }
        else if (hardwareStr == hardware[MODBUS])
        {
            std::string busAddr;
            int deviceAddr = 0;
            int baudrate = 9600;
            std::string protocolConfig;
            node_handle_->declare_parameter("modbus.bus_addr", "ttyUSB0");
            node_handle_->declare_parameter("modbus.device_addr", 0);
            node_handle_->declare_parameter("modbus.baudrate", 9600);
            node_handle_->declare_parameter("modbus.protocol_config", std::string());
            
            busAddr = node_handle_->get_parameter("modbus.bus_addr").as_string();
            deviceAddr = node_handle_->get_parameter("modbus.device_addr").as_int();
            baudrate = node_handle_->get_parameter("modbus.baudrate").as_int();
            protocolConfig = node_handle_->get_parameter("modbus.protocol_config").as_string();

            battery_inst_ = std::make_unique<BatteryModbus>(node_handle_, busAddr, deviceAddr, baudrate);
            battery_inst_->parseProtocol(protocolConfig);
            battery_inst_->setChargeThresh((uint16_t)(charge_thresh_), (uint16_t)(ready_thresh_),
                (uint16_t)(full_thresh_));
        }
        else
        {
            RCLCPP_FATAL_STREAM(node_handle_->get_logger(), "\033[1;31m" << "failed to init driver of " <<
                hardwareStr.c_str() << "\033[0m");
        }
        battery_inst_->setPublishParams(frameId, "battery_data");

        // auto charge mechanism
        node_handle_->declare_parameter("auto_charge.enabled", true);
        node_handle_->declare_parameter("auto_charge.charger_handshake", true);
        auto_charge_active_ = node_handle_->get_parameter("auto_charge.enabled").as_bool();
        charger_handshake_ = node_handle_->get_parameter("auto_charge.charger_handshake").as_bool();
        
        if (auto_charge_active_)
        {
            node_handle_->declare_parameter("auto_charge.positioned_xy_tolerance", 0.05);
            node_handle_->declare_parameter("auto_charge.failed_retry_delay", 10.0);
            node_handle_->declare_parameter("auto_charge.move_base_max_try_time", 10.0);
            
            xy_tolerance_ = node_handle_->get_parameter("auto_charge.positioned_xy_tolerance").as_double();
            failed_retry_delay_ = node_handle_->get_parameter("auto_charge.failed_retry_delay").as_double();
            movebase_try_max_time_ = node_handle_->get_parameter("auto_charge.move_base_max_try_time").as_double();

            std::vector<double> coarseList;
            std::vector<double> bufferList;
            
            node_handle_->declare_parameter("auto_charge.coarse_pose", std::vector<double>{0.0, 0.0, 0.0});
            if (!node_handle_->get_parameter("auto_charge.coarse_pose", coarseList))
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
            
            node_handle_->declare_parameter("auto_charge.buffer_pose", std::vector<double>{});
            if (!node_handle_->get_parameter("auto_charge.buffer_pose", bufferList))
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

            sub_current_goal_ = node_handle_->create_subscription<geometry_msgs::msg::PoseStamped>(
			    "current_goal", 10, std::bind(&BatteryMonitor::subCallbackCurrentGoal, this, std::placeholders::_1));
            pub_state_ = node_handle_->create_publisher<std_msgs::msg::String>("charging_state", 10);
            
            // motion state subscriber
            std::string topicMotionState;
            node_handle_->declare_parameter("auto_charge.motion_state_topic", "motion_state");
            topicMotionState = node_handle_->get_parameter("auto_charge.motion_state_topic").as_string();
            sub_motion_state_ = node_handle_->create_subscription<whi_interfaces::msg::WhiMotionState>(
                topicMotionState, 10,
                std::bind(&BatteryMonitor::subCallbackMotionState, this, std::placeholders::_1));
        }

        // new goal arrived service
        std::string service;
        node_handle_->declare_parameter("new_arrived_service", "new_arrived");
        service = node_handle_->get_parameter("new_arrived_service").as_string();
        new_arrived_client_ = node_handle_->create_client<std_srvs::srv::SetBool>(service);
        
        auto updateFreq2 = std::chrono::milliseconds(static_cast<int>(1000.0 / 10.0));
        non_realtime_new_arrived_ = node_handle_->create_wall_timer(
            updateFreq2, std::bind(&BatteryMonitor::isNewGoalArrived, this)); 

#if DEBUG_INTERACTION
        sub_eng_ = node_handle_->create_subscription<whi_interfaces::msg::WhiEng>(
            "debug_auto_charge", 1,
			std::bind(&BatteryMonitor::subCallbackEngMsg, this, std::placeholders::_1));
#endif

        // spinner
        node_handle_->declare_parameter("loop_hz", 10.0);
        loop_hz_ = node_handle_->get_parameter("loop_hz").as_double();
        auto updateFreq = std::chrono::milliseconds(static_cast<int>(1000.0 / loop_hz_));
        non_realtime_loop_ = node_handle_->create_wall_timer(
            updateFreq, std::bind(&BatteryMonitor::update, this));  
    }

    void BatteryMonitor::update()
    {   
        static rclcpp::Time last_time = node_handle_->now();
        rclcpp::Time current_time = node_handle_->now();
        elapsed_time_ = current_time - last_time;
        last_time = current_time;

        if (!failed_retry_.first)
        {
#if DEBUG_INTERACTION
            handleAutoCharge(debug_soc_);
            switch (state_)
            {
            case whi_interfaces::msg::WhiBattery::STA_NORMAL:
                std::cout << "normal: " << debug_soc_ << std::endl;
                break;
            case whi_interfaces::msg::WhiBattery::STA_CHARGING:
                std::cout << "charging: " << debug_soc_ << std::endl;
                break;
            case whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK:
                std::cout << "good for task: " << debug_soc_ << std::endl;
                break;
            case whi_interfaces::msg::WhiBattery::STA_FAILURE_RECOVERING:
                std::cout << "failure recovering: " << debug_soc_ << std::endl;
                break;
            default:
                std::cout << "unexpected state " << state_ << ": " << debug_soc_ << std::endl;
                break;
            }
#else
            battery_inst_->request();
            handleAutoCharge(battery_inst_->readSoc());
#endif
        }
        else
        {
            // wait for seconds that configured in yaml file to retry the charge
            failed_retry_.second -= elapsed_time_.seconds();
            if (failed_retry_.second < 0.0)
            {
                failed_retry_.first = false;
            }
        }
    }

    void BatteryMonitor::handleAutoCharge(int16_t Soc)
    {
        if (auto_charge_active_)
        {
            if (Soc > 0 && Soc <= charge_thresh_)
            {
                if (state_ == whi_interfaces::msg::WhiBattery::STA_NORMAL &&
                    motion_state_ != whi_interfaces::msg::WhiMotionState::STA_OPERATING &&
                    motion_state_ != whi_interfaces::msg::WhiMotionState::STA_FAULT)
                {
                    if (charger_handshake_)
                    {
                        // send msg for requesting charger
                    }
                    else
                    {
                        setMoveBaseGoal(&coarse_goal_, BLOCK);

                        pubStateMsg("moving to coarse position of charger");
                    }

                    state_ = whi_interfaces::msg::WhiBattery::STA_CHARGING;
                    pose_registration_tried_count_ = 0;
                }
            }
            else if (Soc >= ready_thresh_ && Soc < full_thresh_)
            {
                if (state_ == whi_interfaces::msg::WhiBattery::STA_CHARGING)
                {
                    setMoveBaseGoal(nullptr, WAITBLOCK);

                    state_ = whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK;

                    pubStateMsg("SOC is good for task");
                }
            }
            else if (Soc >= full_thresh_)
            {
                if (state_ == whi_interfaces::msg::WhiBattery::STA_CHARGING ||
                    state_ == whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK)
                {
                    if (charger_handshake_)
                    {
                        // send msg for cancelling charger
                    }
                    else
                    {
                        setPoseRegGoal();

                    }

                    state_ = whi_interfaces::msg::WhiBattery::STA_NORMAL;

                    pubStateMsg("SOC is full");
                }
            }
        }
    }

    bool BatteryMonitor::setMoveBaseGoal(const geometry_msgs::msg::Pose* Goal, Intertype Blocktype)
    {
        if (!movebase_client_)
        {
            movebase_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
                node_handle_, "navigate_to_pose");
        }

        // wait for the action server to come up
        RCLCPP_INFO(node_handle_->get_logger(), "Waiting for the navigate_to_pose action server to come up");
	    if (!movebase_client_->wait_for_action_server(std::chrono::seconds(1)))
	    {
            RCLCPP_WARN_STREAM(node_handle_->get_logger(), 
                "can't set the goal to navigate_to_pose, please check if the action server is on");
		    return false;
	    }

        auto goalMsg = nav2_msgs::action::NavigateToPose::Goal();
        goalMsg.pose.header.frame_id = "map";
        goalMsg.pose.header.stamp = node_handle_->now();
        if (Goal)
        {
            goalMsg.pose.pose = *Goal;
            if (Blocktype == BLOCK)
            {
                goalMsg.behavior_tree = "navigate_to_pose_w_replanning_and_recovery.xml";
            }
            else if (Blocktype == UNBLOCK)
            {
                goalMsg.behavior_tree = "navigate_to_pose_w_replanning_and_recovery.xml";
            }
            else if (Blocktype == WAITBLOCK)
            {
                goalMsg.behavior_tree = "navigate_to_pose_w_replanning_and_recovery.xml";
            }
        }
	    else
        {
            if (Blocktype == BLOCK)
            {
                goalMsg.behavior_tree = "navigate_to_pose_w_replanning_and_recovery.xml";
            }
            else if (Blocktype == UNBLOCK)
            {
                goalMsg.behavior_tree = "navigate_to_pose_w_replanning_and_recovery.xml";
            }
            else if (Blocktype == WAITBLOCK)
            {
                goalMsg.behavior_tree = "navigate_to_pose_w_replanning_and_recovery.xml";
            }
        }

        auto send_goal_options = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
        send_goal_options.goal_response_callback =
            std::bind(&BatteryMonitor::callbackMoveBaseGoalResponse, this, std::placeholders::_1);
        send_goal_options.feedback_callback =
            std::bind(&BatteryMonitor::callbackMoveBaseGoalFeedback, this, std::placeholders::_1, std::placeholders::_2);
        send_goal_options.result_callback =
            std::bind(&BatteryMonitor::callbackMoveBaseGoalResult, this, std::placeholders::_1);

	    movebase_client_->async_send_goal(goalMsg, send_goal_options);

        movebase_try_time_ = 0.0;
        movebase_stuck_time_ = 0.0;

        return true;
    }

    void BatteryMonitor::cancelMovebaseGoal()
    {
        if (!movebase_client_)
        {
            movebase_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
                node_handle_, "navigate_to_pose");
        }
	    // wait for the action server to come up
	    if (!movebase_client_->wait_for_action_server(std::chrono::seconds(5)))
	    {
		    RCLCPP_INFO(node_handle_->get_logger(), "Waiting for the navigate_to_pose action server to come up");
	    }
	    movebase_client_->async_cancel_all_goals();
    }

    void BatteryMonitor::callbackMoveBaseGoalResponse(
        std::shared_future<rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr> GoalHandle)
    {
        auto goal_handle = GoalHandle.get();
        if (!goal_handle)
        {
            RCLCPP_ERROR(node_handle_->get_logger(), "Goal was rejected by server");
        }
        else
        {
            RCLCPP_INFO(node_handle_->get_logger(), "Goal accepted by server, waiting for result");
        }
    }

    void BatteryMonitor::callbackMoveBaseGoalResult(
        const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult& Result)
    {
#ifdef DEBUG
	    std::cout << "goal state " << std::to_string(static_cast<int>(Result.code)) << std::endl;
#endif
        if (state_ == whi_interfaces::msg::WhiBattery::STA_CHARGING)
        {
            if (Result.code == rclcpp_action::ResultCode::SUCCEEDED)
            {
            }
            else if (Result.code == rclcpp_action::ResultCode::ABORTED)
            {
                if (charger_handshake_)
                {
                    // send msg for cancelling charger
                }
                // IMPORTANT: DO NOT SEND GOAL DIRECTLY IN ITS CALLBACK DONE,
                // otherwise it would cause state re-entry bug
                // using the eventqueue to send goal in separate thread
                queue_move_base_->produce(
                    std::bind(&BatteryMonitor::setMoveBaseGoal, this, &buffer_goal_, UNBLOCK), "move_base");

                setFailedRetry();
                state_ = whi_interfaces::msg::WhiBattery::STA_NORMAL;
            }
        }
        else if (state_ == whi_interfaces::msg::WhiBattery::STA_FAILURE_RECOVERING)
        {
            // IMPORTANT: DO NOT SEND GOAL DIRECTLY IN ITS CALLBACK DONE,
            // otherwise it would cause state re-entry bug
            // using the eventqueue to send goal in separate thread
            queue_move_base_->produce(std::bind(&BatteryMonitor::setMoveBaseGoal, this, nullptr, UNBLOCK), "move_base");

            setFailedRetry();
            state_ = whi_interfaces::msg::WhiBattery::STA_NORMAL;
        }
    }

    void BatteryMonitor::callbackMoveBaseGoalFeedback(
        rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr,
        const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> Feedback)
    {
        static geometry_msgs::msg::Pose prePose = Feedback->current_pose.pose;
        static rclcpp::Time preTime_ = node_handle_->now();
        rclcpp::Time nowTime = node_handle_->now();

        prePose = Feedback->current_pose.pose;
        preTime_ = nowTime;
    }

    bool BatteryMonitor::setPoseRegGoal()
    {
        if (!pose_reg_client_)
        {
            pose_reg_client_ = rclcpp_action::create_client<whi_interfaces::action::PoseRegistration>(
                node_handle_, "pose_registration");
        }

        // wait for the action server to come up
        RCLCPP_INFO(node_handle_->get_logger(), "Waiting for the pose_registration action server to come up");
	    if (!pose_reg_client_->wait_for_action_server(std::chrono::seconds(1)))
	    {
            RCLCPP_WARN_STREAM(node_handle_->get_logger(), 
                "can't set the goal to pose_registration, please check if the action server is on");
		    return false;
	    }

        auto goalMsg = whi_interfaces::action::PoseRegistration::Goal();
        goalMsg.target_pose.header.frame_id = "charging_safe_pose"; // flag of back to the safe pose to avoid collision

        auto send_goal_options = rclcpp_action::Client<whi_interfaces::action::PoseRegistration>::SendGoalOptions();
        send_goal_options.goal_response_callback =
            std::bind(&BatteryMonitor::callbackPoseRegGoalResponse, this, std::placeholders::_1);
        send_goal_options.feedback_callback =
            std::bind(&BatteryMonitor::callbackPoseRegGoalFeedback, this, std::placeholders::_1, std::placeholders::_2);
        send_goal_options.result_callback =
            std::bind(&BatteryMonitor::callbackPoseRegGoalResult, this, std::placeholders::_1);

	    pose_reg_client_->async_send_goal(goalMsg, send_goal_options);

        ++pose_registration_tried_count_;

        return true;
    }

    void BatteryMonitor::callbackPoseRegGoalResponse(
        std::shared_future<rclcpp_action::ClientGoalHandle<whi_interfaces::action::PoseRegistration>::SharedPtr> GoalHandle)
    {
        auto goal_handle = GoalHandle.get();
        if (!goal_handle)
        {
            RCLCPP_ERROR(node_handle_->get_logger(), "Goal was rejected by server");
        }
        else
        {
            RCLCPP_INFO(node_handle_->get_logger(), "Goal accepted by server, waiting for result");
        }
    }

    void BatteryMonitor::callbackPoseRegGoalResult(
        const rclcpp_action::ClientGoalHandle<whi_interfaces::action::PoseRegistration>::WrappedResult& Result)
    {
        if (Result.code == rclcpp_action::ResultCode::SUCCEEDED)
        {
            if (charger_handshake_)
            {
                // send msg for starting charger
            }
            else
            {
                queue_move_base_->produce(
                    std::bind(&BatteryMonitor::setMoveBaseGoal, this, &buffer_goal_, UNBLOCK), "move_base");
                pubStateMsg("moving to buffer position");
            }
        }
        else if (Result.code == rclcpp_action::ResultCode::ABORTED)
        {
            if (pose_registration_tried_count_ < 3)
            {
                // IMPORTANT: DO NOT SEND GOAL DIRECTLY IN ITS CALLBACK DONE,
                // otherwise it would cause state re-entry bug
                // using the eventqueue to send goal in separate thread
                queue_move_base_->produce(
                    std::bind(&BatteryMonitor::setPoseRegGoal, this), "pose_registration");
            }
            else
            {
                queue_move_base_->produce(
                    std::bind(&BatteryMonitor::setMoveBaseGoal, this, &buffer_goal_, UNBLOCK), "move_base");
            }
        }
    }
	
    void BatteryMonitor::callbackPoseRegGoalFeedback(
        rclcpp_action::ClientGoalHandle<whi_interfaces::action::PoseRegistration>::SharedPtr,
        const std::shared_ptr<const whi_interfaces::action::PoseRegistration::Feedback> Feedback)
    {

    }

    void BatteryMonitor::subCallbackCurrentGoal(const geometry_msgs::msg::PoseStamped::SharedPtr Goal)
    {
        RCLCPP_INFO(node_handle_->get_logger(), "in subCallbackCurrentGoal");
        if (Goal->pose != coarse_goal_ && state_ == whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK)
        {
            if (charger_handshake_)
            {
                // send msg for cancelling charger
            }

            state_ = whi_interfaces::msg::WhiBattery::STA_NORMAL;
        }
    }

    void BatteryMonitor::threadEventQueue()
    {
        while (!terminated_.load())
        {
            // handle send goal in callback done logic
            EventQueue::EventFunc eventMovebase(queue_move_base_->consume("move_base"));
	        if (eventMovebase != nullptr)
	        {
		        // invoke the event means executing the action binded with it
		        eventMovebase();
	        }
            EventQueue::EventFunc eventPoseReg(queue_move_base_->consume("pose_registration"));
	        if (eventPoseReg != nullptr)
	        {
		        // invoke the event means executing the action binded with it
		        eventPoseReg();
	        }

            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
    }

    void BatteryMonitor::setFailedRetry()
    {
        failed_retry_.first = true;
        failed_retry_.second = failed_retry_delay_;
    }

    bool BatteryMonitor::exceedMaxTryTime(const geometry_msgs::msg::Pose& SrcPose, const geometry_msgs::msg::Pose& DstPose,
        const geometry_msgs::msg::Pose& PrePose, double TimeSpan)
    {
        // user configured params to expedite positioned
        if (fabs(SrcPose.position.x - DstPose.position.x) < xy_tolerance_ &&
            fabs(SrcPose.position.y - DstPose.position.y) < xy_tolerance_)
        {
            movebase_try_time_ += TimeSpan;
        }
        else
        {
            movebase_try_time_ = 0.0;
        }
        // avoid stuck
        if (fabs(SrcPose.position.x - PrePose.position.x) < 1e-4 &&
            fabs(SrcPose.position.y - PrePose.position.y) < 1e-4)
        {
            movebase_stuck_time_ += TimeSpan;
        }
        else
        {
            movebase_stuck_time_ = 0.0;
        }

        return movebase_try_time_ > movebase_try_max_time_ || movebase_stuck_time_ > movebase_try_max_time_;
    }

    void BatteryMonitor::pubStateMsg(const std::string& Msg)
    {
        auto msgState = std_msgs::msg::String();
        msgState.data.assign(Msg);
        pub_state_->publish(msgState);
    }

    void BatteryMonitor::isNewGoalArrived()
    {
        if (state_ == whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK)
        {
            auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
            request->data = true;
            
            auto result = new_arrived_client_->async_send_request(request);
            if (rclcpp::spin_until_future_complete(node_handle_, result) == rclcpp::FutureReturnCode::SUCCESS)
            {
                auto response = result.get();
                if (response->success)
                {
                    RCLCPP_INFO(node_handle_->get_logger(), "srv.response.success, new goal arrived");
                    state_ = whi_interfaces::msg::WhiBattery::STA_NORMAL;
                    setPoseRegGoal();
                }
            }
            else
            {
                RCLCPP_ERROR(node_handle_->get_logger(), "Failed to call service new_arrived");
            }        
        }
    }

    void BatteryMonitor::subCallbackMotionState(const whi_interfaces::msg::WhiMotionState::SharedPtr MotionState)
    {
        motion_state_ = MotionState->state;
    }

#if DEBUG_INTERACTION
    void BatteryMonitor::subCallbackEngMsg(const whi_interfaces::msg::WhiEng::SharedPtr Msg)
    {
        debug_soc_ = Msg->eng_flag;
    }
#endif
}
