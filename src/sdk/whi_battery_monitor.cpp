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
#include <std_msgs/String.h>


namespace whi_motion_interface
{
    BatteryMonitor::BatteryMonitor(std::shared_ptr<ros::NodeHandle>& NodeHandle)
        : node_handle_(NodeHandle), queue_move_base_(std::make_unique<EventQueue>(false))
    {
        init();
        // spawn the event queue thread
		th_queue_ = std::thread(std::bind(&BatteryMonitor::threadEventQueue, this));
    }

    BatteryMonitor::~BatteryMonitor()
    {
        non_realtime_loop_->stop();

        terminated_.store(true);
        th_queue_.join();
    }

    void BatteryMonitor::init()
    {
        // drivers
        std::string frameId;
        node_handle_->param("frame_id", frameId, std::string("base_link"));
        node_handle_->param("charge_thresh", charge_thresh_, 20);
        node_handle_->param("ready_thresh", ready_thresh_, 80);
        node_handle_->param("full_thresh", full_thresh_, 100);

        std::string hardwareStr;
        node_handle_->param("hardware", hardwareStr, std::string(hardware[ON_BOARD]));
        if (hardwareStr == hardware[CAN_BUS])
        {
            std::string busAddr;
            int deviceAddr = 0;
            std::string protocolConfig;
            node_handle_->param("canbus/bus_addr", busAddr, std::string("can0"));
            node_handle_->param("canbus/device_addr", deviceAddr, 0);
            node_handle_->param("canbus/protocol_config", protocolConfig, std::string());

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
            node_handle_->param("modbus/bus_addr", busAddr, std::string("ttyUSB0"));
            node_handle_->param("modbus/device_addr", deviceAddr, 0);
            node_handle_->param("modbus/baudrate", baudrate, 9600);
            node_handle_->param("modbus/protocol_config", protocolConfig, std::string());

            battery_inst_ = std::make_unique<BatteryModbus>(node_handle_, busAddr, deviceAddr, baudrate);
            battery_inst_->parseProtocol(protocolConfig);
            battery_inst_->setChargeThresh((uint16_t)(charge_thresh_), (uint16_t)(ready_thresh_),
                (uint16_t)(full_thresh_));
        }
        else
        {
            ROS_FATAL_STREAM_NAMED("failed to init driver of %s", hardwareStr.c_str());
        }
        battery_inst_->setPublishParams(frameId, "battery_data");

        // auto charge mechanism
        node_handle_->param("auto_charge/enabled", auto_charge_active_, true);
        node_handle_->param("auto_charge/charger_handshake", charger_handshake_, true);
        if (auto_charge_active_)
        {
            node_handle_->param("auto_charge/positioned_xy_tolerance", xy_tolerance_, 0.05);
            node_handle_->param("auto_charge/failed_retry_delay", failed_retry_delay_, 10.0);
            node_handle_->param("auto_charge/move_base_max_try_time", movebase_try_max_time_, 10.0);

            std::vector<double> coarseList;
            std::vector<double> bufferList;
            if (!node_handle_->getParam("auto_charge/coarse_pose", coarseList))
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
            if (!node_handle_->getParam("auto_charge/buffer_pose", bufferList))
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

            sub_current_goal_ = std::make_unique<ros::Subscriber>(node_handle_->subscribe<geometry_msgs::PoseStamped>(
			    "current_goal", 10, std::bind(&BatteryMonitor::subCallbackCurrentGoal, this, std::placeholders::_1)));
            pub_state_ = std::make_unique<ros::Publisher>(
                node_handle_->advertise<std_msgs::String>("charging_state", 10));
            // motion state subscriber
            std::string topicMotionState;
            node_handle_->param("auto_charge/motion_state_topic", topicMotionState, std::string("motion_state"));
            sub_motion_state_ = std::make_unique<ros::Subscriber>(
                node_handle_->subscribe<whi_interfaces::WhiMotionState>(topicMotionState, 10,
                std::bind(&BatteryMonitor::subCallbackMotionState, this, std::placeholders::_1)));
        }

        // new goal arrived service
        std::string service;
        node_handle_->param("new_arrived_service", service, std::string("new_arrived"));
        new_arrived_client_ = node_handle_->serviceClient<std_srvs::SetBool>(service);
        ros::Duration updateFreq2 = ros::Duration(1.0 / 10.0);
        non_realtime_new_arrived_ = std::make_unique<ros::Timer>(
            node_handle_->createTimer(updateFreq2, std::bind(&BatteryMonitor::isNewGoalArrived, this, std::placeholders::_1))); 

#if DEBUG_INTERACTION
        sub_eng_ = std::make_unique<ros::Subscriber>(
            node_handle_->subscribe<whi_interfaces::WhiEng>("debug_auto_charge", 1,
			std::bind(&BatteryMonitor::subCallbackEngMsg, this, std::placeholders::_1)));
#endif

        // spinner
        node_handle_->param("loop_hz", loop_hz_, 10.0);
        ros::Duration updateFreq = ros::Duration(1.0 / loop_hz_);
        non_realtime_loop_ = std::make_unique<ros::Timer>(
            node_handle_->createTimer(updateFreq, std::bind(&BatteryMonitor::update, this, std::placeholders::_1)));  
    }

    void BatteryMonitor::update(const ros::TimerEvent& Event)
    {
        elapsed_time_ = ros::Duration(Event.current_real - Event.last_real);

        if (!failed_retry_.first)
        {
#if DEBUG_INTERACTION
            handleAutoCharge(debug_soc_);
            switch (state_)
            {
            case whi_interfaces::WhiBattery::STA_NORMAL:
                std::cout << "normal: " << debug_soc_ << std::endl;
                break;
            case whi_interfaces::WhiBattery::STA_CHARGING:
                std::cout << "charging: " << debug_soc_ << std::endl;
                break;
            case whi_interfaces::WhiBattery::STA_GOOD_FOR_TASK:
                std::cout << "good for task: " << debug_soc_ << std::endl;
                break;
            case whi_interfaces::WhiBattery::STA_FAILURE_RECOVERING:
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
            failed_retry_.second -= elapsed_time_.toSec();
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
                if (state_ == whi_interfaces::WhiBattery::STA_NORMAL &&
                    motion_state_ != whi_interfaces::WhiMotionState::STA_OPERATING &&
                    motion_state_ != whi_interfaces::WhiMotionState::STA_FAULT)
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

                    state_ = whi_interfaces::WhiBattery::STA_CHARGING;
                    pose_registration_tried_count_ = 0;
                }
            }
            else if (Soc >= ready_thresh_ && Soc < full_thresh_)
            {
                if (state_ == whi_interfaces::WhiBattery::STA_CHARGING)
                {
                    setMoveBaseGoal(nullptr, WAITBLOCK);

                    state_ = whi_interfaces::WhiBattery::STA_GOOD_FOR_TASK;

                    pubStateMsg("SOC is good for task");
                }
            }
            else if (Soc >= full_thresh_)
            {
                if (state_ == whi_interfaces::WhiBattery::STA_CHARGING ||
                    state_ == whi_interfaces::WhiBattery::STA_GOOD_FOR_TASK)
                {
                    if (charger_handshake_)
                    {
                        // send msg for cancelling charger
                    }
                    else
                    {
                        setPoseRegGoal();

                    }

                    state_ = whi_interfaces::WhiBattery::STA_NORMAL;

                    pubStateMsg("SOC is full");
                }
            }
        }
    }

    bool BatteryMonitor::setMoveBaseGoal(const geometry_msgs::Pose* Goal, Intertype Blocktype)
    {
        if (!movebase_client_)
        {
            movebase_client_ = std::make_unique<MoveBaseClient>("move_base", true);
        }

        // wait for the action server to come up
        ROS_INFO("Waiting for the move_base action server to come up");
	    while (!movebase_client_->waitForServer(ros::Duration(1.0)))
	    {
            ROS_WARN_STREAM("can't set the goal to move_base, please check if the action server is on");
		    return false;
	    }

        move_base_msgs::MoveBaseGoal goalMsg;
        goalMsg.target_pose.header.frame_id = "map";
        goalMsg.target_pose.header.stamp = ros::Time::now();
        if (Goal)
        {
            goalMsg.target_pose.pose = *Goal;
            if (Blocktype == BLOCK)
            {
                goalMsg.inter_type = move_base_msgs::MoveBaseGoal::INTERACTION_BLOCK;
            }
            else if (Blocktype == UNBLOCK)
            {
                goalMsg.inter_type = move_base_msgs::MoveBaseGoal::INTERACTION_UNBLOCK;
            }
            else if (Blocktype == WAITBLOCK)
            {
                goalMsg.inter_type = move_base_msgs::MoveBaseGoal::INTERACTION_WAITBLOCK;
            }
        }
	    else
        {
            if (Blocktype == BLOCK)
            {
                goalMsg.inter_type = move_base_msgs::MoveBaseGoal::INTERACTION_BLOCK;
            }
            else if (Blocktype == UNBLOCK)
            {
                goalMsg.inter_type = move_base_msgs::MoveBaseGoal::INTERACTION_UNBLOCK;
            }
            else if (Blocktype == WAITBLOCK)
            {
                goalMsg.inter_type = move_base_msgs::MoveBaseGoal::INTERACTION_WAITBLOCK;
            }
        }

	    movebase_client_->sendGoal(goalMsg,
            std::bind(&BatteryMonitor::callbackMoveBaseGoalDone, this, std::placeholders::_1, std::placeholders::_2),
		    std::bind(&BatteryMonitor::callbackMoveBaseGoalActive, this),
		    std::bind(&BatteryMonitor::callbackMoveBaseGoalFeedback, this, std::placeholders::_1));

        movebase_try_time_ = 0.0;
        movebase_stuck_time_ = 0.0;

        return true;
    }

    void BatteryMonitor::cancelMovebaseGoal()
    {
        if (!movebase_client_)
        {
            movebase_client_ = std::make_unique<MoveBaseClient>("move_base", true);
        }
	    // wait for the action server to come up
	    while (!movebase_client_->waitForServer(ros::Duration(5.0)))
	    {
		    ROS_INFO("Waiting for the move_base action server to come up");
	    }
	    movebase_client_->cancelAllGoals();
    }

    void BatteryMonitor::callbackMoveBaseGoalDone(const actionlib::SimpleClientGoalState& State,
        const move_base_msgs::MoveBaseResultConstPtr& Result)
    {
#ifdef DEBUG
	    std::cout << "goal state " << std::to_string(State.state_) << std::endl;
#endif
        if (state_ == whi_interfaces::WhiBattery::STA_CHARGING)
        {
            if (State.state_ == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
            }
            else if (State.state_ == actionlib::SimpleClientGoalState::ABORTED)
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
                state_ = whi_interfaces::WhiBattery::STA_NORMAL;
            }
        }
        else if (state_ == whi_interfaces::WhiBattery::STA_FAILURE_RECOVERING)
        {
            // IMPORTANT: DO NOT SEND GOAL DIRECTLY IN ITS CALLBACK DONE,
            // otherwise it would cause state re-entry bug
            // using the eventqueue to send goal in separate thread
            queue_move_base_->produce(std::bind(&BatteryMonitor::setMoveBaseGoal, this, nullptr, UNBLOCK), "move_base");

            setFailedRetry();
            state_ = whi_interfaces::WhiBattery::STA_NORMAL;
        }
    }

    void BatteryMonitor::callbackMoveBaseGoalActive()
    {

    }

    void BatteryMonitor::callbackMoveBaseGoalFeedback(const move_base_msgs::MoveBaseFeedbackConstPtr& Feedback)
    {
        static geometry_msgs::Pose prePose = Feedback->base_position.pose;
        static ros::Time preTime_ = ros::Time::now();
        ros::Time nowTime = ros::Time::now();

        prePose = Feedback->base_position.pose;
        preTime_ = nowTime;
    }

    bool BatteryMonitor::setPoseRegGoal()
    {
        if (!pose_reg_client_)
        {
            pose_reg_client_ = std::make_unique<PoseRegClient>("pose_registration", true);
        }

        // wait for the action server to come up
        ROS_INFO("Waiting for the pose_registration action server to come up");
	    while (!pose_reg_client_->waitForServer(ros::Duration(1.0)))
	    {
            ROS_WARN_STREAM("can't set the goal to pose_registration, please check if the action server is on");
		    return false;
	    }

        whi_interfaces::PoseRegistrationGoal goalMsg;
        goalMsg.target_pose.header.frame_id = "charging_safe_pose"; // flag of back to the safe pose to avoid collision

	    pose_reg_client_->sendGoal(goalMsg,
            std::bind(&BatteryMonitor::callbackPoseRegGoalDone, this, std::placeholders::_1, std::placeholders::_2),
		    std::bind(&BatteryMonitor::callbackPoseRegGoalActive, this),
		    std::bind(&BatteryMonitor::callbackPoseRegGoalFeedback, this, std::placeholders::_1));

        ++pose_registration_tried_count_;

        return true;
    }

    void BatteryMonitor::callbackPoseRegGoalDone(const actionlib::SimpleClientGoalState& State,
            const whi_interfaces::PoseRegistrationResultConstPtr& Result)
    {
        if (State.state_ == actionlib::SimpleClientGoalState::SUCCEEDED)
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
        else if (State.state_ == actionlib::SimpleClientGoalState::ABORTED)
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
	
    void BatteryMonitor::callbackPoseRegGoalActive()
    {

    }
	
    void BatteryMonitor::callbackPoseRegGoalFeedback(
        const whi_interfaces::PoseRegistrationFeedbackConstPtr& Feedback)
    {

    }

    void BatteryMonitor::subCallbackCurrentGoal(const geometry_msgs::PoseStamped::ConstPtr& Goal)
    {
        ROS_INFO("in subCallbackCurrentGoal");
        if (Goal->pose != coarse_goal_ && state_ == whi_interfaces::WhiBattery::STA_GOOD_FOR_TASK)
        {
            if (charger_handshake_)
            {
                // send msg for cancelling charger
            }

            state_ = whi_interfaces::WhiBattery::STA_NORMAL;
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

    bool BatteryMonitor::exceedMaxTryTime(const geometry_msgs::Pose& SrcPose, const geometry_msgs::Pose& DstPose,
        const geometry_msgs::Pose& PrePose, double TimeSpan)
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
        std_msgs::String msgState;
        msgState.data.assign(Msg);
        pub_state_->publish(msgState);
    }

    void BatteryMonitor::isNewGoalArrived(const ros::TimerEvent& Event)
    {
        if (state_ == whi_interfaces::WhiBattery::STA_GOOD_FOR_TASK)
        {
            std_srvs::SetBool srv;
            srv.request.data = true;
            if (new_arrived_client_.call(srv))
            {
                if (srv.response.success)
                {
                    ROS_INFO("srv.response.success, new goal arrived");
                    state_ = whi_interfaces::WhiBattery::STA_NORMAL;
                    setPoseRegGoal();
                }
            }
            else
            {
                ROS_ERROR("Failed to call service new_arrived");
            }        
        }
    }

    void BatteryMonitor::subCallbackMotionState(const whi_interfaces::WhiMotionState::ConstPtr& MotionState)
    {
        motion_state_ = MotionState->state;
    }

#if DEBUG_INTERACTION
    void BatteryMonitor::subCallbackEngMsg(const whi_interfaces::WhiEng::ConstPtr& Msg)
    {
        debug_soc_ = Msg->eng_flag;
    }
#endif
}
