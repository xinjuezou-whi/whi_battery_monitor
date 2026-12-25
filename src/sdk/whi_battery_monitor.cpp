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
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <angles/angles.h>
#include <std_msgs/msg/string.hpp>
#include <nav2_util/robot_utils.hpp>
#include <nav2_util/geometry_utils.hpp>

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
        node_handle_->declare_parameter("debug.simulate_charge", false);
        node_handle_->declare_parameter("debug.print_state", false);

        frameId = node_handle_->get_parameter("frame_id").as_string();
        charge_thresh_ = node_handle_->get_parameter("charge_thresh").as_int();
        ready_thresh_ = node_handle_->get_parameter("ready_thresh").as_int();
        ready_thresh_ = ready_thresh_ <= charge_thresh_ ? charge_thresh_ + 1 : ready_thresh_;
        full_thresh_ = node_handle_->get_parameter("full_thresh").as_int();
        full_thresh_ = full_thresh_ < ready_thresh_ ? ready_thresh_ + 1 : full_thresh_;
        debug_simulate_charge_ = node_handle_->get_parameter("debug.simulate_charge").as_bool();
        debug_print_state_ = node_handle_->get_parameter("debug.print_state").as_bool();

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
            node_handle_->declare_parameter("modbus.protocol_config", std::string());
            node_handle_->declare_parameter("modbus.modbus_instance", std::string("stand_alone"));
            node_handle_->declare_parameter("modbus.device_addr", 0);

            std::string protocolConfig = node_handle_->get_parameter("modbus.protocol_config").as_string();
            std::string modbusInstance = node_handle_->get_parameter("modbus.modbus_instance").as_string();
            int deviceAddr = node_handle_->get_parameter("modbus.device_addr").as_int();

            if (modbusInstance == "stand_alone")
            {
                node_handle_->declare_parameter("modbus.stand_alone.bus_addr", "ttyUSB0");
                node_handle_->declare_parameter("modbus.stand_alone.baudrate", 9600);
                std::string busAddr = node_handle_->get_parameter("modbus.stand_alone.bus_addr").as_string();
                int baudrate = node_handle_->get_parameter("modbus.stand_alone.baudrate").as_int();

                battery_inst_ = std::make_unique<BatteryModbus>(node_handle_, busAddr, deviceAddr, baudrate);
            }
            else
            {
                node_handle_->declare_parameter("modbus.server_depend.modbus_service", "modbus_request");
                std::string service = node_handle_->get_parameter("modbus.server_depend.modbus_service").as_string();
                battery_inst_ = std::make_unique<BatteryModbus>(node_handle_, deviceAddr, service);
            }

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
            node_handle_->declare_parameter("auto_charge.failed_retry_delay", 10.0);
            failed_retry_delay_ = node_handle_->get_parameter("auto_charge.failed_retry_delay").as_double();

            std::vector<double> coarseList;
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
            prestage_goal_.position.x = coarseList[0];
            prestage_goal_.position.y = coarseList[1];
            prestage_goal_.position.z = 1.0;
            tf2::Quaternion orientation;
		    orientation.setRPY(0.0, 0.0, angles::from_degrees(coarseList[2]));
            prestage_goal_.orientation = tf2::toMsg(orientation);
            
            std::vector<double> bufferList;
            node_handle_->declare_parameter("auto_charge.buffer_pose", std::vector<double>{});
            if (node_handle_->get_parameter("auto_charge.buffer_pose", bufferList) && !bufferList.empty())
            {
                if (bufferList.size() < 2)
                {
                    bufferList.push_back(0.5 + coarseList[1]);
                    bufferList.push_back(coarseList[2]);
                }
                else if (bufferList.size() < 3)
                {
                    bufferList.push_back(coarseList[2]);
                }

                buffer_goal_ = std::make_shared<geometry_msgs::msg::Pose>();
                buffer_goal_->position.x = bufferList[0];
                buffer_goal_->position.y = bufferList[1];
                buffer_goal_->position.z = 1.0;
                orientation.setRPY(0.0, 0.0, angles::from_degrees(bufferList[2]));
                buffer_goal_->orientation = tf2::toMsg(orientation);
            }

            node_handle_->declare_parameter("auto_charge.backup.dist", 1.0);
            backup_dist_ = node_handle_->get_parameter("auto_charge.backup.dist").as_double();
            node_handle_->declare_parameter("auto_charge.backup.velocity", 0.15);
            backup_velocity_ = node_handle_->get_parameter("auto_charge.backup.velocity").as_double();
            node_handle_->declare_parameter("auto_charge.backup.time_allowance", 10.0);
            backup_time_allowance_ = node_handle_->get_parameter("auto_charge.backup.time_allowance").as_double();

            // clients
            nav_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
                node_handle_, "navigate_to_pose");
            backup_client_ = rclcpp_action::create_client<nav2_msgs::action::BackUp>(
                node_handle_, "backup");
            // services
            service_state_ = node_handle_->create_service<whi_interfaces::srv::WhiSrvBatteryState>("battery_state", 
                std::bind(&BatteryMonitor::onServiceState, this, std::placeholders::_1, std::placeholders::_2));
            service_forced_docking_ = node_handle_->create_service<std_srvs::srv::Trigger>("forced_docking",
                std::bind(&BatteryMonitor::onServiceForcedDocking, this, std::placeholders::_1, std::placeholders::_2));
            service_forced_undocking_ = node_handle_->create_service<std_srvs::srv::Trigger>("forced_undocking",
                std::bind(&BatteryMonitor::onServiceForcedUndocking, this, std::placeholders::_1, std::placeholders::_2));

            node_handle_->declare_parameter("auto_charge.io_service", "modbus_io_request");
            auto ioService = node_handle_->get_parameter("auto_charge.io_service").as_string();
            node_handle_->declare_parameter("auto_charge.io_addr", 17);
            io_addr_ = node_handle_->get_parameter("auto_charge.io_addr").as_int();
            io_client_ = node_handle_->create_client<whi_interfaces::srv::WhiSrvIo>(ioService);

            node_handle_->declare_parameter("auto_charge.indicator_topic", "lamp_request");
            auto indicatorTopic = node_handle_->get_parameter("auto_charge.indicator_topic").as_string();
			pub_indicator_state_ = node_handle_->create_publisher<whi_interfaces::msg::WhiIndicator>(indicatorTopic, 10);

            node_handle_->declare_parameter("auto_charge.dock_pose_topic", "detected_dynamic_pose");
            auto dockPoseTopic = node_handle_->get_parameter("auto_charge.dock_pose_topic").as_string();
            sub_dock_pose_ = node_handle_->create_subscription<geometry_msgs::msg::PoseStamped>(
				dockPoseTopic, 1, std::bind(&BatteryMonitor::callbackDockPose, this, std::placeholders::_1));
            node_handle_->declare_parameter("auto_charge.global_frame", "odom");
            global_frame_ = node_handle_->get_parameter("auto_charge.global_frame").as_string();
            node_handle_->declare_parameter("auto_charge.base_frame", "base_link");
            base_frame_ = node_handle_->get_parameter("auto_charge.base_frame").as_string();
            tf_ = std::make_shared<tf2_ros::Buffer>(node_handle_->get_clock());
            tf_->setUsingDedicatedThread(true);
            tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
            node_handle_->declare_parameter("auto_charge.in_dock_dist", 1.0);
            in_dock_dist_ = node_handle_->get_parameter("auto_charge.in_dock_dist").as_double();
        }

        pub_state_ = node_handle_->create_publisher<whi_interfaces::msg::WhiState>("whi_state", 10);

        if (debug_simulate_charge_)
        {
            soc_ = 100;
            sub_eng_ = node_handle_->create_subscription<whi_interfaces::msg::WhiEng>(
                "debug_auto_charge", 1,
                std::bind(&BatteryMonitor::subCallbackEngMsg, this, std::placeholders::_1));
        }
        else
        {
            soc_ = -1;
        }

        node_handle_->declare_parameter("publish_frequency", 0.5);
        double publishFrequency = node_handle_->get_parameter("publish_frequency").as_double();
        publish_duration_ = 1.0 / publishFrequency;

        // spinner
        node_handle_->declare_parameter("frequency", 10.0);
        double frequency = node_handle_->get_parameter("frequency").as_double();
        auto period = std::chrono::duration<double>(1.0 / frequency);
        non_realtime_loop_ = node_handle_->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            std::bind(&BatteryMonitor::update, this));
    }

    void BatteryMonitor::update()
    {   
        static rclcpp::Time lastTime = node_handle_->now();
        rclcpp::Time currentTime = node_handle_->now();
        elapsed_time_ = currentTime - lastTime;
        lastTime = currentTime;

        static rclcpp::Time lastReadTime = node_handle_->now();
        if ((currentTime - lastReadTime).seconds() > publish_duration_)
        {
            lastReadTime = currentTime;

            if (!debug_simulate_charge_)
            {
                battery_inst_->request();
                auto current = battery_inst_->readSoc();
                // if the soc changes too much suddenly, consider it as a read failure and retry in next loop
                if (soc_ == -1 || fabs(current - soc_) < 10)
                {
                    soc_ = current;
                }
            }
            if (auto_charge_active_)
            {
                chargeRelayState();
            }
        }

        if (!failed_retry_.first)
        {
            handleAutoCharge(soc_);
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

        if (debug_print_state_)
        {
            switch (state_)
            {
            case whi_interfaces::msg::WhiBattery::STA_NORMAL:
                std::cout << "normal: " << std::dec << soc_ << std::endl;
                break;
            case whi_interfaces::msg::WhiBattery::STA_PRE_STAGING:
                std::cout << "pre staging: " << std::dec << soc_ << std::endl;
                break;
            case whi_interfaces::msg::WhiBattery::STA_DOCKING:
                std::cout << "docking: " << std::dec << soc_ << std::endl;
                break;
            case whi_interfaces::msg::WhiBattery::STA_CHARGING:
                std::cout << "charging: " << std::dec << soc_ << std::endl;
                break;
            case whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK:
                std::cout << "charging but good for task: " << std::dec << soc_ << std::endl;
                break;
            case whi_interfaces::msg::WhiBattery::STA_FAILURE_RECOVERING:
                std::cout << "failure recovering: " << std::dec << soc_ << std::endl;
                break;
            case whi_interfaces::msg::WhiBattery::STA_FAULT:
                std::cout << "fault: " << std::dec << soc_ << std::endl;
                break;
            default:
                std::cout << "unexpected state " << state_ << ": " << std::dec << soc_ << std::endl;
                break;
            }
        }
    }

    void BatteryMonitor::handleAutoCharge(int16_t Soc)
    {
        if (auto_charge_active_)
        {
            {
                const std::lock_guard<std::mutex> lock(mtx_);
            }
            if ((Soc > 0 && Soc <= charge_thresh_) || forced_docking_)
            {
                if (state_ == whi_interfaces::msg::WhiBattery::STA_NORMAL ||
                    state_ == whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK ||
                    state_ == whi_interfaces::msg::WhiBattery::STA_FAILURE_RECOVERING)
                {
                    if (charger_handshake_)
                    {
                        // send msg for requesting charger
                    }
                    else
                    {
                        setNavToPoseGoal(prestage_goal_);
                    }
                }
                else if (state_ == whi_interfaces::msg::WhiBattery::STA_DOCKING)
                {
                    if (isInDockingPose(in_dock_dist_) && charge_relay_)
                    {
                        stateUpdate(whi_interfaces::msg::WhiBattery::STA_CHARGING);
                        forced_docking_ = false;
                    }
                }
            }
            else if (Soc >= ready_thresh_ && Soc < full_thresh_)
            {
                if (state_ == whi_interfaces::msg::WhiBattery::STA_CHARGING)
                {
                    stateUpdate(whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK);
                }
                else if (state_ == whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK)
                {
                    if (!isInDockingPose(in_dock_dist_) && !charge_relay_)
                    {
                        stateUpdate(whi_interfaces::msg::WhiBattery::STA_NORMAL);
                    }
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
                        activateCharge(false);
                        // then backup first
                        setBackupGoal();
                    }
                }
            }
        }

        publishState(state_);
        if (state_ == whi_interfaces::msg::WhiBattery::STA_CHARGING ||
            state_ == whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK)
        {
            whi_interfaces::msg::WhiIndicator indicatorMsg;
            indicatorMsg.name = "lamp";
            indicatorMsg.param = "charging";
            pub_indicator_state_->publish(indicatorMsg);
        }
    }

    bool BatteryMonitor::setNavToPoseGoal(const geometry_msgs::msg::Pose& Goal)
    {
        // wait for the action server to come up
        RCLCPP_INFO(node_handle_->get_logger(), "Waiting for the navigate_to_pose action server to come up");
	    if (!nav_client_->wait_for_action_server(std::chrono::seconds(1)))
	    {
            // try later
            setFailedRetry();

            RCLCPP_WARN_STREAM(node_handle_->get_logger(), 
                "can't set the goal to navigate_to_pose, please check if the action server is on");
		    return false;
	    }

        auto goalMsg = nav2_msgs::action::NavigateToPose::Goal();
        goalMsg.pose.header.frame_id = "map";
        goalMsg.pose.header.stamp = node_handle_->now();
        goalMsg.pose.pose = Goal;

        auto goalOptions = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
        goalOptions.goal_response_callback =
            std::bind(&BatteryMonitor::callbackNavToPoseGoalResponse, this, std::placeholders::_1);
        goalOptions.feedback_callback =
            std::bind(&BatteryMonitor::callbackNavToPoseGoalFeedback, this, std::placeholders::_1, std::placeholders::_2);
        goalOptions.result_callback =
            std::bind(&BatteryMonitor::callbackNavToPoseGoalResult, this, std::placeholders::_1);

	    nav_client_->async_send_goal(goalMsg, goalOptions);

        return true;
    }

    void BatteryMonitor::cancelNavToPoseGoal()
    {
	    // wait for the action server to come up
	    if (!nav_client_->wait_for_action_server(std::chrono::seconds(1)))
	    {
		    RCLCPP_INFO(node_handle_->get_logger(), "Waiting for the navigate_to_pose action server to come up");
	    }
	    nav_client_->async_cancel_all_goals();
    }

    void BatteryMonitor::callbackNavToPoseGoalResponse(const NavToGoalHandle::SharedPtr& GoalHandle)
    {
        auto goalHandle = GoalHandle.get();
        if (!goalHandle)
        {
            // try later
            setFailedRetry();

            RCLCPP_ERROR(node_handle_->get_logger(), "Goal was rejected by navigate_to_pose server");
        }
        else
        {
            if (soc_ <= charge_thresh_ || forced_docking_)
            {
                const std::lock_guard<std::mutex> lock(mtx_);
                // initiate the state of state machine
                stateUpdate(whi_interfaces::msg::WhiBattery::STA_PRE_STAGING);
            }

            RCLCPP_INFO(node_handle_->get_logger(), "Goal accepted by navigate_to_pose server, waiting for result");
        }
    }

    void BatteryMonitor::callbackNavToPoseGoalResult(const NavToGoalHandle::WrappedResult& Result)
    {
#ifdef DEBUG
	    std::cout << "goal state " << std::to_string(static_cast<int>(Result.code)) << std::endl;
#endif
        if (Result.code == rclcpp_action::ResultCode::SUCCEEDED)
        {
            if (state_ == whi_interfaces::msg::WhiBattery::STA_PRE_STAGING)
            {
                stateUpdate(whi_interfaces::msg::WhiBattery::STA_DOCKING);
            }
            else if (state_ == whi_interfaces::msg::WhiBattery::STA_FAULT)
            {
                // do nothing: 
                // 1. in buffer pose with fault
            }
        }
        else
        {
            if (state_ == whi_interfaces::msg::WhiBattery::STA_PRE_STAGING)
            {
                // try later
                setFailedRetry();
                stateUpdate(whi_interfaces::msg::WhiBattery::STA_FAILURE_RECOVERING);
            }
            else if (state_ == whi_interfaces::msg::WhiBattery::STA_FAULT)
            {
                // do nothing: 
                // 1. to buffer pose with fault
            }
        }
    }

    void BatteryMonitor::callbackNavToPoseGoalFeedback(NavToGoalHandle::SharedPtr GoalHandle,
        const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> Feedback)
    {
        static geometry_msgs::msg::Pose prePose = Feedback->current_pose.pose;
        static rclcpp::Time preTime_ = node_handle_->now();
        rclcpp::Time nowTime = node_handle_->now();

        prePose = Feedback->current_pose.pose;
        preTime_ = nowTime;
    }

    bool BatteryMonitor::setBackupGoal()
    {
        // wait for the action server to come up
        RCLCPP_INFO(node_handle_->get_logger(), "Waiting for the backup action server to come up");
	    if (!backup_client_->wait_for_action_server(std::chrono::seconds(1)))
	    {
            RCLCPP_WARN_STREAM(node_handle_->get_logger(), 
                "can't set the goal to backup, please check if the action server is on");
		    return false;
	    }

        auto goalMsg = nav2_msgs::action::BackUp::Goal();
        goalMsg.target.x = backup_dist_;
        goalMsg.target.y = 0.0;
        goalMsg.target.z = 0.0;
        goalMsg.speed = backup_velocity_;
        goalMsg.time_allowance = rclcpp::Duration::from_seconds(backup_time_allowance_);

        auto goalOptions = rclcpp_action::Client<nav2_msgs::action::BackUp>::SendGoalOptions();
        goalOptions.goal_response_callback =
            std::bind(&BatteryMonitor::callbackBackupGoalResponse, this, std::placeholders::_1);
        goalOptions.feedback_callback =
            std::bind(&BatteryMonitor::callbackBackupGoalFeedback, this, std::placeholders::_1, std::placeholders::_2);
        goalOptions.result_callback =
            std::bind(&BatteryMonitor::callbackBackupGoalResult, this, std::placeholders::_1);

	    backup_client_->async_send_goal(goalMsg, goalOptions);

        return true;
    }

    void BatteryMonitor::callbackBackupGoalResponse(const BackupHandle::SharedPtr& GoalHandle)
    {
        auto goalHandle = GoalHandle.get();
        if (!goalHandle)
        {
            RCLCPP_ERROR(node_handle_->get_logger(), "Goal was rejected by backup server");
        }
        else
        {
            RCLCPP_INFO(node_handle_->get_logger(), "Goal accepted by backup server, waiting for result");
        }
    }

    void BatteryMonitor::callbackBackupGoalResult(const BackupHandle::WrappedResult& Result)
    {
        if (Result.code == rclcpp_action::ResultCode::SUCCEEDED)
        {
            stateUpdate(whi_interfaces::msg::WhiBattery::STA_NORMAL);

            if (buffer_goal_ != nullptr)
            {
                // IMPORTANT: DO NOT SEND GOAL DIRECTLY IN ITS CALLBACK DONE,
                // otherwise it would cause state re-entry bug
                // using the eventqueue to send goal in separate thread
                queue_move_base_->produce(
                    std::bind(&BatteryMonitor::setNavToPoseGoal, this, *buffer_goal_), "move_base");
            }
        }
        else
        {
            stateUpdate(whi_interfaces::msg::WhiBattery::STA_FAULT);
        }
    }

    void BatteryMonitor::callbackBackupGoalFeedback(BackupHandle::SharedPtr GoalHandle,
        const std::shared_ptr<const nav2_msgs::action::BackUp::Feedback> Feedback)
    {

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

            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
    }

    void BatteryMonitor::setFailedRetry()
    {
        failed_retry_.first = true;
        failed_retry_.second = failed_retry_delay_;

        forced_docking_ = false;
    }

    void BatteryMonitor::publishState(int State)
    {
        std::string stateStr;
        switch (State)
        {
        case whi_interfaces::msg::WhiBattery::STA_NORMAL:
            stateStr.assign("normal");
            break;
        case whi_interfaces::msg::WhiBattery::STA_NEED_CHARGING:
            stateStr.assign("need_charging");
            break;
        case whi_interfaces::msg::WhiBattery::STA_PRE_STAGING:
            stateStr.assign("pre_staging");
            break;
        case whi_interfaces::msg::WhiBattery::STA_DOCKING:
            stateStr.assign("docking");
            break;
        case whi_interfaces::msg::WhiBattery::STA_CHARGING:
            stateStr.assign("charging");
            break;
        case whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK:
            stateStr.assign("charging_good_for_task");
            break;
        case whi_interfaces::msg::WhiBattery::STA_FULL:
            stateStr.assign("full");
            break;
        case whi_interfaces::msg::WhiBattery::STA_FAILURE_RECOVERING:
            stateStr.assign("recovering");
            break;
        case whi_interfaces::msg::WhiBattery::STA_FAULT:
            stateStr.assign("fault");
            break;
        default:
            stateStr.assign("undefined_state");
            break;
        }

        publishState(whi_interfaces::msg::WhiState::INFO, "state", stateStr);
    }

	void BatteryMonitor::publishState(int Level, const std::string& Key, const std::string& Value,
		const std::string& Description/* = std::string("")*/)
	{
		std::vector<std::pair<std::string, std::string>> keyAndValues = { std::make_pair(Key, Value) };

		whi_interfaces::msg::WhiState stateMsg;
		stateMsg.header.stamp = node_handle_->get_clock()->now();
		stateMsg.hardware_id = "whi_battery_monitor";
		stateMsg.level = Level;
		stateMsg.description = Description;
		for (const auto& it : keyAndValues)
		{
			diagnostic_msgs::msg::KeyValue value;
			value.key = it.first;
			value.value = it.second;
			stateMsg.values.push_back(value);
		}
	
		pub_state_->publish(stateMsg);
	}

    void BatteryMonitor::onServiceState(const std::shared_ptr<whi_interfaces::srv::WhiSrvBatteryState::Request> Request,
        std::shared_ptr<whi_interfaces::srv::WhiSrvBatteryState::Response> Response)
    {
        Response->state.header.stamp = node_handle_->now();
        Response->state.header.frame_id = battery_inst_->getFrameId();
        Response->state.state = state_;
        Response->result = true;
    }

    void BatteryMonitor::onServiceForcedDocking(const std::shared_ptr<std_srvs::srv::Trigger::Request> Request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> Response)
    {
        if (auto_charge_active_)
        {
            if (!forced_docking_ && (
                state_ == whi_interfaces::msg::WhiBattery::STA_NORMAL ||
                state_ == whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK ||
                state_ == whi_interfaces::msg::WhiBattery::STA_FAILURE_RECOVERING))
            {
                forced_docking_ = true;

                Response->success = true;
                Response->message = "forced docking initiated";
            }
            else
            {
                Response->success = false;
                Response->message = "robot is not in a state that allows forced docking";
            }
        }
        else
        {
            Response->success = false;
            Response->message = "auto charge is not active";
        }
    }

    void BatteryMonitor::onServiceForcedUndocking(const std::shared_ptr<std_srvs::srv::Trigger::Request> Request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> Response)
    {
        if (auto_charge_active_)
        {
            if (state_ == whi_interfaces::msg::WhiBattery::STA_CHARGING ||
                state_ == whi_interfaces::msg::WhiBattery::STA_GOOD_FOR_TASK)
            {
                activateCharge(false);
                Response->success = setBackupGoal();
                Response->message = Response->success ? "forced undocking initiated" : "failed to initiate forced undocking";
            }
            else
            {
                Response->success = false;
                Response->message = "robot is not in a state that allows forced undocking";
            }
        }
        else
        {
            Response->success = false;
            Response->message = "auto charge is not active";
        }
    }

    void BatteryMonitor::activateCharge(bool Activate)
    {
        if (io_client_)
        {
            auto request = std::make_shared<whi_interfaces::srv::WhiSrvIo::Request>();
            request->io.addr = io_addr_;
            request->io.operation = 1;
            request->io.level = Activate ? 1 : 0;

            io_client_->async_send_request(
                request,
                [this, request](rclcpp::Client<whi_interfaces::srv::WhiSrvIo>::SharedFuture future)
                {
                    if (future.get()->result)
                    {
                        charge_relay_ = request->io.level ? true : false;
                        // RCLCPP_INFO(node_handle_->get_logger(), "IO service returned level: %d", future.get()->level);
                    }
                    else
                    {
                        RCLCPP_ERROR(node_handle_->get_logger(), "Write IO service failed");
                    }
                });
        }
        else
        {
            RCLCPP_ERROR(node_handle_->get_logger(), "IO service is not initialized");
        }
    }

    void BatteryMonitor::chargeRelayState()
    {
        if (io_client_)
        {
            auto request = std::make_shared<whi_interfaces::srv::WhiSrvIo::Request>();
            request->io.addr = io_addr_;
            request->io.operation = 0;

            io_client_->async_send_request(
                request,
                [this](rclcpp::Client<whi_interfaces::srv::WhiSrvIo>::SharedFuture future)
                {
                    if (future.get()->result)
                    {
                        charge_relay_ = future.get()->level == 1 ? true : false;
                        // RCLCPP_INFO(node_handle_->get_logger(), "IO service returned level: %d", future.get()->level);
                    }
                    else
                    {
                        RCLCPP_ERROR(node_handle_->get_logger(), "Read IO service failed");
                    }
                });
        }
        else
        {
            RCLCPP_ERROR(node_handle_->get_logger(), "IO service is not initialized");
        }
    }

    void BatteryMonitor::callbackDockPose(const geometry_msgs::msg::PoseStamped::SharedPtr Msg)
    {
        // get transform from dock pose to global frame
        geometry_msgs::msg::TransformStamped transform = tf_->lookupTransform(
            global_frame_,         // target frame
            Msg->header.frame_id,  // source frame
            tf2::TimePointZero     // latest available
        );
        tf2::doTransform(*Msg, dock_pose_in_global_, transform);
    }

    bool BatteryMonitor::isInDockingPose(double Tolerance/* = 0.1*/)
    {
        geometry_msgs::msg::PoseStamped currentPose;
		if (!nav2_util::getCurrentPose(currentPose, *tf_, global_frame_, base_frame_, 0.5))
		{
			RCLCPP_ERROR(node_handle_->get_logger(), "Current robot pose is not available");
            return false;
		}

        auto dist = nav2_util::geometry_utils::euclidean_distance(dock_pose_in_global_, currentPose);

        return dist < Tolerance;
    }

    void BatteryMonitor::stateUpdate(int State)
    {
        state_ = State;
    }

    void BatteryMonitor::subCallbackEngMsg(const whi_interfaces::msg::WhiEng::SharedPtr Msg)
    {
        soc_ = Msg->eng_flag;
    }
}
