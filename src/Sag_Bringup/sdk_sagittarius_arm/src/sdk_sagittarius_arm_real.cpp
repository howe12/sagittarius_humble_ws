/*
 *  Copyright (c) 2023, NXROBO Ltd.
 *
 *  Licensed under the Apache License, Version 2.0 (the "License");
 *  you may not use this file except in compliance with the License.
 *  You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 *  Unless required by applicable law or agreed to in writing, software
 *  distributed under the License is distributed on an "AS IS" BASIS,
 *  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *  See the License for the specific language governing permissions and
 *  limitations under the License.
 *
 *  Authors: Litian Zhuang <litian.zhuang@nxrobo.com>
 */
#include <sdk_sagittarius_arm/sdk_sagittarius_arm_real.h>
#include <sdk_sagittarius_arm/sdk_safety_utils.h>
#include <cmath>
using namespace std::placeholders;
using namespace std::chrono_literals;

namespace sdk_sagittarius_arm
{
    SagittariusArmReal::SagittariusArmReal(bool & success, const rclcpp::NodeOptions & options) : rclcpp::Node("sdk_sagittarius_arm_real", options)
    {
        sgr_init_parameters();
        if (!get_param_from_yaml_urdf()) {
            RCLCPP_FATAL(LOGGER, "Invalid SGR532 configuration; refusing to initialize driver.");
            success = false;
            return;
        }
        if (!sgr_init_driver()) {
            success = false;
            return;
        }
        sgr_init_topics();
        sgr_wait_for_joint_states();
        sgr_init_setup();
        sgr_init_services();
    }
    SagittariusArmReal::~SagittariusArmReal()
    {
        if(pSDKarm != NULL)
        {
            delete pSDKarm;
        }
        DestroyThread(&mThrcv);

    }
    bool SagittariusArmReal::get_param_from_yaml_urdf()
    {
        int i;
        std::string urdf_string;
        urdf::Model urdfModel;
        YAML::Node joint_configs;
        // parameters_client_ = std::make_shared<rclcpp::SyncParametersClient>(this, "/" + robot_model + "/robot_state_publisher");
        parameters_client_ = std::make_shared<rclcpp::SyncParametersClient>(this, "/" + robot_name + "/robot_state_publisher");
        while (!parameters_client_->wait_for_service(1s))
        {
            if (!rclcpp::ok())
            {
                RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
                rclcpp::shutdown();
            }
            RCLCPP_INFO(this->get_logger(), "Service not available, waiting again...");
        }

        auto parameters = parameters_client_->get_parameters({ "robot_description" });
        for (auto& parameter : parameters)
        {
            if (parameter.get_name() == "robot_description")
            {
                urdf_string = parameter.value_to_string();
                break;
            }
        }
        urdfModel.initString(urdf_string);
        this->declare_parameter<std::string>("joint_configs", "");
        this->get_parameter("joint_configs", filepath_joint_configs);
        try{
            joint_configs = YAML::LoadFile(filepath_joint_configs.c_str());
        } 
        catch (YAML::BadFile & error) {
            RCLCPP_ERROR(LOGGER, "maybe can not read the file:%s",filepath_joint_configs.c_str());
            RCLCPP_FATAL(LOGGER, "YAML Error: '%s'", error.what());
            return false;
        }
        if (joint_configs.IsNull()) 
        {
            RCLCPP_FATAL(LOGGER, "joint config file was not found. Shutting down...");
            return false;
        }        
        const YAML::Node sleep_pos = joint_configs["sleep"];
        const YAML::Node joint_names = joint_configs["joint_names"];
        const YAML::Node joint_num_node = joint_configs["joint_num"];
        if (!joint_num_node || !sleep_pos || !joint_names ||
            !sleep_pos.IsSequence() || !joint_names.IsSequence())
        {
            RCLCPP_FATAL(
                LOGGER,
                "joint_num/sleep/joint_names must exist and sleep/joint_names must be sequences.");
            return false;
        }
        int joint_num = 0;
        std::vector<double> sleep_values;
        try {
            joint_num = joint_num_node.as<int>(0);
            for (std::size_t index = 0; index < sleep_pos.size(); ++index) {
                sleep_values.push_back(sleep_pos[index].as<double>());
            }
        } catch (const YAML::Exception & error) {
            RCLCPP_FATAL(LOGGER, "Invalid joint configuration values: %s", error.what());
            return false;
        }
        if (!sdk_sagittarius_arm::safety::validate_sleep_values(
                joint_num, sleep_values, joint_names.size()))
        {
            RCLCPP_FATAL(
                LOGGER,
                "joint_num (%d) must match sleep (%zu finite values) and be covered by joint_names (%zu).",
                joint_num, sleep_values.size(), joint_names.size());
            return false;
        }
        arm_info_res.num_joints = static_cast<int8_t>(joint_num);
        for (i = 0; i < joint_num; i++) {
            arm_info_res.sleep_pos.push_back(
                static_cast<float>(sleep_values[static_cast<std::size_t>(i)]));
        }
        try {
            for (i = 0; i < joint_num; i++) {
                const std::string joint_name =
                    joint_names[static_cast<std::size_t>(i)].as<std::string>();
                arm_info_res.joint_names.push_back(joint_name);
                urdf::JointConstSharedPtr urdf_joint = urdfModel.getJoint(joint_name);
                if (!urdf_joint || !urdf_joint->limits) {
                    RCLCPP_FATAL(LOGGER, "Failed to get joint %s from URDF.", joint_name.c_str());
                    return false;
                }
                const double upper_limit = urdf_joint->limits->upper;
                const double lower_limit = urdf_joint->limits->lower;
                const double velocity_limits = urdf_joint->limits->velocity;
                if (!sdk_sagittarius_arm::safety::is_finite(upper_limit) ||
                    !sdk_sagittarius_arm::safety::is_finite(lower_limit) ||
                    !sdk_sagittarius_arm::safety::is_finite(velocity_limits))
                {
                    RCLCPP_FATAL(LOGGER, "Joint %s has non-finite URDF limits.", joint_name.c_str());
                    return false;
                }
                arm_info_res.upper_joint_limits.push_back(upper_limit);
                arm_info_res.lower_joint_limits.push_back(lower_limit);
                arm_info_res.velocity_limits.push_back(velocity_limits);
            }
        } catch (const YAML::Exception & error) {
            RCLCPP_FATAL(LOGGER, "Invalid joint_names entry: %s", error.what());
            return false;
        }
        arm_info_res.upper_gripper_limit = arm_info_res.upper_joint_limits.at(arm_info_res.num_joints-1);
        arm_info_res.lower_gripper_limit = arm_info_res.lower_joint_limits.at(arm_info_res.num_joints-1);
        return true;
    }



    bool SagittariusArmReal::arm_get_robot_info(
        const std::shared_ptr<rmw_request_id_t> request_header, 
        const std::shared_ptr<sagittarius_common_msgs::srv::ArmInfo::Request> req, 
        const std::shared_ptr<sagittarius_common_msgs::srv::ArmInfo::Response> res)
    {
        (void)request_header;
        *res = arm_info_res;
        RCLCPP_INFO(this->get_logger(), "arm_get_robot_info is called ");
        return true;
    }


    void SagittariusArmReal::sgr_init_setup()
    {
        sleep(1);
        GetAndSetServoVelocity(pSDKarm);
        sleep(1);
        GetAndSetServoAcceleration(pSDKarm);
        sleep(1);
        GetAndSetServoTorque(pSDKarm);
        sleep(1);
    }


    bool SagittariusArmReal::sgr_init_driver()
    {
        int result = sdk_sagittarius_arm::ExitError;
        mThrcv = NULL;
        pSDKarm = NULL;
        if (exit_free_torque && !allow_torque_release_) {
            RCLCPP_WARN(
                LOGGER,
                "exit_free_torque=true is gated by allow_torque_release=false; automatic torque release stays disabled.");
        }
        const bool exit_release_enabled = exit_free_torque && allow_torque_release_;
        pSDKarm = new sdk_sagittarius_arm::CSDarmCommonSerial(serial_port, baudrate, time_limit, exit_release_enabled);
        result = pSDKarm->Init();
        if(result != sdk_sagittarius_arm::ExitError)
        {
            torque_status = true;
            StartReceiveSerail();
            return true;
        }
        else 
            return false;
    }


    bool SagittariusArmReal::DestroyThread(boost::thread **th)
    {
        if((*th) != NULL)
        {
            (*th)->interrupt();
            (*th)->join();
            delete (*th);
            (*th) = NULL;
            return true;
        }
        return true;
    }

    void SagittariusArmReal::sgr_init_parameters()
    {
        RCLCPP_INFO(LOGGER, "sgr_init_parameters");
        just_rviz_control = false;
        execute_gripper_traj = false;
        torque_status = false;
        this->declare_parameter<std::string>("serial_port", "/dev/sagittarius");
        this->declare_parameter<std::string>("baudrate", "1000000");
        this->declare_parameter<int>("time_limit", 5);
        this->declare_parameter<std::string>("robot_model", "");
        this->declare_parameter<std::string>("robot_name", "");
        this->declare_parameter<bool>("just_rviz_control", false);
        this->declare_parameter<bool>("exit_free_torque", false);   //程序退出时，是否释放舵机扭矩。
        this->declare_parameter<bool>("allow_torque_release", false);

        this->get_parameter("serial_port", serial_port);
        this->get_parameter("baudrate", baudrate);
        this->get_parameter("time_limit", time_limit);
        this->get_parameter("robot_model", robot_model);
        this->get_parameter("robot_name", robot_name);
        this->get_parameter("just_rviz_control", just_rviz_control);
        this->get_parameter("exit_free_torque", exit_free_torque);
        this->get_parameter("allow_torque_release", allow_torque_release_);
    }

    void SagittariusArmReal::sgr_init_topics()
    {
        sub_command_group = this->create_subscription<sagittarius_common_msgs::msg::JointGroupCommand>(
            "commands/joint_group",
            1,
            std::bind(&SagittariusArmReal::sgr_sub_command_group, this, _1));
        sub_command_single = this->create_subscription<sagittarius_common_msgs::msg::JointSingleCommand>(
            "commands/joint_single",
            1,
            std::bind(&SagittariusArmReal::sgr_sub_command_single, this, _1));
        sub_command_traj = this->create_subscription<sagittarius_common_msgs::msg::JointTrajectoryCommand>(
            "commands/joint_trajectory",
            1,
            std::bind(&SagittariusArmReal::sgr_sub_command_traj, this, _1));
        if(just_rviz_control)
        {
            sub_js = this->create_subscription<sensor_msgs::msg::JointState>(
                "joint_states",
                10,
                std::bind(&SagittariusArmReal::JointStatesCb, this, _1));
        }
        else
        {
            motionPlan_pub = this->create_publisher<sensor_msgs::msg::JointState>("joint_states",10);
        }
        sub_ct = this->create_subscription<std_msgs::msg::String>(
            "control_torque",
            10,
            std::bind(&SagittariusArmReal::ControlTorque, this, _1));
    }


    void SagittariusArmReal::sgr_init_services()
    {
        srv_get_servo_info = this->create_service<sagittarius_common_msgs::srv::ServoRtInfo>(
            "get_servo_info",
            std::bind(&SagittariusArmReal::arm_get_servo_info, this, _1, _2, _3));

        srv_get_robot_info = this->create_service<sagittarius_common_msgs::srv::ArmInfo>(
            "get_robot_info",
            std::bind(&SagittariusArmReal::arm_get_robot_info, this, _1, _2, _3)); //arm_get_robot_info
    }
    void SagittariusArmReal::sgr_sub_command_group(const sagittarius_common_msgs::msg::JointGroupCommand::SharedPtr msg)
    {
        if(pSDKarm!=NULL)
        {
            const std::vector<double> command(msg->cmd.begin(), msg->cmd.end());
            if (!sdk_sagittarius_arm::safety::validate_joint_command(
                    command, static_cast<std::size_t>(arm_info_res.num_joints)))
            {
                RCLCPP_ERROR(
                    LOGGER,
                    "Rejected JointGroupCommand: expected %d finite values, got %zu.",
                    static_cast<int>(arm_info_res.num_joints), command.size());
                return;
            }
            for (int index = 0; index < arm_info_res.num_joints; ++index) {
                angle[index] = static_cast<float>(command[static_cast<std::size_t>(index)]);
            }
            if(torque_status)
            {
                pSDKarm->SendArmAllServerCB(
                    angle[0], angle[1], angle[2], angle[3], angle[4], angle[5]);
            }
        }

    }
    void SagittariusArmReal::sgr_sub_command_single(const sagittarius_common_msgs::msg::JointSingleCommand::SharedPtr msg)
    {
        if (!sdk_sagittarius_arm::safety::is_finite(static_cast<double>(msg->cmd))) {
            RCLCPP_ERROR(LOGGER, "Rejected JointSingleCommand with non-finite target.");
            return;
        }
        arm_set_gripper_linear_position(static_cast<float>(msg->cmd * 2.0));

    }
    void SagittariusArmReal::sgr_sub_command_traj(const sagittarius_common_msgs::msg::JointTrajectoryCommand::SharedPtr msg)
    {
        RCLCPP_WARN(LOGGER, "sgr_sub_command_traj");
    }

    void SagittariusArmReal::sgr_wait_for_joint_states()
    {
        rclcpp::Rate r(10);
        while (rclcpp::ok() && !joint_states.name.size() && (!just_rviz_control))
        {
            rclcpp::spin_some(this->get_node_base_interface());
            r.sleep();
        }
    }
    
    void SagittariusArmReal::PublishJointStates(unsigned char *buf)
    {
        sensor_msgs::msg::JointState 		joint_state;
        struct  timeval    tv;
        struct  timezone   tz;
        gettimeofday(&tv,&tz);
        static long long ct,lt;
        joint_state.header.stamp = this->get_clock()->now();
        joint_state.name.resize(8);
        joint_state.position.resize(8);
        joint_state.name[0] = "joint1";
        joint_state.position[0] = (short(buf[0]|buf[1]<<8))/1800.0*PI;
        joint_state.name[1] = "joint2";
        joint_state.position[1] = (short(buf[2]|buf[3]<<8))/1800.0*PI;
        joint_state.name[2] = "joint3";
        joint_state.position[2] = (short(buf[4]|buf[5]<<8))/1800.0*PI;         
        joint_state.name[3] = "joint4";
        joint_state.position[3] = (short(buf[6]|buf[7]<<8))/1800.0*PI;
        joint_state.name[4] = "joint5";
        joint_state.position[4] = (short(buf[8]|buf[9]<<8))/1800.0*PI;
        joint_state.name[5] = "joint6";
        joint_state.position[5] = (short(buf[10]|buf[11]<<8))/1800.0*PI;
        joint_state.name[6] = "joint_gripper_left";
        joint_state.position[6] = -(short(buf[12]|buf[13]<<8))*0.026/900.0;
        joint_state.name[7] = "joint_gripper_right";
        joint_state.position[7] = -(short(buf[12]|buf[13]<<8))*0.026/900.0;
        //	printf("[[[[%f,%f]]]]\n",joint_state.position[6],joint_state.position[7]);
        /*	joint_state.name[6] = "nx07";
                    joint_state.position[6] = 0;*/
        ct = tv.tv_sec*800000+tv.tv_usec;
        if((!just_rviz_control))//ct>=lt)
        {
            //RCLCPP_INFO_ONCE(LOGGER, "ARM->ROS:[%f,%f,%f,%f,%f,%f]", joint_state.position[0],joint_state.position[1],joint_state.position[2],joint_state.position[3],joint_state.position[4],joint_state.position[5]);
            //RCLCPP_INFO(LOGGER, "ARM->ROS:[%f,%f,%f,%f,%f,%f]", joint_state.position[0],joint_state.position[1],joint_state.position[2],joint_state.position[3],joint_state.position[4],joint_state.position[5]);
            joint_states = joint_state;
            motionPlan_pub->publish(joint_state);
            lt = ct+100000;
        }
    }

    void SagittariusArmReal::StartReceiveSerail()
    {
        if(mThrcv == NULL)
            mThrcv = new boost::thread(boost::bind(&SagittariusArmReal::LoopRcv, this));
    }

    void SagittariusArmReal::LoopRcv()
    {
        sleep(2);
        while(rclcpp::ok())
        {

            if(pSDKarm->LoopOnce()==0)
            {

                PublishJointStates(pSDKarm->mFrameBuffer+5);
            }
            else
            {

            }
        }

    }


    bool SagittariusArmReal::GetAndSetServoVelocity(sdk_sagittarius_arm::CSDarmCommon *pt)
    {
        std::string str_arm_vel;
        int arm_vel;
        this->declare_parameter<int>("~arm_velocity", 1000);   //舵机速度。

        this->get_parameter("~arm_velocity", arm_vel);

        RCLCPP_WARN(this->get_logger(),"arm_vel is %d",arm_vel);
        if(pt != NULL)
            pt->SetArmVel(arm_vel);     
       return true;

    }

    bool SagittariusArmReal::GetAndSetServoAcceleration(sdk_sagittarius_arm::CSDarmCommon *pt)
    {
        std::string str_arm_acc;
        int arm_acc;
        this->declare_parameter<int>("~arm_acceleration", 5);   //加速度。

        this->get_parameter("~arm_acceleration", arm_acc);
        RCLCPP_WARN(this->get_logger(),"arm_acceleration is %d",arm_acc);
        if(pt != NULL)
            pt->SetArmAcc(arm_acc);
        return true;
    }

    bool SagittariusArmReal::GetAndSetServoTorque(sdk_sagittarius_arm::CSDarmCommon *pt)
    {
        std::string str_arm_acc;
        int arm_torque[7];

        this->declare_parameter<int>("~servo_torque1", 1000);   
        this->get_parameter("~servo_torque1", arm_torque[0]);
        RCLCPP_INFO(this->get_logger(), "servo_torque1=%d", arm_torque[0]);
        this->declare_parameter<int>("~servo_torque2", 1000);   
        this->get_parameter("~servo_torque2", arm_torque[1]);
        RCLCPP_INFO(this->get_logger(), "servo_torque2=%d", arm_torque[1]);
        this->declare_parameter<int>("~servo_torque3", 1000);   
        this->get_parameter("~servo_torque3", arm_torque[2]);
        RCLCPP_INFO(this->get_logger(), "servo_torque3=%d", arm_torque[2]);
        this->declare_parameter<int>("~servo_torque4", 1000);   
        this->get_parameter("~servo_torque4", arm_torque[3]);
        RCLCPP_INFO(this->get_logger(), "servo_torque4=%d", arm_torque[3]);
        this->declare_parameter<int>("~servo_torque5", 1000);   
        this->get_parameter("~servo_torque5", arm_torque[4]);
        RCLCPP_INFO(this->get_logger(), "servo_torque5=%d", arm_torque[4]);
        this->declare_parameter<int>("~servo_torque6", 1000);   
        this->get_parameter("~servo_torque6", arm_torque[5]);
        RCLCPP_INFO(this->get_logger(), "servo_torque6=%d", arm_torque[5]);
        this->declare_parameter<int>("~servo_torque7", 1000);   
        this->get_parameter("~servo_torque7", arm_torque[6]);
        RCLCPP_INFO(this->get_logger(), "servo_torque7=%d", arm_torque[6]);

        if(pt != NULL)
            pt->SetArmTorque(arm_torque);
        return true;
    }  


    bool SagittariusArmReal::arm_get_servo_info(
        const std::shared_ptr<rmw_request_id_t> request_header, 
        const std::shared_ptr<sagittarius_common_msgs::srv::ServoRtInfo::Request> req, 
        const std::shared_ptr<sagittarius_common_msgs::srv::ServoRtInfo::Response> res)    
    {
        (void)request_header;
        int t_cnt = 500;
        if (req->servo_id>0)
        {
            pSDKarm->servo_state.flag = 0;
            pSDKarm->SendGetServoRealTimeInfo(req->servo_id);
        }    
        else
        {
            RCLCPP_ERROR(this->get_logger(), "the servo id must be more than 0");
            return false;
        }    
        while((pSDKarm->servo_state.flag == 0)&&(t_cnt--))
        {
            usleep(1000*2);
        }
        if(pSDKarm->servo_state.flag)
        {
            res->speed = pSDKarm->servo_state.speed;
            res->voltage = pSDKarm->servo_state.voltage;
            res->current = pSDKarm->servo_state.current;
            res->payload = pSDKarm->servo_state.payload;
            return true;
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "get the servo state: timeout");
            return false;
        }   


    }


    void SagittariusArmReal::ControlTorque(const std_msgs::msg::String::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "ControlTorque:%s.\n",msg->data.c_str());
        if (pSDKarm == NULL) {
            RCLCPP_ERROR(LOGGER, "ControlTorque ignored: driver is not initialized.");
            return;
        }
        const auto command = sdk_sagittarius_arm::safety::parse_torque_command(
            msg->data, allow_torque_release_);
        if (command == sdk_sagittarius_arm::safety::TorqueCommand::kHold) {
            const int result = pSDKarm->SendArmLockOrFree(1);
            if (result == sdk_sagittarius_arm::ExitSuccess) {
                torque_status = true;
            } else {
                RCLCPP_ERROR(LOGGER, "Failed to hold torque (result=%d).", result);
            }
        } else if (command == sdk_sagittarius_arm::safety::TorqueCommand::kRelease) {
            const int result = pSDKarm->SendArmLockOrFree(0);
            torque_status = false;
            if (result != sdk_sagittarius_arm::ExitSuccess) {
                RCLCPP_ERROR(
                    LOGGER,
                    "Torque release command failed (result=%d); motion commands remain disabled.",
                    result);
            }
        } else {
            RCLCPP_WARN(
                LOGGER,
                "Ignored control_torque value '%s'. Allowed: 'open' (hold), explicit gated 'release'/'close'.",
                msg->data.c_str());
        }
    }

    void SagittariusArmReal::JointStatesCb(const sensor_msgs::msg::JointState& cmd_arm)
    {
        if(pSDKarm!=NULL)
        {
            if (!sdk_sagittarius_arm::safety::validate_joint_state_positions(
                    cmd_arm.position, 7))
            {
                RCLCPP_ERROR(
                    LOGGER,
                    "Rejected joint_states command: expected at least 7 finite positions, got %zu.",
                    cmd_arm.position.size());
                return;
            }
            angle[0] = cmd_arm.position[0];
            angle[1] = cmd_arm.position[1];
            angle[2] = cmd_arm.position[2];
            angle[3] = cmd_arm.position[3];
            angle[4] = cmd_arm.position[4];
            angle[5] = cmd_arm.position[5];
            if(torque_status)
            {
                pSDKarm->SendArmAllServerCB(angle[0],angle[1],angle[2],angle[3],angle[4],angle[5]);			//插补
                arm_set_gripper_linear_position(static_cast<float>(cmd_arm.position[6] * 2.0));
                //pSDKarm->SendArmAllServer(angle[0],angle[1],angle[2],angle[3],angle[4],angle[5]);
                //ROS_INFO("[%f,%f,%f,%f,%f,%f]", angle[0],angle[1],angle[2],angle[3],angle[4],angle[5]);
            }
        }

    }


    /// @brief arm_calculate_gripper_degree_position 距离转换成角度
    /// @param dist - 夹爪的距离值
    bool SagittariusArmReal::arm_calculate_gripper_degree_position(const float dist, short & g_degree)
    {
        return sdk_sagittarius_arm::safety::gripper_degree_from_distance(
            static_cast<double>(dist), g_degree);
    }

    /// @brief arm_set_gripper_linear_position 设置夹爪的位置
    /// @param dist - 夹爪的距离值
    void SagittariusArmReal::arm_set_gripper_linear_position(const float dist)
    {
        short g_degree = 0;
        if (!arm_calculate_gripper_degree_position(dist, g_degree)) {
            RCLCPP_ERROR(LOGGER, "Rejected invalid gripper target distance.");
            return;
        }
        arm_set_single_joint_degree_position(g_degree);
    }

    /// @brief arm_set_single_joint_degree_position 发送单个关节的角度。
    /// @param g_degree - 角度值
    void SagittariusArmReal::arm_set_single_joint_degree_position(short g_degree)
    {
        if(torque_status)
        {
            pSDKarm->SendArmEndAction(0,g_degree);
        }
    }

    /// @brief arm_execute_gripper_trajectory    夹爪的轨迹跟踪定时器
    /// @param - TimerEvent 事件定时器参数
    // void SagittariusArmReal::arm_execute_gripper_trajectory(const ros::TimerEvent&)
    // {
    //     static uint8_t cntr = 0;
    //     if (!execute_gripper_traj)
    //     {
    //         if (cntr != 0)
    //         {
    //             RCLCPP_INFO(this->get_logger(), "Gripper Trajectory stopped.");
    //             cntr = 0;
    //         }
    //         return;
    //     }
    //     int traj_size = gripper_tra_msg.points.size();
    //     double time_now = ros::Time::now().toSec() - gripper_start_time;
    //     double time_from_start = gripper_tra_msg.points.at(cntr).time_from_start.toSec();
    //     if (time_now > time_from_start)
    //     {
    //         while (time_now > time_from_start && cntr < (traj_size - 1))
    //         {
    //             cntr++;
    //             time_from_start = gripper_tra_msg.points.at(cntr).time_from_start.toSec();
    //         }
    //         if (cntr < (traj_size - 1))
    //         {
    //             arm_set_gripper_linear_position(gripper_tra_msg.points.at(cntr).positions.at(0)*2.0);
    //         }
    //         else
    //         {
    //             arm_set_gripper_linear_position(gripper_tra_msg.points.at(cntr).positions.at(0)*2.0);
    //             RCLCPP_INFO(this->get_logger(), "Trajectory done being executed.");
    //             execute_gripper_traj = false;
    //             cntr = 0;
    //         }
    //     }
    // }

    /// @brief arm_set_joint_positions - 控制机械臂各个舵机的移动到目标位置
    /// @param joint_positions - 舵机的目标弧度; diff_time - 用时
    void SagittariusArmReal::arm_set_joint_positions(const double joint_positions[], double diff_time)
    {
        if(pSDKarm!=NULL)
        {
            for (int index = 0; index < 6; ++index) {
                if (!sdk_sagittarius_arm::safety::is_finite(joint_positions[index])) {
                    RCLCPP_ERROR(LOGGER, "Rejected non-finite joint target.");
                    return;
                }
            }
            if (!sdk_sagittarius_arm::safety::is_finite(diff_time) || diff_time < 0.0) {
                RCLCPP_ERROR(LOGGER, "Rejected invalid motion duration.");
                return;
            }
            angle[0] = joint_positions[0];
            angle[1] = joint_positions[1];
            angle[2] = joint_positions[2];
            angle[3] = joint_positions[3];
            angle[4] = joint_positions[4];
            angle[5] = joint_positions[5];
            short difftime = diff_time*1000;
            if(torque_status)
            {
                pSDKarm->SendArmAllServerTime(difftime, angle[0],angle[1],angle[2],angle[3],angle[4],angle[5]);
            }

        }
    }

    /// @brief arm_write_joint_commands - 处理订阅到的机械臂控制命令。并控制机械臂各个舵机的移动到目标位置
    /// @param msg - 自定义消息。机械臂的位置控制。
    void SagittariusArmReal::arm_write_joint_commands(const sagittarius_common_msgs::msg::ArmRadControl::SharedPtr msg)
    {
        const std::vector<double> command(msg->rad.begin(), msg->rad.end());
        if (!sdk_sagittarius_arm::safety::validate_joint_command(command, 6U)) {
            RCLCPP_ERROR(
                LOGGER,
                "Rejected ArmRadControl: expected 6 finite values, got %zu.",
                command.size());
            return;
        }
        arm_set_joint_positions(command.data(), 0.0);
    }

    /// @brief arm_write_gripper_command - 控制机械臂末端舵机的移动长度
    /// @param msg -
    void SagittariusArmReal::arm_write_gripper_command(const std_msgs::msg::Float64::SharedPtr msg)
    {
        arm_set_gripper_linear_position(msg->data*2.0);
    } 

}





