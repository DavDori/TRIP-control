#include <memory>
#include <vector>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "trip_control/differential_drive_model.hpp"


class DifferentialDriveNode : public rclcpp::Node
{
public:
    DifferentialDriveNode()
    : Node("differential_drive_node")
    {
        declareParameters();
        loadParameters();
        configureDriveType();
        createModel();
        createInterfaces();
        printParameters();
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr cmd_jointstate_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_ros2control_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;

    std::string cmd_vel_topic_;
    std::string joint_cmd_topic_;

    std::unique_ptr<trip::DifferentialDriveModel> model_;

    std::vector<std::string> joint_names_;
    trip::DriveType drive_type_;
    bool use_ros2control_{true};

    void declareParameters()
    {
        declare_parameter<std::vector<std::string>>(
            "joint_names",
            {
                "left_front_wheel_joint",
                "right_front_wheel_joint",
                "left_back_wheel_joint",
                "right_back_wheel_joint"
            });

        declare_parameter<double>("sprocket_radius_m", 0.035);
        declare_parameter<double>("track_distance_m", 0.16);
        declare_parameter<double>("gearbox_ratio", 1.0);
        declare_parameter<bool>("active_front_wheels", true);
        declare_parameter<bool>("active_rear_wheels", true);
        declare_parameter<bool>("ros2control_enabled", true);

        declare_parameter<std::string>("topic.in.vel_cmd", "/cmd_vel");
        declare_parameter<std::string>("topic.out.joints", "/wheels_velocity_controller/commands");
    }

    void loadParameters()
    {
        get_parameter("joint_names", joint_names_);
        get_parameter("topic.in.vel_cmd", cmd_vel_topic_);
        get_parameter("topic.out.joints", joint_cmd_topic_);
        get_parameter("ros2control_enabled", use_ros2control_);

    }

    void configureDriveType()
    {
        bool front{false}, rear{false};
        get_parameter("active_front_wheels", front);
        get_parameter("active_rear_wheels", rear);

        if (front && rear)
            drive_type_ = trip::DriveType::FourByFour;
        else if (front)
            drive_type_ = trip::DriveType::Front;
        else if (rear)
            drive_type_ = trip::DriveType::Rear;
        else
            throw std::runtime_error("At least one axle must be active");
    }

    void createModel()
    {
        double wheel_r{0.0}, wheel_d{0.0}, gearbox{1.0};
        get_parameter("sprocket_radius_m", wheel_r);
        get_parameter("track_distance_m",wheel_d);
        get_parameter("gearbox_ratio", gearbox);

        model_ = std::make_unique<trip::DifferentialDriveModel>(wheel_r, wheel_d, gearbox);
    }

    void createInterfaces()
    {
        cmd_sub_ =
            create_subscription<geometry_msgs::msg::Twist>(
                cmd_vel_topic_,
                10,
                std::bind(
                    &DifferentialDriveNode::twistCallback,
                    this,
                    std::placeholders::_1));

        if (use_ros2control_)
        {
            cmd_ros2control_pub_ =
                create_publisher<std_msgs::msg::Float64MultiArray>(joint_cmd_topic_, 10);
            cmd_jointstate_pub_ = nullptr;
        }
        else
        {
            cmd_ros2control_pub_ = nullptr;
            cmd_jointstate_pub_ =
                create_publisher<sensor_msgs::msg::JointState>(joint_cmd_topic_, 10);
        }
    }

    void printParameters() const
    {
        RCLCPP_INFO(get_logger(), "=== DifferentialDriveNode parameters ===");

        // Joint names
        std::ostringstream joints;
        for (const auto & name : joint_names_)
            joints << name << " ";
        RCLCPP_INFO(get_logger(), "joint_names            : [%s]", joints.str().c_str());

        // Scalars
        double sprocket_radius{0.0};
        double track_distance{0.0};
        double gearbox_ratio{1.0};
        bool active_front{false};
        bool active_rear{false};
        bool ros2control{true};
        std::string in_topic;
        std::string out_topic;

        get_parameter("sprocket_radius_m", sprocket_radius);
        get_parameter("track_distance_m", track_distance);
        get_parameter("gearbox_ratio", gearbox_ratio);
        get_parameter("active_front_wheels", active_front);
        get_parameter("active_rear_wheels", active_rear);
        get_parameter("ros2control_enabled", ros2control);
        get_parameter("topic.in.vel_cmd", in_topic);
        get_parameter("topic.out.joints", out_topic);

        RCLCPP_INFO(get_logger(), "sprocket_radius_m       : %.4f", sprocket_radius);
        RCLCPP_INFO(get_logger(), "track_distance_m       : %.4f", track_distance);
        RCLCPP_INFO(get_logger(), "gearbox_ratio          : %.3f", gearbox_ratio);
        RCLCPP_INFO(get_logger(), "active_front_wheels    : %s", active_front ? "true" : "false");
        RCLCPP_INFO(get_logger(), "active_rear_wheels     : %s", active_rear ? "true" : "false");
        RCLCPP_INFO(get_logger(), "ros2control_enabled    : %s", ros2control ? "true" : "false");
        RCLCPP_INFO(get_logger(), "topic.in.vel_cmd       : %s", in_topic.c_str());
        RCLCPP_INFO(get_logger(), "topic.out.joints       : %s", out_topic.c_str());

        RCLCPP_INFO(get_logger(), "======================================");
    }
    // -----------------------------------------------------------------------------------

    void twistCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        model_->setUnicycleVel(msg->linear.x, msg->angular.z);

        const double left_vel  = model_->getLeftMotorRotationalVel();
        const double right_vel = model_->getRightMotorRotationalVel();

        if (use_ros2control_)
        {
            std_msgs::msg::Float64MultiArray ros2control_msg;

            ros2control_msg.data.resize(joint_names_.size(), 0.0);

            fillJointVelocities(ros2control_msg.data, left_vel, right_vel);

            cmd_ros2control_pub_->publish(ros2control_msg);
        }
        else
        {
            sensor_msgs::msg::JointState joint_state_msg;
            joint_state_msg.header.stamp = this->now();
            joint_state_msg.name = joint_names_;

            joint_state_msg.position.resize(joint_names_.size(), 0.0);
            joint_state_msg.velocity.resize(joint_names_.size(), 0.0);
            joint_state_msg.effort.resize(joint_names_.size(), 0.0);

            fillJointVelocities(joint_state_msg.velocity, left_vel, right_vel);

            cmd_jointstate_pub_->publish(joint_state_msg);
        }
        
    }


    // -----------------------------------------------------------------------------------

    void fillJointVelocities(
        std::vector<double>& velocities,
        double left,
        double right) const
    {
        // Index meaning:
        // 0 = LF, 1 = RF, 2 = LB, 3 = RB

        switch (drive_type_)
        {
            case trip::DriveType::FourByFour:
                velocities[0] = left;
                velocities[1] = right;
                velocities[2] = left;
                velocities[3] = right;
                break;

            case trip::DriveType::Front:
                velocities[0] = left;
                velocities[1] = right;
                velocities[2] = 0.0;
                velocities[3] = 0.0;
                break;

            case trip::DriveType::Rear:
                velocities[0] = 0.0;
                velocities[1] = 0.0;
                velocities[2] = left;
                velocities[3] = right;
                break;
        }
    }
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DifferentialDriveNode>());
    rclcpp::shutdown();
    return 0;
}
