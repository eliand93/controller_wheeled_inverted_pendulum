#ifndef SEGWAY__BALANCING_CONTROLLER_HPP_
#define SEGWAY__BALANCING_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <kdl/frames.hpp>
#include <urdf/model.h>
#include <fstream>


namespace segway

{

class BalancingController : public controller_interface::ControllerInterface{

public:

    BalancingController() = default;

    virtual ~BalancingController() = default;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    controller_interface::CallbackReturn on_init() override;





protected:


    std::vector<std::string> joint_names_;
    unsigned int num_joints_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;


    // State interfaces
    std::vector<std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>> joint_state_interface_;
    // Command interfaces
    std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> joint_velocity_command_interface_;



    // Allowed interface types
    const std::vector<std::string> allowed_state_interface_types_ = {
    hardware_interface::HW_IF_POSITION,
    hardware_interface::HW_IF_VELOCITY
    };
    urdf::Model model_;
    // State variables
    double left_wheel_pos_;
    double right_wheel_pos_;
    double left_wheel_vel_;
    double right_wheel_vel_;

    KDL::Frame current_pose_;
    double roll_;
    double pitch_;
    double pitch_desired_;
    double jaw_;
    double jaw_desired_;
    double prev_pitch_;
    double prev_jaw_;

    double pitch_vel_;
    double jaw_vel_;

    // control commands
    double left_command_;
    double right_command_;

    // TODO add control parameters (PID gains etc)

    double kp_;
    double kd_;
    double ki_;

    double kqv_ = 2.0;
    double kq_ = 5.0;
    double kav_ = 20.0;
    double ka_ = 100.0;

    // Robot constants
    double Mb_;
    double Mw_;
    double R_;
    double cz_;
    double Iwa_;
    double Ixx_;
    double Ixy_;
    double Iyy_;
    double Iyz_;
    double Izz_;
    rclcpp::Time start_time_;
    

private:
    void send_command(double left_command, double right_command);
    void read_joint_positions();
    void pose_state_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void calculate_angular_vel(double dt);
    double calculate_w1();
    double calculate_w2();
    double calculate_f_2_3();
    double calculate_f_2_1();
    double calculate_g_1_5();
    void init_urdf_model();
    void set_robot_constants();

    
 
 };

}

#endif
