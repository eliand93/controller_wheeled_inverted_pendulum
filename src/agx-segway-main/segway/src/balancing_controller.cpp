#include "segway/balancing_controller.hpp"
#include <pluginlib/class_list_macros.hpp>
#include "controller_interface/controller_interface_base.hpp"
#include "controller_interface/helpers.hpp"

namespace segway
{   
    // Called during loading
    controller_interface::InterfaceConfiguration BalancingController::command_interface_configuration() const{
        controller_interface::InterfaceConfiguration conf;
        conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
        conf.names.reserve(joint_names_.size());

        for (const auto& joint_name : joint_names_){
            conf.names.push_back(joint_name + "/" + hardware_interface::HW_IF_EFFORT);
        }
        return conf;
    }

    // Called during loading
    controller_interface::InterfaceConfiguration BalancingController::state_interface_configuration() const{
        controller_interface::InterfaceConfiguration conf;
        conf.type = controller_interface::interface_configuration_type::ALL;
        
        return conf;
    }


    // Reads parameters from yaml - setting up hardware
    controller_interface::CallbackReturn BalancingController::on_configure(const rclcpp_lifecycle::State& previous_state){
        const auto logger = get_node()->get_logger();
        RCLCPP_INFO(logger, "Balancing controller configuring");

        auto_declare<std::vector<std::string>>("joints", std::vector<std::string>());
        auto_declare<std::vector<std::string>>("state_interfaces", std::vector<std::string>());
    

        // Get joint names from parameters
        joint_names_ = get_node()->get_parameter("joints").as_string_array();

        num_joints_ = joint_names_.size();

        if (num_joints_ == 0){
            RCLCPP_ERROR(logger, "joints paramter is empty");
            return CallbackReturn::FAILURE;
        }

        // Get state interfaces
        auto state_interfaces = get_node()->get_parameter("state_interfaces").as_string_array();

        // init storage
        joint_state_interface_.resize(allowed_state_interface_types_.size());


        pose_sub_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
            "gt_pose", 
            rclcpp::SystemDefaultsQoS(),
            std::bind(&BalancingController::pose_state_callback, 
            this,
            std::placeholders::_1)
        );

        RCLCPP_INFO(logger, "Subscirbed to gt_pose");

        init_urdf_model();

        

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn BalancingController::on_init(){
        RCLCPP_INFO(get_node()->get_logger(), "Balancing controller initializing");

        roll_ = 0.0;
        pitch_ = 0.0;
        yaw_ = 0.0;
        pitch_vel_ = 0.0;
        yaw_vel_ = 0.0;
        prev_pitch_ = 0.0;
        prev_yaw_ = 0.0;


        pitch_desired_ = 0.0;
        yaw_desired_ = 0.0;
        // TODO init parameters


        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn BalancingController::on_activate(const rclcpp_lifecycle::State& previous_state){
        (void)previous_state;
        const auto logger = get_node()->get_logger();
        RCLCPP_INFO(logger, "Balancing controller activating");

        auto state_interfaces = get_node()->get_parameter("state_interfaces").as_string_array();

        for (const auto& interface : state_interfaces){
            auto it =
                std::find(allowed_state_interface_types_.begin(), 
                allowed_state_interface_types_.end(), 
                interface);
            
            auto index = std::distance(allowed_state_interface_types_.begin(), it);

            if (it==allowed_state_interface_types_.end()){
                RCLCPP_ERROR(logger, "Could not find interface of type %s in allowed interfaces", interface.c_str());
                return CallbackReturn::ERROR;
            }

            if (!controller_interface::get_ordered_interfaces(state_interfaces_, joint_names_, interface, joint_state_interface_[index])){
                RCLCPP_ERROR(logger, "Expected %zu '%s' state interfaces, got %zu.", num_joints_, interface.c_str(), joint_state_interface_[index].size());
                return CallbackReturn::ERROR;
            }
        }

        controller_interface::get_ordered_interfaces(
            command_interfaces_,
            joint_names_,
            hardware_interface::HW_IF_EFFORT,
            joint_torque_command_interface_
        );


        // TODO init control state variables
        set_robot_constants();

        start_time_ = get_node()->now();

        RCLCPP_INFO(logger, "Balancing controller activated");
        return CallbackReturn::SUCCESS;
    }

    void BalancingController::init_urdf_model(){
        //get_node()->declare_parameter<std::string>("robot_description","");


        std::string urdf_string = get_node()->get_parameter("robot_description").as_string();

        if (urdf_string.empty()){
            RCLCPP_ERROR(get_node()->get_logger(), "No URDF file specified");
            return;
        }


        model_.initString(urdf_string);

        RCLCPP_INFO(get_node()->get_logger(), "URDF model initiated");

    }

    void BalancingController::pose_state_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg){

        current_pose_.p = KDL::Vector(
            msg->pose.position.x,
            msg->pose.position.y,
            msg->pose.position.z
        );

        current_pose_.M = KDL::Rotation::Quaternion(
            msg->pose.orientation.x,
            msg->pose.orientation.y,
            msg->pose.orientation.z,
            msg->pose.orientation.w
        );
        double new_roll, new_pitch, new_yaw;

        current_pose_.M.GetRPY(new_roll, new_pitch, new_yaw);

            // Calculate velocity in the callback using message timestamp
        if (last_pose_time_.seconds() > 0) {
            double dt = (rclcpp::Time(msg->header.stamp) - last_pose_time_).seconds();
            if (dt > 0) {
                pitch_vel_ = (new_pitch - pitch_) / dt;
                yaw_vel_ = (new_yaw - yaw_) / dt;
            }
        }
        
        pitch_ = new_pitch;
        roll_ = new_roll;
        yaw_ = new_yaw;
        last_pose_time_ = rclcpp::Time(msg->header.stamp);


        
    }


    controller_interface::return_type BalancingController::update(const rclcpp::Time& time, const rclcpp::Duration& period){

        double dt = period.seconds();
        auto logger = get_node()->get_logger();

        double elapsed_seconds = (time - start_time_).seconds();

        std::vector<std::vector<double>> commands = {{0.0,0.0},
                                                    {0.06, 0.0},
                                                    {-0.06, 0.0},
                                                    {0.0,3.14/3},
                                                    {-0.06,3.14/3},
                                                    {0.06,3.14/3},
                                                    {0.0,2*3.14/3},
                                                    {0.06, 2*3.14/3},
                                                    {-0.06, 2*3.14/3},
                                                    {0.0,3.14/3}};

        int p = 5000;
        // test to give new command, movement in a triangle
        if (counter % p == 0){
            int index = (counter/p)%commands.size();
            //pitch_desired_ = commands[index][0];
            //yaw_desired_ = commands[index][1];
        }

        // This is where our control is running
        else{
            read_joint_positions();

            std::vector<double> V = compute_V(dt);
            std::vector<double> tau = compute_torque(V);
            
            double torque_right = -tau[0];
            double torque_left = -tau[1];

            send_command(torque_right,torque_left);

        }

        // Record data to plot
        recorded_pitch_.push_back(pitch_);
        recorded_yaw_.push_back(yaw_);
        desired_p_.push_back(pitch_desired_);
        desired_y_.push_back(yaw_desired_);
        timestamps_.push_back((time-start_time_).seconds());

        // write to fle after 5000 iterations
        if (counter == 5000){
            write_to_file();
        }

        counter++;
        return controller_interface::return_type::OK;
    }

    void BalancingController::read_joint_positions(){
        left_wheel_pos_ = joint_state_interface_[0][0].get().get_value();
        right_wheel_pos_ = joint_state_interface_[0][1].get().get_value();

        left_wheel_vel_ = joint_state_interface_[1][0].get().get_value();
        right_wheel_vel_ = joint_state_interface_[1][1].get().get_value();

    }

    // Equations 33, 34 from paper
    std::vector<double> BalancingController::compute_V(double dt){
        double sin_a = std::sin(pitch_);
        double cos_a = std::cos(pitch_);
        double sin_2a = std::sin(2.0 * pitch_);
        double g = 9.81;

        double w1 = calculate_w1(dt);
        double w2 = calculate_w2(dt);

        double V1 = (w2 - calculate_f_2_1())/calculate_g_1_5();
        double V2 = w1 - calculate_f_2_3();
        
        std::vector<double> V;
        V.push_back(V1);
        V.push_back(V2);


        return V;

    }

    std::vector<double> BalancingController::compute_torque(std::vector<double> V){
        double cos_a = std::cos(pitch_);

        double H_bar = calculate_h_bar();

        double d_alpha = Iyy_ + Mb_ * cz_*cz_ + 2.0*Iwd_ + 2.0*Mw_*R_*R_ 
                        - Mb_*cz_*cz_*cos_a*cos_a;
        double d_theta = 2.0*b_*b_*(Iwa_/(R_*R_) + Mw_ +Mb_);

        // simplified tourqe calculations - symmetric around cx
        double V1 = V[0];
        double V2 = V[1];

        // isolate tau from equation of motion premultiplied by S-transpose
        double tau_pitch = (H_bar*V1 + Mb_*cz_*cos_a*V2)/R_;
        double tau_yaw = d_theta * V1 / (2.0*b_);

        double tau_r = (tau_pitch-tau_yaw)/2.0;
        double tau_l = (tau_pitch+tau_yaw)/2.0;
        
        double tau_limit = 40.0;

        tau_r = std::max(std::min(tau_r, tau_limit),-tau_limit);
        tau_l = std::max(std::min(tau_l, tau_limit),-tau_limit);

        std::vector<double> tau;
        // Same for both wheels only balancing
        tau.push_back(tau_r);
        tau.push_back(tau_l);
        return tau;

    }

    //Equation 85 from paper
    double BalancingController::calculate_h_bar(){
        double cos_a = std::cos(pitch_);
        return 0.5*Mb_*R_*R_*Izz_+Iwa_*Izz_ - Mw_*R_*R_*Ixx_ - Iwa_*Ixx_ - Mb_*cz_*cz_*Mw_*R_*R_ - Mb_*cz_*cz_*Iwa_ - 0.5*Mb_*R_*R_*Ixx_ + Mw_*R_*R_*Izz_; 
    }

    // Equation 81 from paper
    double BalancingController::calculate_g_alpha(){
        double cos_a = std::cos(pitch_);
        return (-Mb_*cz_*cz_ + Izz_ - Ixx_)*R_*R_*cos_a*cos_a + (Mb_*cz_*cz_ + Ixx_ + 2.0*Iwd_ + 2.0*b_*b_*Mw_)*R_*R_ + 2.0*b_*b_*Iwa_;
    }

    double BalancingController::compute_forward_vel(){
        return R_ * (left_wheel_vel_ + right_wheel_vel_) / 2.0;
    }

    // Equation 50 from paper
    double BalancingController::calculate_w1(double dt){
        yaw_integral_ += (yaw_-yaw_desired_)*dt;
        double integral_limit = 0.5;
        yaw_integral_ = std::min(integral_limit, std::max(-integral_limit, yaw_integral_));
        double w1 = -kqv_*yaw_vel_ - kq_*(yaw_ - yaw_desired_) - kqi_*yaw_integral_;
        
        return w1;
    }

    // Equation 50 from paper
    double BalancingController::calculate_w2(double dt){
        pitch_integral_ += (pitch_-pitch_desired_)*dt;
        double integral_limit = 10;
        pitch_integral_ = std::min(integral_limit, std::max(-integral_limit, pitch_integral_));
        double w2 = -kav_*pitch_vel_ - ka_*(pitch_ - pitch_desired_) - kai_*pitch_integral_;

        return w2;
    }

    // Equation 89 from paper
    double BalancingController::calculate_f_2_3(){
        double sin_2a = std::sin(2.0*pitch_);
        double sin_a = std::sin(pitch_);
        double g_alpha = calculate_g_alpha();
        double forward_velocity = compute_forward_vel();

        return (-(Ixx_-Izz_)*R_*R_ - Mb_*cz_*cz_*R_*R_)*sin_2a*pitch_vel_*yaw_vel_/g_alpha - sin_a*R_*R_*Mb_*cz_*forward_velocity*yaw_vel_/g_alpha;
    }

    // Equation 87 from paper
    double BalancingController::calculate_f_2_1(){
        double g = 9.81;
        double d_alpha = calculate_d_alpha();
        double sin_2a = std::sin(2.0*pitch_);
        double sin_a = std::sin(pitch_);
        double H_bar = calculate_h_bar();
        return sin_2a*yaw_vel_*yaw_vel_*H_bar/d_alpha + 0.5*Mb_*Mb_*cz_*cz_*R_*R_*sin_2a*pitch_vel_*pitch_vel_/d_alpha + 
                0.5*(-2.0*Mb_*Mb_*R_*R_*cz_ - 4.0*Iwa_*Mb_*cz_ - 4.0*Mw_*R_*R_*Mb_*cz_)*g*sin_a/d_alpha;
    }

    // Equation 83 from paper
    double BalancingController::calculate_g_1_5(){
        double d_alpha = calculate_d_alpha();
        double cos_a = std::cos(pitch_);
        return (Mb_*R_*R_ +  2.0*Mw_*R_*R_ + 2.0*Iwa_ + Mb_*cos_a*cz_*R_)/d_alpha;
    }

    // Equation 80 from paper
    double BalancingController::calculate_d_alpha(){
        return Mb_*Mb_*std::cos(pitch_)*std::cos(pitch_)*cz_*cz_*R_*R_ + 
                ((-Mb_*Mb_ - 2.0*Mw_*Mb_) * cz_*cz_ - 2.0*Iyy_*Mw_ - Iyy_*Mb_) * R_*R_ 
                - 2.0*Mb_*cz_*cz_*Iwa_ - 2.0*Iyy_*Iwa_;
    }

    void BalancingController::set_robot_constants(){
        urdf::LinkConstSharedPtr base_link = model_.getLink("base_frame");
        if (!base_link) {
        RCLCPP_ERROR(get_node()->get_logger(), "Could not find base_frame link");
        return;
        }
        if (base_link->inertial){
            Mb_ = base_link->inertial->mass;
            Ixx_ = base_link->inertial->ixx;
            Ixy_ = base_link->inertial->ixy;
            Iyy_ = base_link->inertial->iyy;
            Iyz_ = base_link->inertial->iyz;
            Izz_ = base_link->inertial->izz;
            cz_ = base_link->inertial->origin.position.z;
        }
        auto wheel_link = model_.getLink("left_wheel");
        if (wheel_link) {
            // Get wheel mass
            if (wheel_link->inertial) {
                Mw_ = wheel_link->inertial->mass;
            }
            else{
                Mw_ = 0.0;
            }
            
            // Get wheel radius from collision geometry
            if (wheel_link->collision && wheel_link->collision->geometry) {
                auto cylinder = std::dynamic_pointer_cast<urdf::Cylinder>(
                    wheel_link->collision->geometry);
                if (cylinder) {
                    R_ = cylinder->radius;
                }
            }
        }
        RCLCPP_INFO(get_node()->get_logger(), "Wheel weight: %.3f", 
                                Mw_);

        Iwa_ = Iyy_;
        Iwd_ = Ixx_;
         // half distance between wheels - from urdf
        b_ = 0.3;
    }


    void BalancingController::send_command(double left_command, double right_command){
        joint_torque_command_interface_[0].get().set_value(left_command);
        joint_torque_command_interface_[1].get().set_value(right_command);
    }

    void BalancingController::write_to_file(){

        std::string filepath = std::string(getenv("HOME")) + 
                          "/ros2ws/src/agx-segway-main/segway/src/data.csv";
        std::ofstream file(filepath);

    
        if (!file.is_open()) {
            std::cerr << "Error: Could not open data.csv" << std::endl;
            return;
        }
        
        // Write header
        file << "timestamp,pitch,yaw,desired_pitch,desired_yaw\n";
        
        // Write data rows
        for (size_t i = 0; i < timestamps_.size(); i++) {
            file << timestamps_[i] << ","
                << recorded_pitch_[i] << ","
                << recorded_yaw_[i] << ","
                << desired_p_[i] << ","
                << desired_y_[i] << "\n";
        }
        
        file.close();
        std::cout << "Data written to data.csv" << std::endl;
    }
    

}

PLUGINLIB_EXPORT_CLASS(
    segway::BalancingController,
    controller_interface::ControllerInterface
);