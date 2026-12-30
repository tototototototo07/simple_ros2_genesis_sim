#include "publisher_joint_target.hpp"
#include <algorithm>
#include <set>
#include <stdexcept>

JointPublisher::JointPublisher(): Node("snake_joint_publisher"){
    // パラメータ
    this->declare_parameter<std::vector<std::string>>("jnt_names", {""});
    jnt_names = this->get_parameter("jnt_names").as_string_array();

    this->declare_parameter<double>("link_lengh", 0.090);
    link_lengh = this->get_parameter("link_lengh").as_double(); 
    
    this->declare_parameter<int>("timer_period_ms", 50);
    this->declare_parameter<double>("s_h", 0.0);
    this->declare_parameter<double>("psi", 0.0);
    this->declare_parameter<double>("radius", 2.0);
    min_radius = this->declare_parameter<double>("min_radius", 0.13);
    this->declare_parameter<double>("d_s_h", 0.5);
    this->declare_parameter<double>("d_psi", 3.14);
    this->declare_parameter<double>("radius_threshold", 0.8);
    this->declare_parameter<double>("d_radius_large", 0.5);
    this->declare_parameter<double>("d_radius_small", 0.1);
    this->declare_parameter<double>("d_ratio", 0.25);
    timer_period_ms   = this->get_parameter("timer_period_ms").as_int();
    s_h               = this->get_parameter("s_h").as_double(); 
    psi               = this->get_parameter("psi").as_double(); 
    radius            = this->get_parameter("radius").as_double(); 
    d_s_h             = this->get_parameter("d_s_h").as_double(); 
    d_psi             = this->get_parameter("d_psi").as_double(); 
    radius_threshold  = this->get_parameter("radius_threshold").as_double(); 
    d_radius_large    = this->get_parameter("d_radius_large").as_double(); 
    d_radius_small    = this->get_parameter("d_radius_small").as_double(); 
    d_ratio           = this->get_parameter("d_ratio").as_double(); 

    
    if (jnt_names.empty() || std::find(jnt_names.begin(), jnt_names.end(), "") != jnt_names.end() ||
        std::set<std::string>(jnt_names.begin(), jnt_names.end()).size() != jnt_names.size()) {
        throw std::invalid_argument("jnt_names must contain unique, non-empty joint names");
    }
    for (double value : {link_lengh, s_h, psi, radius, min_radius, d_s_h, d_psi, radius_threshold,
                         d_radius_large, d_radius_small, d_ratio}) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("Gait parameters must be finite");
        }
    }
    if (link_lengh <= 0 || timer_period_ms <= 0 || d_ratio <= 0) {
        throw std::invalid_argument("link_lengh, timer_period_ms and d_ratio must be positive");
    }
    // Lateral uses 2L/r, and helical curvature is at most 1/r.
    // Enforce the URDF angle limit even if the configured minimum is too small.
    min_radius = std::max(min_radius, 2.0 * link_lengh / 1.57);
    radius = std::max(radius, min_radius);
    snake_gait = std::make_unique<SnakeGait>(jnt_names.size(), link_lengh);

    target_pos.resize(jnt_names.size(), 0.0);
    current_pos.resize(jnt_names.size(), 0.0);
    switch_gait_flag = false;

    msg = sensor_msgs::msg::JointState();
    publisher = this->create_publisher<sensor_msgs::msg::JointState>("/target_pos", 1);

    // Serialize all state changes in the default mutually exclusive group.
    sub_joint_state = this->create_subscription<sensor_msgs::msg::JointState>("/joint_state", 10, std::bind(&JointPublisher::sub_joint_state_callback, this, std::placeholders::_1));
    sub_gait_cmd = this->create_subscription<std_msgs::msg::String>("gait_cmd", 10, std::bind(&JointPublisher::gait_cmd_callback, this, std::placeholders::_1));
    sub_motion_cmd = this->create_subscription<std_msgs::msg::Int8MultiArray>("motion_cmd", 10, std::bind(&JointPublisher::motion_cmd_callback, this, std::placeholders::_1));

    timer_motion_pub = rclcpp::create_timer(this->get_node_base_interface(), this->get_node_timers_interface(), this->get_clock(),
                        std::chrono::milliseconds(timer_period_ms), std::bind(&JointPublisher::timer_motion_callback, this));
    timer_motion_pub->cancel();

    timer_switch_gait = rclcpp::create_timer(this->get_node_base_interface(), this->get_node_timers_interface(), this->get_clock(),
                        std::chrono::milliseconds(timer_period_ms), std::bind(&JointPublisher::timer_switch_gait_callback, this));
    timer_switch_gait->cancel();

    // Keep the GUI in sync even while waiting for the first simulation clock tick.
    gait_state_pub = create_publisher<snake_sim_interfaces::msg::GaitState>("gait_state", 1);
    gait_state_timer = create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&JointPublisher::publish_gait_state, this));
}

void JointPublisher::publish_gait_state(){
    snake_sim_interfaces::msg::GaitState state;
    state.current_gait = snake_gait->get_current_gait();
    state.target_gait = gait_mode;
    state.transition_progress = switch_gait_flag ? switch_gait_ratio : 1.0;
    state.radius = radius;
    state.s_h = s_h;
    state.psi = psi;
    gait_state_pub->publish(state);
}

void JointPublisher::publish_target_pos(){
    sim_time = this->now();
    msg.header.stamp = sim_time;
    msg.name = jnt_names;
    msg.position = target_pos;
    publisher->publish(msg);
}

void JointPublisher::sub_joint_state_callback(const sensor_msgs::msg::JointState & msg){
    if (msg.name.size() != jnt_names.size() || msg.position.size() != jnt_names.size() ||
        !std::all_of(msg.position.begin(), msg.position.end(), [](double x){ return std::isfinite(x); })) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid /joint_state positions");
        return;
    }
    if (msg.name == jnt_names) {
        current_pos = msg.position;
        return;
    }
    std::vector<double> ordered;
    ordered.reserve(jnt_names.size());
    for (const auto & name : jnt_names) {
        auto it = std::find(msg.name.begin(), msg.name.end(), name);
        if (it == msg.name.end()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Missing joint: %s", name.c_str());
            return;
        }
        ordered.push_back(msg.position[it - msg.name.begin()]);
    }
    current_pos = std::move(ordered);
}

void JointPublisher::gait_cmd_callback(const std_msgs::msg::String & msg){
    if (msg.data != pedal_gait_mode && msg.data != lateral_gait_mode && msg.data != helical_gait_mode) {
        RCLCPP_WARN(get_logger(), "Unknown gait: %s", msg.data.c_str());
        return;
    }
    if(!switch_gait_flag){
        motion_cmd = {0, 0, 0};
        switch_gait_flag = true;
        switch_gait_ratio = 0.0;
        if(gait_mode != msg.data){
            gait_mode = msg.data;
            snake_gait->ready_next_gait(gait_mode, current_pos, s_h, psi, radius);
        } else {
            RCLCPP_INFO(this->get_logger(), "Invert shape");
            snake_gait->invert_gait(gait_mode, current_pos, s_h, psi, radius);
        }
        timer_motion_pub->cancel();
        timer_switch_gait->reset();
    }
}

void JointPublisher::motion_cmd_callback(const std_msgs::msg::Int8MultiArray & msg){
    if (msg.data.size() != 3 ||
        !std::all_of(msg.data.begin(), msg.data.end(), [](int8_t x){ return x >= -1 && x <= 1; })) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid motion_cmd");
        return;
    }
    // Keep the latest command, including STOP, while the motion timer is paused.
    motion_cmd = msg.data;
}

void JointPublisher::timer_motion_callback(){
    if(!switch_gait_flag){
        s_h += (gait_mode != pedal_gait_mode) ? motion_cmd[0]*d_s_h * timer_period_ms*1e-3 : motion_cmd[0]*d_s_h*(-1) * timer_period_ms*1e-3;
        psi += motion_cmd[1]*d_psi * timer_period_ms*1e-3;
        if(radius > radius_threshold){
            radius += motion_cmd[2]*d_radius_large * timer_period_ms*1e-3;
        } else {
            radius += motion_cmd[2]*d_radius_small * timer_period_ms*1e-3;
        }
        radius = std::max(radius, min_radius);

        RCLCPP_DEBUG(this->get_logger(), "s_h: %3.4f, psi: %3.4f, radius: %3.4f", s_h, psi, radius);

        if(gait_mode == pedal_gait_mode){
            target_pos = snake_gait->pedal_gait.calc_joint(s_h, psi);
        } else if(gait_mode == lateral_gait_mode){
            target_pos = snake_gait->lateral_gait.calc_joint(psi, 1/radius);
        } else if(gait_mode == helical_gait_mode){
            target_pos = snake_gait->helical_gait.calc_joint(s_h, psi, radius);
        }
        publish_target_pos();
    }
}

void JointPublisher::timer_switch_gait_callback(){
    switch_gait_ratio += d_ratio * timer_period_ms*1e-3;
    RCLCPP_DEBUG(this->get_logger(), "switch_gait_ratio: %f", switch_gait_ratio);

    target_pos = snake_gait->switch_or_invert_gait(switch_gait_ratio);
    publish_target_pos();

    if(switch_gait_ratio >= 1.0){
        timer_switch_gait->cancel();
        timer_motion_pub->reset();
        switch_gait_flag = false;
    }
}

int main(int argc, char * argv[]){
    rclcpp::init(argc, argv);

    try {
        rclcpp::spin(std::make_shared<JointPublisher>());
    } catch (const std::invalid_argument & error) {
        RCLCPP_ERROR(rclcpp::get_logger("pub_joint"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
