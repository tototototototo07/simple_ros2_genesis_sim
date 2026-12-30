#include <algorithm>
#include <chrono>
#include <set>
#include <stdexcept>
#include <functional>
#include <memory>
#include <string>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/joint_state.hpp"


class JointPublisher : public rclcpp::Node
{
  public:
    JointPublisher(): Node("franka_joint_publisher"){
      // パラメータ
      this->declare_parameter<std::vector<std::string>>("jnt_names", {""});
      jnt_names = this->get_parameter("jnt_names").as_string_array();
      if (jnt_names.size() != 9 ||
          std::set<std::string>(jnt_names.begin(), jnt_names.end()).size() != 9 ||
          std::find(jnt_names.begin(), jnt_names.end(), "") != jnt_names.end()) {
        throw std::invalid_argument("jnt_names must specify 9 unique, non-empty joint names");
      }

      publisher = this->create_publisher<sensor_msgs::msg::JointState>("/target_pos", 1);

      msg = sensor_msgs::msg::JointState();
      timer = rclcpp::create_timer(this->get_node_base_interface(), this->get_node_timers_interface(), this->get_clock(),
          std::chrono::milliseconds(100), std::bind(&JointPublisher::timer_callback, this));
    }

  private:
    void timer_callback(){
      sim_time = this->now();
      sec = sim_time.seconds();
      //std::cout << "sec: " << sec << std::endl;
      msg.header.stamp = sim_time; 
      msg.name = jnt_names;
      // Keep joint4 inside the Panda MJCF range [-3.0718, -0.0698].
      const double joint4 = 1.5 * sin(sec) - 1.5708;
      msg.position = {1.5*cos(sec), 1.5*sin(sec), 1.5*cos(sec), joint4, 1.5*cos(sec), 0.0, 0.0, 0.0, 0.0}; //目標角の例
      publisher->publish(msg);
    }

    rclcpp::TimerBase::SharedPtr timer;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher;
    sensor_msgs::msg::JointState msg;
    rclcpp::Time sim_time;

    std::vector<std::string> jnt_names;

    double sec;
};

int main(int argc, char * argv[])
{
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