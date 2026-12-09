#include <rclcpp/rclcpp.hpp>

#include <algorithm>

#include "lart_common.h"
#include "topics.h"
#include "lart_msgs/msg/dynamics_cmd.hpp"
#include "lart_msgs/msg/cone.hpp"
#include "lart_msgs/msg/cone_array.hpp"
#include "lart_msgs/msg/dynamics.hpp"
#include "pacsim/msg/stamped_scalar.hpp"
#include "pacsim/msg/wheels.hpp"
#include "pacsim/msg/landmark.hpp"
#include "pacsim/msg/perception_detections.hpp"
#include "pacsim/msg/wheels.hpp"

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"

#include "sensor_msgs/msg/imu.hpp"

class LartToPacSimBridge : public rclcpp::Node {
public:
  LartToPacSimBridge() : rclcpp::Node("lart_to_pacsim_bridge") {
    declare_parameter<double>("powered_ground_value", 0.3);
    // acc_cmd per rpm of speed error for /control/rpm_target; default: full throttle at 1 m/s error
    declare_parameter<double>("rpm_kp", 1.0 / MS_TO_RPM(1.0));

    pub_steer_  = create_publisher<pacsim::msg::StampedScalar>("/pacsim/steering_setpoint", 10);
    pub_pg_     = create_publisher<pacsim::msg::StampedScalar>("/pacsim/powerground_setpoint", 10);
    pub_torque_ = create_publisher<pacsim::msg::Wheels>("/pacsim/torques_max", 10);

    pub_cones_ = create_publisher<lart_msgs::msg::ConeArray>(TOPIC_CONES, 10);

    pub_dynamics_ = create_publisher<lart_msgs::msg::Dynamics>(TOPIC_CONTROL_FEEDBACK, 10);

    pub_angular_vel_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(TOPIC_IMU_ANGULAR_VELOCITY, 10);

    // p-puma publishes on torque_target (acc_mode) or rpm_target (default), like race_director handles on the car
    sub_cmd_ = create_subscription<lart_msgs::msg::DynamicsCMD>(
      TOPIC_CONTROL_TORQUE_TARGET, 10,
      std::bind(&LartToPacSimBridge::onTorqueCmd, this, std::placeholders::_1));

    sub_rpm_cmd_ = create_subscription<lart_msgs::msg::DynamicsCMD>(
      TOPIC_CONTROL_RPM_TARGET, 10,
      std::bind(&LartToPacSimBridge::onRpmCmd, this, std::placeholders::_1));

    sub_landmark_ = create_subscription<pacsim::msg::PerceptionDetections>(
      "/pacsim/perception/livox_front/landmarks", 10,
      std::bind(&LartToPacSimBridge::landmarksCallback, this, std::placeholders::_1));

    sub_wheels_ = create_subscription<pacsim::msg::Wheels>("/pacsim/wheelspeeds",10,
      std::bind(&LartToPacSimBridge::wheelsCallback, this, std::placeholders::_1));

    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "/pacsim/imu/cog_imu", 10, std::bind(&LartToPacSimBridge::imuCallback, this, std::placeholders::_1));
    
    sub_velocity_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/pacsim/velocity", 10, std::bind(&LartToPacSimBridge::velocityCallback, this, std::placeholders::_1));
      

    RCLCPP_INFO(get_logger(), "LART to PacSim bridge started");

    this->rpm_from_ms_ = 0.0;
    this->last_imu_time_ = this->now();
  }

private:
  void onTorqueCmd(const lart_msgs::msg::DynamicsCMD::SharedPtr msg) {
    sendCommand(msg->steering_angle, msg->acc_cmd);
  }

  // shortcut: P-only speed loop stands in for the VCU rpm control (PacSim ignores wheelspeed setpoints); add I if sim speed lags the target
  void onRpmCmd(const lart_msgs::msg::DynamicsCMD::SharedPtr msg) {
    double kp = get_parameter("rpm_kp").as_double();
    sendCommand(msg->steering_angle, std::clamp(kp * (msg->rpm - rpm_from_ms_), -1.0, 1.0));
  }

  void sendCommand(double steering_angle, double acc_cmd) {
    // Same polynomial as race_director (wheel rad -> steering wheel deg); p-puma inverts the angle for the cubemars, undo it here
    double sw_deg = -(-49.3021*std::pow(steering_angle,3) + 90.5065*std::pow(steering_angle,2) + 312.5504*steering_angle);

    // Steering wheel angle (rad)
    pacsim::msg::StampedScalar steer;
    steer.stamp = now();
    steer.value = DEG_TO_RAD(sw_deg);
    pub_steer_->publish(steer);

    // Powered ground (0..1)
    pacsim::msg::StampedScalar pg;
    pg.stamp = now();
    pg.value = static_cast<float>(get_parameter("powered_ground_value").as_double());
    pub_pg_->publish(pg);

    // Torque command (Nm) — placeholder mapping from RPM
    pacsim::msg::Wheels tq;

    tq.fl = acc_cmd*4;
    tq.fr = acc_cmd*4;
    tq.rl = acc_cmd*4;
    tq.rr = acc_cmd*4;
    pub_torque_->publish(tq);
  }

  void landmarksCallback(const pacsim::msg::PerceptionDetections::SharedPtr msg) {
    lart_msgs::msg::ConeArray cone_array;
    // livox_front sits at the car origin, so detections are already in base_footprint like ZED_Bridge's cones
    cone_array.header.stamp = msg->header.stamp;
    cone_array.header.frame_id = "base_footprint";
    for (const auto& det : msg->detections) {
      lart_msgs::msg::Cone cone;
      cone.position.x = det.pose.pose.position.x;
      cone.position.y = det.pose.pose.position.y;
      cone.position.z = det.pose.pose.position.z;
      cone.cone_id.data = det.id;
      cone.class_type.data =getConeClass(det.class_probabilities);
      cone_array.cones.push_back(cone);
    }
    pub_cones_->publish(cone_array);
  }

  void wheelsCallback(const pacsim::msg::Wheels::SharedPtr msg) {
    lart_msgs::msg::Dynamics dyn;
    //double average = (msg->fl + msg->fr + msg->rl + msg->rr )/4.0;
    //dyn.rpm = (uint16_t)((average/3.0575)+this->rpm_from_ms_)/2.0; // 3.0575 is the max speed in m/s at 100% power, so this normalizes the average wheel speed to a percentage of max speed, then adds the RPM derived from velocity
    //dyn.rpm = (uint16_t)(average + this->rpm_from_ms_)/2.0;
    //pub_dynamics_->publish(dyn);
  }

  void velocityCallback(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg) {
    lart_msgs::msg::Dynamics dyn;
    dyn.header.stamp = msg->header.stamp;
    // dyn.rpm = MS_TO_RPM(sqrt(msg->twist.twist.linear.x*msg->twist.twist.linear.x + msg->twist.twist.linear.y*msg->twist.twist.linear.y));
    this->rpm_from_ms_ = MS_TO_RPM(msg->twist.twist.linear.x);
    dyn.rpm = std::max(0.0, this->rpm_from_ms_); // rpm is uint16: a tiny negative speed at standstill would wrap to ~65535
    pub_dynamics_->publish(dyn);
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    geometry_msgs::msg::Vector3Stamped angular_vel;
    angular_vel.header = msg->header;
    angular_vel.vector.x = msg->angular_velocity.x;
    angular_vel.vector.y = msg->angular_velocity.y;
    angular_vel.vector.z = msg->angular_velocity.z;

    // Convert the message stamp to rclcpp::Time
    rclcpp::Time current_time = msg->header.stamp;

    // Calculate dt safely using rclcpp::Duration
    double dt = (current_time - last_imu_time_).seconds();
    
    // Fallback for the very first callback execution where last_imu_time_ is 0
    if (dt > 100.0 || dt < 0.0) { 
      dt = 0.0; 
    }

    // Integrate acceleration to get velocity for dynamics message
    //this->rpm_from_ms_ += MS_TO_RPM(sqrt(msg->linear_acceleration.x*msg->linear_acceleration.x + msg->linear_acceleration.y*msg->linear_acceleration.y)*dt);
    last_imu_time_ = current_time; 
    pub_angular_vel_->publish(angular_vel);
  }

  int getConeClass(std::array<double, 7> class_probs) {
    int max_index = 0;
    double max_prob = class_probs[0];
    for (size_t i = 1; i < class_probs.size(); ++i) {
      if (class_probs[i] > max_prob) {
        max_prob = class_probs[i];
        max_index = i;
      }
    }
    return pacsimConeToLartCone(max_index);
  }

  int pacsimConeToLartCone(int pacsim_class) {
    switch (pacsim_class) {
      case 0: return lart_msgs::msg::Cone::UNKNOWN; // Unknown
      case 1: return lart_msgs::msg::Cone::UNKNOWN; // Invisible
      case 2: return lart_msgs::msg::Cone::BLUE; // Blue
      case 3: return lart_msgs::msg::Cone::YELLOW; // Yellow
      case 4: return lart_msgs::msg::Cone::ORANGE_SMALL; // Orange small
      case 5: return lart_msgs::msg::Cone::ORANGE_BIG; // Orange big
      case 6: return lart_msgs::msg::Cone::UNKNOWN; //timekeeping
      default: return lart_msgs::msg::Cone::UNKNOWN; // Unknown
    }
  }

  rclcpp::Subscription<lart_msgs::msg::DynamicsCMD>::SharedPtr sub_cmd_, sub_rpm_cmd_;
  rclcpp::Subscription<pacsim::msg::PerceptionDetections>::SharedPtr sub_landmark_;
  rclcpp::Subscription<pacsim::msg::Wheels>::SharedPtr sub_wheels_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr sub_velocity_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr pub_angular_vel_;

  rclcpp::Publisher<pacsim::msg::StampedScalar>::SharedPtr pub_steer_, pub_pg_;
  rclcpp::Publisher<pacsim::msg::Wheels>::SharedPtr pub_torque_;

  rclcpp::Publisher<lart_msgs::msg::ConeArray>::SharedPtr pub_cones_;
  rclcpp::Publisher<lart_msgs::msg::Dynamics>::SharedPtr pub_dynamics_;
  double rpm_from_ms_ = 0.0;
  rclcpp::Time last_imu_time_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LartToPacSimBridge>());
  rclcpp::shutdown();
  return 0;
}
