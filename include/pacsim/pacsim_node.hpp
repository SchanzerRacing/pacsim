#pragma once

#include <cstdint>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "configParser.hpp"
#include "logger.hpp"
#include "pacsim/msg/front_steering.hpp"
#include "pacsim/msg/gnss.hpp"
#include "pacsim/msg/perception_detections.hpp"
#include "pacsim/msg/stamped_scalar.hpp"
#include "pacsim/msg/track.hpp"
#include "pacsim/msg/wheels.hpp"
#include "pacsim/pacsim.hpp"
#include "pacsim/pacsim_node_params.hpp"
#include "pacsim/srv/clock_trigger_absolute.hpp"
#include "pacsim/srv/clock_trigger_relative.hpp"
#include "ros2Helpers.hpp"
#include "sensorModels/gnssSensor.hpp"
#include "sensorModels/imuSensor.hpp"
#include "sensorModels/perceptionSensor.hpp"
#include "sensorModels/scalarValueSensor.hpp"
#include "sensorModels/wheelsSensor.hpp"
#include "types.hpp"

namespace pacsim
{

class PacSimNode : public rclcpp::Node
{
public:
  explicit PacSimNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// Ready after the final simulation step. Retrieve this future once before spinning.
  std::future<void> completion() {return completion_.get_future();}

  /// Write the competition report after spinning ends, including on interruption.
  void writeReport();

private:
  void cbFuncLat(const pacsim::msg::StampedScalar & msg);
  void cbFuncTorquesInverterMin(const pacsim::msg::Wheels & msg);
  void cbFuncTorquesInverterMax(const pacsim::msg::Wheels & msg);
  void cbWheelspeeds(const pacsim::msg::Wheels & msg);
  void cbPowerGround(const pacsim::msg::StampedScalar & msg);

  void cbFinishSignal(
    std_srvs::srv::Empty::Request::SharedPtr, std_srvs::srv::Empty::Response::SharedPtr);
  void cbClockTriggerAbsolute(
    const std::shared_ptr<pacsim::srv::ClockTriggerAbsolute::Request> request,
    std::shared_ptr<pacsim::srv::ClockTriggerAbsolute::Response> response);
  void cbClockTriggerRelative(
    const std::shared_ptr<pacsim::srv::ClockTriggerRelative::Request> request,
    std::shared_ptr<pacsim::srv::ClockTriggerRelative::Response> response);

  void initPerceptionSensors();
  void initSensors();
  MainConfig fillMainConfig(std::string path);
  void handleTf2StaticTransforms();

  void simulationTimerCallback();
  void publishSensors(double simTime);
  double simTimeSeconds() const {return static_cast<double>(sim_time_ns_) / 1e9;}
  void updateTimer();

  pacsim::ParamListener param_listener_;
  pacsim::Params params;
  MainConfig mainConfig;

  std::shared_ptr<Logger> logger;
  std::unique_ptr<pacsim::PacSim> engine;

  // Keep service deadlines and /clock on the same integer time base.
  int64_t sim_time_ns_ = 0;
  int64_t clock_stop_ns_ = std::numeric_limits<int64_t>::max();
  double last_ego_sample_time_ = 0.0;

  bool finish_requested_{false};
  std::promise<void> completion_;
  rclcpp::TimerBase::SharedPtr simulation_timer_;

  LandmarkList track_landmarks_;
  visualization_msgs::msg::MarkerArray map_markers_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;

  std::vector<std::string> jointNames = {
    "FL_steer", "FL_rotate", "FR_steer", "FR_rotate", "RR_rotate", "RL_rotate", "steering"
  };

  std::vector<std::shared_ptr<PerceptionSensor>> perceptionSensors;
  std::vector<std::shared_ptr<ImuSensor>> imus;
  std::vector<std::shared_ptr<GnssSensor>> gnssSensors;

  std::shared_ptr<ScalarValueSensor> steeringSensorFront;
  std::shared_ptr<ScalarValueSensor> steeringSensorRear;
  std::shared_ptr<WheelsSensor> wheelspeedSensor;
  std::shared_ptr<WheelsSensor> torquesSensor;
  std::shared_ptr<ScalarValueSensor> currentSensorTS;
  std::shared_ptr<ScalarValueSensor> voltageSensorTS;

  rclcpp::Subscription<pacsim::msg::StampedScalar>::SharedPtr steering_sub_;
  rclcpp::Subscription<pacsim::msg::FrontSteering>::SharedPtr front_steering_sub_;
  rclcpp::Subscription<pacsim::msg::Wheels>::SharedPtr min_torques_sub_;
  rclcpp::Subscription<pacsim::msg::Wheels>::SharedPtr max_torques_sub_;
  rclcpp::Subscription<pacsim::msg::Wheels>::SharedPtr wheel_speeds_sub_;
  rclcpp::Subscription<pacsim::msg::StampedScalar>::SharedPtr power_ground_sub_;

  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr finish_service_;
  rclcpp::Service<pacsim::srv::ClockTriggerAbsolute>::SharedPtr absolute_clock_service_;
  rclcpp::Service<pacsim::srv::ClockTriggerRelative>::SharedPtr relative_clock_service_;

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clockPub;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr velocity_pub;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr mapVizPub;
  rclcpp::Publisher<pacsim::msg::Track>::SharedPtr trackPub;
  rclcpp::Publisher<pacsim::msg::StampedScalar>::SharedPtr steeringFrontPub;
  rclcpp::Publisher<pacsim::msg::StampedScalar>::SharedPtr steeringRearPub;
  rclcpp::Publisher<pacsim::msg::Wheels>::SharedPtr wheelspeedPub;
  rclcpp::Publisher<pacsim::msg::Wheels>::SharedPtr torquesPub;
  rclcpp::Publisher<pacsim::msg::StampedScalar>::SharedPtr voltageSensorTSPub;
  rclcpp::Publisher<pacsim::msg::StampedScalar>::SharedPtr currentSensorTSPub;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr jointStatePublisher;

  template<typename Sensor, typename Message>
  using SensorPubs = std::map<
    std::shared_ptr<Sensor>, typename rclcpp::Publisher<Message>::SharedPtr>;

  using MarkerArray = visualization_msgs::msg::MarkerArray;
  using PerceptionMarkers = std::map<
    std::shared_ptr<PerceptionSensor>, std::shared_ptr<LandmarksMarkerWrapper>>;

  SensorPubs<PerceptionSensor, pacsim::msg::PerceptionDetections> perceptionSensorPublisherMap;
  SensorPubs<PerceptionSensor, MarkerArray> perceptionSensorVizPublisherMap;
  PerceptionMarkers perceptionSensorMarkersWrappersMap;

  SensorPubs<ImuSensor, sensor_msgs::msg::Imu> imuPublisherMap;
  SensorPubs<GnssSensor, pacsim::msg::GNSS> gnssPublisherMap;
};

}  // namespace pacsim
