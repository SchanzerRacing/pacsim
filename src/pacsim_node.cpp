#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include "pacsim/pacsim_node.hpp"
#include "reportWriter.hpp"

using namespace std::placeholders;

namespace pacsim
{

PacSimNode::PacSimNode(const rclcpp::NodeOptions & options)
: Node("pacsim_node", options),
  param_listener_(get_node_parameters_interface()),
  params(param_listener_.get_params())
{
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
  tf_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

  logger = std::make_shared<Logger>();

  mainConfig = fillMainConfig(params.main_config_path);
  initPerceptionSensors();
  initSensors();
  handleTf2StaticTransforms();

  engine = std::make_unique<pacsim::PacSim>(
    logger, mainConfig, params.track_name, params.grip_map_path, params.vehicle_model_config_path);

  // Subscribers

  steering_sub_ = create_subscription<pacsim::msg::StampedScalar>(
    "/pacsim/steering_setpoint", 1, std::bind(&PacSimNode::cbFuncLat, this, _1));
  front_steering_sub_ = create_subscription<pacsim::msg::FrontSteering>(
    "/pacsim/front_steering_setpoint", 1, [this](const pacsim::msg::FrontSteering & msg) {
      if (std::isfinite(msg.column_angle) && std::isfinite(msg.left_angle) &&
        std::isfinite(msg.right_angle))
      {
        engine->steer({msg.column_angle, msg.left_angle, msg.right_angle}, simTimeSeconds());
      }
    });

  min_torques_sub_ = create_subscription<pacsim::msg::Wheels>(
    "/pacsim/torques_min", 1, std::bind(&PacSimNode::cbFuncTorquesInverterMin, this, _1));

  max_torques_sub_ = create_subscription<pacsim::msg::Wheels>(
    "/pacsim/torques_max", 1, std::bind(&PacSimNode::cbFuncTorquesInverterMax, this, _1));

  wheel_speeds_sub_ = create_subscription<pacsim::msg::Wheels>(
    "/pacsim/wheelspeed_setpoints", 1, std::bind(&PacSimNode::cbWheelspeeds, this, _1));

  power_ground_sub_ = create_subscription<pacsim::msg::StampedScalar>(
    "/pacsim/powerground_setpoint", 1, std::bind(&PacSimNode::cbPowerGround, this, _1));

  // Services

  finish_service_ = create_service<std_srvs::srv::Empty>(
    "/pacsim/finish_signal", std::bind(&PacSimNode::cbFinishSignal, this, _1, _2));

  absolute_clock_service_ = create_service<pacsim::srv::ClockTriggerAbsolute>(
    "/pacsim/clock_trigger/absolute", std::bind(&PacSimNode::cbClockTriggerAbsolute, this, _1, _2));

  relative_clock_service_ = create_service<pacsim::srv::ClockTriggerRelative>(
    "/pacsim/clock_trigger/relative", std::bind(&PacSimNode::cbClockTriggerRelative, this, _1, _2));

  // Publishers

  velocity_pub = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
    "/pacsim/velocity", 3);

  clockPub = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 1);

  mapVizPub = create_publisher<visualization_msgs::msg::MarkerArray>(
    "/pacsim/track/visualization", 1);

  trackPub = create_publisher<pacsim::msg::Track>("/pacsim/track/landmarks", 1);

  steeringFrontPub = create_publisher<pacsim::msg::StampedScalar>("/pacsim/steeringFront", 1);

  steeringRearPub = create_publisher<pacsim::msg::StampedScalar>("/pacsim/steeringRear", 1);

  voltageSensorTSPub = create_publisher<pacsim::msg::StampedScalar>("/pacsim/ts/voltage", 1);

  currentSensorTSPub = create_publisher<pacsim::msg::StampedScalar>("/pacsim/ts/current", 1);

  wheelspeedPub = create_publisher<pacsim::msg::Wheels>("/pacsim/wheelspeeds", 1);

  torquesPub = create_publisher<pacsim::msg::Wheels>("/pacsim/torques", 1);

  jointStatePublisher = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 3);

  // Sensor publishers

  for (auto & i : perceptionSensors) {
    auto detectionsMarkersWrapper = std::make_shared<LandmarksMarkerWrapper>(
      0.8, "pacsim/" + i->getName());

    auto pub = create_publisher<pacsim::msg::PerceptionDetections>(
      "/pacsim/perception/" + i->getName() + "/landmarks", 1);
    auto pubViz = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/pacsim/perception/" + i->getName() + "/visualization", 1);

    perceptionSensorPublisherMap[i] = pub;
    perceptionSensorMarkersWrappersMap[i] = detectionsMarkersWrapper;
    perceptionSensorVizPublisherMap[i] = pubViz;

    pubViz->publish(detectionsMarkersWrapper->deleteAllMsg(i->getFrameId()));
  }

  for (auto & i : imus) {
    auto pub = create_publisher<sensor_msgs::msg::Imu>("/pacsim/imu/" + i->getName(), 3);
    imuPublisherMap[i] = pub;
  }

  for (auto & i : gnssSensors) {
    auto pub = create_publisher<pacsim::msg::GNSS>("/pacsim/gnss/" + i->getName(), 3);
    gnssPublisherMap[i] = pub;
  }

  // Initial track publication

  auto & track = engine->track();
  track_landmarks_ = trackToLMList(track);

  LandmarksMarkerWrapper markers(0.8, "pacsim");
  map_markers_ = markers.markerFromLMs(track, params.track_frame, 0.0);

  mapVizPub->publish(map_markers_);
  trackPub->publish(createRosTrackMessage(track, "map", 0.0));

  // Use a wall timer because this node publishes /clock.

  const std::chrono::duration<double> period(PacSim::timestep / params.realtime_ratio);
  if (!std::isfinite(period.count()) || period < std::chrono::nanoseconds(1) ||
    period >= std::chrono::nanoseconds::max())
  {
    throw std::invalid_argument("realtime_ratio produces an unsupported wall timer period");
  }

  simulation_timer_ = create_wall_timer(
    period, std::bind(&PacSimNode::simulationTimerCallback, this));

  RCLCPP_INFO(get_logger(), "Started PacSim");
}

void PacSimNode::simulationTimerCallback()
{
  rosgraph_msgs::msg::Clock clockMsg;
  clockMsg.clock = rclcpp::Time(sim_time_ns_);
  clockPub->publish(clockMsg);

  const double time = simTimeSeconds();
  const bool finished = engine->step(time, finish_requested_);
  publishSensors(time);

  sim_time_ns_ += static_cast<int64_t>(PacSim::timestep * 1e9);

  if (finished) {
    simulation_timer_->cancel();
    completion_.set_value();
  } else if (sim_time_ns_ >= clock_stop_ns_) {
    simulation_timer_->cancel();
  }
}

void PacSimNode::publishSensors(double simTime)
{
  // Vehicle pose and velocity

  constexpr double egoMotionSensorRate = 200.0;

  auto & lms = engine->track();
  auto & model = engine->vehicle();

  auto t = model.getPosition();
  auto rEulerAngles = model.getOrientation();
  auto alpha = model.getAngularAcceleration();

  geometry_msgs::msg::TransformStamped transformStamped =
    createRosTransformMsg(t, rEulerAngles, params.track_frame, "car", simTime);

  tf_broadcaster_->sendTransform(transformStamped);

  if (simTime >= (last_ego_sample_time_ + 1 / egoMotionSensorRate)) {
    last_ego_sample_time_ += 1 / egoMotionSensorRate;

    Eigen::Vector3d vel = model.getVelocity();
    Eigen::Vector3d rot = model.getAngularVelocity();
    geometry_msgs::msg::TwistWithCovarianceStamped velMsg = createRosTwistMsg(
      vel, rot, "car", simTime);
    velocity_pub->publish(velMsg);
  }

  // IMUs

  ImuData imuDataCog {
    model.getAcceleration(), model.getAngularVelocity(),
    Eigen::Matrix3d::Zero(), Eigen::Matrix3d::Zero(), simTime, ""
  };

  for (auto & imuSensor : imus) {
    if (imuSensor->RunTick(imuDataCog, alpha, simTime)) {
      ImuData imuData = imuSensor->getOldest();
      sensor_msgs::msg::Imu imuMsg = createRosImuMsg(imuData);
      imuPublisherMap[imuSensor]->publish(imuMsg);
    }
  }

  // Steering

  Wheels steeringCurr = model.getSteeringAngles();
  double steeringWheelCurr = model.getSteeringWheelAngle();

  StampedScalar steeringDataFront {steeringWheelCurr, simTime};
  if (steeringSensorFront->RunTick(steeringDataFront, simTime)) {
    StampedScalar steeringData = steeringSensorFront->getOldest();
    pacsim::msg::StampedScalar msg;
    msg.value = steeringData.data;
    msg.stamp = rclcpp::Time(static_cast<uint64_t>(steeringData.timestamp * 1e9));
    steeringFrontPub->publish(msg);
  }

  StampedScalar steeringDataRear {(steeringCurr.RL + steeringCurr.RR) * 0.5, simTime};
  if (steeringSensorRear->RunTick(steeringDataRear, simTime)) {
    StampedScalar steeringData = steeringSensorRear->getOldest();
    pacsim::msg::StampedScalar msg;
    msg.value = steeringData.data;
    msg.stamp = rclcpp::Time(static_cast<uint64_t>(steeringData.timestamp * 1e9));
    steeringRearPub->publish(msg);
  }

  // Tractive system

  double voltageTsCurr = model.getVoltageTS();
  StampedScalar voltageTSData {voltageTsCurr, simTime};
  if (voltageSensorTS->RunTick(voltageTSData, simTime)) {
    StampedScalar voltageData = voltageSensorTS->getOldest();
    pacsim::msg::StampedScalar msg;
    msg.value = voltageData.data;
    msg.stamp = rclcpp::Time(static_cast<uint64_t>(voltageData.timestamp * 1e9));
    voltageSensorTSPub->publish(msg);
  }

  double currentTsCurr = model.getCurrentTS();
  StampedScalar currentTSData {currentTsCurr, simTime};
  if (currentSensorTS->RunTick(currentTSData, simTime)) {
    StampedScalar currentData = currentSensorTS->getOldest();
    pacsim::msg::StampedScalar msg;
    msg.value = currentData.data;
    msg.stamp = rclcpp::Time(static_cast<uint64_t>(currentData.timestamp * 1e9));
    currentSensorTSPub->publish(msg);
  }

  // GNSS

  for (auto & gnss : gnssSensors) {
    if (gnss->RunTick(
        lms.gnssOrigin, lms.enuToTrackRotation,
        t, rEulerAngles, simTime,
        model.getVelocity(), model.getAngularVelocity(),
        engine->startPosition(), engine->startOrientation(),
        mainConfig.pre_transform_track))
    {
      auto gnssData = gnss->getOldest();
      auto gnssMsg = createRosGnssMessage(gnssData);
      gnssPublisherMap[gnss]->publish(gnssMsg);
    }
  }

  // Perception

  for (auto & perceptionSensor : perceptionSensors) {
    if (perceptionSensor->RunTick(track_landmarks_, t, rEulerAngles, simTime)) {
      LandmarkList sensorLms = perceptionSensor->getOldest();

      // The marker wrapper takes a track, while the detection message uses the landmark list.
      Track trackMsg = lmListToTrack(sensorLms);
      auto lmsMarkerMsg = perceptionSensorMarkersWrappersMap[perceptionSensor]->markerFromLMs(
        trackMsg, sensorLms.frame_id, sensorLms.timestamp);
      perceptionSensorVizPublisherMap[perceptionSensor]->publish(lmsMarkerMsg);

      mapVizPub->publish(map_markers_);
      trackPub->publish(createRosTrackMessage(lms, "map", simTime));

      pacsim::msg::PerceptionDetections lmsMsg =
        LandmarkListToRosMessage(sensorLms, sensorLms.frame_id, sensorLms.timestamp);
      perceptionSensorPublisherMap[perceptionSensor]->publish(lmsMsg);
    }
  }

  // Wheel speeds and torques

  Wheels wspd = model.getWheelspeeds();
  Wheels torques = model.getTorques();
  wspd.timestamp = simTime;
  torques.timestamp = simTime;

  Wheels orientation = model.getWheelOrientations();

  if (wheelspeedSensor->RunTick(wspd, t, rEulerAngles, simTime)) {
    wspd = wheelspeedSensor->getOldest();

    pacsim::msg::Wheels wspdMsg;
    wspdMsg.fl = wspd.FL;
    wspdMsg.fr = wspd.FR;
    wspdMsg.rl = wspd.RL;
    wspdMsg.rr = wspd.RR;
    wspdMsg.stamp = rclcpp::Time(static_cast<uint64_t>(wspd.timestamp * 1e9));
    wheelspeedPub->publish(wspdMsg);
  }

  if (torquesSensor->RunTick(torques, t, rEulerAngles, simTime)) {
    torques = torquesSensor->getOldest();

    pacsim::msg::Wheels torquesMsg;
    torquesMsg.fl = torques.FL;
    torquesMsg.fr = torques.FR;
    torquesMsg.rl = torques.RL;
    torquesMsg.rr = torques.RR;
    torquesMsg.stamp = rclcpp::Time(static_cast<uint64_t>(torques.timestamp * 1e9));
    torquesPub->publish(torquesMsg);
  }

  // Joint states

  std::vector<double> jointMsg = {
    steeringCurr.FL, orientation.FL, steeringCurr.FR, orientation.FR,
    orientation.RR, orientation.RL, -steeringWheelCurr
  };

  sensor_msgs::msg::JointState jointStamped = createRosJointMsg(jointNames, jointMsg, simTime);
  jointStatePublisher->publish(jointStamped);
}

void PacSimNode::writeReport()
{
  Report report = engine->report(simTimeSeconds());
  report.seed = params.random_seed;
  report.track_name = params.track_name;
  reportToFile(report, params.report_file_dir);
}

void PacSimNode::cbFuncLat(const pacsim::msg::StampedScalar & msg)
{
  engine->steer(msg.value, simTimeSeconds());
}

void PacSimNode::cbFuncTorquesInverterMin(const pacsim::msg::Wheels & msg)
{
  const double time = simTimeSeconds();
  engine->setMinTorques({msg.fl, msg.fr, msg.rl, msg.rr, time}, time);
}

void PacSimNode::cbFuncTorquesInverterMax(const pacsim::msg::Wheels & msg)
{
  const double time = simTimeSeconds();
  engine->setMaxTorques({msg.fl, msg.fr, msg.rl, msg.rr, time}, time);
}

void PacSimNode::cbWheelspeeds(const pacsim::msg::Wheels & msg)
{
  const double time = simTimeSeconds();
  engine->setWheelSpeeds({msg.fl, msg.fr, msg.rl, msg.rr, time}, time);
}

void PacSimNode::cbPowerGround(const pacsim::msg::StampedScalar & msg)
{
  engine->setPowerGround(msg.value, simTimeSeconds());
}

void PacSimNode::cbFinishSignal(
  std_srvs::srv::Empty::Request::SharedPtr,
  std_srvs::srv::Empty::Response::SharedPtr)
{
  finish_requested_ = true;
  updateTimer();
}

void PacSimNode::updateTimer()
{
  // A finish request needs one last step even when the clock is paused.
  if (!finish_requested_ && sim_time_ns_ >= clock_stop_ns_) {
    simulation_timer_->cancel();
  } else if (simulation_timer_->is_canceled()) {
    simulation_timer_->reset();
  }
}

void PacSimNode::cbClockTriggerAbsolute(
  const std::shared_ptr<pacsim::srv::ClockTriggerAbsolute::Request> request,
  std::shared_ptr<pacsim::srv::ClockTriggerAbsolute::Response> response)
{
  clock_stop_ns_ = rclcpp::Time(request->stop_time).nanoseconds();
  response->already_past = clock_stop_ns_ < sim_time_ns_;
  updateTimer();
}

void PacSimNode::cbClockTriggerRelative(
  const std::shared_ptr<pacsim::srv::ClockTriggerRelative::Request> request,
  std::shared_ptr<pacsim::srv::ClockTriggerRelative::Response> response)
{
  const auto runtime = rclcpp::Duration(request->runtime).nanoseconds();
  clock_stop_ns_ = sim_time_ns_ + std::max<int64_t>(0, runtime);
  response->stop_time = rclcpp::Time(clock_stop_ns_);
  updateTimer();
}

void PacSimNode::initPerceptionSensors()
{
  Config cfg(params.perception_config_path);
  auto perceptionSensorsConfig = cfg.getElement("perception_sensors");
  std::vector<ConfigElement> sensors;
  perceptionSensorsConfig.getElements(&sensors);

  unsigned int stream = 0;
  for (auto & sensor : sensors) {
    std::shared_ptr<PerceptionSensor> perceptionSensor = std::make_shared<PerceptionSensor>();
    perceptionSensor->readConfig(sensor);
    perceptionSensor->setRandomSeed(params.random_seed, stream++);
    perceptionSensors.push_back(perceptionSensor);
  }
}

void PacSimNode::initSensors()
{
  Config cfg(params.sensors_config_path);
  auto sensorsConfig = cfg.getElement("sensors");

  auto gnssConfigs = sensorsConfig.getElement("gnssSensors");
  std::vector<ConfigElement> gnssSensorConfigs;
  gnssConfigs.getElements(&gnssSensorConfigs);

  unsigned int stream = 100;
  for (auto & sensor : gnssSensorConfigs) {
    std::shared_ptr<GnssSensor> gnssSensor = std::make_shared<GnssSensor>();
    gnssSensor->readConfig(sensor);
    gnssSensor->setRandomSeed(params.random_seed, stream++);
    gnssSensors.push_back(gnssSensor);
  }

  auto imuConfigs = sensorsConfig.getElement("imus");
  std::vector<ConfigElement> sensors;
  imuConfigs.getElements(&sensors);

  for (auto & sensor : sensors) {
    std::shared_ptr<ImuSensor> imuSensor = std::make_shared<ImuSensor>(200.0, 0.002);
    imuSensor->readConfig(sensor);
    imuSensor->setRandomSeed(params.random_seed, stream++);
    imus.push_back(imuSensor);
  }

  steeringSensorFront = std::make_shared<ScalarValueSensor>(200.0, 0.005);
  auto frontSteeringConfig = sensorsConfig.getElement("steering_front");
  steeringSensorFront->readConfig(frontSteeringConfig);
  steeringSensorFront->setRandomSeed(params.random_seed, stream++);

  steeringSensorRear = std::make_shared<ScalarValueSensor>(200.0, 0.005);
  auto rearSteeringConfig = sensorsConfig.getElement("steering_rear");
  steeringSensorRear->readConfig(rearSteeringConfig);
  steeringSensorRear->setRandomSeed(params.random_seed, stream++);

  auto wheelSpeedConfig = sensorsConfig.getElement("wheelspeeds");
  wheelspeedSensor = std::make_shared<WheelsSensor>(200.0, 0.005);
  wheelspeedSensor->readConfig(wheelSpeedConfig);
  wheelspeedSensor->setRandomSeed(params.random_seed, stream++);

  voltageSensorTS = std::make_shared<ScalarValueSensor>(200.0, 0.005);
  auto voltageTSConfig = sensorsConfig.getElement("voltage_ts");
  voltageSensorTS->readConfig(voltageTSConfig);
  voltageSensorTS->setRandomSeed(params.random_seed, stream++);

  currentSensorTS = std::make_shared<ScalarValueSensor>(200.0, 0.005);
  auto currentTSConfig = sensorsConfig.getElement("current_ts");
  currentSensorTS->readConfig(currentTSConfig);
  currentSensorTS->setRandomSeed(params.random_seed, stream++);

  auto torquesConfig = sensorsConfig.getElement("wheelspeeds");
  torquesSensor = std::make_shared<WheelsSensor>(200.0, 0.005);
  torquesSensor->readConfig(torquesConfig);
  torquesSensor->setRandomSeed(params.random_seed, stream++);
}

MainConfig PacSimNode::fillMainConfig(std::string path)
{
  MainConfig ret;
  Config cfg(path);
  ConfigElement config = cfg.getElement("pacsim");

  config["timeouts"].getElement<double>(&ret.timeout_start, "start");
  config["timeouts"].getElement<double>(&ret.timeout_acceleration, "acceleration");
  config["timeouts"].getElement<double>(&ret.timeout_autocross, "autocross");
  config["timeouts"].getElement<double>(&ret.timeout_skidpad, "skidpad");
  config["timeouts"].getElement<double>(&ret.timeout_trackdrive_first, "trackdrive_first");
  config["timeouts"].getElement<double>(&ret.timeout_trackdrive_total, "trackdrive_total");

  config.getElement<std::string>(&ret.cog_frame_id_pipeline, "cog_frame_id_pipeline");
  config.getElement<bool>(&ret.broadcast_sensors_tf2, "broadcast_sensors_tf2");

  config.getElement<bool>(&ret.oc_detect, "oc_detect");
  config.getElement<bool>(&ret.doo_detect, "doo_detect");
  config.getElement<bool>(&ret.uss_detect, "uss_detect");
  config.getElement<bool>(&ret.finish_validate, "finish_validate");

  config.getElement<bool>(&ret.pre_transform_track, "pre_transform_track");

  ret.discipline = stringToDiscipline(params.discipline);
  return ret;
}

void PacSimNode::handleTf2StaticTransforms()
{
  if (mainConfig.broadcast_sensors_tf2) {
    for (auto sensor : perceptionSensors) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = rclcpp::Time(0, 0);
      t.header.frame_id = mainConfig.cog_frame_id_pipeline;
      t.child_frame_id = sensor->getFrameId();

      auto translation = sensor->getPosition();
      auto orientation = sensor->getOrientation();
      t.transform.translation.x = translation.x();
      t.transform.translation.y = translation.y();
      t.transform.translation.z = translation.z();

      tf2::Quaternion q;
      q.setRPY(orientation.x(), orientation.y(), orientation.z());
      t.transform.rotation.x = q.x();
      t.transform.rotation.y = q.y();
      t.transform.rotation.z = q.z();
      t.transform.rotation.w = q.w();

      tf_static_broadcaster_->sendTransform(t);
    }
  }
}

} // namespace pacsim
