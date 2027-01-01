#include "pacsim/pacsim.hpp"
#include "track/trackLoader.hpp"

namespace pacsim
{

PacSim::PacSim(
  const std::shared_ptr<Logger> & logger,
  const MainConfig & config,
  const std::string & track_path,
  const std::string & grip_path,
  const std::string & vehicle_path)
: grip_(logger),
  track_(loadMap(track_path, start_position_, start_orientation_))
{
  Config model_config(vehicle_path);
  auto vehicle_config = model_config.getElement("vehicle_model");
  model_.readConfig(vehicle_config);

  grip_.loadConfig(grip_path);

  if (config.pre_transform_track) {
    track_ = transformTrack(track_, start_position_, start_orientation_);
    grip_.transformPoints(start_position_, start_orientation_);
    start_position_.setZero();
    start_orientation_.setZero();
  }

  model_.setPosition(start_position_);
  model_.setOrientation(start_orientation_);

  competition_ = std::make_unique<CompetitionLogic>(logger, track_, config);
}

bool PacSim::step(double time, bool finish_requested)
{
  model_.forwardIntegrate(timestep, grip_.getGripValues(model_.getWheelPositions()));

  auto position = model_.getPosition();
  auto orientation = model_.getOrientation();

  if (finish_requested) {
    competition_->setFinish(true);
  }

  const bool finished = competition_->performAllChecks(track_, time, position, orientation);

  // Controls whose delays have elapsed take effect on the next integration step.
  if (steering_.availableDeadTime(time)) {
    model_.setSteeringFront(steering_.getOldest());
    model_.setSteeringSetpointRear(0.0);
  }

  if (wheel_speeds_.availableDeadTime(time)) {
    model_.setRpmSetpoints(wheel_speeds_.getOldest());
  }

  if (max_torques_.availableDeadTime(time)) {
    model_.setMaxTorques(max_torques_.getOldest());
  }

  if (min_torques_.availableDeadTime(time)) {
    model_.setMinTorques(min_torques_.getOldest());
  }

  if (power_ground_.availableDeadTime(time)) {
    model_.setPowerGroundSetpoint(power_ground_.getOldest());
  }

  return finished;
}

Report PacSim::report(double time)
{
  Report result{};
  competition_->fillReport(result, time);

  return result;
}

void PacSim::steer(double angle, double time)
{
  steer(model_.steeringFromColumn(angle), time);
}

void PacSim::steer(VehicleModelBicycle::FrontSteering angles, double time)
{
  steering_.addVal(angles, time);
}

void PacSim::setMinTorques(Wheels values, double time)
{
  min_torques_.addVal(values, time);
}

void PacSim::setMaxTorques(Wheels values, double time)
{
  max_torques_.addVal(values, time);
}

void PacSim::setWheelSpeeds(Wheels values, double time)
{
  wheel_speeds_.addVal(values, time);
}

void PacSim::setPowerGround(double value, double time)
{
  power_ground_.addVal(value, time);
}

} // namespace pacsim
