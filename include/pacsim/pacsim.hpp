#pragma once

#include <memory>
#include <string>

#include "VehicleModel/VehicleModelBicycle.hpp"
#include "VehicleModel/deadTime.hpp"
#include "competitionLogic.hpp"
#include "track/gripMap.hpp"

namespace pacsim
{

// Callbacks enqueue timestamped controls. The timer advances the model.
class PacSim
{
public:
  static constexpr double timestep = 0.001;

  PacSim(
    const std::shared_ptr<Logger> & logger,
    const MainConfig & config,
    const std::string & track_path,
    const std::string & grip_path,
    const std::string & vehicle_path);

  /// Integrate one timestep and return true when the run has ended.
  bool step(double time, bool finish_requested);

  Report report(double time);

  void steer(double angle, double time);
  void steer(VehicleModelBicycle::FrontSteering angles, double time);
  void setMinTorques(Wheels values, double time);
  void setMaxTorques(Wheels values, double time);
  void setWheelSpeeds(Wheels values, double time);
  void setPowerGround(double value, double time);

  IVehicleModel & vehicle() {return model_;}
  Track & track() {return track_;}
  const Eigen::Vector3d & startPosition() const {return start_position_;}
  const Eigen::Vector3d & startOrientation() const {return start_orientation_;}

private:
  VehicleModelBicycle model_;
  gripMap grip_;
  Eigen::Vector3d start_position_;
  Eigen::Vector3d start_orientation_;

  Track track_;
  std::unique_ptr<CompetitionLogic> competition_;

  DeadTime<VehicleModelBicycle::FrontSteering> steering_{0.05};
  DeadTime<Wheels> wheel_speeds_{0.02};
  DeadTime<Wheels> max_torques_{0.02};
  DeadTime<Wheels> min_torques_{0.02};
  DeadTime<double> power_ground_{0.05};
};

} // namespace pacsim
