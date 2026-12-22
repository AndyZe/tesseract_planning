/**
 * @file diff_drive_mobile_manipulator_example.h
 * @brief Kinodynamic TrajOpt for a mobile manipulator on a differential-drive base
 *
 * @copyright Copyright (c) 2026, Southwest Research Institute
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#ifndef TESSERACT_EXAMPLES_DIFF_DRIVE_MOBILE_MANIPULATOR_EXAMPLE_H
#define TESSERACT_EXAMPLES_DIFF_DRIVE_MOBILE_MANIPULATOR_EXAMPLE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <memory>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/examples/example.h>

namespace tesseract::examples
{
/** @brief Peaks of the base's motion over a plan */
struct DiffDriveMetrics
{
  /** @brief Sideways speed [m/s] */
  double slip_speed{ 0 };
  /** @brief Either wheel's rim speed [m/s] */
  double wheel_speed{ 0 };
  /** @brief Forward acceleration, from rest and to rest [m/s^2] */
  double accel{ 0 };
  /** @brief Yaw acceleration, from rest and to rest [rad/s^2] */
  double yaw_accel{ 0 };
};

/**
 * @brief A KUKA LBR iiwa 14 on a differential-drive base drives between two shelves, turns a quarter circle to a
 * table and reaches its tool down over the table's centre.
 *
 * One TrajOpt-Ifopt solve plans the base and the arm together, ten joints per waypoint, at a fixed time step. The base
 * is planned as three joints (base_x, base_y, base_theta), which on their own let it slide sideways. The
 * differential-drive constraints of trajopt_ifopt make it drive: no sideways slip between waypoints, each wheel's rim
 * speed within the motors' limit, and forward and yaw accelerations bounded, starting and ending at rest. With the
 * waypoints a fixed time step apart the plan comes out of the solver timed, so no time parameterization runs after
 * it.
 *
 * The environment must hold package://tesseract/support/urdf/diff_drive_iiwa.urdf and its SRDF.
 */
class DiffDriveMobileManipulatorExample : public Example
{
public:
  /**
   * @param env The environment of the diff_drive_iiwa robot
   * @param plotter Optional visualization
   * @param debug Log at debug level
   */
  DiffDriveMobileManipulatorExample(std::shared_ptr<tesseract::environment::Environment> env,
                                    std::shared_ptr<tesseract::visualization::Visualization> plotter = nullptr,
                                    bool debug = false);
  ~DiffDriveMobileManipulatorExample() override = default;
  DiffDriveMobileManipulatorExample(const DiffDriveMobileManipulatorExample&) = default;
  DiffDriveMobileManipulatorExample& operator=(const DiffDriveMobileManipulatorExample&) = default;
  DiffDriveMobileManipulatorExample(DiffDriveMobileManipulatorExample&&) = default;
  DiffDriveMobileManipulatorExample& operator=(DiffDriveMobileManipulatorExample&&) = default;

  /**
   * @brief Plan the drive to the table and the reach over it.
   * @return True if the plan reaches the goal without contact and drives within the limits
   */
  bool run() override final;

  /** @brief The base's motion over the last plan */
  const DiffDriveMetrics& getMetrics() const { return metrics_; }

private:
  bool debug_;
  DiffDriveMetrics metrics_;
};

}  // namespace tesseract::examples

#endif  // TESSERACT_EXAMPLES_DIFF_DRIVE_MOBILE_MANIPULATOR_EXAMPLE_H
