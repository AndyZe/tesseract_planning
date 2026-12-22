/**
 * @file diff_drive_mobile_manipulator_example.cpp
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <array>
#include <cmath>
#include <Eigen/Geometry>
#include <trajopt_common/collision_types.h>
#include <trajopt_ifopt/constraints/base/diff_drive_constraints.h>
#include <trajopt_ifopt/constraints/joint_acceleration_constraint.h>
#include <trajopt_ifopt/constraints/joint_velocity_constraint.h>
#include <trajopt_ifopt/variable_sets/node.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/examples/diff_drive_mobile_manipulator_example.h>

#include <tesseract/common/logging.h>
#include <tesseract/common/profile_dictionary.h>
#include <tesseract/common/stopwatch.h>

#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/collision/types.h>

#include <tesseract/geometry/impl/box.h>

#include <tesseract/kinematics/joint_group.h>

#include <tesseract/scene_graph/joint.h>
#include <tesseract/scene_graph/link.h>

#include <tesseract/state_solver/state_solver.h>

#include <tesseract/environment/commands/add_link_command.h>
#include <tesseract/environment/environment.h>
#include <tesseract/environment/utils.h>

#include <tesseract/command_language/cartesian_waypoint.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/joint_waypoint.h>
#include <tesseract/command_language/move_instruction.h>
#include <tesseract/command_language/state_waypoint.h>
#include <tesseract/command_language/utils.h>

#include <tesseract/motion_planners/types.h>
#include <tesseract/motion_planners/trajopt_ifopt/trajopt_ifopt_motion_planner.h>
#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_default_composite_profile.h>
#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_default_move_profile.h>
#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_piqp_solver_profile.h>

#include <tesseract/visualization/visualization.h>
#include <tesseract/visualization/markers/toolpath_marker.h>

using namespace tesseract::command_language;
using namespace tesseract::motion_planners;

namespace tesseract::examples
{
namespace
{
const std::string TRAJOPT_IFOPT_NAMESPACE = "TrajOptIfoptMotionPlannerTask";
const std::string GROUP = "mobile_manipulator";
const std::string TCP = "tool0";
const std::string BASE_LINK = "base_footprint";

/** @brief The base joints come first in the group, then the arm's seven */
constexpr Eigen::Index BASE_JOINTS = 3;
constexpr Eigen::Index ARM_JOINTS = 7;

/** @brief Distance between the drive wheels [m]; must match diff_drive_iiwa.urdf */
constexpr double TRACK = 0.57;

/**
 * Drive limits: wheel rim speed [m/s], forward acceleration [m/s^2], yaw acceleration [rad/s^2], and the cruising
 * speed the time step is chosen for [m/s]
 */
constexpr double MAX_WHEEL_SPEED = 1.0;
constexpr double MAX_ACCEL = 0.6;
constexpr double MAX_YAW_ACCEL = 1.5;
constexpr double CRUISE_SPEED = 0.5;

/** @brief Arm limits: fraction of each joint's URDF velocity limit, and one acceleration [rad/s^2] */
constexpr double ARM_SPEED_FRACTION = 0.5;
constexpr double ARM_ACCEL = 2.0;

/** @brief Waypoints, start included */
constexpr Eigen::Index N_WAYPOINTS = 40;
/** @brief Hermite tangent length per metre of chord: 1.2 bends the seed close to a circular arc */
constexpr double HERMITE_TANGENT_PER_CHORD = 1.2;
/** @brief Samples for measuring the seed curve's length */
constexpr Eigen::Index LENGTH_SAMPLES = 400;

/** @brief Start and approach poses of the base: x [m], y [m], yaw [rad] */
const Eigen::Vector3d START_POSE(0.0, 0.0, 0.0);
const Eigen::Vector3d APPROACH_POSE(2.4, 2.4, M_PI / 2);

/** @brief Arm joints a1..a7 [rad]: tucked over the chassis for driving, and reaching forward with the tool down */
const std::array<double, ARM_JOINTS> ARM_TUCKED{ 0.0, -1.2, 0.0, 1.8, 0.0, -1.6, 0.0 };
const std::array<double, ARM_JOINTS> ARM_REACH{ 0.0, 0.75, 0.0, -1.2, 0.0, 1.15, 0.0 };

/** @brief An obstacle: name, size (x, y, z) [m], centre (x, y, z) [m], RGBA colour */
struct Obstacle
{
  std::string name;
  Eigen::Vector3d size;
  Eigen::Vector3d centre;
  Eigen::Vector4d rgba;
};

const Eigen::Vector4d SHELF_RGBA(0.62, 0.45, 0.28, 1.0);
const Eigen::Vector4d TABLE_RGBA(0.80, 0.80, 0.76, 1.0);

/** @brief Two shelves either side of the turn, and the table at its end */
const std::vector<Obstacle>& obstacles()
{
  static const std::vector<Obstacle> all{
    { "shelf_inner", { 1.2, 0.5, 1.6 }, { 0.9, 2.0, 0.8 }, SHELF_RGBA },
    { "shelf_outer", { 0.6, 1.6, 1.6 }, { 3.3, 0.6, 0.8 }, SHELF_RGBA },
    { "table", { 0.8, 0.7, 0.55 }, { 2.4, 3.35, 0.275 }, TABLE_RGBA },
  };
  return all;
}

/** @brief Tool goal: 12 cm above the table's centre, pointing down, its x axis along -y [m, rad] */
const Eigen::Vector3d TARGET_XYZ(2.4, 3.18, 0.67);
const Eigen::Vector3d TARGET_RPY(M_PI, 0.0, -M_PI / 2);

/**
 * TrajOpt collision constraint: margin [m], merit coefficient, and the longest segment between collision checks along
 * each step [joint units]
 */
constexpr double COLLISION_MARGIN = 0.05;
constexpr double COLLISION_COEFF = 20.0;
constexpr double COLLISION_LVS = 0.05;
/** @brief Merit coefficient of the no-slip rows: their violations are in metres per step, small */
constexpr double NO_SLIP_COEFF = 10.0;
/** @brief The SQP's limit on convexifications per penalty iteration */
constexpr int SQP_MAX_ITER = 200;
/** @brief Final check of the plan: swept collision between waypoints at zero margin, segment [joint units] */
constexpr double CHECK_LVS = 0.02;
/** @brief Tolerances the plan is held to: no-slip [m/s], limits [relative], tool position [m] */
constexpr double SLIP_SPEED_TOL = 1e-3;
constexpr double LIMIT_TOL = 1e-2;
constexpr double TOOL_POSITION_TOL = 1e-3;

tesseract::environment::Command::Ptr addObstacle(const Obstacle& obstacle)
{
  tesseract::scene_graph::Link link(obstacle.name);

  auto visual = std::make_shared<tesseract::scene_graph::Visual>();
  visual->geometry =
      std::make_shared<tesseract::geometry::Box>(obstacle.size.x(), obstacle.size.y(), obstacle.size.z());
  visual->material = std::make_shared<tesseract::scene_graph::Material>(obstacle.name + "_material");
  visual->material->color = obstacle.rgba;
  link.visual.push_back(visual);

  auto collision = std::make_shared<tesseract::scene_graph::Collision>();
  collision->geometry = visual->geometry;
  link.collision.push_back(collision);

  tesseract::scene_graph::Joint joint("joint_" + obstacle.name);
  joint.parent_link_id = "world";
  joint.child_link_id = obstacle.name;
  joint.type = tesseract::scene_graph::JointType::FIXED;
  joint.parent_to_joint_origin_transform = Eigen::Isometry3d::Identity();
  joint.parent_to_joint_origin_transform.translation() = obstacle.centre;

  return std::make_shared<tesseract::environment::AddLinkCommand>(link, joint);
}

/** @brief Pose from position and roll-pitch-yaw, R = Rz(yaw) Ry(pitch) Rx(roll) */
Eigen::Isometry3d poseFromXyzRpy(const Eigen::Vector3d& xyz, const Eigen::Vector3d& rpy)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = xyz;
  pose.linear() =
      (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
          .toRotationMatrix();
  return pose;
}

/** @brief Position and derivative along the cubic Hermite curve from `start` to `end` (x, y, yaw), at `s` */
std::pair<Eigen::Vector2d, Eigen::Vector2d> hermite(const Eigen::Vector3d& start, const Eigen::Vector3d& end, double s)
{
  const double tangent = HERMITE_TANGENT_PER_CHORD * (end.head<2>() - start.head<2>()).norm();
  const Eigen::Vector2d m0 = tangent * Eigen::Vector2d(std::cos(start.z()), std::sin(start.z()));
  const Eigen::Vector2d m1 = tangent * Eigen::Vector2d(std::cos(end.z()), std::sin(end.z()));
  const double s2 = s * s;
  const double s3 = s2 * s;
  const Eigen::Vector2d p = ((2 * s3) - (3 * s2) + 1) * start.head<2>() + (s3 - (2 * s2) + s) * m0 +
                            ((-2 * s3) + (3 * s2)) * end.head<2>() + (s3 - s2) * m1;
  const Eigen::Vector2d dp = ((6 * s2) - (6 * s)) * start.head<2>() + ((3 * s2) - (4 * s) + 1) * m0 +
                             ((-6 * s2) + (6 * s)) * end.head<2>() + ((3 * s2) - (2 * s)) * m1;
  return { p, dp };
}

/** @brief Time between waypoints [s]: the seed curve at cruising speed, plus one speed-up */
double timeStep()
{
  double length = 0.0;
  Eigen::Vector2d previous = hermite(START_POSE, APPROACH_POSE, 0.0).first;
  for (Eigen::Index i = 1; i < LENGTH_SAMPLES; ++i)
  {
    const double s = static_cast<double>(i) / static_cast<double>(LENGTH_SAMPLES - 1);
    const Eigen::Vector2d p = hermite(START_POSE, APPROACH_POSE, s).first;
    length += (p - previous).norm();
    previous = p;
  }
  const double duration = (length / CRUISE_SPEED) + (CRUISE_SPEED / MAX_ACCEL);
  return duration / static_cast<double>(N_WAYPOINTS - 1);
}

/**
 * @brief Waypoints (base x, y, yaw, then arm) along the flat-output curve, rest to rest.
 *
 * A unicycle is differentially flat: its position (x, y) alone fixes the rest, heading atan2(dy, dx). The base
 * follows the Hermite curve with that heading, so the seed is already nearly drivable. A smoothstep in time starts
 * and stops it at rest; the curve's shape, and so the no-slip condition, does not depend on the timing.
 */
Eigen::MatrixXd flatSeed()
{
  Eigen::MatrixXd seed(N_WAYPOINTS, BASE_JOINTS + ARM_JOINTS);
  double previous_heading = 0.0;
  for (Eigen::Index i = 0; i < N_WAYPOINTS; ++i)
  {
    const double tau = static_cast<double>(i) / static_cast<double>(N_WAYPOINTS - 1);
    const double s = (3 * tau * tau) - (2 * tau * tau * tau);
    const auto [p, dp] = hermite(START_POSE, APPROACH_POSE, s);

    // Unwrap the heading so the yaw never jumps by a full turn
    double heading = std::atan2(dp.y(), dp.x());
    if (i > 0)
      heading = previous_heading + std::remainder(heading - previous_heading, 2 * M_PI);
    previous_heading = heading;

    seed(i, 0) = p.x();
    seed(i, 1) = p.y();
    seed(i, 2) = heading;
    for (Eigen::Index j = 0; j < ARM_JOINTS; ++j)
    {
      const auto k = static_cast<std::size_t>(j);
      seed(i, BASE_JOINTS + j) = ARM_TUCKED[k] + (s * (ARM_REACH[k] - ARM_TUCKED[k]));
    }
  }
  return seed;
}

/**
 * @brief Start fixed at the seed's first row, free waypoints along it, the tool's goal last.
 *
 * The free waypoints are unconstrained joint waypoints: the planner starts its nodes from them and adds no terms for
 * them. The goal is Cartesian, so the base's final pose is the optimizer's choice; the seed's last row is where it
 * starts looking.
 */
CompositeInstruction buildProgram(const std::vector<tesseract::common::JointId>& joint_ids,
                                  const Eigen::MatrixXd& seed,
                                  const Eigen::Isometry3d& target)
{
  CompositeInstruction program("DEFAULT");
  program.setManipulatorInfo(tesseract::common::ManipulatorInfo(GROUP, "world", TCP));

  program.push_back(
      MoveInstruction(JointWaypoint(joint_ids, seed.row(0).transpose()), MoveInstructionType::FREESPACE, "DEFAULT"));
  for (Eigen::Index i = 1; i < seed.rows() - 1; ++i)
  {
    program.push_back(MoveInstruction(
        JointWaypoint(joint_ids, seed.row(i).transpose(), false), MoveInstructionType::FREESPACE, "DEFAULT"));
  }

  CartesianWaypoint goal(target);
  goal.setSeed(tesseract::common::JointState(joint_ids, seed.row(seed.rows() - 1).transpose()));
  program.push_back(MoveInstruction(goal, MoveInstructionType::FREESPACE, "DEFAULT"));
  return program;
}

/**
 * @brief The default composite terms, plus the differential-drive constraints and the arm's limits.
 *
 * The default profile adds the collision constraint and the velocity and acceleration smoothing. This profile appends
 * per-step joint speed and acceleration limits and the base's no-slip, wheel speed and acceleration constraints.
 */
class DiffDriveCompositeProfile : public TrajOptIfoptCompositeProfile
{
public:
  DiffDriveCompositeProfile(double dt, Eigen::VectorXd arm_speed) : dt_(dt), arm_speed_(std::move(arm_speed))
  {
    const Eigen::Index n_joints = BASE_JOINTS + arm_speed_.size();
    default_.collision_cost_config.enabled = false;
    default_.collision_constraint_config =
        trajopt_common::TrajOptCollisionConfig(COLLISION_MARGIN,
                                               COLLISION_COEFF,
                                               tesseract::collision::ContactRequest(),
                                               tesseract::collision::CollisionEvaluatorType::LVS_DISCRETE,
                                               COLLISION_LVS);
    default_.velocity_coeff = Eigen::VectorXd::Ones(n_joints);
    default_.smooth_accelerations = true;
    default_.acceleration_coeff = Eigen::VectorXd::Ones(n_joints);
  }

  TrajOptIfoptTermInfos create(const tesseract::common::ManipulatorInfo& composite_manip_info,
                               const std::shared_ptr<const tesseract::environment::Environment>& env,
                               const std::vector<std::shared_ptr<const trajopt_ifopt::Node>>& nodes,
                               const std::vector<int>& fixed_indices) const override
  {
    TrajOptIfoptTermInfos terms = default_.create(composite_manip_info, env, nodes, fixed_indices);

    std::vector<std::shared_ptr<const trajopt_ifopt::Var>> waypoints;
    waypoints.reserve(nodes.size());
    for (const auto& node : nodes)
      waypoints.push_back(node->getVar("position"));

    // Per-step joint limits, in joint units per step. The base's rows hold what the wheel speed limit already
    // implies: at most a full-speed step along x or y, or a turn on the spot at full wheel speed. Its acceleration
    // rows hold two such steps in opposite directions, so they never bind: the base's accelerations are the
    // differential-drive constraint's.
    const Eigen::Vector3d base_step = MAX_WHEEL_SPEED * dt_ * Eigen::Vector3d(1.0, 1.0, 2.0 / TRACK);
    std::vector<trajopt_ifopt::Bounds> step_bounds;
    std::vector<trajopt_ifopt::Bounds> change_bounds;
    for (Eigen::Index j = 0; j < BASE_JOINTS; ++j)
    {
      step_bounds.emplace_back(-base_step(j), base_step(j));
      change_bounds.emplace_back(-2.0 * base_step(j), 2.0 * base_step(j));
    }
    for (Eigen::Index j = 0; j < arm_speed_.size(); ++j)
    {
      const double step = arm_speed_(j) * dt_;
      const double change = ARM_ACCEL * dt_ * dt_;
      step_bounds.emplace_back(-step, step);
      change_bounds.emplace_back(-change, change);
    }
    terms.constraints.push_back(
        std::make_shared<trajopt_ifopt::JointVelConstraint>(step_bounds, waypoints, Eigen::VectorXd(), "JointSpeed"));
    terms.constraints.push_back(std::make_shared<trajopt_ifopt::JointAccelConstraint>(
        change_bounds, waypoints, Eigen::VectorXd(), "JointAccel"));

    terms.constraints.push_back(std::make_shared<trajopt_ifopt::DiffDriveNoSlipConstraint>(
        waypoints, 0.0, trajopt_ifopt::DEFAULT_DIFF_DRIVE_BASE_JOINTS, Eigen::VectorXd::Constant(1, NO_SLIP_COEFF)));
    terms.constraints.push_back(
        std::make_shared<trajopt_ifopt::DiffDriveWheelSpeedConstraint>(waypoints, TRACK, MAX_WHEEL_SPEED, dt_));
    terms.constraints.push_back(
        std::make_shared<trajopt_ifopt::DiffDriveAccelerationConstraint>(waypoints, MAX_ACCEL, MAX_YAW_ACCEL, dt_));
    return terms;
  }

private:
  double dt_;
  Eigen::VectorXd arm_speed_;
  TrajOptIfoptDefaultCompositeProfile default_;
};

/** @brief Measure the base columns (x, y, yaw first) of `positions`, waypoints `dt` apart */
DiffDriveMetrics measure(const Eigen::MatrixXd& positions, double dt)
{
  const Eigen::Index n_steps = positions.rows() - 1;
  Eigen::VectorXd forward(n_steps);
  Eigen::VectorXd turn(n_steps);
  DiffDriveMetrics metrics;
  for (Eigen::Index i = 0; i < n_steps; ++i)
  {
    const double dx = positions(i + 1, 0) - positions(i, 0);
    const double dy = positions(i + 1, 1) - positions(i, 1);
    turn(i) = positions(i + 1, 2) - positions(i, 2);
    const double mid = 0.5 * (positions(i, 2) + positions(i + 1, 2));
    forward(i) = (dx * std::cos(mid)) + (dy * std::sin(mid));
    const double slip = (dx * std::sin(mid)) - (dy * std::cos(mid));

    // The step's arc is the chord over sinc(turn / 2)
    const double half_turn = 0.5 * turn(i);
    const double arc = (half_turn == 0.0) ? forward(i) : forward(i) * half_turn / std::sin(half_turn);
    const double wheels = std::abs(arc) + (std::abs(turn(i)) * TRACK / 2);

    metrics.slip_speed = std::max(metrics.slip_speed, std::abs(slip) / dt);
    metrics.wheel_speed = std::max(metrics.wheel_speed, wheels / dt);
  }

  // The largest change between steps, from rest and to rest
  auto peak_change = [](const Eigen::VectorXd& per_step) {
    double peak = std::abs(per_step(0));
    for (Eigen::Index i = 1; i < per_step.size(); ++i)
      peak = std::max(peak, std::abs(per_step(i) - per_step(i - 1)));
    return std::max(peak, std::abs(per_step(per_step.size() - 1)));
  };
  metrics.accel = peak_change(forward) / (dt * dt);
  metrics.yaw_accel = peak_change(turn) / (dt * dt);
  return metrics;
}

/** @brief The plan drives like a differential drive, within the drive limits */
bool withinLimits(const DiffDriveMetrics& metrics)
{
  const double slack = 1.0 + LIMIT_TOL;
  return metrics.slip_speed <= SLIP_SPEED_TOL && metrics.wheel_speed <= MAX_WHEEL_SPEED * slack &&
         metrics.accel <= MAX_ACCEL * slack && metrics.yaw_accel <= MAX_YAW_ACCEL * slack;
}

/** @brief Contacts along the plan, swept between waypoints by the continuous manager, at zero margin */
int countContacts(const tesseract::environment::Environment& env,
                  const tesseract::kinematics::JointGroup& group,
                  const Eigen::MatrixXd& positions)
{
  auto manager = env.getContinuousContactManager();
  manager->setActiveCollisionObjects(group.getActiveLinkIds());
  manager->setCollisionMarginData(tesseract::common::CollisionMarginData(0.0));
  tesseract::collision::CollisionCheckConfig config;
  config.type = tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS;
  config.longest_valid_segment_length = CHECK_LVS;
  config.check_program_mode = tesseract::collision::CollisionCheckProgramType::ALL;
  std::vector<tesseract::collision::ContactResultMap> contacts;
  return tesseract::environment::checkTrajectory(contacts, *manager, group, positions, config).numContacts();
}

/** @brief The poses of `link` at every waypoint, as one toolpath segment */
tesseract::common::Toolpath linkPath(const tesseract::kinematics::JointGroup& group,
                                     const Eigen::MatrixXd& positions,
                                     const std::string& link)
{
  tesseract::common::VectorIsometry3d poses;
  for (Eigen::Index i = 0; i < positions.rows(); ++i)
    poses.push_back(group.calcFwdKin(positions.row(i).transpose()).at(tesseract::common::LinkId(link)));
  return { poses };
}
}  // namespace

DiffDriveMobileManipulatorExample::DiffDriveMobileManipulatorExample(
    std::shared_ptr<tesseract::environment::Environment> env,
    std::shared_ptr<tesseract::visualization::Visualization> plotter,
    bool debug)
  : Example(std::move(env), std::move(plotter)), debug_(debug)
{
}

bool DiffDriveMobileManipulatorExample::run()
{
  if (debug_)
    tesseract::common::getLogger()->set_level(spdlog::level::debug);
  else
    tesseract::common::getLogger()->set_level(spdlog::level::info);

  if (plotter_ != nullptr)
    plotter_->waitForConnection();

  for (const Obstacle& obstacle : obstacles())
  {
    if (!env_->applyCommand(addObstacle(obstacle)))
      return false;
  }

  auto group = env_->getJointGroup(GROUP);
  const std::vector<tesseract::common::JointId>& joint_ids = group->getJointIds();

  const double dt = timeStep();
  const Eigen::MatrixXd seed = flatSeed();
  const Eigen::Isometry3d target = poseFromXyzRpy(TARGET_XYZ, TARGET_RPY);
  const Eigen::VectorXd arm_speed = ARM_SPEED_FRACTION * group->getLimits().velocity_limits.col(1).tail(ARM_JOINTS);

  // Start the environment at the seed's first waypoint
  env_->setState(joint_ids, seed.row(0).transpose());

  auto profiles = std::make_shared<tesseract::common::ProfileDictionary>();
  profiles->addProfile(TRAJOPT_IFOPT_NAMESPACE, "DEFAULT", std::make_shared<TrajOptIfoptDefaultMoveProfile>());
  profiles->addProfile(TRAJOPT_IFOPT_NAMESPACE, "DEFAULT", std::make_shared<DiffDriveCompositeProfile>(dt, arm_speed));
  auto solver = std::make_shared<TrajOptIfoptPIQPSolverProfile>();
  solver->opt_params.max_iter = SQP_MAX_ITER;
  profiles->addProfile(TRAJOPT_IFOPT_NAMESPACE, "DEFAULT", solver);

  // The planner is called directly, not through a task composer pipeline: a pipeline would time-parameterize the
  // plan, and the fixed time step already times it
  PlannerRequest request;
  request.instructions = buildProgram(joint_ids, seed, target);
  request.env = env_;
  request.profiles = profiles;

  if (plotter_ != nullptr)
    plotter_->waitForInput("Hit enter to plan the drive to the table");

  TESSERACT_LOG_INFO("Planning {} waypoints {:.3f} s apart...", N_WAYPOINTS, dt);
  tesseract::common::Stopwatch stopwatch;
  stopwatch.start();
  PlannerResponse response = TrajOptIfoptMotionPlanner(TRAJOPT_IFOPT_NAMESPACE).solve(request);
  stopwatch.stop();
  if (!response)
  {
    TESSERACT_LOG_ERROR("Planning failed: {}", response.message);
    return false;
  }

  // Waypoint i is at i * dt
  std::vector<std::reference_wrapper<InstructionPoly>> moves = response.results.flatten(&moveFilter);
  Eigen::MatrixXd positions(static_cast<Eigen::Index>(moves.size()), static_cast<Eigen::Index>(joint_ids.size()));
  for (std::size_t i = 0; i < moves.size(); ++i)
  {
    auto& waypoint = moves[i].get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>();
    waypoint.setTime(static_cast<double>(i) * dt);
    positions.row(static_cast<Eigen::Index>(i)) = waypoint.getPosition().transpose();
  }

  metrics_ = measure(positions, dt);
  const Eigen::VectorXd last = positions.row(positions.rows() - 1).transpose();
  const Eigen::Vector3d tool = group->calcFwdKin(last).at(tesseract::common::LinkId(TCP)).translation();
  const double tool_error = (tool - target.translation()).norm();
  const int contacts = countContacts(*env_, *group, positions);

  TESSERACT_LOG_INFO("Solved in {:.2f} s; {:.1f} s of motion",
                     stopwatch.elapsedSeconds(),
                     dt * static_cast<double>(positions.rows() - 1));
  TESSERACT_LOG_INFO("  sideways slip     {:8.1e} m/s      (wheels cannot: 0)", metrics_.slip_speed);
  TESSERACT_LOG_INFO("  wheel speed       {:8.3f} m/s      (limit {})", metrics_.wheel_speed, MAX_WHEEL_SPEED);
  TESSERACT_LOG_INFO("  acceleration      {:8.3f} m/s^2    (limit {})", metrics_.accel, MAX_ACCEL);
  TESSERACT_LOG_INFO("  yaw acceleration  {:8.3f} rad/s^2  (limit {})", metrics_.yaw_accel, MAX_YAW_ACCEL);
  TESSERACT_LOG_INFO("  tool error        {:8.3f} mm", tool_error * 1e3);
  TESSERACT_LOG_INFO("  contacts          {:8d}", contacts);

  // The base's path with its heading at each waypoint, and the tool's path. The base drives without slipping, so each
  // heading's x axis is tangent to the base's path. Each path has its own marker namespace, so a viewer can show one
  // without the other.
  if (plotter_ != nullptr && plotter_->isConnected())
  {
    plotter_->plotMarker(tesseract::visualization::ToolpathMarker(linkPath(*group, positions, BASE_LINK)), "base");
    plotter_->plotMarker(tesseract::visualization::ToolpathMarker(linkPath(*group, positions, TCP)), "tool");
    plotter_->plotTrajectory(toJointTrajectory(response.results), *env_->getStateSolver());
  }

  return tool_error <= TOOL_POSITION_TOL && contacts == 0 && withinLimits(metrics_);
}
}  // namespace tesseract::examples
