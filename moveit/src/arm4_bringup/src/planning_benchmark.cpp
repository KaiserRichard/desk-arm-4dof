#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <moveit/ompl_interface/ompl_interface.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <ompl/util/RandomNumbers.h>
#include <srdfdom/model.h>
#include <urdf/model.h>
#include <yaml-cpp/yaml.h>

namespace
{
constexpr double MAX_PLAN_SECONDS = 2.0;
constexpr double SCALING = 0.45;
constexpr double CHECK_STEP_RAD = 0.005;
constexpr double GOAL_TOLERANCE = 0.005;

std::string field(std::istream& stream)
{
  std::string value;
  if (!std::getline(stream, value, ','))
    throw std::runtime_error("Missing scenario field");
  return value;
}

void addTable(planning_scene::PlanningScene& scene, const YAML::Node& config)
{
  moveit_msgs::msg::CollisionObject table;
  table.id = "table";
  table.header.frame_id = scene.getPlanningFrame();
  table.operation = table.ADD;
  shape_msgs::msg::SolidPrimitive box;
  box.type = box.BOX;
  const auto dimensions = config["size_m"].as<std::vector<double>>();
  box.dimensions.assign(dimensions.begin(), dimensions.end());
  const auto center = config["center_m"].as<std::vector<double>>();
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  pose.position.x = center.at(0);
  pose.position.y = center.at(1);
  pose.position.z = center.at(2);
  table.primitives.push_back(box);
  table.primitive_poses.push_back(pose);
  if (!scene.processCollisionObjectMsg(table))
    throw std::runtime_error("Could not insert collision table");
}

bool validPath(const robot_trajectory::RobotTrajectory& path, const planning_scene::PlanningScene& scene,
               const std::vector<double>& start, const std::vector<double>& goal, std::size_t& checked)
{
  if (path.getWayPointCount() < 2)
    return false;
  const auto* group = path.getGroup();
  std::vector<double> positions;
  for (const auto& endpoint : {std::make_pair(&path.getFirstWayPoint(), &start),
                              std::make_pair(&path.getLastWayPoint(), &goal)})
  {
    endpoint.first->copyJointGroupPositions(group, positions);
    for (std::size_t joint = 0; joint < positions.size(); ++joint)
      if (std::abs(positions[joint] - endpoint.second->at(joint)) > GOAL_TOLERANCE)
        return false;
  }
  moveit::core::RobotState sample(path.getFirstWayPoint());
  for (std::size_t index = 1; index < path.getWayPointCount(); ++index)
  {
    const auto& before = path.getWayPoint(index - 1);
    const auto& after = path.getWayPoint(index);
    const auto count = std::max(1, static_cast<int>(std::ceil(before.distance(after, group) / CHECK_STEP_RAD)));
    for (int part = 0; part <= count; ++part)
    {
      before.interpolate(after, static_cast<double>(part) / count, sample, group);
      ++checked;
      if (!sample.satisfiesBounds(group) || scene.isStateColliding(sample, group->getName()))
        return false;
    }
  }
  return true;
}

int run(const char* urdf_path, const char* config_dir, const char* cases_path, const std::string& output)
{
  const std::string config = config_dir;
  auto urdf = std::make_shared<urdf::Model>();
  auto srdf = std::make_shared<srdf::Model>();
  if (!urdf->initFile(urdf_path) || !srdf->initFile(*urdf, config + "/arm4.srdf"))
    throw std::runtime_error("Could not parse arm model");
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  const auto* arm = model->getJointModelGroup("arm");
  if (!arm)
    throw std::runtime_error("Missing arm group");
  const auto& names = arm->getVariableNames();
  const auto joint_limits = YAML::LoadFile(config + "/joint_limits.yaml")["joint_limits"];
  for (const auto& name : names)
  {
    auto* joint = model->getJointModel(name);
    auto bounds = joint->getVariableBounds(name);
    bounds.acceleration_bounded_ = joint_limits[name]["has_acceleration_limits"].as<bool>();
    bounds.max_acceleration_ = joint_limits[name]["max_acceleration"].as<double>();
    bounds.min_acceleration_ = -bounds.max_acceleration_;
    joint->setVariableBounds(name, bounds);
  }
  auto scene = std::make_shared<planning_scene::PlanningScene>(model);
  moveit::core::RobotState table_probe(model);
  table_probe.setToDefaultValues();
  table_probe.update();
  if (scene->isStateColliding(table_probe, "arm"))
    throw std::runtime_error("Collision table probe already collides without the table");
  addTable(*scene, YAML::LoadFile(config + "/table.yaml")["table"]);
  if (!scene->isStateColliding(table_probe, "arm"))
    throw std::runtime_error("Collision table probe did not detect the table");
  std::cout << "TABLE_PROBE: clear without table; colliding with table [COMPUTED]\n";
  const auto ompl = YAML::LoadFile(config + "/ompl_planning.yaml");
  const auto planner = ompl["arm"]["default_planner_config"].as<std::string>();
  planning_interface::PlannerConfigurationSettings settings;
  settings.name = "arm";
  settings.group = "arm";
  for (const auto& option : ompl["planner_configs"][planner])
    settings.config[option.first.as<std::string>()] = option.second.as<std::string>();
  settings.config["longest_valid_segment_fraction"] = ompl["arm"]["longest_valid_segment_fraction"].as<std::string>();
  settings.config["enforce_joint_model_state_space"] =
      ompl["arm"]["enforce_joint_model_state_space"].as<bool>() ? "1" : "0";
  auto node = std::make_shared<rclcpp::Node>("arm4_in_process");
  ompl_interface::OMPLInterface pipeline(model, {{"arm", settings}}, node, "ompl");
  trajectory_processing::TimeOptimalTrajectoryGeneration retime;
  std::ifstream cases(cases_path);
  std::ofstream plans(output + "/planning_benchmark.csv");
  std::ofstream points(output + "/planned_joint_trajectories.csv");
  if (!cases || !plans || !points)
    throw std::runtime_error("Could not open benchmark input or outputs");
  plans << "trial [COMPUTED],pick_x_m [COMPUTED],pick_y_m [COMPUTED],leg,planning_time_s [COMPUTED],"
           "states_checked [COMPUTED],status\n" << std::setprecision(17);
  points << "trial [COMPUTED],leg,time_s [COMPUTED]";
  for (const auto* unit : {"rad", "rad_s", "rad_s2"})
    for (const auto& name : names)
      points << ',' << name << '_' << unit << " [COMPUTED]";
  points << '\n' << std::setprecision(17);

  std::string row;
  std::getline(cases, row);
  std::stringstream header(row);
  for (const auto* label : {"trial [COMPUTED]", "pick_x_m [COMPUTED]", "pick_y_m [COMPUTED]", "leg"})
    if (field(header) != label)
      throw std::runtime_error("Unexpected scenario header");
  for (const auto* endpoint : {"start", "goal"})
    for (const auto& name : names)
      if (field(header) != std::string(endpoint) + "_" + name + "_rad [COMPUTED]")
        throw std::runtime_error("Scenario joint order differs from the robot model");

  int planned = 0, total = 0;
  std::size_t all_checks = 0;
  while (std::getline(cases, row))
  {
    std::stringstream fields(row);
    const auto trial = field(fields), pick_x = field(fields), pick_y = field(fields), leg = field(fields);
    std::vector<double> start, goal;
    for (const auto* name : {"start", "goal"})
    {
      auto& values = std::string(name) == "start" ? start : goal;
      for (std::size_t index = 0; index < names.size(); ++index)
        values.push_back(std::stod(field(fields)));
    }

    auto& origin = scene->getCurrentStateNonConst();
    origin.setJointGroupPositions(arm, start);
    origin.update();
    planning_interface::MotionPlanRequest request;
    request.group_name = "arm";
    request.allowed_planning_time = MAX_PLAN_SECONDS;
    request.num_planning_attempts = 1;
    request.start_state.is_diff = true;
    request.goal_constraints.resize(1);
    for (std::size_t index = 0; index < names.size(); ++index)
    {
      moveit_msgs::msg::JointConstraint joint;
      joint.joint_name = names[index];
      joint.position = goal[index];
      joint.tolerance_above = joint.tolerance_below = 0.0001;
      joint.weight = 1.0;
      request.goal_constraints.front().joint_constraints.push_back(joint);
    }

    std::size_t checked = 0;
    moveit_msgs::msg::MoveItErrorCodes error;
    auto context = pipeline.getPlanningContext(scene, request, error);
    planning_interface::MotionPlanResponse response;
    std::string status = "plan_failed";
    if (context && origin.satisfiesBounds(arm) && !scene->isStateColliding(origin, "arm") &&
        context->solve(response))
    {
      auto& trajectory = *response.trajectory_;
      status = "retime_failed";
      if (retime.computeTimeStamps(trajectory, SCALING, SCALING))
      {
        status = "invalid_path";
        if (validPath(trajectory, *scene, start, goal, checked))
        {
          status = "planned";
          ++planned;
          for (std::size_t index = 0; index < trajectory.getWayPointCount(); ++index)
          {
            const auto& state = trajectory.getWayPoint(index);
            points << trial << ',' << leg << ',' << trajectory.getWayPointDurationFromStart(index);
            for (const auto& name : names)
              points << ',' << state.getVariablePosition(name);
            for (const auto& name : names)
              points << ',' << state.getVariableVelocity(name);
            for (const auto& name : names)
              points << ',' << state.getVariableAcceleration(name);
            points << '\n';
          }
        }
      }
    }
    ++total;
    all_checks += checked;
    plans << trial << ',' << pick_x << ',' << pick_y << ',' << leg << ',' << response.planning_time_ << ','
          << checked << ',' << status << '\n';
  }
  std::cout << "IN_PROCESS_OMPL: " << planned << '/' << total << " legs planned [COMPUTED]; "
            << all_checks << " collision/limit samples checked [COMPUTED]; no controller execution\n";
  return total > 0 && planned == total ? 0 : 1;
}
}

int main(int argc, char** argv)
{
  if (argc != 5)
  {
    std::cerr << "Usage: planning_benchmark URDF CONFIG_DIR SCENARIOS_CSV OUTPUT_DIR\n";
    return 2;
  }
  ompl::RNG::setSeed(11025);
  rclcpp::init(0, nullptr);
  int result = 1;
  try
  {
    result = run(argv[1], argv[2], argv[3], argv[4]);
  }
  catch (const std::exception& error)
  {
    std::cerr << error.what() << '\n';
  }
  rclcpp::shutdown();
  return result;
}
