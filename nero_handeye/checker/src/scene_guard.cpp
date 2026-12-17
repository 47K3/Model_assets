// Standalone, read-only collision queries. No ROS node, control client or hardware driver.
#include <geometric_shapes/shapes.h>
#if __has_include(<moveit/planning_scene/planning_scene.hpp>)
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#else
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#endif
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <fstream>
#include <iostream>
#include <locale>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace
{
using moveit::core::RobotModel;
using moveit::core::RobotState;
using planning_scene::PlanningScene;
using std::string;

void require(bool valid, const string& reason)
{
  if (!valid)
    throw std::runtime_error(reason);
}

// Keep stdout exclusively for the protocol, even if a dependency logs to stdout.
void reply(int fd, const string& message)
{
  const string data = message + "\n";
  std::size_t offset = 0;
  while (offset < data.size())
  {
    const auto written = ::write(fd, data.data() + offset, data.size() - offset);
    if (written < 0 && errno == EINTR)
      continue;
    require(written > 0, "protocol output failed");
    offset += static_cast<std::size_t>(written);
  }
}

string read_xml(const string& path)
{
  require(!path.empty() && path.front() == '/', "expected absolute URDF and SRDF paths");
  std::ifstream in(path);
  std::ostringstream buffer;
  buffer << in.rdbuf();
  require(in.is_open() && !in.bad() && buffer.good(), "cannot read " + path);
  return buffer.str();
}

template <std::size_t N>
bool numbers(const string& line, std::array<double, N>& values)
{
  std::istringstream fields(line);
  fields.imbue(std::locale::classic());
  string token;
  for (double& value : values)
  {
    if (!(fields >> token))
      return false;
    std::istringstream number(token);
    number.imbue(std::locale::classic());
    if (!(number >> value) || !number.eof() || !std::isfinite(value))
      return false;
  }
  return !(fields >> token);
}

const std::array<string, 7> JOINTS{"joint1", "joint2", "joint3", "joint4",
                                   "joint5", "joint6", "joint7"};

void verify_description(const urdf::ModelInterface& robot, const srdf::Model& srdf)
{
  require(robot.getName() == "nero_d435_review" && srdf.getName() == robot.getName(),
          "URDF/SRDF robot name mismatch");
  require(srdf.getNoDefaultCollisionLinks().empty(), "unexpected blanket collision exclusion");
  for (const auto& pair : srdf.getDisabledCollisionPairs())
  {
    const auto a = robot.getLink(pair.link1_);
    const auto b = robot.getLink(pair.link2_);
    require(a && b, "unknown link in SRDF collision exclusions");
    const bool mount = (a->name == "nero_camera_mount" && b->name == "gripper_base") ||
                       (b->name == "nero_camera_mount" && a->name == "gripper_base");
    require(mount || a->getParent() == b || b->getParent() == a,
            "unexpected SRDF collision exclusion " + a->name + "/" + b->name);
  }
  auto check_joint = [&](const string& name, int type, const string& from, const string& to) {
    const auto joint = robot.getJoint(name);
    require(joint && joint->type == type && joint->parent_link_name == from &&
                joint->child_link_name == to, "unexpected joint " + name);
    if (type != urdf::Joint::FIXED)
      require(joint->limits && std::isfinite(joint->limits->lower) &&
                  std::isfinite(joint->limits->upper) && joint->limits->lower < joint->limits->upper,
              "invalid position limits " + name);
  };
  check_joint("world_to_base_link", urdf::Joint::FIXED, "world", "base_link");
  for (std::size_t i = 0; i < JOINTS.size(); ++i)
    check_joint(JOINTS[i], urdf::Joint::REVOLUTE, i ? "link" + std::to_string(i) : "base_link",
                "link" + std::to_string(i + 1));
  check_joint("flange_joint", urdf::Joint::FIXED, "link7", "flange_link");
  check_joint("nero_camera_mount_joint", urdf::Joint::FIXED, "flange_link", "nero_camera_mount");
  check_joint("nero_camera_body_joint", urdf::Joint::FIXED, "nero_camera_mount", "nero_camera_body");
  check_joint("gripper_base_joint", urdf::Joint::FIXED, "flange_link", "gripper_base");
  check_joint("gripper_joint1", urdf::Joint::PRISMATIC, "gripper_base", "gripper_link1");
  check_joint("gripper_joint2", urdf::Joint::PRISMATIC, "gripper_base", "gripper_link2");
  const auto mimic = robot.getJoint("gripper_joint2")->mimic;
  require(mimic && mimic->joint_name == "gripper_joint1" && mimic->multiplier == -1.0 &&
              mimic->offset == 0.0, "invalid gripper mimic");
}

void verify_shapes(const RobotModel& model, const string& name, std::size_t count)
{
  const auto* link = model.getLinkModel(name);
  require(link && link->getShapes().size() == count &&
              link->getCollisionOriginTransforms().size() == count,
          "missing collision geometry for " + name + " (check sourced asset package)");
  for (const auto& shape : link->getShapes())
  {
    if (name == "nero_camera_body")
    {
      const auto* box = dynamic_cast<const shapes::Box*>(shape.get());
      require(box && box->size[0] >= 0.0280547 && box->size[1] >= 0.0929143 && box->size[2] >= 0.028,
              "missing or undersized D435 collision box");
    }
    else
    {
      const auto* mesh = dynamic_cast<const shapes::Mesh*>(shape.get());
      require(mesh && mesh->vertices && mesh->triangles && mesh->vertex_count >= 3 &&
                  mesh->triangle_count > 0, "empty collision mesh for " + name);
      for (std::size_t k = 0; k < 3ULL * mesh->vertex_count; ++k)
        require(std::isfinite(mesh->vertices[k]), "invalid mesh vertex for " + name);
      for (std::size_t k = 0; k < 3ULL * mesh->triangle_count; ++k)
        require(mesh->triangles[k] < mesh->vertex_count, "invalid mesh face for " + name);
    }
  }
}

void verify_model(const RobotModel& model)
{
  require(model.getRootLinkName() == "world" && model.getModelFrame() == "world" &&
              model.getVariableCount() == 9 && model.getActiveJointModels().size() == 8 &&
              model.hasJointModelGroup("arm") && model.hasJointModelGroup("gripper"),
          "unexpected model root, groups or joint count");
  verify_shapes(model, "base_link", 1);
  for (int i = 1; i <= 7; ++i)
    verify_shapes(model, "link" + std::to_string(i), 1);
  verify_shapes(model, "flange_link", 1);
  verify_shapes(model, "gripper_base", 24);
  verify_shapes(model, "gripper_link1", 1);
  verify_shapes(model, "gripper_link2", 1);
  verify_shapes(model, "nero_camera_mount", 21);
  verify_shapes(model, "nero_camera_body", 1);
}

void load_boxes(PlanningScene& scene, const string& path)
{
  std::ifstream input(path);
  require(input.is_open(), "cannot open obstacle file");
  string line;
  std::size_t count = 0;
  const auto& world = scene.getWorldNonConst();
  while (std::getline(input, line))
  {
    std::array<double, 6> b{};
    const string id = "box_" + std::to_string(++count);
    require(numbers(line, b) && b[3] > 0 && b[4] > 0 && b[5] > 0, "invalid " + id);
    if (count == 1)
      require(b[2] + b[5] / 2 <= -0.002 + 1e-6, "first box top must be <= -0.002 m");
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(b[0], b[1], b[2]);
    world->addToObject(id, std::make_shared<shapes::Box>(b[3], b[4], b[5]), pose);
    require(world->hasObject(id), "failed to add " + id);
  }
  require(count && input.eof() && !input.bad(), "empty or unreadable obstacle file");
}

string query(const PlanningScene& scene, RobotState& state, const string& line)
{
  std::array<double, 7> values{};
  if (!numbers(line, values))
    return "NERO_BLOCK invalid_input";
  for (std::size_t i = 0; i < values.size(); ++i)
  {
    state.setVariablePosition(JOINTS[i], values[i]);
    if (!state.satisfiesBounds(state.getJointModel(JOINTS[i])))
      return "NERO_BLOCK limit_" + JOINTS[i];
  }
  state.update();
  if (!state.satisfiesBounds())
    return "NERO_BLOCK position_limits";
  collision_detection::CollisionRequest request;
  request.contacts = true;
  request.max_contacts = 1;
  request.max_contacts_per_pair = 1;
  // No group filter. Include base, camera, mount, both fingers and environment.
  collision_detection::CollisionResult result;
  scene.checkCollision(request, result, state);
  if (!result.contacts.empty())
  {
    const auto& pair = result.contacts.begin()->first;
    return "NERO_BLOCK " + std::min(pair.first, pair.second) + "/" + std::max(pair.first, pair.second);
  }
  return result.collision ? "NERO_BLOCK collision" : "NERO_OK";
}
}  // namespace

int main(int argc, char** argv)
{
  const int protocol = ::dup(STDOUT_FILENO);
  try
  {
    require(protocol >= 0 && ::dup2(STDERR_FILENO, STDOUT_FILENO) >= 0, "cannot isolate stdout");
    require(argc == 5, "usage: scene_guard /path/robot.urdf /path/robot.srdf boxes.txt width_m");
    std::array<double, 1> width{};
    require(numbers(argv[4], width) && width[0] >= 0 && width[0] <= 0.10, "invalid gripper width");
    const auto xml = read_xml(argv[1]);
    require(xml.find("package://nero_d435_assets/meshes/") != string::npos,
            "use the installed nero_d435.ros.urdf");
    const auto robot = urdf::parseURDF(xml);
    require(robot && robot->getRoot(), "cannot parse URDF");
    const auto semantic = std::make_shared<srdf::Model>();
    require(semantic->initString(*robot, read_xml(argv[2])), "cannot parse SRDF");
    verify_description(*robot, *semantic);
    const auto model = std::make_shared<RobotModel>(robot, semantic);
    verify_model(*model);
    RobotState state(model);
    state.setToDefaultValues();
    state.setVariablePosition("gripper_joint1", width[0] / 2.0);
    state.update();
    require(state.getVariablePosition("gripper_joint2") == -width[0] / 2.0 &&
                state.satisfiesBounds(state.getJointModel("gripper_joint1")) &&
                state.satisfiesBounds(state.getJointModel("gripper_joint2")), "invalid finger positions");
    require(state.getGlobalLinkTransform("base_link").matrix().isIdentity(1e-10),
            "world and base_link must coincide");
    PlanningScene scene(model);
    load_boxes(scene, argv[3]);
    reply(protocol, "NERO_READY");
    string line;
    while (std::getline(std::cin, line))
      reply(protocol, query(scene, state, line));
    require(std::cin.eof() && !std::cin.bad(), "stdin failed");
    ::close(protocol);
    return 0;
  }
  catch (const std::exception& error)
  {
    std::cerr << "scene_guard: " << error.what() << std::endl;
  }
  catch (...)
  {
    std::cerr << "scene_guard: unexpected failure" << std::endl;
  }
  if (protocol >= 0)
    ::close(protocol);
  return 2;
}
