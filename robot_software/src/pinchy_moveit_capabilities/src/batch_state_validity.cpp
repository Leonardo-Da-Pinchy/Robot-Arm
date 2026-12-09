// Batch state validity for move_group: the same per-state collision check as
// MoveIt's /check_state_validity capability (MoveGroupStateValidationService),
// run for many states under ONE read lock of move_group's live planning scene
// and spread over worker threads. Checks only; it never commands motion.
//
// Kept identical to the stock service: group, self + world collision, contact
// reporting (max_contacts as in the stock service), planning-frame contact
// headers. Not computed: cost sources (the stock service fills them; no caller
// reads them and they never change validity or contacts).

#include <moveit/collision_detection/collision_common.hpp>
#include <moveit/collision_detection/collision_tools.hpp>
#include <moveit/move_group/move_group_capability.hpp>
#include <moveit/moveit_cpp/moveit_cpp.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <pinchy_motion_interfaces/srv/check_states.hpp>

#include <algorithm>
#include <atomic>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace pinchy_moveit_capabilities
{
using CheckStates = pinchy_motion_interfaces::srv::CheckStates;

class BatchStateValidity : public move_group::MoveGroupCapability
{
public:
  BatchStateValidity() : MoveGroupCapability("BatchStateValidity")
  {
  }

  void initialize() override
  {
    service_ = context_->moveit_cpp_->getNode()->create_service<CheckStates>(
        "/pinchy_motion/check_states",
        [this](const std::shared_ptr<rmw_request_id_t>& /*header*/, const std::shared_ptr<CheckStates::Request>& req,
               const std::shared_ptr<CheckStates::Response>& res) { compute(*req, *res); });
  }

private:
  void compute(const CheckStates::Request& req, CheckStates::Response& res)
  {
    res.success = false;
    const std::size_t width = req.joint_names.size();
    if (width == 0 || req.positions.size() % width != 0)
    {
      res.message = "positions must be a whole number of rows of joint_names";
      return;
    }
    const std::size_t count = req.positions.size() / width;
    if (count > 100000)
    {
      res.message = "too many states in one request";
      return;
    }
    res.valid.assign(count, false);

    planning_scene_monitor::LockedPlanningSceneRO scene(context_->planning_scene_monitor_);
    moveit::core::RobotState base = scene->getCurrentState();
    if (!moveit::core::robotStateMsgToRobotState(req.robot_state, base))
    {
      res.message = "robot_state could not be applied";
      return;
    }
    std::vector<const moveit::core::JointModel*> joints;
    for (const std::string& name : req.joint_names)
    {
      const moveit::core::JointModel* joint = base.getRobotModel()->getJointModel(name);
      if (joint == nullptr || joint->getVariableCount() != 1)
      {
        res.message = "unknown or multi-variable joint: " + name;
        return;
      }
      joints.push_back(joint);
    }
    if (!req.group_name.empty() && !base.getRobotModel()->hasJointModelGroup(req.group_name))
    {
      res.message = "unknown group: " + req.group_name;
      return;
    }

    // Same request as MoveGroupStateValidationService (minus cost sources).
    collision_detection::CollisionRequest creq;
    creq.group_name = req.group_name;
    creq.contacts = true;
    creq.max_contacts = scene->getWorld()->size() + scene->getRobotModel()->getLinkModelsWithCollisionGeometry().size();
    creq.max_contacts *= creq.max_contacts;

    // Not res.valid directly: std::vector<bool> packs bits, so writes from
    // different threads to neighbouring states would race.
    std::vector<uint8_t> valid(count, 0);
    std::vector<std::vector<moveit_msgs::msg::ContactInformation>> contacts(count);
    const std::string frame = scene->getPlanningFrame();
    const rclcpp::Time stamp = context_->moveit_cpp_->getNode()->get_clock()->now();
    std::atomic<std::size_t> next{ 0 };
    std::mutex error_mutex;
    std::string error;

    auto worker = [&]() {
      try
      {
        moveit::core::RobotState state(base);
        for (std::size_t i = next++; i < count; i = next++)
        {
          for (std::size_t j = 0; j < width; ++j)
            state.setJointPositions(joints[j], &req.positions[i * width + j]);
          state.update();
          collision_detection::CollisionResult cres;
          scene->checkCollision(creq, cres, state);  // updates this copy's collision transforms first
          valid[i] = cres.collision ? 0 : 1;
          if (cres.collision)
          {
            for (const auto& pair : cres.contacts)
            {
              for (const collision_detection::Contact& contact : pair.second)
              {
                contacts[i].emplace_back();
                collision_detection::contactToMsg(contact, contacts[i].back());
                contacts[i].back().header.frame_id = frame;
                contacts[i].back().header.stamp = stamp;
              }
            }
          }
        }
      }
      catch (const std::exception& e)
      {
        std::lock_guard<std::mutex> lock(error_mutex);
        error = e.what();
        next = count;
      }
    };

    const std::size_t hardware = std::max(1u, std::thread::hardware_concurrency());
    const std::size_t threads = std::max<std::size_t>(1, std::min(hardware, (count + 3) / 4));
    std::vector<std::thread> pool;
    for (std::size_t t = 1; t < threads; ++t)
      pool.emplace_back(worker);
    worker();
    for (std::thread& thread : pool)
      thread.join();

    if (!error.empty())
    {
      res.valid.assign(count, false);
      res.message = "collision check failed: " + error;
      return;
    }
    for (std::size_t i = 0; i < count; ++i)
    {
      res.valid[i] = valid[i] != 0;
      for (auto& contact : contacts[i])
      {
        res.contacts.push_back(std::move(contact));
        res.contact_state.push_back(static_cast<uint32_t>(i));
      }
    }
    res.success = true;
  }

  rclcpp::Service<CheckStates>::SharedPtr service_;
};
}  // namespace pinchy_moveit_capabilities

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(pinchy_moveit_capabilities::BatchStateValidity, move_group::MoveGroupCapability)
