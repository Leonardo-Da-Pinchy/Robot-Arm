cmake_minimum_required(VERSION 3.8)
project(pinchy_motion_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/PlanPose.srv" "srv/PlanPath.srv" "srv/GrabberCommand.srv" "srv/PlanJob.srv" "action/ExecutePlan.action"
  "srv/ConfigureForce.srv" "srv/CheckStates.srv" "msg/ForceSample.msg" "msg/ForceControlState.msg"
  DEPENDENCIES geometry_msgs moveit_msgs action_msgs trajectory_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
