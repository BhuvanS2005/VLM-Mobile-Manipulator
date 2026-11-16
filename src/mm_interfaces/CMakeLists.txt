cmake_minimum_required(VERSION 3.8)
project(mm_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DetectedObject.msg" "msg/DetectedObjectArray.msg"
  "msg/DetectedSurface.msg" "msg/DetectedSurfaceArray.msg"
  "msg/TaskState.msg" "msg/Notification.msg"
  "msg/LocalizationStatus.msg"
  "srv/ParseCommand.srv" "srv/VerifyTask.srv" "srv/SubmitCommand.srv" "srv/ChooseOption.srv" "srv/SurveyViewpoint.srv"
  "action/ApproachTarget.action" "action/Pick.action" "action/Place.action"
  DEPENDENCIES action_msgs builtin_interfaces geometry_msgs std_msgs)
ament_package()
