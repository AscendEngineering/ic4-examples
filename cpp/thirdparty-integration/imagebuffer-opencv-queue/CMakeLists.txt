cmake_minimum_required(VERSION 3.22)

project(imagebuffer-opencv-queue)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package( OpenCV REQUIRED )
find_package( ic4 CONFIG REQUIRED )

add_executable( ${PROJECT_NAME}
	"src/imagebuffer-opencv-queue.cpp"
)

target_include_directories( ${PROJECT_NAME}
	PRIVATE ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries( ${PROJECT_NAME}
	PRIVATE ic4::core
	PRIVATE opencv_core
	PRIVATE opencv_imgproc
	rclcpp::rclcpp
	sensor_msgs::sensor_msgs
	cv_bridge::cv_bridge
	camera_info_manager::camera_info_manager
)

# Jazzy requires C++17 (rclcpp, cv_bridge).
set_target_properties( ${PROJECT_NAME}
	PROPERTIES CXX_STANDARD 17
)

ic4_copy_runtime_to_target(${PROJECT_NAME})

# Make the node launchable via `ros2 run imagebuffer-opencv-queue imagebuffer-opencv-queue`
install(TARGETS ${PROJECT_NAME}
	DESTINATION lib/${PROJECT_NAME}
)

ament_package()
