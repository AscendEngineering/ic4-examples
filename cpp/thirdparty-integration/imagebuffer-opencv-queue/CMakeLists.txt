
cmake_minimum_required(VERSION 3.22)

project("imagebuffer-opencv-queue")

find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Boost REQUIRED)
find_package(image_common REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(ament_cmake REQUIRED)
find_package( OpenCV REQUIRED )
find_package( ic4 REQUIRED )

add_executable( imagebuffer-opencv-queue
	"src/imagebuffer-opencv-queue.cpp"
)

target_include_directories( imagebuffer-opencv-queue
	${OpenCV_INCLUDE_DIRS})

target_link_libraries( imagebuffer-opencv-queue
	PRIVATE ic4::core
	PRIVATE opencv_core
	PRIVATE opencv_imgproc
	PRIVATE opencv_imgcodecs
	PRIVATE opencv_highgui
)

ament_target_dependencies(${PROJECT_NAME}_node rclcpp std_msgs sensor_msgs OpenCV image_common cv_bridge)

set_target_properties( imagebuffer-opencv-queue
	PROPERTIES CXX_STANDARD 14
)

ic4_copy_runtime_to_target(imagebuffer-opencv-queue)

ament_package()
