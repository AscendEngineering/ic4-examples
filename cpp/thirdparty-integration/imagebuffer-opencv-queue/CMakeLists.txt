
cmake_minimum_required(VERSION 3.22)

project("imagebuffer-opencv-queue")

find_package( OpenCV REQUIRED )
find_package( ic4 REQUIRED )

add_executable( imagebuffer-opencv-queue
	"src/imagebuffer-opencv-queue.cpp"
)

target_include_directories( imagebuffer-opencv-queue
	PRIVATE "../../common"
)
target_link_libraries( imagebuffer-opencv-queue
	PRIVATE ic4::core
	PRIVATE opencv_core
	PRIVATE opencv_imgproc
	PRIVATE opencv_imgcodecs
	PRIVATE opencv_highgui
)
set_target_properties( imagebuffer-opencv-queue
	PROPERTIES CXX_STANDARD 14
)

ic4_copy_runtime_to_target(imagebuffer-opencv-queue)
