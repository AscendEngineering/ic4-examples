
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image_msg.hpp>

#include <atomic>
#include <chrono>
#include <functional>
#include <iostream>
#include <string>
#include <thread>

#include <ic4/ic4.h>
#include <ic4-interop/interop-OpenCV.h>

// The pixel format the sink receives from the device.
// If this differs from the device's native pixel format, the image data is
// transformed automatically.
// ic4interop::OpenCV::wrap() supports Mono8, Mono16, BGR8, BGRa8, YCbCr422_8
// and the various Bayer formats.
static const ic4::PixelFormat SINK_PIXEL_FORMAT = ic4::PixelFormat::Mono8;

static const char* DISPLAY_WINDOW_NAME = "display";

// This class receives the callbacks of the queue sink.
//
// In contrast to a SnapSink, whose snap()/snapSingle() calls block the calling
// thread and drop frames, a QueueSink continuously fills a ring of buffers
// while the stream is running. The listener's framesQueued() callback is
// invoked on a dedicated sink thread whenever filled buffers are waiting in
// the sink's output queue, so frames are pulled as soon as they arrive.
class OpenCVQueueSinkListener : public ic4::QueueSinkListener 
{
public:
	bool sinkConnected(ic4::QueueSink& sink, const ic4::ImageType& imageType, size_t min_buffers_required) override
	{
		std::cout << "Sink connected: ";
		std::cout << imageType.width() << "x" << imageType.height() << " ";
		std::cout << ic4::to_string(imageType.pixel_format()) << std::endl;

		// Allocate and queue the minimum number of buffers required by the
		// device, so the stream can start. The sink requeues each buffer to
		// its free queue automatically when it is released.
		if (!sink.allocAndQueueBuffers(min_buffers_required))
		{
			std::cerr << "Failed to allocate buffers" << std::endl;
			return false;
		}
		return true;
	}
	cv::Mat out_buffer;
	void sinkDisconnected(ic4::QueueSink& sink) override
	{
		(void)sink;
		std::cout << "Sink disconnected" << std::endl;
	}

	void framesQueued(ic4::QueueSink& sink) override
	{
		// Pop every buffer that is currently waiting in the output queue and
		// display it. If a lengthy operation were performed here, the loop
		// would have to check sink.isCancelRequested() regularly, because
		// streamStop() blocks until all framesQueued() callbacks have returned.
		while (auto buffer = sink.popOutputBuffer())
		{
			if (!ic4interop::OpenCV::canWrap(*buffer))
				continue;

			// Create a cv::Mat pointing into the buffer.
			auto mat = ic4interop::OpenCV::wrap(*buffer);
			mat.copyTo(out_buffer);

			// Releasing 'buffer' by leaving its scope returns it to the
			// sink's free queue for reuse.
		}
	}

class Ic4ImageNode : public rclcpp::Node 
{
	public:
		Ic4ImageNode(): Node("ic4_image_node") 
		{

			_image_topic = this->declare_parameter("image_topic", "/image_raw");
			_serial_num = this->declare_parameter("device_serial", "12620325");
			_image_encoding = this->declare_parameter("image_encoding", "mono8");
			_image_width = this->declare_parameter("image_width", 1920);
			_image_height = this->declare_parameter("image_height", 1080);
			_exposure_auto = this->declare_parameter("exposure_auto", "On");
			_gain_auto = this->declare_parameter("gain_auto", "Continuous");
			_pub_img = create_publisher<sensor_msgs::msg::ImageMsg>(_image_topic, 10);
		
			_listener = new OpenCVQueueSinkListener;
			imagebuffer_opencv_stream();
			_timer = this->create_wall_timer(33ms, std::bind(&Ic4ImageNode::publish_img, this));
		}

	private:
		void imagebuffer_opencv_stream();
		void publish_img();
		int _image_width{1920};
		int _image_height{1080};
		std::string _exposure_auto{false};
		std::string _serial_num;
		std::string _image_encoding;
		std::string _image_topic;
		std::string _gain_auto;
		rclcpp::Publisher<sensor_msgs::msg::ImageMsg>::SharedPtr _pub_img;
		rclcpp::TimerBase::SharedPtr _timer;
		std::shared_ptr<OpenCVQueueSinkListener> _listener;
};
void Ic4ImageNode::publish_img() {

	sensor_msgs::msg::image_msg ros_img;
	if (_listener->out_buffer != nullptr) {
		auto cv_img = listener->out_buffer;
		ros_img = cv_img.toImageMsg();
		ros_img.header.stamp = this->get_clock()->now();
		//TODO:
		ros_msg.header.frame_id = "camera";
		_pub_img->publish(ros_img);

	}

}
void Ic4ImageNode::device_setup() {
	// Let the user select a device
	bool device_matched = false;
	auto devices = ic4::DeviceEnum::enumDevices();
	ic4::Grabber grabber;
	
	for(size_t i = 0; i < devices.size(); ++i) {
		auto model_name           = devices[i].modelName();
		auto serial               = devices[i].serial();;
		auto itf                  = devices[i].getInterface();
		auto transport_layer_name = itf.transportLayerName();
		std::cout << "[" << i << "] ";
						std::cout << model_name << " (" << serial << ", " << transport_layer_name << ")";
						std::cout << std::endl;
		if(serial.compare(_serial_num)) {
			device_matched = true;
		} else if(i >= devices.size() && !device_matched) {
			RCLCPP_ERROR(this->get_logger(), "No devices matching requested serial number");
			return;
		}
	}
	
	// Create a new Grabber and open the user-selected device
	grabber.deviceOpen(serial);
	// Set resolution to 1920x1080
	grabber.devicePropertyMap().setValue(ic4::PropId::Width, _image_width);
	grabber.devicePropertyMap().setValue(ic4::PropId::Height, _image_height);

	// Set the origin of the ROI to the top-left corner of the sensor
	grabber.devicePropertyMap().setValue(ic4::PropId::OffsetAutoCenter, "Off");
	grabber.devicePropertyMap().setValue(ic4::PropId::OffsetX, 0);
	grabber.devicePropertyMap().setValue(ic4::PropId::OffsetY, 0);

	// Configure the exposure time to 5ms (5000us)
	grabber.devicePropertyMap().setValue(ic4::PropId::ExposureAuto, _exposure_auto);
	//grabber.devicePropertyMap().setValue(ic4::PropId::ExposureTime, 5000.0);

	// Enable GainAuto
	grabber.devicePropertyMap().setValue(ic4::PropId::GainAuto, _gain_auto);


}
void Ic4ImageNode::imagebuffer_opencv_stream()
{

	// Create a queue sink that delivers the image data in SINK_PIXEL_FORMAT
	auto sink = ic4::QueueSink::create(*_listener, SINK_PIXEL_FORMAT);
	if (!sink)
	{
		std::cerr << "Failed to create queue sink" << std::endl;
		return;
	}

	if (!grabber.streamSetup(sink))
	{
		std::cerr << "Failed to setup stream" << std::endl;
		return;
	}

	std::cout << "Stream running. Press ESC in the display window to stop." << std::endl;

	// The main thread just waits until the user quits from the sink callback.
	while (1)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}

	// Stop the stream; this triggers sinkDisconnected() on the listener.
	grabber.streamStop();

}

int main(int argc, char**argv)
{
	ic4::initLibrary();
	rclcpp::init(argc, argv);
	rclcpp::executors::SingleThreadedExecutor exec;
	
	// imagebuffer_opencv_stream();
	auto ic4_image = std::make_shared<Ic4ImageNode()>();
	exec.add_node(ic4_image);
	exec.spin();
	
	rclcpp::shutdown();
	ic4::exitLibrary();
}
