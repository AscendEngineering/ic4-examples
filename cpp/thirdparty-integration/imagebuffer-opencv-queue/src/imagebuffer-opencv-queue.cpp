#include <opencv2/opencv.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/header.hpp>
#include <camera_info_manager/camera_info_manager.hpp>

#include <atomic>
#include <chrono>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <ic4/ic4.h>
#include <ic4-interop/interop-OpenCV.h>

// The pixel format the sink receives from the device.
// If this differs from the device's native pixel format, the image data is
// transformed automatically.
// ic4interop::OpenCV::wrap() supports Mono8, Mono16, BGR8, BGRa8, YCbCr422_8
// and the various Bayer formats.
//
// The actual sink pixel format is looked up from the `image_encoding`
// parameter at node construction time; see pixel_format_from_encoding().
static const ic4::PixelFormat DEFAULT_SINK_PIXEL_FORMAT = ic4::PixelFormat::Mono8;

// Publish interval, ~30 Hz.
static const std::chrono::milliseconds PUBLISH_INTERVAL{ 33 };

// This class receives the callbacks of the queue sink.
//
// In contrast to a SnapSink, whose snap()/snapSingle() calls block the calling
// thread and drop frames, a QueueSink continuously fills a ring of buffers
// while the stream is running. The listener's framesQueued() callback is
// invoked on a dedicated sink thread whenever filled buffers are waiting in
// the sink's output queue, so frames are pulled as soon as they arrive.
//
// framesQueued() runs on the sink's internal thread, while the ROS executor
// timer runs on the executor thread, so the shared out_buffer is guarded by
// a mutex in both directions.
class OpenCVQueueSinkListener : public ic4::QueueSinkListener
{
public:
	//explicit OpenCVQueueSinkListener(std::string encoding)
	//	: _encoding(std::move(encoding))
	//{
	//}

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

	void sinkDisconnected(ic4::QueueSink& sink) override
	{
		(void)sink;
		std::cout << "Sink disconnected" << std::endl;
	}

	void framesQueued(ic4::QueueSink& sink) override
	{
		// Pop every buffer that is currently waiting in the output queue and
		// store a copy of the latest frame. If a lengthy operation were
		// performed here, the loop would have to check sink.isCancelRequested()
		// regularly, because streamStop() blocks until all framesQueued()
		// callbacks have returned.
		while (auto buffer = sink.popOutputBuffer())
		{
			if (!ic4interop::OpenCV::canWrap(*buffer))
				continue;

			// Create a cv::Mat pointing into the buffer -- no copy involved.
			auto mat = ic4interop::OpenCV::wrap(*buffer);

			{
				std::lock_guard<std::mutex> lock(_mutex);
				mat.copyTo(out_buffer);
			}

			// Releasing 'buffer' by leaving its scope returns it to the
			// sink's free queue for reuse.
		}
	}

	// Latest frame as a private copy. Empty Mat until the first frame arrives.
	// This is a snapshot, so the sink can keep filling buffers while the ROS
	// side converts and publishes it.
	cv::Mat get_latest_frame()
	{
		std::lock_guard<std::mutex> lock(_mutex);
		return out_buffer.clone();
	}

	const std::string& encoding() const
	{
		return _encoding;
	}

private:
	std::mutex _mutex;
	cv::Mat out_buffer;
	std::string _encoding;
};

class Ic4ImageNode : public rclcpp::Node
{
public:
	Ic4ImageNode()
		: Node("ic4_image_node")
	{
		_image_topic = this->declare_parameter("image_topic", "/image_raw");
		_serial_num = this->declare_parameter("device_serial", "12620325");
		_image_encoding = this->declare_parameter("image_encoding", "mono8");
		_image_width = this->declare_parameter("image_width", 2048);
		_image_height = this->declare_parameter("image_height", 1536);
		_exposure_auto = this->declare_parameter("exposure_auto", "On");
		_gain_auto = this->declare_parameter("gain_auto", "Continuous");
		_frame_id = this->declare_parameter("frame_id", "camera");
		_calibration_file = this->declare_parameter("calibration_file", "");

		_pub_img = create_publisher<sensor_msgs::msg::Image>(_image_topic, 10);

		// Load the calibration for this camera and create the camera_info
		// publisher. The manager requires the camera_name in the YAML file
		// to match the name given here.
		if (_calibration_file.empty())
		{
			RCLCPP_ERROR(this->get_logger(),
				"No camera calibration: set the 'calibration_file' parameter, camera_info not published");
		}
		else
		{
			std::string cinfo_name = (std::string)"imx900" + (std::string)"/" + _image_encoding;
			camera_info_manager::CameraInfoManager cinfo(this, cinfo_name, _calibration_file);
			if (cinfo.loadCameraInfo(_calibration_file))
			{
				_info = cinfo.getCameraInfo();
				_calibration_loaded = true;
			}
			else
			{
				RCLCPP_ERROR(this->get_logger(), "Failed to load camera calibration from '%s'",
					_calibration_file.c_str());
			}
		}

		_pub_cam_info =
			create_publisher<sensor_msgs::msg::CameraInfo>(_image_topic + "/camera_info", 1);

		_listener = std::make_shared<OpenCVQueueSinkListener>();

		if (!device_setup())
		{
			throw std::runtime_error("Device setup failed: no matching device found or device could not be opened");
		}

		if (!imagebuffer_opencv_stream())
		{
			throw std::runtime_error("Stream setup failed");
		}

		_timer = this->create_wall_timer(PUBLISH_INTERVAL, std::bind(&Ic4ImageNode::publish_img, this));
	}

	~Ic4ImageNode() override
	{
		// Stop the stream; this triggers sinkDisconnected() on the listener.
		if (_streaming)
		{
			_grabber.streamStop();
		}
	}

private:
	bool device_setup();
	bool imagebuffer_opencv_stream();
	void publish_img();

	static ic4::PixelFormat pixel_format_from_encoding(const std::string& encoding)
	{
		if (encoding == "mono8")
			return ic4::PixelFormat::Mono8;
		if (encoding == "mono16")
			return ic4::PixelFormat::Mono16;
		if (encoding == "bgr8")
			return ic4::PixelFormat::BGR8;
		if (encoding == "bgra8")
			return ic4::PixelFormat::BGRa8;
		return DEFAULT_SINK_PIXEL_FORMAT;
	}

	int _image_width{ 2048 };
	int _image_height{ 1536 };
	std::string _exposure_auto;
	std::string _serial_num;
	std::string _image_encoding;
	std::string _image_topic;
	std::string _gain_auto;
	std::string _frame_id;
	std::string _calibration_file;

	// Image and camera info publishers.
	rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr _pub_img;
	rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr _pub_cam_info;

	// The grabber, the sink and the listener must outlive the stream.
	std::shared_ptr<OpenCVQueueSinkListener> _listener;
	ic4::Grabber _grabber;
	std::shared_ptr<ic4::QueueSink> _sink;
	std::atomic<bool> _streaming{ false };

	// Camera info: loaded once at startup, re-stamped at publish time.
	sensor_msgs::msg::CameraInfo _info;
	bool _calibration_loaded{ false };

	rclcpp::TimerBase::SharedPtr _timer;
};

bool Ic4ImageNode::device_setup()
{
	auto devices = ic4::DeviceEnum::enumDevices();

	if (devices.size() == 0)
	{
		RCLCPP_ERROR(this->get_logger(), "No devices found");
		return false;
	}

	std::string matched_serial;
	for (auto it = devices.begin(); it != devices.end(); ++it)
	{
		auto model_name = it->modelName();
		auto serial = it->serial();
		auto itf = it->getInterface();
		auto transport_layer_name = itf.transportLayerName();

		RCLCPP_INFO(this->get_logger(), "Found device: %s (serial: %s, transport layer: %s)",
			model_name.c_str(), serial.c_str(), transport_layer_name.c_str());

		// devices[i].serial() returns std::string; compare equality directly.
		if (serial == _serial_num)
		{
			matched_serial = serial;
		}
	}

	if (matched_serial.empty())
	{
		RCLCPP_ERROR(this->get_logger(), "No device matching requested serial number '%s'", _serial_num.c_str());
		return false;
	}

	if (!_grabber.deviceOpen(matched_serial))
	{
		RCLCPP_ERROR(this->get_logger(), "Failed to open device with serial '%s'", matched_serial.c_str());
		return false;
	}

	// Set the desired resolution
	if (!_grabber.devicePropertyMap().setValue(ic4::PropId::Width, _image_width) ||
		!_grabber.devicePropertyMap().setValue(ic4::PropId::Height, _image_height))
	{
		RCLCPP_WARN(this->get_logger(),
			"Width/Height setting rejected: device stays at %dx%d (requested %dx%d). "
			"Calibration must match the actual streamed resolution.",
			_grabber.devicePropertyMap().getValueInt64(ic4::PropId::Width),
			_grabber.devicePropertyMap().getValueInt64(ic4::PropId::Height),
			_image_width, _image_height);
	}

	// Set the origin of the ROI to the top-left corner of the sensor.
	_grabber.devicePropertyMap().setValue(ic4::PropId::OffsetAutoCenter, "Off");
	_grabber.devicePropertyMap().setValue(ic4::PropId::OffsetX, 0);
	_grabber.devicePropertyMap().setValue(ic4::PropId::OffsetY, 0);

	_grabber.devicePropertyMap().setValue(ic4::PropId::ExposureAuto, _exposure_auto.c_str());

	_grabber.devicePropertyMap().setValue(ic4::PropId::GainAuto, _gain_auto.c_str());

	return true;
}

bool Ic4ImageNode::imagebuffer_opencv_stream()
{
	// Create a queue sink that delivers the image data in the pixel format
	// matching the configured image encoding.
	_sink = ic4::QueueSink::create(_listener, pixel_format_from_encoding(_image_encoding));
	if (_sink == nullptr)
	{
		RCLCPP_ERROR(this->get_logger(), "Failed to create queue sink");
		return false;
	}

	// This triggers sinkConnected() on the listener.
	if (!_grabber.streamSetup(_sink))
	{
		RCLCPP_ERROR(this->get_logger(), "Failed to setup stream");
		return false;
	}

	_streaming = true;

	// No polling loop here: the sink fills its output queue on its own thread,
	// and the ROS timer publishes from the queue's latest frame.
	RCLCPP_INFO(this->get_logger(), "Stream running, publishing to '%s' at ~%d Hz", _image_topic.c_str(),
		(int)(1000 / PUBLISH_INTERVAL.count()));

	return true;
}

void Ic4ImageNode::publish_img()
{
	// The listener hands out a private snapshot of the latest frame; empty
	// until the first frame has been queued by the sink.
	cv::Mat frame = _listener->get_latest_frame();
	if (frame.empty())
	{
		return;
	}

	std_msgs::msg::Header header;
	header.stamp = this->get_clock()->now();
	header.frame_id = _frame_id;

	cv_bridge::CvImage cv_image(header, _image_encoding, frame);
	_pub_img->publish(*cv_image.toImageMsg());

	if (_calibration_loaded)
	{
		// Same stamp as the image: TimeSynchronizer-style consumers (e.g. the
		// apriltag node) match images and camera_info on exact timestamps.
		_info.header = header;
		_pub_cam_info->publish(_info);
	}
}

int main(int argc, char** argv)
{
	ic4::initLibrary();
	rclcpp::init(argc, argv);

	{
		try
		{
			auto ic4_image = std::make_shared<Ic4ImageNode>();

			rclcpp::executors::SingleThreadedExecutor exec;
			exec.add_node(ic4_image);
			exec.spin();

			// Destroy the node (which stops the stream) while the ic4 library
			// is still initialized.
			exec.remove_node(ic4_image);
			ic4_image.reset();
		}
		catch (const std::exception& e)
		{
			RCLCPP_ERROR(rclcpp::get_logger("ic4_image_node"), "Failed to start image stream: %s", e.what());
			rclcpp::shutdown();
			ic4::exitLibrary();
			return 1;
		}
	}

	rclcpp::shutdown();
	ic4::exitLibrary();
	return 0;
}
