
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>

#include <atomic>
#include <chrono>
#include <functional>
#include <iostream>
#include <string>
#include <thread>

#include <ic4/ic4.h>
#include <ic4-interop/interop-OpenCV.h>

#include <console-helper.h>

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

			// Create a cv::Mat pointing into the buffer -- no copy involved.
			auto mat = ic4interop::OpenCV::wrap(*buffer);

			cv::imshow(DISPLAY_WINDOW_NAME, mat);
			char c = static_cast<char>(cv::waitKey(1));
			if (c == 27) // ESC
			{
				quit_requested_ = true;
			}

			// Releasing 'buffer' by leaving its scope returns it to the
			// sink's free queue for reuse.
		}
	}

	bool quitRequested() const { return quit_requested_; }

private:
	std::atomic<bool> quit_requested_{ false };
};

void imagebuffer_opencv_stream()
{
	bool device_found = false;
	std::string _serial_num = "12620325";
	//std::string _serial_num = "31620558";
	auto devices = ic4::DeviceEnum::enumDevices();
	ic4::Grabber grabber;
	// auto it = ic4_examples::console::select_from_list(devices);
	// if (it == devices.end())
	// 	return;
	for(size_t i = 0; i < devices.size(); ++i) {
		auto model_name           = devices[i].modelName();
		auto serial               = devices[i].serial();;
		auto itf                  = devices[i].getInterface();
		auto transport_layer_name = itf.transportLayerName();
		std::cout << "[" << i << "] ";
						std::cout << model_name << " (" << serial << ", " << transport_layer_name << ")";
						std::cout << std::endl;
		if(serial.compare(_serial_num)) {
			// Create a new Grabber and open the user-selected device
			grabber.deviceOpen(serial);
			device_found = true;

		}
	}
	// Let the user select a device
	//auto devices = ic4::DeviceEnum::enumDevices();
	//auto it = ic4_examples::console::select_from_list(devices);
	//if (it == devices.end())
	//	return;

	// Create a new Grabber and open the user-selected device
	//ic4::Grabber grabber;
	//grabber.deviceOpen(*it);
	if(device_found) {
		// Set resolution to 1920x1080
		grabber.devicePropertyMap().setValue(ic4::PropId::Width, 1920);
		grabber.devicePropertyMap().setValue(ic4::PropId::Height, 1080);

		// Set the origin of the ROI to the top-left corner of the sensor
		grabber.devicePropertyMap().setValue(ic4::PropId::OffsetAutoCenter, "Off");
		grabber.devicePropertyMap().setValue(ic4::PropId::OffsetX, 0);
		grabber.devicePropertyMap().setValue(ic4::PropId::OffsetY, 0);

		// Configure the exposure time to 5ms (5000us)
		grabber.devicePropertyMap().setValue(ic4::PropId::ExposureAuto, "On");
		//grabber.devicePropertyMap().setValue(ic4::PropId::ExposureTime, 5000.0);

		// Enable GainAuto
		grabber.devicePropertyMap().setValue(ic4::PropId::GainAuto, "Continuous");

		// The display window is created, used and destroyed on the sink's
		// callback thread, since OpenCV GUI functions are not thread-safe.
		// The window therefore must not be touched from the main thread here.
		cv::namedWindow(DISPLAY_WINDOW_NAME);

		OpenCVQueueSinkListener listener;

		// Create a queue sink that delivers the image data in SINK_PIXEL_FORMAT
		auto sink = ic4::QueueSink::create(listener, SINK_PIXEL_FORMAT);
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
		// Note: do not call cv::waitKey() here -- it belongs to the callback thread.
		while (!listener.quitRequested())
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}

		// Stop the stream; this triggers sinkDisconnected() on the listener.
		grabber.streamStop();

		cv::destroyAllWindows();
		
	}

}

int main()
{
	ic4::initLibrary();

	imagebuffer_opencv_stream();

	ic4::exitLibrary();
}
