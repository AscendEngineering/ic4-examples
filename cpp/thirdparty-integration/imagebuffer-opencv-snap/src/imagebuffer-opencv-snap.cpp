
#include <opencv2/opencv.hpp>
//#include <rclcpp/rclcpp.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
//#include <cv_bridge/cv_bridge.h>
//#include <sensor_msgs/image_encodings.hpp>
//#include <sensor_msgs/image_transport.hpp>
//#include <camera_info_manager/camera_info_manager.hpp>
//#include <chrono>
#include <functional>
#include <string>
#include <ic4/ic4.h>
#include <ic4-interop/interop-OpenCV.h>

#include <console-helper.h>

#include <iostream>

void imagebuffer_opencv_stream()
{
	// Let the user select a device
	auto devices = ic4::DeviceEnum::enumDevices();
	auto it = ic4_examples::console::select_from_list(devices);
	if( it == devices.end() )
		return;

	// Create a new Grabber and open the user-selected device
	ic4::Grabber grabber;
	grabber.deviceOpen(*it);
	
	// Set resolution to 1920x1080
	grabber.devicePropertyMap().setValue(ic4::PropId::Width, 1920);
	grabber.devicePropertyMap().setValue(ic4::PropId::Height, 1080);

	// Set the origin of the ROI to the top-left corner of the sensor
	grabber.devicePropertyMap().setValue(ic4::PropId::OffsetAutoCenter, "Off");
	grabber.devicePropertyMap().setValue(ic4::PropId::OffsetX, 0);
	grabber.devicePropertyMap().setValue(ic4::PropId::OffsetY, 0);
	
	// Configure the exposure time to 5ms (5000�s)
	grabber.devicePropertyMap().setValue(ic4::PropId::ExposureAuto, "On");
	//grabber.devicePropertyMap().setValue(ic4::PropId::ExposureTime, 5000.0);
	 
	// Enable GainAuto
	grabber.devicePropertyMap().setValue(ic4::PropId::GainAuto, "Continuous");
	
	// Create an OpenCV display window
	cv::namedWindow("display");

	// Create a sink that converts the data to something that OpenCV can work with (e.g. BGR8)
	auto sink = ic4::SnapSink::create(ic4::PixelFormat::Mono8);
	//auto qsink = ic4::QueueSink::create(ic4::PixelFormat::Mono8);
	grabber.streamSetup(sink);
	do
	{
		// Snap image from running data stream
		auto buffer = sink->snapSingle(std::chrono::milliseconds(500));
		bool canwrap = ic4interop::OpenCV::canWrap(*buffer);
		if (canwrap) {
			// Create a cv::Mat pointing into the BGR8 buffer
			auto mat = ic4interop::OpenCV::wrap(*buffer);
			//cv::Mat mono_convert;
			//cv::cvtColor(mat, mono_convert, cv::COLOR_BGR2GRAY);
			//while(print_once > 0) { 
			//std::cout << "M = " << std::endl << " " << mat << std::endl << std::endl;
			//print_once--;	
			//}

			//video.write(mat);
			//cv::imshow("display", mono_convert);
			cv::imshow("display", mat);
			char c =(char)cv::waitKey(25);
			if(c==27)
				break;
		}



	} while (1);
	cv::destroyAllWindows();
	grabber.streamStop();
}

int main()
{
	ic4::initLibrary();

	imagebuffer_opencv_stream();

	ic4::exitLibrary();
}
