#include "camera.h"
//#include <string.h>

Camera::Camera()	// 构造函数
{
	// 摄像头由 Page1Dlg 的采集线程独占打开，这里不再 open(0)，否则两路 VideoCapture 会争抢同一台设备
	frame_width = 640;
	frame_height = 480;
	fps = 30.0;
	fourcc = VideoWriter::fourcc('M', 'J', 'P', 'G');	// 视频格式为.avi
}

void Camera::OpenFile(double start, double end) 
{
	// 创建视频写入对象
	char buffer[30];
	sprintf_s(buffer, "%.2f", start);
	string name1 = buffer;
	start_string = buffer;
	sprintf_s(buffer, "%.2f", end);
	string name2 = buffer;
	oldname = name1 + "_" + name2 + ".avi";
	CamRecorder.open(oldname, fourcc, fps, Size(frame_width, frame_height));
	CamRecorder.set(VIDEOWRITER_PROP_QUALITY, 100);
}

void Camera::SaveFrame()
{
	// 摄像头由 Page1Dlg 的采集线程独占，Camera 不再自行取帧；请改用 SaveFrame(frame) 传入共享帧
}

void Camera::SaveFrame(const cv::Mat& frame)
{
	if (frame.empty() || !CamRecorder.isOpened())
		return;
	if (frame.cols != frame_width || frame.rows != frame_height)
	{
		// 实际帧尺寸与打开 writer 时不一致，按实际尺寸重开，避免写入失败
		frame_width = frame.cols;
		frame_height = frame.rows;
		CamRecorder.release();
		CamRecorder.open(oldname, fourcc, fps, Size(frame_width, frame_height));
		CamRecorder.set(VIDEOWRITER_PROP_QUALITY, 100);
	}
	CamRecorder.write(frame);
}

void Camera::CloseFile()
{
	CamRecorder.release();
}

void Camera::NewName(double end)
{
	char buffer[30];
	sprintf_s(buffer, "%.2f", end);
	string name = buffer;
	string filename = start_string + "_" + name + ".avi";
	std::rename(oldname.c_str(), filename.c_str());
}
