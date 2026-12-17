#pragma once

// 「图像显示」页（IDD_DIALOG1 / CPage3Dlg）与图像处理线程之间的实时视图接口。
// 实现在 Page1Dlg.cpp（结果槽就在那里），CPage3Dlg 只负责取图和贴图。
// 开关关着时工作线程连图都不拼，等于零开销。

#include <opencv2/opencv.hpp>

void LiveProc_SetOn(bool on);	// 开/关：只有开着时工作线程才拼图
bool LiveProc_IsOn();

// 取最新实时视图；没有新图返回 false（调用方保持上一张）。
// roi 为本帧处理区域（拉到 ROI 条带时就是条带，整幅处理时为空）
bool LiveProc_TakeView(cv::Mat& view, cv::Rect& roi, int& roiW, int& roiH, int& lines);

// 取本帧量出的 87° 线段（全帧像素坐标的两个端点：P2 交点 -> 沿 87° 往上数到的顶端，
// 和 TakeView 拿到的视图同一坐标系）；与「开始焊接」停判用的是同一段。
// 返回 false = 本帧没有量到 87° 线段。
bool LiveProc_Get87Line(cv::Point2d& a, cv::Point2d& b);
