#include "img_data.h"
#include <algorithm>
#include <cmath>

ImgData::ImgData() {};
ImgData::~ImgData() {};

void ImgData::clear(){
	// ROI 只建立一次：第一次同时检出两个交点之后的那一帧，按原方法（两个交点 x 各 ±100、
	// 纵向全高）取条带并锁定；锁定后每帧沿用，不再重算。未锁定时 ROI 关闭，整图正常处理。
	if (!inputcolor.empty()) {
		if (roi_locked) {
			// 已锁定：roi_region 保持不变，继续沿用上一帧的条带
		}
		else if (current_interPoint.size() >= 2) {
			double left = current_interPoint.front().x - 140.0;
			double right = current_interPoint.front().x + 140.0;
			for (size_t i = 1; i < current_interPoint.size(); ++i) {
				left = std::min(left, current_interPoint[i].x - 140.0);
				right = std::max(right, current_interPoint[i].x + 140.0);
			}

			int roi_left = std::max(0, (int)std::floor(left));
			int roi_right = std::min(inputcolor.cols, (int)std::ceil(right));
			if (roi_right <= roi_left) roi_right = std::min(inputcolor.cols, roi_left + 1);
			int roi_width = roi_right - roi_left;
			if (roi_width < 1) roi_width = 1;

			roi_region.clear();
			roi_region.push_back(cv::Rect(roi_left, 0, roi_width, inputcolor.rows));
			roi_locked = true;   // 就此固定，后面不再跟着交点移动
			cout << "ROI 已锁定: x范围 [" << roi_left << ", " << roi_left + roi_width
				<< "]  y范围 [0, " << inputcolor.rows << "]" << endl;
		}
		else {
			// 还没同时检出两个交点：ROI 关闭（空），roiProcess 里按整图正常处理
			roi_region.clear();
		}
	}
	/*roi_region.clear();*/

    inputcolor = cv::Mat();
    
    binary = cv::Mat();
    bilFilt_img = cv::Mat();
    input2 = cv::Mat();
    skeleton = cv::Mat();
    global_skeleton = cv::Mat();
    input_roicolor = cv::Mat();
    inclined_line = cv::Vec4i();
    vertical_line = cv::Vec4i();
    lineEquation_vertical = LineEquation();
    lineEquation_incline = LineEquation();
    inclined_line2 = cv::Vec4i();
    vertical_line2 = cv::Vec4i();
    lineEquation_vertical2 = LineEquation();
    lineEquation_incline2 = LineEquation();
    intersection2 = cv::Point2d();
    upper_line = cv::Vec4f();
    lower_line = cv::Vec4f();
    intersection = cv::Point2d();
    hough_intersection = cv::Point2d();
    hough_intersection2 = cv::Point2d();
    hough_redetected = false;
    long_lines.clear();
    upper_mask = cv::Mat();
    lower_mask = cv::Mat();
    upper_roi = cv::Mat();
    lower_roi = cv::Mat();
    final_lines1.clear();
    final_lines2.clear();
    // 精修框每帧重建：本帧没走 roiProcess 或建框失败时 valid 保持 false，
    // 避免上一帧的框残留，导致叠加显示与本帧结果对不上
    refine_box[0] = RefineBox();
    refine_box[1] = RefineBox();
}
