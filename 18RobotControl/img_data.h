#pragma once
#include <opencv2/opencv.hpp>
#include <iostream>
#include <vector>
using namespace cv;
using namespace std;
//#include "img_lines.h"//不能引用，会发生循环引用！！！

struct LineEquation {
    double a;
    double b;
    bool is_vertical = false;
    double x0;
};

class ImgData { 
public:
    ImgData();
    ~ImgData();
public:
    // img_process.h的成员变量
    cv::Mat inputcolor, gray, binary, equalized, bilFilt_img, input2, skeleton, global_skeleton, input_roicolor;
    vector<Rect> roi_region;
    // ROI 是否已锁定：第一次同时检出两个交点后按两点位置建好条带就置 true，之后不再重算
    bool roi_locked = false;
    // 最终与每个交点相关的两条直线，存 fitLine 形式 (vx, vy, x0, y0)：
    // 顺序固定 0 = 近垂直线、1 = 斜线；精修成功时存拟合结果，否则存 Hough 结果；
    // 方向为零表示该线本帧没检测到，绘制时跳过
    std::vector<cv::Vec4f> final_lines1, final_lines2;
    // 交点精修框：roiProcess 里每个交点用来做 RANSAC 重拟合的两块搜索区域（图像坐标）
    //   up_* = 交点上方的近垂直线区域，lo_* = 交点下方的斜线区域
    // 只供 DrawVideoOverlay 叠加显示，不参与计算；valid == false 表示该点本帧没建框
    // （没有精修中心，或本帧走的不是 roiProcess 流程，比如首帧）
    struct RefineBox {
        int up_x0 = 0, up_x1 = 0, up_y0 = 0, up_y1 = 0;
        int lo_x0 = 0, lo_x1 = 0, lo_y0 = 0, lo_y1 = 0;
        bool valid = false;
    };
    RefineBox refine_box[2];   // 下标 0 = 第一交点 P1，1 = 第二交点 P2

    // img_lines.h的成员变量
    std::vector<cv::Point2d> intersectionPoints, intersectionPoints1, intersectionPoints2, current_interPoint, previous_interPoint;
    Vec4i inclined_line, vertical_line;
    LineEquation lineEquation_vertical, lineEquation_incline;
    // 第二组直线：86 度和 -75 度，用于计算第二个交点
    Vec4i inclined_line2, vertical_line2;
    LineEquation lineEquation_vertical2, lineEquation_incline2;
    cv::Point2d intersection2;
    // 两个交点各自在上一帧的有效值，用于单点异常回退（clear() 不会重置）
    cv::Point2d lastIntersection, lastIntersection2;
    Vec4f upper_line, lower_line;
    cv::Point2d intersection;
    // 本帧 Hough 求出的两个交点备份（findHoughIntersections 每次都刷新）：
    // roiProcess 里精修结果覆盖 intersection / intersection2 之前先存一份，
    // 精修点相对上一帧跳变时拿它做第二次判断，还是跳变才退到全图 Hough
    cv::Point2d hough_intersection, hough_intersection2;
    // 本帧是否已经做过全图 Hough 重检（HoughRedetect 置位，clear() 每帧清零）：
    // 避免 roiProcess 退过全图之后 InterPointUpdate 又白跑一次整图预处理 + Hough
    bool hough_redetected = false;
    vector<Vec4i> long_lines;
    // img_roi.h的成员变量
    cv::Mat upper_mask, lower_mask;
    cv::Mat upper_roi, lower_roi;
    double angle1, angle2;

    // 清除data的部分数据
    void clear();
};
