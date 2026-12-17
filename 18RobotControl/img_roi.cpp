#include "img_roi.h"

bool img_roi::createRoiMasks(cv::Mat& inputImg, cv::Mat& gobal_skeleton,
                      int y_upper_start, int y_upper_end,
                      int y_lower_start, int y_lower_end,
                      int x_upper_start, int x_upper_end,
                      int x_lower_start, int x_lower_end,
                      cv::Mat& upper_mask, cv::Mat& lower_mask,
                      cv::Mat& upper_roi, cv::Mat& lower_roi)
{
    // 边界有效性检查
    if (y_upper_start > y_upper_end || y_lower_start > y_lower_end ||
        x_upper_start >= x_upper_end || x_lower_start >= x_lower_end) {
        std::cout << "边界范围无效" << std::endl;
        return false;
    }

    y_upper_start = std::max(0, min(y_upper_start, inputImg.rows - 1));
    y_upper_end = std::max(0, min(inputImg.rows - 1, y_upper_end));
    if(y_upper_start >= y_upper_end){
        cerr << "上半部分 y 范围无效: start >= end (" << y_upper_start << " >= " << y_upper_end << ")" << endl;
        return false;
    }
    y_lower_start = std::max(0, min(y_lower_start, inputImg.rows - 1));
    y_lower_end = std::max(0, min(inputImg.rows - 1, y_lower_end));
    if(y_lower_start >= y_lower_end){
        cerr << "下半部分 y 范围无效: start >= end (" << y_lower_start << " >= " << y_lower_end << ")" << endl;
        return false;
    }
    x_upper_start = std::max(0, min(x_upper_start, inputImg.cols - 1));
    x_upper_end = std::max(0, min(inputImg.cols - 1, x_upper_end));
    if(x_upper_start >= x_upper_end){
        cerr << "上半部分 x 范围无效: start >= end (" << x_upper_start << " >= " << x_upper_end << ")" << endl;
        return false;
    }
    x_lower_start = std::max(0, min(x_lower_start, inputImg.cols - 1));
    x_lower_end = std::max(0, min(inputImg.cols - 1, x_lower_end));
    if(x_lower_start >= x_lower_end){
        cerr << "下半部分 x 范围无效: start >= end (" << x_lower_start << " >= " << x_lower_end << ")" << endl;
        return false;
    }
    //输出调整后的边界值
   /* cout << "调整后的边界值: \n"
        << "上部分区域: y范围 [" << y_upper_start << ", " << y_upper_end << "]\n"
        << "下部分区域: y范围 [" << y_lower_start << ", " << y_lower_end << "]\n"
        << "上部分区域: x范围: [" << x_upper_start << ", " << x_upper_end << "]\n"
        << "下部分区域: x范围: [" << x_lower_start << ", " << x_lower_end << "]\n" << endl;*/


    // 初始化掩码矩阵
    upper_mask = cv::Mat::zeros(inputImg.size(), CV_8UC1);
    lower_mask = cv::Mat::zeros(inputImg.size(), CV_8UC1);

    //// 像素级掩码生成
    //for (int y = 0; y < inputImg.rows; ++y) {
    //    for (int x = 0; x < inputImg.cols; ++x) {
    //        // 上半区域掩码
    //        if (x >= x_upper_start && x <= x_upper_end &&
    //            y >= y_upper_start && y <= y_upper_end) {
    //            upper_mask.at<uchar>(y, x) = 255;
    //        }
    //        // 下半区域掩码
    //        if (x >= x_lower_start && x <= x_lower_end &&
    //            y >= y_lower_start && y <= y_lower_end) {
    //            lower_mask.at<uchar>(y, x) = 255;
    //        }
    //    }
    //}

    // 使用矩形填充，比逐像素快得多
    cv::rectangle(upper_mask,
        cv::Point(x_upper_start, y_upper_start),
        cv::Point(x_upper_end, y_upper_end),
        cv::Scalar(255), cv::FILLED);

    cv::rectangle(lower_mask,
        cv::Point(x_lower_start, y_lower_start),
        cv::Point(x_lower_end, y_lower_end),
        cv::Scalar(255), cv::FILLED);

    // 尺寸必须一致：掩膜是按 inputImg 建的，骨架图若尺寸不同，坐标就对不上
    if (gobal_skeleton.size() != inputImg.size()) {
        cerr << "掩膜尺寸与骨架图尺寸不一致, 放弃本次 ROI" << endl;
        return false;
    }

    // 应用掩码到骨架图,low_mask复制到roi
    // 注意：copyTo(dst, mask) **只写掩膜内的像素，掩膜外保持 dst 原有内容**，它不会清零！
    // 而 ImgData::clear() 每帧都释放 upper_roi/lower_roi，这两个 Mat 每次都是新分配的：
    //   第 1 个交点时分配到的内存里可能是上一帧的残留（内存池回收），
    //   第 2 个交点时复用同一个 Mat，里面还留着第 1 个交点的框内像素。
    // 结果 RANSAC_fitLine 扫全图取非零点，会把别的框里的骨架点一起拟合，
    // 表现为两条线近乎平行、方向和焊缝完全不符（交点算到图外 → 拟合失败）。
    // 所以这里必须先用整幅黑图打底，再按掩膜复制。
    upper_roi = cv::Mat::zeros(gobal_skeleton.size(), gobal_skeleton.type());
    lower_roi = cv::Mat::zeros(gobal_skeleton.size(), gobal_skeleton.type());
    gobal_skeleton.copyTo(upper_roi, upper_mask);
    gobal_skeleton.copyTo(lower_roi, lower_mask);
    //cv::imshow("Upper Region", upper_roi);
    //cv::imshow("Lower Region", lower_roi);

    return true;
}