#pragma once
#include <opencv2/opencv.hpp>
#include <iostream>
#include "img_data.h"
#include "img_debug.h"
#include "img_thinning.h"

using namespace cv;
using namespace std;

class ImgProcess
{
public:
    ImgProcess() = default;
    ~ImgProcess() = default;
    
	// 双边滤波
	void Img_bilateralFilter(cv::Mat src, cv::Mat& dst,int count);

	// 自适应阈值处理
	void Img_adaptiveThreshold(cv::Mat& src, cv::Mat& dst);

	// 双区域（左右分侧）Otsu 阈值：
	//   p1/p2 为首帧检测到的两个交点，取连线中点作 P1P2 的垂线，把 ROI 分成左右两侧，
	//   两侧各自统计直方图求 Otsu 阈值，再按像素所在侧分别二值化；ROI 外保持黑色。
	//   p1/p2 无效或两点重合时退化为整个 ROI 的全局 Otsu。
	//   roi 默认空 Rect = 整幅图；offset 为阈值偏移（等价于 adaptiveThreshold 的 C，越大前景越少）
	void Img_localOtsu(cv::Mat& src, cv::Mat& dst,
	                   const cv::Point2d& p1, const cv::Point2d& p2,
	                   double offset = 0.0, const cv::Rect& roi = cv::Rect());

    // 面积阈值处理
    void Img_areaThreshold(cv::Mat& src, cv::Mat& src_both, int area_thresh);

    // 开运算
    void Img_open(cv::Mat& src, cv::Mat& src_both, int count, int size);

    // 闭运算
    void Img_close(cv::Mat& src, cv::Mat& src_both, int count, int size);

	void Img_ellipse(cv::Mat& src, cv::Mat& src_both, int count, int size);
	void Img_dilate(cv::Mat& src, cv::Mat& src_both, int count, int size);

	// 巴特沃斯高通滤波：输入灰度图，频域高通后写回同一个 Mat（原地处理）
	// H(u,v) = 1 / (1 + (D0/D(u,v))^(2n))，D 为到频域中心的距离
	// 用 static 是为了支持 ImgProcess::butterworthHighPassFilter(img, 30.0, 2) 这种不带对象的写法
	//   img    : 灰度图，结果原地写回
	//   d0     : 截止频率 D0
	//   n      : 阶数
	//   useAbs : true（默认）= 归一化前先取绝对值，去掉正负号，得到「黑底亮边」的单极性图；
	//            false = 保留正负号（高通去直流后天然有正有负），零值落在中灰附近，
	//            需要看原始带符号结果、或后面还要自己处理符号时用 false
	static void butterworthHighPassFilter(cv::Mat& img, double d0 = 30.0, double n = 2.0,
	                                      bool useAbs = true);

    // 预处理
    void preprocessImage(ImgData& data);
    void roipreprocessImage(ImgData& data);

    //将小尺寸图像复制到大尺寸图像中
    void copySmallImg(cv::Mat& src, cv::Mat& dst, int x, int y);
    void copySmallImg(cv::Mat& src, cv::Mat& dst, Size size, cv::Rect roi);
};
