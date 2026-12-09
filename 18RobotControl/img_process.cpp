#include "img_process.h"
#include <cmath>

// 图像处理测试开关的定义
thread_local bool g_showImageDebug = false;
using namespace cv;
using namespace std;

/**
 * @brief 
 * src_both表示和src为同一个参数，既是输入也是输出
 */
void ImgProcess::Img_bilateralFilter(cv::Mat src,  cv::Mat& dst, int count) {
    for (int i = 0; i < count; i++) {
        cv::bilateralFilter(src, dst,
            /* d= */ 5,            // 邻域直径（建议5-15）
            /* sigmaColor= */ 30,   // 颜色空间滤波sigma（建议30-100）100
            /* sigmaSpace= */ 30);  // 坐标空间滤波sigma（建议30-100）5
        src = dst.clone();
    }
   
}

void ImgProcess::Img_adaptiveThreshold(cv::Mat& src, cv::Mat& dst){
    int adaptive_size = min(51, max(9, (min(src.cols, src.rows) / 50) | 0x01));// 确保blockSize在3-51之间，且为奇数
    //cv::adaptiveThreshold(src, dst, 255, cv::ADAPTIVE_THRESH_MEAN_C, cv::THRESH_BINARY, adaptive_size, -1);//(9,-5)还行
	cv::adaptiveThreshold(src, dst, 255, ADAPTIVE_THRESH_MEAN_C, cv::THRESH_BINARY, adaptive_size, 0);//(9,-5)还行
   
}

// 在给定 256 级直方图上求 Otsu 阈值（类间方差最大）
//   hist: 直方图；vmin/vmax: 实际出现的最小/最大灰度；count: 像素总数
//   count<=0 或只有一个灰度级时直接返回该灰度，避免阈值退化成 0 把整片判成前景
static int otsuFromHist(const int* hist, int vmin, int vmax, int count)
{
	if (count <= 0) return 0;
	if (vmin >= vmax) return vmin;	// 单灰度区域：阈值取灰度本身，区内全判为背景

	const double total = static_cast<double>(count);
	double sumAll = 0.0;
	for (int i = vmin; i <= vmax; ++i) sumAll += static_cast<double>(i) * hist[i];

	double wB = 0.0, sumB = 0.0, maxVar = -1.0;
	int best = vmin;
	for (int t = vmin; t <= vmax; ++t) {
		wB += hist[t];
		if (wB < 1e-9) continue;
		const double wF = total - wB;
		if (wF < 1e-9) break;
		sumB += static_cast<double>(t) * hist[t];
		const double mB = sumB / wB;
		const double mF = (sumAll - sumB) / wF;
		const double var = wB * wF * (mB - mF) * (mB - mF);
		if (var > maxVar) {
			maxVar = var;
			best = t;
		}
	}
	return best;
}

// 统计 ROI 直方图后求 Otsu 阈值（整幅图或整块区域用）
// 入参先做范围/类型保护：越界的 ROI 裁掉，非 8UC1 直接返回 0，
// 避免 gray.ptr<uchar>() 在类型或行号不匹配时抛 cv::Exception
static int otsuThresholdRoi(const cv::Mat& gray, int x0, int y0, int w, int h)
{
	if (gray.empty() || gray.type() != CV_8UC1) return 0;
	if (x0 < 0) { w += x0; x0 = 0; }
	if (y0 < 0) { h += y0; y0 = 0; }
	w = std::min(w, gray.cols - x0);
	h = std::min(h, gray.rows - y0);
	if (w <= 0 || h <= 0) return 0;

	int hist[256] = { 0 };
	int vmin = 255, vmax = 0;
	for (int y = y0; y < y0 + h; ++y) {
		const uchar* p = gray.ptr<uchar>(y) + x0;
		for (int x = 0; x < w; ++x) {
			const int v = p[x];
			++hist[v];
			if (v < vmin) vmin = v;
			if (v > vmax) vmax = v;
		}
	}
	return otsuFromHist(hist, vmin, vmax, w * h);
}

/* 双区域（左右分侧）Otsu 阈值：
   1) 取首帧检测到的两个交点 p1、p2，求连线中点 M 与连线方向的单位向量 u；
   2) 过 M 作 P1P2 的垂线，这条垂线把 ROI 分成左右两侧（P1 侧 / P2 侧）；
   3) 两侧各统计一张 256 级直方图，各自求 Otsu 阈值，两侧亮度/对比度不同也能各自适配；
   4) 逐像素按所在侧用对应阈值二值化，ROI 之外保持黑色。
   交点无效或两点重合时，退化为整个 ROI 的全局 Otsu。
   注意：判左右用的是沿 u 的投影（垂线的法向正好就是 u），不是沿垂线方向的投影。 */
void ImgProcess::Img_localOtsu(cv::Mat& src, cv::Mat& dst,
                               const cv::Point2d& p1, const cv::Point2d& p2,
                               double offset, const cv::Rect& roiIn)
{
	if (src.empty()) { dst.release(); return; }

	// 1) 统一成单通道 8U：任何通道数/深度都收敛到 CV_8UC1，
	//    后面 gray.ptr<uchar>() 才不会因类型不符抛 cv::Exception
	cv::Mat gray;
	if (src.channels() == 1) {
		gray = src;
		if (gray.depth() != CV_8U) gray.convertTo(gray, CV_8U);
	}
	else if (src.channels() == 3 || src.channels() == 4) {
		cv::cvtColor(src, gray, src.channels() == 3 ? cv::COLOR_BGR2GRAY
		                                            : cv::COLOR_BGRA2GRAY);
		if (gray.depth() != CV_8U) gray.convertTo(gray, CV_8U);
	}
	else {
		cv::Mat ch0;
		cv::extractChannel(src, ch0, 0);	// 2 通道等异常输入：只取第 0 通道
		if (ch0.depth() != CV_8U) ch0.convertTo(ch0, CV_8U);
		gray = ch0;
	}
	if (gray.data == dst.data)    gray = gray.clone();	// dst 与 src 同内存时先复制，避免边写边读

	const int rows = gray.rows;
	const int cols = gray.cols;

	// 2) ROI：默认整幅图，越界部分裁掉；ROI 外一律保持 0
	cv::Rect roi = roiIn;
	if (roi.width <= 0 || roi.height <= 0) roi = cv::Rect(0, 0, cols, rows);
	roi &= cv::Rect(0, 0, cols, rows);
	dst = cv::Mat::zeros(rows, cols, CV_8UC1);
	if (roi.width <= 0 || roi.height <= 0) return;

	// 3) 分割线参数：中点 + 连线方向单位向量 u（垂线的法向就是 u）
	const double dx = p2.x - p1.x;
	const double dy = p2.y - p1.y;
	const double len = std::sqrt(dx * dx + dy * dy);
	const bool validP1 = (p1.x > 0 && p1.y > 0 && p1.x < cols && p1.y < rows);
	const bool validP2 = (p2.x > 0 && p2.y > 0 && p2.x < cols && p2.y < rows);

	// 4) 交点不可用：整个 ROI 用一个全局 Otsu 兜底
	if (!validP1 || !validP2 || len < 1e-6) {
		const int t = otsuThresholdRoi(gray, roi.x, roi.y, roi.width, roi.height);
		for (int y = 0; y < roi.height; ++y) {
			const uchar* s = gray.ptr<uchar>(roi.y + y) + roi.x;
			uchar* d = dst.ptr<uchar>(roi.y + y) + roi.x;
			for (int x = 0; x < roi.width; ++x)
				d[x] = (static_cast<double>(s[x]) > t - offset) ? 255 : 0;
		}
		if (g_showImageDebug) cv::imshow("preprocess: split otsu", dst);
		return;
	}

	const cv::Point2d mid((p1.x + p2.x) * 0.5, (p1.y + p2.y) * 0.5);
	const double ux = dx / len;
	const double uy = dy / len;

	// 5) 第一遍：按沿 u 的投影分两侧（>=0 = P2 侧/右，<0 = P1 侧/左），各统计直方图。
	//    投影值逐像素增量累加（proj += ux），省掉每点两次乘法。
	int histP1[256] = { 0 }, histP2[256] = { 0 };
	int minP1 = 255, maxP1 = 0, minP2 = 255, maxP2 = 0;
	int cntP1 = 0, cntP2 = 0;
	for (int y = 0; y < roi.height; ++y) {
		const uchar* s = gray.ptr<uchar>(roi.y + y) + roi.x;
		double proj = (static_cast<double>(roi.x) - mid.x) * ux
		            + (static_cast<double>(roi.y + y) - mid.y) * uy;
		for (int x = 0; x < roi.width; ++x, proj += ux) {
			const int v = s[x];
			if (proj >= 0.0) {
				++histP2[v]; ++cntP2;
				if (v < minP2) minP2 = v;
				if (v > maxP2) maxP2 = v;
			}
			else {
				++histP1[v]; ++cntP1;
				if (v < minP1) minP1 = v;
				if (v > maxP1) maxP1 = v;
			}
		}
	}

	// 6) 两侧各求一个 Otsu 阈值；某一侧像素过少时借用另一侧的阈值
	int tP1 = otsuFromHist(histP1, minP1, maxP1, cntP1);
	int tP2 = otsuFromHist(histP2, minP2, maxP2, cntP2);
	const int kMinSidePixels = 16;
	if (cntP1 < kMinSidePixels && cntP2 >= kMinSidePixels) tP1 = tP2;
	if (cntP2 < kMinSidePixels && cntP1 >= kMinSidePixels) tP2 = tP1;

	// 7) 第二遍：按像素所在侧取各自的阈值二值化
	for (int y = 0; y < roi.height; ++y) {
		const uchar* s = gray.ptr<uchar>(roi.y + y) + roi.x;
		uchar* d = dst.ptr<uchar>(roi.y + y) + roi.x;
		double proj = (static_cast<double>(roi.x) - mid.x) * ux
		            + (static_cast<double>(roi.y + y) - mid.y) * uy;
		for (int x = 0; x < roi.width; ++x, proj += ux) {
			const double t = (proj >= 0.0 ? tP2 : tP1) - offset;
			d[x] = (static_cast<double>(s[x]) > t) ? 255 : 0;
		}
	}

	if (g_showImageDebug) {
		std::cout << "split otsu: P1侧阈值=" << tP1 << " (" << cntP1 << " px), "
		          << "P2侧阈值=" << tP2 << " (" << cntP2 << " px), "
		          << "中点=(" << mid.x << ", " << mid.y << ")" << std::endl;
		cv::imshow("preprocess: split otsu", dst);
	}
}


void ImgProcess::Img_areaThreshold(cv::Mat& src, cv::Mat& src_both, int area_thresh){
    cv::Mat labels, stats, centroids;
    int numObjects = cv::connectedComponentsWithStats(src, labels, stats, centroids, 8, CV_32S);
    // 创建结果图像（默认全黑背景）
    cv::Mat result = cv::Mat::zeros(src.size(), CV_8UC1);
    // 遍历所有连通域（跳过背景0）
    for (int i = 1; i < numObjects; ++i) {
        int area = stats.at<int>(i, cv::CC_STAT_AREA);
        // 只保留大于阈值的区域
        if (area >= area_thresh) {
            // 创建当前区域的掩码
            cv::Mat mask = (labels == i);
            // 将保留的区域设置为白色
            result.setTo(255, mask);
        }
    }
    src_both = result.clone();
   // if (g_showImageDebug) cv::imshow("gray adaptiveThreshold TULV aera_thresh", src_both);
}

void ImgProcess::Img_open(cv::Mat& src, cv::Mat& src_both, int count, int size){
    cv::Mat element = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(size, size));
    for(int i = 0; i < count; i++){
        cv::morphologyEx(src, src_both, cv::MORPH_OPEN, element);
    }
    //if (g_showImageDebug) cv::imshow("preprocess: open (3x3)", src_both);
}

void ImgProcess::Img_close(cv::Mat& src, cv::Mat& src_both, int count, int size){
    cv::Mat element = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(size, size));
    for(int i = 0; i < count; i++){
        cv::morphologyEx(src, src_both, cv::MORPH_CLOSE, element);
    }
    if (g_showImageDebug) cv::imshow("preprocess: close (5x5 x10)", src_both);
}

void ImgProcess::Img_dilate(cv::Mat& src, cv::Mat& src_both, int count, int size) {
	cv::Mat element = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(size, size));
	for (int i = 0; i < count; i++) {
		cv::morphologyEx(src, src_both, cv::MORPH_DILATE, element);
	}
	//cv::imshow("gray adaptiveThreshold TULV aera_thresh close", src_both);
}

void ImgProcess::Img_ellipse(cv::Mat& src, cv::Mat& src_both, int count, int size) {
	cv::Mat element = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(size, size));
	for (int i = 0; i < count; i++) {
		cv::morphologyEx(src, src_both, cv::MORPH_ELLIPSE, element);
	}
	//cv::imshow("gray adaptiveThreshold TULV aera_thresh close", src_both);
}

// 巴特沃斯高通滤波（频域实现，输入输出都是 cv::Mat）
//   img : 输入灰度图，滤波结果原地写回（in-place，与 Img_open 等函数的 src 同参风格一致）
//   d0  : 截止频率 D0（像素单位，取小 → 通过更多高频、背景压制更狠）
//   n   : 阶数，越大越接近理想高通（振铃越明显），n=2 是常用折中
//   useAbs : true = 归一化前先取绝对值，输出只有正值（黑底亮边）；
//            false = 保留正负号（高通去直流后结果天然有正有负）
// 传递函数 H(u,v) = 1 / (1 + (D0/D(u,v))^(2n))
void ImgProcess::butterworthHighPassFilter(cv::Mat& img, double d0, double n, bool useAbs)
{
	if (img.empty() || d0 <= 0.0 || n <= 0.0) return;

	// 1) 统一成单通道 8U：调用方传彩色或浮点也安全
	cv::Mat gray8;
	if (img.channels() == 3)      cv::cvtColor(img, gray8, cv::COLOR_BGR2GRAY);
	else if (img.channels() == 4) cv::cvtColor(img, gray8, cv::COLOR_BGRA2GRAY);
	else                          gray8 = img;
	if (gray8.depth() != CV_8U)   gray8.convertTo(gray8, CV_8U);

	const int rows = gray8.rows;
	const int cols = gray8.cols;

	// 2) 补边到 DFT 最优尺寸：加速变换；BORDER_REPLICATE 比补零更少人工边界条纹
	const int m = cv::getOptimalDFTSize(rows);
	const int nc = cv::getOptimalDFTSize(cols);
	cv::Mat padded;
	cv::copyMakeBorder(gray8, padded, 0, m - rows, 0, nc - cols, cv::BORDER_REPLICATE);

	// 3) 正向 DFT：OpenCV 用双通道存复数（实部=图像，虚部=0），先不缩放
	cv::Mat f32;
	padded.convertTo(f32, CV_32F);
	cv::Mat planes[2] = { f32, cv::Mat::zeros(f32.size(), CV_32F) };
	cv::Mat spectrum;
	cv::merge(planes, 2, spectrum);
	cv::dft(spectrum, spectrum, 0);

	// 4) 生成巴特沃斯高通传递函数。未 fftshift 时直流在 (0,0)，故距离按环绕坐标计算
	cv::Mat H(m, nc, CV_32F);
	for (int v = 0; v < m; ++v)
	{
		float* hRow = H.ptr<float>(v);
		const int dy = (v <= m / 2) ? v : v - m;
		for (int u = 0; u < nc; ++u)
		{
			const int dx = (u <= nc / 2) ? u : u - nc;
			const double d2 = double(dx) * double(dx) + double(dy) * double(dy);
			if (d2 <= 1e-12) { hRow[u] = 0.0f; continue; }	// 直流分量：高通必须置 0
			const double ratio = (d0 * d0) / d2;			// (D0/D)^2
			hRow[u] = static_cast<float>(1.0 / (1.0 + std::pow(ratio, n)));
		}
	}

	// 5) 频域相乘：H 为单通道，不能直接 mulSpectrums，按实部/虚部分别乘
	cv::Mat sp[2];
	cv::split(spectrum, sp);
	cv::multiply(sp[0], H, sp[0]);
	cv::multiply(sp[1], H, sp[1]);
	cv::merge(sp, 2, spectrum);

	// 6) 反变换：DFT_SCALE 补上 1/(M*N)，只取实部
	cv::Mat spatial;
	cv::idft(spectrum, spatial, cv::DFT_SCALE | cv::DFT_REAL_OUTPUT);

	// 7) 裁回原尺寸
	cv::Mat hpImg = spatial(cv::Rect(0, 0, cols, rows));

	// 7.1) useAbs = true：先取绝对值，把结果变成「背景≈0、边缘为正」的单极性图
	//      高通去掉了直流，结果是一组零均值的正负数。直接 normalize 到 0~255 时
	//      零值会被压到中间灰（约 128）：背景一片灰，亮边更亮、暗边更暗，
	//      阈值就得靠自适应去抵消这个中灰底。取绝对值后零值贴到 0（黑），
	//      明暗两侧的边缘都变成正值，归一化出来就是标准的黑底亮边，二值化更干净。
	//      传 false 则跳过这一步，保留带符号的原始结果。
	if (useAbs) {
		// 注意：cv::abs 只有单参数版（返回 MatExpr），没有 abs(src, dst) 这种重载，
		// 逐元素取绝对值要用 absdiff(x, 0, dst)；写成新 Mat 而不是原地，避免别名问题
		cv::Mat hpAbs;
		cv::absdiff(hpImg, cv::Scalar::all(0), hpAbs);
		hpImg = hpAbs;
	}

	// 7.2) 线性拉到 0~255 便于显示与阈值（MINMAX 会把当前极值用满整个动态范围）
	cv::normalize(hpImg, hpImg, 0, 255, cv::NORM_MINMAX);
	hpImg.convertTo(img, CV_8U);
}


void ImgProcess::preprocessImage(ImgData& data) {
	//if (g_showImageDebug) cv::imshow("original", data.inputcolor);
    // 1.双边滤波
   Img_bilateralFilter(data.inputcolor, data.bilFilt_img, 3);
   //if (g_showImageDebug) cv::imshow("dpic", data.bilFilt_img);
    // 2.灰度化
    cv::cvtColor(data.bilFilt_img, data.gray, cv::COLOR_BGR2GRAY);
    //if (g_showImageDebug) cv::imshow("gray", data.gray);


	// 3.均值滤波
	cv::blur(data.gray, data.gray, cv::Size(5, 5));

	//if (g_showImageDebug) cv::imshow("gray Median Blurred", data.gray);
    // 4.自适应阈值
  /* double t = cv::threshold( data.gray,data.binary,0,255,THRESH_OTSU);
   cv::threshold( data.gray, data.binary,t*0.8,255,THRESH_BINARY);*/
	// 4.阈值分割：
	//   首帧还没拿到两个交点 -> 沿用原自适应阈值（保证开机首帧行为不变）；
	//   已有两个交点 -> 以两点连线的中点为垂足、连线方向为法向作垂线，
	//   把画面分成左右两区，两区各自求 Otsu 阈值后分别二值化。
		Img_adaptiveThreshold(data.gray, data.binary);
   //if (g_showImageDebug) cv::imshow("OSTU", data.binary); 
	//cv::threshold(data.gray, data.binary, 0, 255, THRESH_BINARY | THRESH_OTSU);
    // 5.面积阈值处理
    Img_areaThreshold(data.binary, data.binary, 100);
	if (g_showImageDebug) cv::imshow("last", data.binary);
    // 6.开操作
    //Img_open(data.binary, data.binary, 1, 3);
    // 7.闭操作
   // Img_close(data.binary, data.binary, 5, 5);
    // 8.细化骨架
    img_thinning zhangSuen;
    zhangSuen.zhangSuenThinning(data.binary, data.skeleton);
}

void ImgProcess::roipreprocessImage(ImgData& data) {
	//cv::imshow("original", data.inputcolor);
    // 0.防御：ROI 图为空时直接返回，否则 bilateralFilter 本身就会抛 cv::Exception
	if (data.input_roicolor.empty()) {
		std::cout << "roipreprocessImage: input_roicolor 为空, 跳过本帧" << std::endl;
		return;
	}
    // 1.双边滤波
    Img_bilateralFilter(data.input_roicolor, data.bilFilt_img, 3);
    // 2.灰度化：data.gray 必须由 ROI 图重新生成。它现在是上一帧整幅图的灰度，
	//   尺寸和 ROI 不一致，直接拿去 Otsu 会算错，后面细化/回填也会对不上
	if (data.bilFilt_img.channels() == 3)
		cv::cvtColor(data.bilFilt_img, data.gray, cv::COLOR_BGR2GRAY);
	else if (data.bilFilt_img.channels() == 4)
		cv::cvtColor(data.bilFilt_img, data.gray, cv::COLOR_BGRA2GRAY);
	else if (data.bilFilt_img.channels() == 1)
		data.gray = data.bilFilt_img.clone();

	// 灰度图为空时后面的 blur/阈值一定会抛 cv::Exception，这里直接退出
	if (data.gray.empty()) {
		std::cout << "roipreprocessImage: ROI 灰度为空, 跳过本帧" << std::endl;
		return;
	}

	//butterworthHighPassFilter(data.gray, 10.0, 2, true);

	for (int i = 0; i < data.gray.cols; i++)
	{
		for (int j = 0; j < data.gray.rows; j++)
		{
			if (data.gray.at<uchar>(j, i) < 7)	//原本是7
			{
				data.gray.at<uchar>(j, i) = 0;
			}
		}
	}
	//if (g_showImageDebug) cv::imshow("BW binary", data.gray);
	// 闭运算
	//Img_dilate(data.gray, data.gray, 1, 5);
	//cv::imshow("gray dilate", data.gray);
	//Img_close(data.gray, data.gray, 1, 5);
	//cv::imshow("gray close", data.gray);




	// 3.均值滤波
	cv::blur(data.gray, data.gray, cv::Size(5, 5));
	//巴特沃斯高通滤波（D0=30, n=2, useAbs=true → 黑底亮边）
	// 第 4 个参数想改成保留正负号，把 true 改成 false 即可



    // 4.自适应阈值
    Img_adaptiveThreshold(data.gray, data.binary);
	if (g_showImageDebug) cv::imshow("ostu", data.binary);
	//cv::threshold(data.gray, data.binary, 0, 255, THRESH_BINARY | THRESH_OTSU);
	
	//double t = cv::threshold(data.gray, data.binary, 0, 255, THRESH_OTSU);
	//cv::threshold(data.gray, data.binary, t*0.8, 255, THRESH_BINARY);
	//分区域ostu
	/*if (data.lastIntersection.x > 0 && data.lastIntersection.y > 0 &&
		data.lastIntersection2.x > 0 && data.lastIntersection2.y > 0) {
		try {
			// 坐标口径要换算：input_roicolor 是 ROI 条带的子图（0,0 为条带左上角），
			// 而 lastIntersection/lastIntersection2 是全帧坐标，不减去条带原点就对不上，
			// 会直接被 Img_localOtsu 的有效性判断拒掉（退化成全局 Otsu）或算出错的垂线
			const cv::Point2d off = data.roi_region.empty()
				? cv::Point2d(0, 0)
				: cv::Point2d(data.roi_region.back().x, data.roi_region.back().y);
			Img_localOtsu(data.gray, data.binary,
				data.lastIntersection - off, data.lastIntersection2 - off);
		}
		catch (const cv::Exception& e) {
			// 分侧 Otsu 抛异常不能让整条链路挂掉：把真实原因打出来（e.what() 里带断言位置），
			// 然后回退到 ROI 原来的全局 Otsu * 0.8
			std::cout << "Img_localOtsu 异常, 回退全局 Otsu: " << e.what() << std::endl;
			double t = cv::threshold(data.gray, data.binary, 0, 255, THRESH_OTSU);
			cv::threshold(data.gray, data.binary, t * 0.8, 255, THRESH_BINARY);
		}
	}
	else
	{
		double t = cv::threshold(data.gray, data.binary, 0, 255, THRESH_OTSU);
		cv::threshold(data.gray, data.binary, t*0.8, 255, THRESH_BINARY);
	}*/
	//Img_close(data.binary, data.binary, 10, 15);

	//if (g_showImageDebug) cv::imshow("ostu", data.binary);


	//if (g_showImageDebug) cv::imshow("close", data.binary);
    // 5.面积阈值处理
    Img_areaThreshold(data.binary, data.binary, 100);
	if (g_showImageDebug) cv::imshow("area", data.binary);
	Img_open(data.binary, data.binary, 2, 3);

    // 6.开操作
   // 	Img_open(data.binary, data.binary, 1, 3);
 //   // 7.闭操作
    //Img_close(data.binary, data.binary, 10, 15);
	//cv::imshow("gray adaptiveThreshold TULV aera_thresh close", data.binary);
    // 8.细化骨架
    img_thinning zhangSuen;
    zhangSuen.zhangSuenThinning(data.binary, data.skeleton);
	//if (g_showImageDebug) cv::imshow("ZS", data.skeleton);
    data.global_skeleton = cv::Mat::zeros(data.inputcolor.size(), CV_8UC1);
	
    // Guard: only paste when a valid in-frame ROI exists; otherwise global_skeleton
    // stays all-zero and downstream detection degrades to the Hough fallback.
    if (!data.roi_region.empty()) {
        const cv::Rect r = data.roi_region.back();
        if (r.x >= 0 && r.y >= 0 && r.width > 0 && r.height > 0 &&
            r.x + r.width  <= data.global_skeleton.cols &&
            r.y + r.height <= data.global_skeleton.rows) {
            data.skeleton.copyTo(data.global_skeleton(r));
        }
    }
	if (!data.roi_region.empty()) {
		if (g_showImageDebug) cv::imshow("roi global", data.global_skeleton);
	}
}

void ImgProcess::copySmallImg(cv::Mat& src, cv::Mat& dst, int x, int y) {};
void ImgProcess::copySmallImg(cv::Mat& src, cv::Mat& dst, Size size, cv::Rect roi) {
    dst = cv::Mat::zeros(size, CV_8UC1);
    src.copyTo(dst(roi));
};