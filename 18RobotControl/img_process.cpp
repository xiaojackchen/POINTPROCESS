#include "img_process.h"
#include <cmath>

// 图像处理测试开关的定义
thread_local bool g_showImageDebug = false;

// ===== 伽马校正开关与参数（改这里即可，不用动调用点）=====
// g = 255 * (f/fmax)^gamma，fmax 为当前帧最大灰度（逐帧自适应，不固定 255）
// gamma < 1 提亮暗部细线，gamma > 1 压暗
// 若效果不合适，把 kEnableGamma 改成 false 即回到原链路
static const bool   kEnableGamma = true;
static const double kGamma = 0.5;   // 暗背景细线建议 0.4~0.7；越小提亮越强

// ===== 交点方向局部均值增强开关与参数（配合 Img_localOtsu）=====
// 做法：以交点为起点，沿「该交点对应的两条直线方向」滑动，
//       每走一步取一个 1×5 的横向窗口（1 行 5 列，水平居中在射线点上），算窗口内像素的平均灰度，
//       窗口内「灰度高于该均值」的像素置 255。
//       每个交点各跑自己的两条方向，两个交点共四条射线：
//         P1（vertical_line 那条边）：-87° 朝上、75° 朝下；
//         P2（vertical_line2 那条边）：87° 朝上、-75° 朝下。
//       图像坐标 y 向下：朝上就是 uy < 0，朝下就是 uy > 0。
//       算出的方向与要求相反时取反，仍是同一条直线，换成所需的那一半。
// 增强发生在求 Otsu 阈值之前，阈值直接基于增强后的灰度统计。
// 不想启用时把 kEnableDirMeanEnhance 改成 false
static const bool   kEnableDirMeanEnhance = true;
static const int    kDirEnhWinW           = 5;     // 滑动窗口宽＝列数（1×5：一行 5 列）
static const int    kDirEnhWinH           = 1;     // 滑动窗口高＝行数（1 行）
static const int    kDirEnhPeak           = 255;   // 高于窗口均值的像素置成多少
// 每个交点各跑的两条方向（度）：第 1 行给 P1，第 2 行给 P2；
// P1 是 vertical_line 那条边，P2 是 vertical_line2 那条边。
static const double kDirAngles[2][2] = {
	{ -87.0,  75.0 },	// P1：-87°、75°
	{  87.0, -75.0 }	// P2：+87°、-75°
};
// 每条射线的走向：true = 朝上（uy < 0），false = 朝下（uy > 0）。
// 即 87° / -87° 沿交点往上找，75° / -75° 沿交点往下找。
static const bool   kDirUp[2][2] = {
	{ true,  false },	// P1：-87° 朝上、75° 朝下
	{ true,  false }	// P2：+87° 朝上、-75° 朝下
};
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

/* 四区域 Otsu 阈值（交点 + 可调边界分区）：
   每个交点各出两块，纵向「一头钉在 ROI 边界、另一头可调」：
       上区域 = ROI 顶边 ~ (交点 y + up_y1)  —— 顶边固定为 ROI 顶部，下沿可调（负值 = 交点上方的空隙）
       下区域 = (交点 y + lo_y0) ~ ROI 底边  —— 底边固定为 ROI 底部，上沿可调（正值 = 交点下方的空隙）
   也就是上区域永远铺满 ROI 的上半截、下区域永远铺满下半截，中间只给交点留一条窄缝；
   交点上下移动、ROI 变高变矮，两块自动跟着伸缩，不会丢掉大片区域。
   横向仍按「交点 cx + 偏移量」定。横向、纵向偏移都可调，一张表管完（见 kBoxOff）。
   两个交点 × 上/下 = 4 块，各自统计直方图、各自求 Otsu 阈值，母材与焊缝的亮度差不会被平均掉。
   四个框以外的像素（交点附近那条窄缝、两块横向范围之外、两块之间 x 方向的空隙）
   一律置 0，不参与任何阈值判决 —— 二值结果只可能出现在四块框内；某块像素过少
   时借用整个 ROI 的全局 Otsu 阈值。
   交点无效、或按偏移量建的块全部出画时，整个 ROI 改用自适应阈值。 */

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

	// 兜底：整个 ROI 改用自适应阈值。Img_adaptiveThreshold 内部是对整幅图算的，
	//   算完只把 ROI 区域拷回 dst，ROI 外保持 0（与分区二值化的输出约定一致）
	auto adaptiveFallback = [&]() {
		cv::Mat adap;
		Img_adaptiveThreshold(gray, adap);
		if (adap.type() != CV_8UC1 || adap.rows != rows || adap.cols != cols) {
			dst = cv::Mat::zeros(rows, cols, CV_8UC1);
			return;
		}
		adap(roi).copyTo(dst(roi));
	};

	// 3) 交点有效性（坐标是 ROI 子图口径，见 roipreprocessImage 里的换算）
	const bool validP1 = (p1.x > 0 && p1.y > 0 && p1.x < cols && p1.y < rows);
	const bool validP2 = (p2.x > 0 && p2.y > 0 && p2.x < cols && p2.y < rows);

	// 4) 兜底：两个交点都不可用 -> 整个 ROI 改用自适应阈值
	if (!validP1 && !validP2) {
		adaptiveFallback();
		if (g_showImageDebug) cv::imshow("preprocess: box otsu", dst);
		return;
	}

	// 5) 四块区域：上区域钉 ROI 顶、下区域钉 ROI 底，另一边按交点+偏移量可调
	//    每个交点两块：
	//      上区域：[roi.y, 交点 y + up_y1)          —— 顶边固定，下沿可调
	//      下区域：[交点 y + lo_y0, roi 底边)        —— 底边固定，上沿可调
	//    一张表管 x/y：{ up_x0, up_x1, up_y1, lo_x0, lo_x1, lo_y0 }，全部相对交点(cx,cy)
	//    默认 up_y1=-5 / lo_y0=+5：交点上下各让出 5px 给全局阈值，避免交点那块亮斑
	//    （两条线交叉的过曝点）把阈值带偏。
	static const int kBoxOff[2][6] = {
		//         up_x0 up_x1 up_y1   lo_x0 lo_x1 lo_y0
		// P1：下区域偏交点右侧（cx+5 ~ cx+25）
		{  -20,   100,   0,     5,  140,     0 },
		// P2：上区域左侧多留 10px，下区域偏交点左侧（cx-25 ~ cx-5）
		{  -100,   10,   0,    -100, -2,    0 },
	};

	const cv::Point2d pts[2] = { p1, p2 };
	const bool okPt[2] = { validP1, validP2 };
	const cv::Rect imgRect(0, 0, cols, rows);
	const int roiTop = roi.y;
	const int roiBottom = roi.y + roi.height;

	cv::Rect reg[4];	// 0=P1上 1=P1下 2=P2上 3=P2下
	bool regOk[4] = { false, false, false, false };
	int nReg = 0;
	for (int k = 0; k < 2; ++k) {
		if (!okPt[k]) continue;
		const int cx = (int)cvRound(pts[k].x);
		const int cy = (int)cvRound(pts[k].y);
		for (int s = 0; s < 2; ++s) {		// s=0 上区域，s=1 下区域
			const int* o = kBoxOff[k] + (s == 0 ? 0 : 3);
			const int x0 = cx + o[0];
			const int x1 = cx + o[1];
			int y0, y1;
			if (s == 0) {
				// 上区域：顶边固定在 ROI 顶部；下沿 = 交点 y + up_y1
				y0 = roiTop;
				y1 = cy + o[2];
			}
			else {
				// 下区域：底边固定在 ROI 底部；上沿 = 交点 y + lo_y0
				y0 = cy + o[2];
				y1 = roiBottom;
			}
			// 可调的那一头夹进 ROI：调到边界外面时贴边，等于没有分割（那一块自动让给另一块）
			if (y0 < roiTop)    y0 = roiTop;
			if (y0 > roiBottom) y0 = roiBottom;
			if (y1 < roiTop)    y1 = roiTop;
			if (y1 > roiBottom) y1 = roiBottom;
			cv::Rect r(x0, y0, x1 - x0, y1 - y0);
			r &= imgRect;	// 出画的部分裁掉
			r &= roi;		// 只处理 ROI 之内的部分
			if (r.width <= 0 || r.height <= 0) continue;
			const int idx = k * 2 + s;
			reg[idx] = r;
			regOk[idx] = true;
			++nReg;
		}
	}

	// 6) 兜底：一块都没建出来（横向范围整块出画等极端情况）-> 整个 ROI 改用自适应阈值
	if (nReg == 0) {
		adaptiveFallback();
		if (g_showImageDebug) cv::imshow("adative otsu", dst);
		return;
	}

	// 7) 归属表：每个 ROI 像素属于哪一块（0~3），不属于任何一块就是 4（框外）。
	//    先算一遍存下来，第二遍直接查表 —— 保证「统计直方图的块」和「施加阈值的块」绝对一致。
	//    上/下区域的纵向区间默认不重叠（交点上下各让 5px），只有 up_y1 / lo_y0 调成
	//    「跨过交点」时才可能叠上，此时先到先得（P1 两块优先），保证一个像素只统计一次。
	const int kRest = 4;
	std::vector<signed char> label(static_cast<size_t>(roi.width) * roi.height, (signed char)kRest);
	for (int i = 0; i < 4; ++i) {
		if (!regOk[i]) continue;
		for (int y = reg[i].y; y < reg[i].y + reg[i].height; ++y) {
			signed char* lb = &label[static_cast<size_t>(y - roi.y) * roi.width + (reg[i].x - roi.x)];
			for (int x = 0; x < reg[i].width; ++x) {
				if (lb[x] == (signed char)kRest) lb[x] = (signed char)i;
			}
		}
	}

	// 7.5) 交点方向局部均值增强：以交点为起点，沿该交点对应的两条直线方向滑动，
	//      每走一步取一个 1×5 的横向窗口（1 行 5 列，水平居中在射线点上），算窗口内像素的平均灰度，
	//      窗口内「灰度高于该均值」的像素直接置 255（点亮激光条纹脊线，其余不动）。
	//      每个交点各跑自己的两条方向（见 kDirAngles[k]），两个交点共四条射线：
	//        P1 的 -87° 朝上、75° 朝下；P2 的 87° 朝上、-75° 朝下。
	//      图像坐标 y 向下：朝上 uy < 0，朝下 uy > 0；方向不符时取反（见 kDirUp[k][d]），
	//      仍是同一条直线，只是换成所需的那一半。
	//      必须放在第 8 步统计直方图之前，后面的 Otsu 阈值才能吃到增强后的灰度。
	long long dirWrites = 0;	// 本帧被置 255 的次数（调试打印用）
	if (kEnableDirMeanEnhance) {
		// 读快照、写副本：边写边读会把前面置的 255 算进后面窗口的均值，
		// 越走均值越高、越点不亮，所以读原图（snap）、写增强图（gray）
		const cv::Mat snap = gray;
		gray = gray.clone();

		const double kDeg = CV_PI / 180.0;
		const cv::Point2d ctr[2] = { p1, p2 };
		const bool okCtr[2] = { validP1, validP2 };
		const int halfW = kDirEnhWinW / 2;	// 1×5：中心左右各 2 列
		const int halfH = kDirEnhWinH / 2;	// 1 行：上下不向外扩

		for (int k = 0; k < 2; ++k) {			// 两个交点
			if (!okCtr[k]) continue;
			for (int d = 0; d < 2; ++d) {		// 该交点自己的两条方向，各一条射线
				// 走向由 kDirUp[k][d] 指定：图像坐标 y 向下，朝上要求 uy < 0、朝下要求 uy > 0。
				// 87° / -87° 朝上找，75° / -75° 朝下找；算出来方向不符时取反，
				// 仍是同一条直线，只是换成所需的那一半。
				double ux = std::cos(kDirAngles[k][d] * kDeg);
				double uy = std::sin(kDirAngles[k][d] * kDeg);
				const bool wantUp = kDirUp[k][d];
				if (wantUp ? (uy > 0.0) : (uy < 0.0)) { ux = -ux; uy = -uy; }
				for (double t = 0.0; ; t += 1.0) {			// 沿方向向量每次前进 1 像素
					const int cx = cvRound(ctr[k].x + ux * t);
					const int cy = cvRound(ctr[k].y + uy * t);
					cv::Rect w(cx - halfW, cy - halfH, kDirEnhWinW, kDirEnhWinH);
					w &= roi;								// 出 ROI 的部分裁掉
					if (w.width <= 0 || w.height <= 0) break;	// 窗口中心已离开 ROI，这条射线走完
					// 窗口均值
					double sum = 0.0;
					for (int yy = w.y; yy < w.y + w.height; ++yy) {
						const uchar* p = snap.ptr<uchar>(yy);
						for (int xx = w.x; xx < w.x + w.width; ++xx) sum += p[xx];
					}
					const double mean = sum / static_cast<double>(w.width * w.height);
					// 窗口内高于均值的像素置 255（低于均值的保持原样）
					for (int yy = w.y; yy < w.y + w.height; ++yy) {
						const uchar* p = snap.ptr<uchar>(yy);
						uchar* q = gray.ptr<uchar>(yy);
						for (int xx = w.x; xx < w.x + w.width; ++xx) {
							if (static_cast<double>(p[xx]) > mean) {
								q[xx] = static_cast<uchar>(kDirEnhPeak);
								++dirWrites;
							}
						}
					}
				}
			}
		}
		if (g_showImageDebug) cv::imshow("preprocess: dir mean enhance", gray);
	}

	// 8) 五组直方图：四块框 + 框外（框外不再参与判决，只为调试留统计）
	int hist[5][256] = {};
	int vmin[5], vmax[5], cnt[5];
	for (int i = 0; i < 5; ++i) { vmin[i] = 255; vmax[i] = 0; cnt[i] = 0; }

	for (int y = 0; y < roi.height; ++y) {
		const uchar* s = gray.ptr<uchar>(roi.y + y) + roi.x;
		const signed char* lb = &label[static_cast<size_t>(y) * roi.width];
		for (int x = 0; x < roi.width; ++x) {
			const int r = lb[x];
			const int v = s[x];
			++hist[r][v];
			++cnt[r];
			if (v < vmin[r]) vmin[r] = v;
			if (v > vmax[r]) vmax[r] = v;
		}
	}

	// 9) 四块各求 Otsu；「像素太少的块」借用整个 ROI 的全局 Otsu（框外不参与判决，恒为 0）
	const int kMinRegionPixels = 2;
	int tRegion[5];
	tRegion[kRest] = otsuThresholdRoi(gray, roi.x, roi.y, roi.width, roi.height);
	for (int i = 0; i < 4; ++i) {
		if (regOk[i] && cnt[i] >= kMinRegionPixels) {
			tRegion[i] = otsuFromHist(hist[i], vmin[i], vmax[i], cnt[i]);
		}
		else {
			tRegion[i] = tRegion[kRest];
		}
	}

	// 10) 第二遍：按归属表取对应阈值二值化；四个框以外（label==kRest）一律置 0
	//     框外不做任何判决，直接留黑 —— 二值结果只可能出现在四块框内
	for (int y = 0; y < roi.height; ++y) {
		const uchar* s = gray.ptr<uchar>(roi.y + y) + roi.x;
		uchar* d = dst.ptr<uchar>(roi.y + y) + roi.x;
		const signed char* lb = &label[static_cast<size_t>(y) * roi.width];
		for (int x = 0; x < roi.width; ++x) {
			const int r = lb[x];
			if (r == kRest) { d[x] = 0; continue; }	// 框外：不进 Otsu 判决，直接为 0
			const double t = tRegion[r] - offset;
			d[x] = (static_cast<double>(s[x]) > t) ? 255 : 0;
		}
	}

	if (g_showImageDebug) {
		std::cout << "box otsu: P1上=" << tRegion[0] << " (" << cnt[0] << " px), "
		          << "P1下=" << tRegion[1] << " (" << cnt[1] << " px), "
		          << "P2上=" << tRegion[2] << " (" << cnt[2] << " px), "
		          << "P2下=" << tRegion[3] << " (" << cnt[3] << " px), "
		          << "框外(置0)=" << tRegion[kRest] << " (仅少样本块兜底, " << cnt[kRest] << " px), "
		          << "方向增强置255=" << dirWrites << " 次, "
		          << "P1=(" << p1.x << "," << p1.y << ") P2=(" << p2.x << "," << p2.y << ")"
		          << std::endl;
		cv::imshow("preprocess: box otsu", dst);
	}
}

void ImgProcess::Img_Gamma(cv::Mat& img) {
	if (!kEnableGamma || img.empty()) return;
	// 只处理 8U 单通道；类型不符时跳过
	if (img.type() != CV_8UC1) return;
	// 归一化基准改为当前帧的最大灰度值，而不是固定 255：
	// 暗背景图里最亮像素常远低于 255，除以 255 会把细线压在暗部抬不起来。
	// 除以 imgMax 等价于先把动态范围拉满到 0~255，再做幂律映射。
	double imgMax = 0.0;
	cv::minMaxLoc(img, nullptr, &imgMax);
	if (imgMax <= 0.0) return;  // 全黑帧，避免除零

								// 用 256 项 LUT 做幂律映射：s = 255 * (f / imgMax)^gamma
	cv::Mat lut(1, 256, CV_8U);
	for (int i = 0; i < 256; ++i) {
		double v = std::pow(i / imgMax, kGamma) * imgMax;
		lut.at<uchar>(i) = static_cast<uchar>(std::min(255.0, std::max(0.0, v)) + 0.5);
	}
	cv::LUT(img, lut, img);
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
			if (data.gray.at<uchar>(j, i) < 5)	//原本是7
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

	//Img_Gamma(data.gray);
	if (g_showImageDebug) cv::imshow("GM", data.gray);

	// 3.均值滤波
	//cv::blur(data.gray, data.gray, cv::Size(5, 5));
	//巴特沃斯高通滤波（D0=30, n=2, useAbs=true → 黑底亮边）
	// 第 4 个参数想改成保留正负号，把 true 改成 false 即可



    // 4.自适应阈值
    //Img_adaptiveThreshold(data.gray, data.binary);
	//if (g_showImageDebug) cv::imshow("ostu", data.binary);
	//cv::threshold(data.gray, data.binary, 0, 255, THRESH_BINARY | THRESH_OTSU);
	
	//double t = cv::threshold(data.gray, data.binary, 0, 255, THRESH_OTSU);
	//cv::threshold(data.gray, data.binary, t*0.8, 255, THRESH_BINARY);
	//分区域ostu
	if (data.lastIntersection.x > 0 && data.lastIntersection.y > 0 &&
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
			if (g_showImageDebug) cv::imshow("ostu", data.binary);
			std::cout << "Img_localOtsu 完成"  << std::endl;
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
		Img_adaptiveThreshold(data.gray, data.binary);
	}
	//Img_close(data.binary, data.binary, 10, 15);




	//if (g_showImageDebug) cv::imshow("close", data.binary);
    // 5.面积阈值处理
    //Img_areaThreshold(data.binary, data.binary, 100);
	//if (g_showImageDebug) cv::imshow("area", data.binary);
	//Img_open(data.binary, data.binary, 2, 3);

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