// Page1Dlg.cpp : 实现文件

#include "stdafx.h"
#include "18RobotControl.h"
#include "Page1Dlg.h"
#include "afxdialogex.h"
#include "SerialPort.h"
#include "Robot.h"
//#include <vector>	// 头文件已经引用
#include <cmath>
#include <algorithm> // 用于std::min和std::max
//#include <opencv2/opencv.hpp>	// 头文件已经引用
//#include <fstream>  // 需要包含文件流头文件
#include <sstream>  // 需要包含文件流头文件
#include <iostream>  // 需要包含文件流头文件
#include <random>
#include <numeric>
#include <chrono>
#include <iomanip>
//#include <sstream>
#include <filesystem>
#include <atomic>
#include <thread>
#include <mutex>
#include <ctime>
#include <cstdlib>

#include "camera.h"
#include "math_utils.h"
#include "file_utils.h"
#include "img_process.h"//已经引入img_data.h，img_thinning.h，img_lines.h
#include "img_lines.h"
#include "task.h"
#include "LiveProcShare.h"	// 「图像显示」页的实时视图接口

using namespace cv;
using namespace std;

cv::VideoCapture cap(0); // 打开默认摄像头
Camera camera;	//	创建相机对象
FileUtils Log;
ImgData framedata;
ImgTask task;

// 实时预览 / 视频播放共用的识别状态。这两个对象只归图像处理线程所有（见下面的工作线程段
// ProcThreadProc），UI 线程不要再直接读写；它们与抓拍、标定用的 framedata / task 相互独立。
static ImgTask g_videoTask;
static ImgData g_videoData;
static int g_captureFailCount = 0;
static cv::VideoCapture g_videoFileCap;  // 视频文件播放使用的采集对象
static int g_videoSourceFlag = 0;  // 0: 摄像头，1: 视频文件
static std::string g_videoFilePath;  // 已加载的视频文件路径
static std::atomic<bool> g_showVertHoughLine(false);	// 调试按钮：在预览画面上叠加 75° Hough 直线
static std::atomic<bool> g_caliVertHoughOverlay(false);	// 竖直标定期间自动叠加同一条线
// 角度偏差修正开关（默认不启用）：初始角度/初始焊点的角度阶段收敛后，
// 再绕中心旋转「偏差角度」输入框里的值，用于把焊缝人为偏一个角。
static std::atomic<bool> g_angleCorrEnabled(false);
static std::atomic<bool> g_showInterAngle(false);	// 调试按钮：只叠加 P1—P2 连线的倾角标注
static std::atomic<bool> g_showInterConnLine(false);	// 调试按钮：在预览画面上叠加 P1—P2 连线与固定点到连线中点水平线的距离

// 用户输入的固定点像素坐标（-1 表示未输入/无效）。UI 线程写入，图像叠加层读取，
// 用于在画面上显示 y = 固定点 y 的水平参考线。
static std::atomic<int> g_fixedPointX(-1);
static std::atomic<int> g_fixedPointY(-1);

// 角度标定：当前组每帧的“两交点连线倾角 / 机器人角度”，以及 2° 分段旋转完成标志
static std::vector<double> g_anglePix, g_angleRobot;
static std::vector<double> g_anglePixAll, g_angleRobotAll;	// 全部帧（每组最多 10 点）
static bool g_angleRotateDone = false;
static std::ofstream g_angleCaliLog;
static const double kAngleCaliStepDeg = 2.0;	// 每段旋转角度（度）
static double g_angleCaliSavedSpeed = 1.0;	// 角度标定前保存的轮速
static bool g_angleCaliSpeedActive = false;	// 是否已临时改过轮速
static bool g_angleCaliValid = false;	// 本次运行是否已完成角度标定（Angle_a/b 可用）

// 角度标定期间把轮速换算成 1°/s，结束时恢复原轮速
static void RestoreAngleCaliSpeed(double& speed)
{
	if (!g_angleCaliSpeedActive) return;
	speed = g_angleCaliSavedSpeed;
	g_angleCaliSpeedActive = false;
}

static cv::Mat g_lastVideoFrame;      // 最近一次读到的视频帧（急停后供直线方程显示使用）
static bool g_useFrozenFrame = false; // true 表示使用急停瞬间缓存的那一帧

// ============================================================================
// 摄像头采集线程与共享帧（方案A）
// 原则：cap 只允许采集线程访问，它是唯一的消费者；
//       MFC 显示、扫描、标定一律读 g_latestFrame 的副本，不再互相争抢摄像头队列。
// ============================================================================
static std::mutex              g_capLock;			// 保护 cap 对象（open/read/release）
static std::mutex              g_frameLock;			// 保护 g_latestFrame / g_frameSeq
static cv::Mat                 g_latestFrame;		// 最新一帧，写者只有采集线程
static std::atomic<long long>  g_frameSeq(0);		// 帧序号：每来一帧新画面 +1
static std::atomic<bool>       g_captureRunning(false);
static std::thread             g_captureThread;
static const DWORD             g_seqMinIntervalMs = 30;	// seq 计数最小间隔，兜底防虚增
static std::atomic<bool>       g_captureOpenTried(false);	// 采集线程是否尝试过 cap.open
static std::atomic<bool>       g_captureOpenOk(false);		// cap.open 是否成功（失败一般是相机被占用）
static int                     g_caliWaitRetry = 0;			// 标定等待采集就绪的重试计数

// 采集线程：全程序唯一调用 cap.read 的地方
static void CaptureThreadProc()
{
	DWORD lastTick = 0;
	while (g_captureRunning.load(std::memory_order_relaxed))
	{
		if (g_videoSourceFlag == 1)	// 视频文件模式，不占用摄像头
		{
			Sleep(20);
			continue;
		}

		cv::Mat f;
		bool ok = false;
		{
			std::lock_guard<std::mutex> lk(g_capLock);
			if (!cap.isOpened())
			{
				g_captureOpenTried.store(true, std::memory_order_relaxed);
				g_captureOpenOk.store(cap.open(0) != 0, std::memory_order_relaxed);
			}
			if (cap.isOpened())
				ok = cap.read(f) && !f.empty();
		}

		if (ok)
		{
			const DWORD now = GetTickCount();
			std::lock_guard<std::mutex> lk(g_frameLock);
			g_latestFrame = f;							// 浅拷贝，代价 O(1)
			if (now - lastTick >= g_seqMinIntervalMs)	// 只统计真正的新画面
			{
				g_frameSeq.fetch_add(1, std::memory_order_release);
				lastTick = now;
			}
		}
		Sleep(1);
	}
}

static void StartCaptureThread()
{
	if (g_captureRunning.exchange(true)) return;	// 已在运行
	g_captureThread = std::thread(CaptureThreadProc);
}

static void StopCaptureThread()
{
	if (!g_captureRunning.exchange(false)) return;	// 未运行
	if (g_captureThread.joinable())
		g_captureThread.join();

	// 主动释放大块 Mat 与摄像头对象，不要留到静态析构阶段。
	// 进程收尾时 OpenCV/MFC 的堆状态已不完整，此时再释放 Mat 会报
	// debug_heap.cpp 的 __acrt_first_block == header（非法 free）。
	{
		std::lock_guard<std::mutex> lk(g_frameLock);
		g_latestFrame.release();
	}
	{
		std::lock_guard<std::mutex> lk(g_capLock);
		if (cap.isOpened())
			cap.release();
	}
}

// 取最新一帧的副本（不等待）；采集线程还没产出帧时返回 false
static bool GetLatestFrame(cv::Mat& out)
{
	std::lock_guard<std::mutex> lk(g_frameLock);
	if (g_latestFrame.empty()) return false;
	g_latestFrame.copyTo(out);
	return true;
}

// 等待 n 次新帧后取最新帧副本，等价于原来的“连续 cap.grab() n 次再 retrieve 一次”
// 带超时：采集异常时立即返回 false，避免原来 i-- 无上限死循环占满 UI 线程导致无法停车
static bool WaitFreshFrame(cv::Mat& out, int n, int timeoutMs = 3000)
{
	if (n < 1) n = 1;
	const long long start = g_frameSeq.load(std::memory_order_acquire);
	const DWORD t0 = GetTickCount();
	while (g_frameSeq.load(std::memory_order_acquire) - start < n)
	{
		if (GetTickCount() - t0 > (DWORD)timeoutMs)
			return false;
		Sleep(1);
	}
	return GetLatestFrame(out);
}

// 等待“固定时长 + 至少一帧新画面”后取最新帧。
// 与 WaitFreshFrame 的区别：不再用“等 n 帧”来计时。
// 原来等 8 帧在 30fps 下约 267ms，但相机实际只有 5fps 时就是 1.6s，一次标定 10 组要 16s。
// 标定/取初始值都是对同一位置连拍多次做去野值，真正需要的是“换过画面”，不是“跳过若干帧”，
// 因此改为按时间计：先等 settleMs（让画面/机构稳定），再要求 seq 至少 +1（确保不是重复旧帧）。
static bool WaitSettleFrame(cv::Mat& out, DWORD settleMs = 150, DWORD timeoutMs = 1500)
{
	const long long start = g_frameSeq.load(std::memory_order_acquire);
	const DWORD t0 = GetTickCount();
	while (GetTickCount() - t0 < settleMs)
	{
		if (!g_captureRunning.load()) return false;
		Sleep(1);
	}
	while (g_frameSeq.load(std::memory_order_acquire) - start < 1)
	{
		if (!g_captureRunning.load()) return false;
		if (GetTickCount() - t0 > timeoutMs) return false;
		Sleep(1);
	}
	return GetLatestFrame(out);
}

// 采集就绪检查：相机 open 之后要过一会儿才出首帧（USB 相机常 1~3 秒），
// 这段窗口里取帧必然失败，返回 false 让上层重试而不是白等超时。
static bool EnsureCaptureReady(DWORD timeoutMs = 3000)
{
	const DWORD t0 = GetTickCount();
	while (GetTickCount() - t0 < timeoutMs)
	{
		if (!g_captureRunning.load()) return false;
		{
			std::lock_guard<std::mutex> lk(g_frameLock);
			if (!g_latestFrame.empty()) return true;
		}
		Sleep(10);
	}
	return false;
}

// 现场实测采集帧率：ms 内 seq 的增量。返回 0 表示这段时间一帧都没有。
// 用“测一段”而不是“读上一次统计值”，避免刚启动时读到 0 造成误判。
static double MeasureCaptureFps(DWORD ms = 400)
{
	const long long s0 = g_frameSeq.load(std::memory_order_acquire);
	const DWORD t0 = GetTickCount();
	DWORD used = 1;
	while ((used = GetTickCount() - t0) < ms)
	{
		if (!g_captureRunning.load()) return 0.0;
		Sleep(1);
	}
	const long long d = g_frameSeq.load(std::memory_order_acquire) - s0;
	return d * 1000.0 / (double)used;
}

// 就绪失败时给一句能定位原因的说明
static void ReportCaptureNotReady(const char* tag)
{
	if (!g_captureOpenTried.load())
		std::cout << tag << ": 采集线程尚未尝试打开摄像头" << std::endl;
	else if (!g_captureOpenOk.load())
		std::cout << tag << ": 摄像头打开失败(可能被其他程序占用)" << std::endl;
	else
		std::cout << tag << ": 摄像头已打开但无图像输出(曝光过长或设备异常)" << std::endl;
}

// 【已注释：录制视频】从采集线程的共享最新帧取一份写进视频，避免 Camera 自己再打开一路摄像头
// 需要恢复录像时：取消本函数以及各运动函数里 camera.OpenFile / CameraRecordSharedFrame /
//                  camera.CloseFile / camera.NewName 调用的注释即可
//static void CameraRecordSharedFrame()
//{
//	cv::Mat f;
//	if (GetLatestFrame(f))
//		camera.SaveFrame(f);
//}

// ============================================================================
// 图像处理工作线程
// 为什么单独开线程：getIntersection 一帧要跑 预处理 -> 细化 -> Hough -> ROI -> 拟合，
// 单帧几十毫秒起，放在 OnTimer 里等于拿 UI 线程当计算线程用：消息队列被堵住，
// 窗口拖不动、按钮点不动，定时器还会互相叠加。
// 结构是「单槽信箱 + 结果槽」，不排队：
//   提交端（UI 线程） SubmitProcessFrame()  只留最新一帧，处理不完就覆盖丢弃；
//   工作端（本线程）  ProcThreadProc()      取帧 -> 识别 -> 把叠加层画好；
//   显示端（UI 线程） TakeProcessResult()   有新结果才贴图，没有就保持上一帧。
// 延迟因此恒定在 1 帧以内，UI 永远不会被计算拖住。
// 归属约定：g_videoTask / g_videoData / g_procDisplay 只由本线程写，
//           UI 线程一律走下面这几个函数，不要再直接读写这些变量。
// ============================================================================
static void DrawVideoOverlay(cv::Mat& img, const ImgData& data);	// 定义在本文件后面

static std::mutex             g_procJobLock;
static cv::Mat                g_procJobFrame;			// 待处理帧（单槽）
static std::atomic<long long> g_procGen(0);			// 识别代号：每次重置 +1，用来丢弃旧代号的过期结果
static long long              g_procJobGen = 0;		// 当前待处理帧属于哪一代
static std::atomic<long long> g_procJobSeq(0);		// 提交序号：每投递一帧 +1
static long long              g_procJobId = 0;		// 信箱里这一帧的提交序号
static std::atomic<bool>      g_procJobPending(false);	// 信箱里有未处理帧
static std::atomic<bool>      g_procResetRequest(false);	// 请求清空识别状态
static std::atomic<bool>      g_procRunning(false);
static std::thread            g_procThread;
static std::atomic<long long> g_procDropCount(0);		// 被覆盖丢弃的帧数（调试用）

static std::mutex             g_procResultLock;
static cv::Mat                g_procDisplay;			// 已叠好 ROI / P1 / P2 的显示图
static cv::Point2d            g_procP1(0, 0);
static cv::Point2d            g_procP2(0, 0);
static double                 g_procX75 = 0.0;		// 75 度直线与 y=480 的交点 x（竖直标定/竖直初始）
static bool                   g_procX75Valid = false;
static double                 g_procVertLen = 0.0;		// 本帧 87° 近垂直线的检测长度(px)，给「开始焊接」停判用
static bool                   g_procVertLenValid = false;	// false = 本帧没检到 87° 直线
static long long              g_procResultSeq = 0;		// 每出一个结果 +1
static long long              g_procTakenSeq = 0;		// UI 已经取到第几个结果
static long long              g_procResultJobId = 0;		// 已发布结果对应的提交序号

// ---- 「图像显示」页实时视图槽 ----
// 和显示槽同一套约定：工作线程拼好放进这里，UI 线程（CPage3Dlg 的定时器）取走贴图。
static std::atomic<bool>      g_liveProcOn(false);		// 开关：是否拼实时视图
static cv::Mat                g_liveView;			// 拼好的视图：gray | binary | 骨架+直线/交点
static long long              g_liveViewSeq = 0;		// 每拼一张 +1（与 g_procResultSeq 同步）
static long long              g_liveViewTaken = 0;	// UI 已经取到哪一张
static cv::Rect               g_liveRoi;			// 本帧处理区域在全帧中的位置
static int                    g_liveRoiW = 0;		// 处理区域宽度（= 灰度图宽）
static int                    g_liveRoiH = 0;		// 处理区域高度
static int                    g_liveLines = 0;		// 本帧检出长直线条数

// 竖直标定/竖直初始的采样量：75° 斜线与水平参考线 y = kVertSampleY 的交点横坐标。
// 75° 线优先取 P1 的最终线 final_lines1[1]（精修成功时是精修线，精修失败时是 Hough 线），
// final_lines1 为空时退回本帧 Hough 选出的 inclined_line；vertical_line 是 87° 近垂直线。
static const double kVertSampleY = 480.0;

// 取竖直标定用的 75° 斜线方程（精修优先，失败回退 Hough）。
// final_lines1 的顺序固定为 0 = 近垂直线、1 = 斜线。
static bool GetVertCali75Line(const ImgData& data, LineEquation& eq)
{
	img_lines lines;

	if (data.final_lines1.size() >= 2) {
		cv::Vec4f line = data.final_lines1[1];
		const double vx = line[0], vy = line[1];
		if (std::hypot(vx, vy) > 1e-6) {
			double deg = std::atan2(vy, vx) * 180.0 / CV_PI;
			if (deg > 90.0)  deg -= 180.0;
			if (deg < -90.0) deg += 180.0;
			// 角度应接近 75°；偏差过大说明这条不是目标斜线，退回 Hough
			if (std::fabs(std::fabs(deg) - 75.0) <= 5.0) {
				eq = lines.fitLineToEquation(line);
				return true;
			}
		}
	}

	// 退回本帧 Hough 的 75° 线段
	cv::Vec4i seg = data.inclined_line;
	if (seg[0] == 0 && seg[1] == 0 && seg[2] == 0 && seg[3] == 0)
		return false;
	eq = lines.getLineEquation(seg);
	return true;
}

// 75° 斜线与水平线 y 的交点横坐标
static bool Get75DegXAtY(const ImgData& data, double y, double& x)
{
	LineEquation eq;
	if (!GetVertCali75Line(data, eq))
		return false;

	if (eq.is_vertical) {	// 75° 线正常不会是垂直线，保留兜底
		x = eq.x0;
		return true;
	}
	if (std::fabs(eq.a) < 1e-6)
		return false;

	x = (y - eq.b) / eq.a;	// y = a*x + b
	return std::isfinite(x);
}

// ---------------------------------------------------------------------------
// 开始焊接：轮子直线前进，停判标准是「开始焊接后的首帧 87° 直线长度」。
// 长度直接取本帧 Hough 长直线里「|角度| 落在 82~92 度」最长的一条线段长度，
// 不借交点取线：交点要求 75°/-75° 也检出，末端那两条线先丢时会连带判失败。
// 停判：之后连续 10 帧都比首帧短（短出 kWeldRefTol 的噪声余量）→ 判定缝走到头，停车。
// 连续 3 帧都检不到也按「到头」停（缝已整条离开视野）。
// ---------------------------------------------------------------------------
static const int    kWeldRefConfirm = 10;		// 连续多少帧都短于首帧长度就停
static const double kWeldRefTol     = 3.0;	// 噪声余量(px)：比 首帧-3px 更短才算「变短」
static const int    kWeldLostConfirm = 3;	// 连续多少帧检不到 87° 直线就停
static const double kWeldWalkRps     = 1.0;		// 轮子转速(rps)，与「直线行走」按钮同速
static std::atomic<bool> g_weldRunning(false);
static double g_weldRefLen   = 0.0;	// 本次行走的首帧 87° 长度(px)，0 = 还没取到
static int g_weldShortCount = 0;	// 连续「长度 < 首帧长度」帧数
static int g_weldLostCount  = 0;	// 连续「检不到 87° 直线」帧数
static long long g_weldSeq      = -1;	// 已见到的识别结果序号，用来判断画面还在不在更新
static DWORD     g_weldFrameMs  = 0;	// 最近一次收到新识别结果的时刻(ms)

// 本帧 87° 近垂直线的检测长度(px)：long_lines 里取 |角度| 在 82~92 度内最长的一条线段
static bool GetVert87LineLength(const ImgData& data, double& len)
{
	double best = 0.0;
	for (size_t i = 0; i < data.long_lines.size(); ++i)
	{
		const cv::Vec4i& seg = data.long_lines[i];
		const double dx = (double)seg[2] - seg[0];
		const double dy = (double)seg[3] - seg[1];
		const double L = std::hypot(dx, dy);
		if (L <= best) continue;
		// 角度用 atan(dy/dx)：与 findTargetLines 同口径，范围 (-90, 90)，87 度线判成 87 或 -87
		const double deg = (std::fabs(dx) > 1e-6)
			? std::atan(dy / dx) * 180.0 / CV_PI
			: 90.0;	// 像素完全垂直（没检出这段几乎不会发生）
		if (std::fabs(deg) >= 82.0 && std::fabs(deg) <= 92.0)
			best = L;
	}
	if (best > 0.5)
	{
		len = best;
		return true;
	}

	// 兜底：Hough 分组选出的两条 87° 线（交点用的那两条），长直线里没挑到时用它们
	for (int k = 0; k < 2; ++k)
	{
		const cv::Vec4i& seg = (k == 0) ? data.vertical_line : data.vertical_line2;
		if (seg[0] == 0 && seg[1] == 0 && seg[2] == 0 && seg[3] == 0) continue;
		const double L = std::hypot((double)seg[2] - seg[0], (double)seg[3] - seg[1]);
		if (L > 0.5)
		{
			len = L;
			return true;
		}
	}
	return false;
}

// UI 线程：取本帧 87° 直线长度；返回 false 表示本帧没测到
// seqOut 带出当前结果序号：序号长时间不变说明画面根本没在更新（预览没开/被停掉），
// 这种情况不能当成「检不到 87° 直线到头了」，要单独提示，否则会误判成焊接结束。
static bool GetLatestVert87Len(double& len, long long* seqOut = nullptr)
{
	std::lock_guard<std::mutex> rk(g_procResultLock);
	if (seqOut) *seqOut = g_procResultSeq;
	if (!g_procVertLenValid) return false;
	len = g_procVertLen;
	return true;
}

static void RequestProcessReset()
{
	g_procGen.fetch_add(1, std::memory_order_release);	// 代号加一，在路上的帧也算过期
	g_procResetRequest.store(true, std::memory_order_release);
}

// UI 线程调用：投递一帧，不等结果也不阻塞；处理不过来就覆盖旧帧
static long long SubmitProcessFrame(const cv::Mat& frame)
{
	if (frame.empty()) return 0;	// 空帧不投递，返回 0 表示没有排队
	std::lock_guard<std::mutex> lk(g_procJobLock);
	if (g_procJobPending.load(std::memory_order_relaxed))
		g_procDropCount.fetch_add(1, std::memory_order_relaxed);
	g_procJobGen = g_procGen.load(std::memory_order_acquire);	// 记下这帧属于哪一代
	g_procJobId = g_procJobSeq.fetch_add(1, std::memory_order_acq_rel) + 1;	// 这一帧的提交序号
	frame.copyTo(g_procJobFrame);	// 深拷贝：采集线程会复用缓冲
	g_procJobPending.store(true, std::memory_order_release);
	return g_procJobId;
}

// UI 线程调用：取最新结果；没有新结果返回 false，调用方直接跳过本次贴图
static bool TakeProcessResult(cv::Mat& display, cv::Point2d& p1, cv::Point2d& p2)
{
	std::lock_guard<std::mutex> rk(g_procResultLock);
	if (g_procResultSeq == g_procTakenSeq || g_procDisplay.empty())
		return false;
	g_procTakenSeq = g_procResultSeq;
	g_procDisplay.copyTo(display);
	p1 = g_procP1;
	p2 = g_procP2;
	return true;
}

// 需要「点」而不只是「图」的场合（标定取点）用这个：
// 投递自己的那一帧 -> 等图像处理线程算到它（或更新的帧）-> 取交点。
// 好处是 calc 用的是和实时预览同一个 g_videoTask（ROI 已锁定、历史点连续），
// 不会像另起一个 task 那样两套状态各跑各的、读数互相漂移。
// jobId 为 SubmitProcessFrame 的返回值；被更新的帧覆盖也算成功（那帧更新，不影响标定）。
// displayOut 非空时把这一帧的显示图（已画好 ROI / 交点）一并带出，标定期间由标定自己贴图。
static bool WaitProcessIntersection(long long jobId, cv::Point2d& p1, cv::Point2d& p2,
                                    DWORD timeoutMs = 2000, cv::Mat* displayOut = nullptr,
                                    double* x75Out = nullptr, bool* x75ValidOut = nullptr)
{
	if (jobId <= 0) return false;
	const DWORD t0 = GetTickCount();
	for (;;)
	{
		{
			std::lock_guard<std::mutex> rk(g_procResultLock);
			if (g_procResultJobId >= jobId)
			{
				p1 = g_procP1;
				p2 = g_procP2;
				if (x75Out) *x75Out = g_procX75;
				if (x75ValidOut) *x75ValidOut = g_procX75Valid;
				if (displayOut)
				{
					g_procDisplay.copyTo(*displayOut);
					g_procTakenSeq = g_procResultSeq;	// 这张图由标定贴出去了，别让 timer13 再贴一遍
				}
				return true;
			}
		}
		if (!g_procRunning.load(std::memory_order_acquire)) return false;
		if (GetTickCount() - t0 >= timeoutMs)
		{
			std::cout << "WaitProcessIntersection: 等待识别结果超时(jobId=" << jobId << ")" << std::endl;
			return false;
		}
		Sleep(1);
	}
}

// ---------------------------------------------------------------------------
// 给「图像显示」页（IDD_DIALOG1 / CPage3Dlg）的三个接口。
// 放在本文件是因为结果槽是这里的静态变量，页面只能通过这三个函数取图。
// ---------------------------------------------------------------------------
void LiveProc_SetOn(bool on)
{
	if (on)
	{
		std::lock_guard<std::mutex> rk(g_procResultLock);
		g_liveView.release();			// 丢掉打开之前的旧图，第一帧不会先闪一张陈图
		g_liveViewTaken = g_liveViewSeq;
	}
	g_liveProcOn.store(on, std::memory_order_relaxed);
	std::cout << "实时图像处理: " << (on ? "开启" : "关闭") << std::endl;
}

bool LiveProc_IsOn()
{
	return g_liveProcOn.load(std::memory_order_relaxed);
}

bool LiveProc_TakeView(cv::Mat& view, cv::Rect& roi, int& roiW, int& roiH, int& lines)
{
	std::lock_guard<std::mutex> rk(g_procResultLock);
	if (g_liveView.empty() || g_liveViewSeq == g_liveViewTaken)
		return false;
	g_liveView.copyTo(view);
	roi = g_liveRoi;
	roiW = g_liveRoiW;
	roiH = g_liveRoiH;
	lines = g_liveLines;
	g_liveViewTaken = g_liveViewSeq;
	return true;
}

// ---------------------------------------------------------------------------
// 组装实时视图：只输出骨架图，按原图尺寸，不做任何缩放。
//   「图像显示」页（IDD_DIALOG1）拿到这张图后 1:1 贴出去，这里一旦 resize 就等于压缩，
//   所以只能原样输出，缩放/平移全部交给 UI 端处理。
//   整幅预处理时骨架本身就是全幅；ROI 预处理时骨架只是条带，按 roi_region 贴回全幅画布，
//   保证输出永远是一张全幅图，尺寸不随 ROI 锁定与否而变化。
// 只在 g_liveProcOn 为真时由工作线程调用；不做任何业务判定，也不改 data。
// ---------------------------------------------------------------------------
static void BuildLiveProcView(const ImgData& data, cv::Mat& out)
{
	out.release();
	if (data.gray.empty() || data.binary.empty())
		return;	// 本帧没走预处理链路

	// 1) 取全幅骨架（图像显示页按 1:1 贴图，所以这里必须是整幅、原尺寸）
	//    - 整幅预处理（ROI 未锁）：data.skeleton 本身就是全幅，直接用
	//    - ROI 预处理：data.skeleton 只是条带，按 roi_region 贴回全幅画布。
	//      global_skeleton 是预处理贴好的一份，但整幅那一路不刷新它，可能留着上一帧的旧图，
	//      所以这里自己贴，避免看到过期内容。
	const cv::Mat& skelSrc = data.skeleton.empty() ? data.binary : data.skeleton;
	if (skelSrc.empty())
		return;

	const cv::Size frameSz = data.inputcolor.empty() ? skelSrc.size() : data.inputcolor.size();
	cv::Mat skel;
	if (skelSrc.cols == frameSz.width && skelSrc.rows == frameSz.height)
	{
		skel = skelSrc;	// 已经是全幅骨架
	}
	else
	{
		if (frameSz.width < skelSrc.cols || frameSz.height < skelSrc.rows)
			return;	// 画布比条带还小：这帧数据不自洽，丢掉
		skel = cv::Mat::zeros(frameSz, CV_8UC1);
		cv::Rect r(0, 0, skelSrc.cols, skelSrc.rows);
		if (!data.roi_region.empty())
		{
			r.x = data.roi_region.back().x;
			r.y = data.roi_region.back().y;
		}
		if (r.x < 0) r.x = 0;
		if (r.y < 0) r.y = 0;
		if (r.x + r.width > frameSz.width) r.width = frameSz.width - r.x;
		if (r.y + r.height > frameSz.height) r.height = frameSz.height - r.y;
		if (r.width <= 0 || r.height <= 0)
			return;
		skelSrc(cv::Rect(0, 0, r.width, r.height)).copyTo(skel(r));
	}

	// 2) 8U 单通道骨架 -> BGR（黑底白线），尺寸就是原图尺寸，后面全程不再缩放
	if (skel.channels() == 1)
		cv::cvtColor(skel, out, cv::COLOR_GRAY2BGR);
	else if (skel.channels() == 3)
		out = skel.clone();
	else if (skel.channels() == 4)
		cv::cvtColor(skel, out, cv::COLOR_BGRA2BGR);
	else
		out.release();
}

// 工作线程主体：所有图像计算都在这里，算完只交接结果
static void ProcThreadProc()
{
	while (g_procRunning.load(std::memory_order_relaxed))
	{
		if (g_procResetRequest.exchange(false))
		{
			std::lock_guard<std::mutex> lk(g_procJobLock);
			g_procJobFrame.release();
			g_procJobPending.store(false);
			g_videoData = ImgData();	// 清空上一轮的 ROI / 交点历史
			g_videoTask.Reset();
			std::lock_guard<std::mutex> rk(g_procResultLock);
			g_procDisplay.release();
			g_liveView.release();	// 实时视图也是上一轮的，一并丢掉
			g_procP1 = cv::Point2d(0, 0);
			g_procP2 = cv::Point2d(0, 0);
			g_procX75 = 0.0;
			g_procX75Valid = false;
			g_procVertLen = 0.0;
			g_procVertLenValid = false;
			++g_procResultSeq;			// 让 UI 丢掉重置之前的旧图
		}

		cv::Mat frame;
		long long jobGen = 0;
		long long jobId = 0;
		{
			std::lock_guard<std::mutex> lk(g_procJobLock);
			if (g_procJobPending.load(std::memory_order_acquire) && !g_procJobFrame.empty())
			{
				frame = g_procJobFrame;
				jobGen = g_procJobGen;
				jobId = g_procJobId;
				g_procJobPending.store(false, std::memory_order_release);
			}
		}
		if (frame.empty())
		{
			Sleep(3);	// 空闲让出 CPU，别空转
			continue;
		}

		cv::Mat display;
		try
		{
			// 重计算：预处理 / 细化 / Hough / ROI / 直线拟合
			g_videoTask.getIntersection(g_videoData, frame, cv::Point2d(0, 0));
			display = frame.clone();
			DrawVideoOverlay(display, g_videoData);	// 叠加层也在这里画，UI 只负责贴图
		}
		catch (const cv::Exception& e)
		{
			std::cout << "图像处理线程异常(cv): " << e.what() << std::endl;
			continue;	// 这一帧丢掉，线程不能死
		}
		catch (const std::exception& e)
		{
			std::cout << "图像处理线程异常: " << e.what() << std::endl;
			continue;
		}

		// 这帧是否已经被「重置」作废：作废就丢，不能把旧状态的结果发给 UI
		if (jobGen != g_procGen.load(std::memory_order_acquire))
			continue;

		double x75 = 0.0;
		const bool x75_valid = Get75DegXAtY(g_videoData, kVertSampleY, x75);

		double vlen = 0.0;							// 87° 直线检测长度：给「开始焊接」停判
		const bool vlen_valid = GetVert87LineLength(g_videoData, vlen);

		// 实时视图：开关关着就完全不做；拼图异常只丢这一张，不影响识别
		cv::Mat liveView;
		if (g_liveProcOn.load(std::memory_order_relaxed))
		{
			try
			{
				BuildLiveProcView(g_videoData, liveView);
			}
			catch (const cv::Exception& e)
			{
				std::cout << "实时图像处理视图异常: " << e.what() << std::endl;
				liveView.release();
			}
		}

		std::lock_guard<std::mutex> rk(g_procResultLock);
		g_procDisplay = display;
		g_procP1 = g_videoData.intersection;
		g_procP2 = g_videoData.intersection2;
		g_procX75 = x75;
		g_procX75Valid = x75_valid;
		g_procVertLen = vlen;
		g_procVertLenValid = vlen_valid;
		g_procResultJobId = jobId;	// 结果与提交序号配对，供标定这类「要等自己那帧」的调用方使用
		++g_procResultSeq;

		if (!liveView.empty())
		{
			g_liveView = liveView;
			g_liveRoi = g_videoData.roi_region.empty() ? cv::Rect() : g_videoData.roi_region.back();
			g_liveRoiW = g_videoData.gray.cols;
			g_liveRoiH = g_videoData.gray.rows;
			g_liveLines = (int)g_videoData.long_lines.size();
			g_liveViewSeq = g_procResultSeq;	// 与显示图同一序号，UI 拿一张就够
		}
	}
}

static void StartProcessThread()
{
	if (g_procRunning.exchange(true)) return;	// 已经在跑
	g_procThread = std::thread(ProcThreadProc);
}

static void StopProcessThread()
{
	if (!g_procRunning.exchange(false)) return;	// 没在跑
	if (g_procThread.joinable())
		g_procThread.join();	// 等当前这一帧算完再退出
}

// ---------------------------------------------------------------------------
// 标定期间「独占」预览定时器 13
// 标定自己会投帧（见 CalibrateVerti），timer13 同时开着两路会抢同一个信箱，
// 结果槽里的图也会被预览帧顶掉。所以标定开始时停掉 timer13，由标定自己贴图，
// 结束时恢复；只恢复「本来在跑」的，用户没开预览时不替他开。
// ---------------------------------------------------------------------------
static UINT g_previewTimerMs = 200;			// 预览定时器当前周期，SetTimer(13) 的两处同步更新
static bool g_previewResumePending = false;	// 标定停掉了预览，结束后需要恢复

static void PausePreviewTimer(CWnd* pWnd)
{
	if (!pWnd) return;
	if (pWnd->KillTimer(13))
		g_previewResumePending = true;	// KillTimer 返回非 0 说明本来就有定时器
}

static void ResumePreviewTimer(CWnd* pWnd)
{
	if (!pWnd || !g_previewResumePending) return;
	g_previewResumePending = false;
	pWnd->SetTimer(13, g_previewTimerMs, nullptr);	// 按原周期恢复
}

// 水平/竖直按钮的交点记录状态
static std::ofstream g_intersectionLog;
static int g_intersectionRecordAxis = 0;  // 0: 未记录，1: 水平，2: 竖直
static int g_intersectionFrameIndex = 0;
static void StopIntersectionRecord();
static void WriteIntersectionRecord(const cv::Point2d& p1, const cv::Point2d& p2);

// CPage1Dlg 对话框
#define M_PI 3.14169265
#define M_PI_2 M_PI/2.0
// MPC控制参数结构体
struct MPCConfig {
	double dt = 0.5;         // 控制周期（秒）
	double L = 210.0;         // 轮距（mm）
	double v_max = 14.0;      // 最大轮速（mm/s）
	double v_min = -14.0;     // 最小轮速（mm/s）
};
double m_x0 = 0.0,m_y0 = 0.0, m_theta0 = 0.0; // 初始角度

vector<pair<double, double>> runMPCController(const vector<pair<double, double>>& path, const MPCConfig& config, vector<double>& v1_history,  // 输出参数：左轮速度历史
	vector<double>& v2_history) {  // 输出参数：右轮速度历史
	vector<pair<double, double>> trajectory = { { m_x0, m_y0 } };
	// 清空历史记录
	//    v1_history.clear();
	//    v2_history.clear();
	// MPC主循环
	for (size_t i = 0; i < path.size() - 1; ++i) {
		// 计算目标点偏差
		const auto& target = path[i + 1];
		double dx = target.first - m_x0;
		double dy = target.second - m_y0;
		// 速度计算（核心公式）
		double v = sqrt(dx*dx + dy*dy) / config.dt;          // 线速度
		double theta_desired = atan2(dy, dx);                // 期望角度
		double w = (theta_desired - m_theta0) / config.dt;     // 角速度
		// 轮速转换公式
		double v1 = (2 * v - config.L*w) / 2;  // 左轮速度
		double v2 = (2 * v + config.L*w) / 2;  // 右轮速度
		// 速度限幅
		v1 = max(config.v_min, min(v1, config.v_max));//max(config.v_min, min(v1, config.v_max))
		v2 = max(config.v_min, min(v2, config.v_max));//max(config.v_min, min(v2, config.v_max))
		// 记录速度
		v1_history.push_back(v1);
		v2_history.push_back(v2);
		// 状态更新（运动学模型）
		double v_avg = (v1 + v2) / 2;
		w = (v2 - v1) / config.L;
		m_x0 += v_avg * cos(m_theta0) * config.dt;
		m_y0 += v_avg * sin(m_theta0) * config.dt;
		m_theta0 += w * config.dt;
		// 记录轨迹
		trajectory.emplace_back(m_x0, m_y0);
	}
	return trajectory;
}
// 辅助函数：生成等差数列
vector<double> linspace(double start, double end, int num) {
	vector<double> result(num);
	double step = (end - start) / (num - 1);
	for (int i = 0; i < num; ++i) {
		result[i] = start + i * step;
	}
	return result;
}
vector<double> v1_history, v2_history;
void MPCContor() {
	// 生成目标路径
	vector<pair<double, double>> path, path1, path2;
	//vector<double> x_values = linspace(0, 10, 50);
	// 直线段部分 (0,0)到(5,0)
	vector<double> x_line = linspace(0, 100, 20); // 前25个点
	for (double x : x_line) {
		path.emplace_back(x, 0.0);
	}
	// 1/4圆弧部分 (圆心(5,5), 半径5)
	vector<double> theta = linspace(3 * M_PI / 2, 2 * M_PI, 100); // 后25个点
	double R = 50.0, Cx = path.back().first, Cy = path.back().second+R;
	for (double t : theta) {
		double x = Cx + R*cos(t);
		double y = Cy + R*sin(t);
		path1.emplace_back(x, y);
	}
	vector<double> y_line = linspace(path1.back().second, path1.back().second +100, 20); // 前25个点
	for (double y : y_line) {
		path2.emplace_back(path1.back().first, y);
	}
	// 配置参数
	MPCConfig config;
	config.dt = 0.5;    // 可在此修改参数
	config.L = 210.0;
	// 执行MPC控制
	auto trajectory = runMPCController(path, config, v1_history, v2_history);
	m_x0 = path.back().first; m_y0 = path.back().second; m_theta0 = 0;//更新状态变量
	trajectory = runMPCController(path1, config, v1_history, v2_history);
	m_x0 = path1.back().first; m_y0 = path1.back().second; m_theta0 = M_PI_2;//更新状态变量
	trajectory = runMPCController(path2, config, v1_history, v2_history);
}

IMPLEMENT_DYNAMIC(CPage1Dlg, CDialogEx)

CPage1Dlg::CPage1Dlg(CWnd* pParent /*=NULL*/)	// CPage1Dlg 类的构造函数实现，用于初始化对话框对象的成员变量。
	: CDialogEx(IDD_Page1, pParent)
	, m_edit1(0.0)
	, m_edit2(0)
	, m_edit3(0)
	, m_edit4(0)
	, m_static1(_T(""))
	//新增代码----------------------------------
	, selfrotateangle(0)
	, m_speed(1.0)
	, Tread(210.0)
	, horitemp(0)
	, vertitemp(0)
	, LineDistance(0)// 控件IDC_EDIT7 (Edit Control)对应的变量
	, m_bLimitTest(FALSE)
	, m_lastLimitMask(0xFF)// 限位测试：初始置为「未记录」，首次读到触发即提示
	, m_vTopVertOut(0.0)
{
	StartCaptureThread();	// 采集线程：全程序唯一访问 cap 的地方
	StartProcessThread();	// 图像处理线程：识别 / Hough / 拟合都在这条线程上跑
	LoadCalibrationData();	// 载入上次标定的拟合数据：关机再启动后仍可直接初始复位
}

CPage1Dlg::~CPage1Dlg()
{
	StopProcessThread();	// 先停图像处理线程（它可能正在用采集帧）
	StopCaptureThread();	// 再停采集线程，最后让 cap 随全局对象析构
	//KillTimer(13);
}

//---------------------------------------------------------------------------
// Safe numeric DDX helpers.
// The wide-char _snwscanf_s (used by MFC as _sntscanf_s) in MSVC 14.0 does NOT
// stop at the terminating '\0'; it keeps scanning up to "count" characters.
// MFC's AfxTextFloatFormat / _Afx_DDX_TextWithFormat pass an UNINITIALIZED stack
// buffer, so leftover characters from the previous field get parsed too
// (e.g. vertical "0.3" leaves '3' behind, making horizontal "0" parse as 3).
// Use a zero-initialized buffer and _tcstod/_tcstol, which stop at '\0'.
//---------------------------------------------------------------------------
static void DDX_TextFloatSafe(CDataExchange* pDX, int nIDC, float& value)
{
	HWND hWnd = pDX->PrepareEditCtrl(nIDC);
	TCHAR sz[64] = { 0 };
	if (pDX->m_bSaveAndValidate)
	{
		::GetWindowText(hWnd, sz, _countof(sz));
		TCHAR* end = nullptr;
		double d = _tcstod(sz, &end);
		if (end == sz)
		{
			AfxMessageBox(AFX_IDP_PARSE_REAL);
			pDX->Fail();
		}
		value = (float)d;
	}
	else
	{
		_stprintf_s(sz, _countof(sz), _T("%.6g"), (double)value);
		::SetWindowText(hWnd, sz);
	}
}

static void DDX_TextDoubleSafe(CDataExchange* pDX, int nIDC, double& value)
{
	HWND hWnd = pDX->PrepareEditCtrl(nIDC);
	TCHAR sz[64] = { 0 };
	if (pDX->m_bSaveAndValidate)
	{
		::GetWindowText(hWnd, sz, _countof(sz));
		TCHAR* end = nullptr;
		double d = _tcstod(sz, &end);
		if (end == sz)
		{
			AfxMessageBox(AFX_IDP_PARSE_REAL);
			pDX->Fail();
		}
		value = d;
	}
	else
	{
		_stprintf_s(sz, _countof(sz), _T("%.15g"), value);
		::SetWindowText(hWnd, sz);
	}
}

static void DDX_TextIntSafe(CDataExchange* pDX, int nIDC, int& value)
{
	HWND hWnd = pDX->PrepareEditCtrl(nIDC);
	TCHAR sz[64] = { 0 };
	if (pDX->m_bSaveAndValidate)
	{
		::GetWindowText(hWnd, sz, _countof(sz));
		TCHAR* end = nullptr;
		long n = _tcstol(sz, &end, 10);
		if (end == sz)
		{
			AfxMessageBox(AFX_IDP_PARSE_INT);
			pDX->Fail();
		}
		value = (int)n;
	}
	else
	{
		_stprintf_s(sz, _countof(sz), _T("%d"), value);
		::SetWindowText(hWnd, sz);
	}
}

void CPage1Dlg::DoDataExchange(CDataExchange* pDX)	// CPage1Dlg 类的数据交换函数实现，用于将数据从对话框控件复制到成员变量或从成员变量复制到对话框控件。
{
	CDialogEx::DoDataExchange(pDX);
	DDX_TextFloatSafe(pDX, IDC_EDIT1, m_edit1);	// IDC_EDIT1 控件 <--> m_edit1 变量
	DDX_TextFloatSafe(pDX, IDC_EDIT2, m_edit2);
	DDX_TextFloatSafe(pDX, IDC_EDIT3, m_edit3);
	DDX_TextFloatSafe(pDX, IDC_EDIT4, m_edit4);
	DDX_Text(pDX, IDC_STATIC1, m_static1);
	DDX_TextDoubleSafe(pDX, IDC_EDIT8, selfrotateangle);
	DDX_TextDoubleSafe(pDX, IDC_EDIT9, horitemp);
	DDX_TextDoubleSafe(pDX, IDC_EDIT10, vertitemp);
	DDX_TextDoubleSafe(pDX, IDC_EDIT7, LineDistance);
	DDX_Check(pDX, IDC_CHECK_LIMIT_TEST, m_bLimitTest);	// 限位测试模式复选框
}

// 控件建立后立即读回上次保存的固定点（CaliData\fixed_point.txt），回填两个编辑框。
// 没有历史文件时什么都不做：编辑框留空、画面不画固定点，与首次运行表现一致。
BOOL CPage1Dlg::OnInitDialog()
{
	CDialogEx::OnInitDialog();

	LoadFixedPointData();

	return TRUE;	// 除非将焦点设置到控件，否则返回 TRUE
}

// CPage1Dlg 类的消息映射表实现，用于处理对话框的消息。
// BEGIN_MESSAGE_MAP宏定义了CPage1Dlg类的消息处理映射关系，告诉MFC框架当特定消息发生时应该调用哪个成员函数。
BEGIN_MESSAGE_MAP(CPage1Dlg, CDialogEx)
	ON_WM_SIZE()  // 窗口大小变化时，重新调整图片控件大小和位置
	ON_WM_TIMER()  // 定时器触发时的响应
	ON_BN_CLICKED(IDC_BUTTON1, &CPage1Dlg::OnBnClickedButton1)
	ON_BN_CLICKED(IDC_BUTTON3, &CPage1Dlg::OnBnClickedButton3)
	ON_BN_CLICKED(IDC_BUTTON4, &CPage1Dlg::OnBnClickedButton4)
	ON_BN_CLICKED(IDC_BUTTON5, &CPage1Dlg::OnBnClickedButton5)

	ON_BN_CLICKED(IDC_BUTTON10, &CPage1Dlg::OnBnClickedButton10)
	ON_BN_CLICKED(IDC_BUTTON9, &CPage1Dlg::OnBnClickedButton9)
	ON_BN_CLICKED(IDC_BUTTON11, &CPage1Dlg::OnBnClickedButton11)
	ON_BN_CLICKED(IDC_BUTTON13, &CPage1Dlg::OnBnClickedButton13)
	ON_BN_CLICKED(IDC_BUTTON14, &CPage1Dlg::OnBnClickedButton14)
	ON_BN_CLICKED(IDC_BUTTON15, &CPage1Dlg::OnBnClickedButton15)
	ON_BN_CLICKED(IDC_BUTTON16, &CPage1Dlg::OnBnClickedButton16)
	ON_BN_CLICKED(IDC_BUTTON17, &CPage1Dlg::OnBnClickedButton17)
	ON_BN_CLICKED(IDC_BUTTON18, &CPage1Dlg::OnBnClickedButton18)
	ON_BN_CLICKED(IDC_BUTTON19, &CPage1Dlg::OnBnClickedButton19)
	ON_BN_CLICKED(IDC_BUTTON_ANGLE_CALI, &CPage1Dlg::OnBnClickedButtonAngleCali)
	ON_BN_CLICKED(IDC_BUTTON20, &CPage1Dlg::OnBnClickedButton20)
	ON_BN_CLICKED(IDC_BUTTON6, &CPage1Dlg::OnBnClickedButton6)
	ON_BN_CLICKED(IDC_BUTTON7, &CPage1Dlg::OnBnClickedButton7)
	ON_BN_CLICKED(IDC_BUTTON21, &CPage1Dlg::OnBnClickedButton21)
	ON_BN_CLICKED(IDC_BUTTON_LOADVIDEO, &CPage1Dlg::OnBnClickedButtonLoadVideo)

	ON_EN_CHANGE(IDC_EDIT2, &CPage1Dlg::OnEnChangeEdit2)
	ON_EN_CHANGE(IDC_EDIT7, &CPage1Dlg::OnEnChangeEdit7)
	ON_STN_CLICKED(IDC_STATIC1, &CPage1Dlg::OnStnClickedStatic1)
	ON_EN_CHANGE(IDC_EDIT4, &CPage1Dlg::OnEnChangeEdit4)
	ON_EN_CHANGE(IDC_EDIT3, &CPage1Dlg::OnEnChangeEdit3)
	ON_EN_CHANGE(IDC_EDIT9, &CPage1Dlg::OnEnChangeEdit9)
	ON_EN_CHANGE(IDC_EDIT_FIXED_X, &CPage1Dlg::OnEnChangeEditFixedX)
	ON_EN_CHANGE(IDC_EDIT_FIXED_Y, &CPage1Dlg::OnEnChangeEditFixedY)
	ON_BN_CLICKED(IDC_CHECK_LIMIT_TEST, &CPage1Dlg::OnBnClickedCheckLimitTest)
	ON_BN_CLICKED(IDC_BUTTON_VERT_TEST, &CPage1Dlg::OnBnClickedButtonVertTest)
	ON_BN_CLICKED(IDC_BUTTON_HOUGH_LINE, &CPage1Dlg::OnBnClickedButtonHoughLine)
	ON_BN_CLICKED(IDC_BUTTON_INTER_LINE, &CPage1Dlg::OnBnClickedButtonInterLine)
	ON_BN_CLICKED(IDC_BUTTON_INTER_ANGLE, &CPage1Dlg::OnBnClickedButtonInterAngle)

	ON_BN_CLICKED(IDC_BUTTON_ROI_DEBUG, &CPage1Dlg::OnBnClickedButtonRoiDebug)
	ON_BN_CLICKED(IDC_BUTTON_FIXED_SET, &CPage1Dlg::OnBnClickedButtonFixedSet)
	ON_BN_CLICKED(IDC_BUTTON_TEST_DLG, &CPage1Dlg::OnBnClickedButtonTestDlg)
	ON_BN_CLICKED(IDC_BUTTON_ANGLE_CORR, &CPage1Dlg::OnBnClickedButtonAngleCorr)
	ON_BN_CLICKED(IDC_BUTTON_WELD_START, &CPage1Dlg::OnBnClickedButtonWeldStart)
END_MESSAGE_MAP()
// 日志写入接口
bool WriteToLogEnd(const CString& filePath, const CString& message){
	try {// 创建或打开文件（追加模式）
		CStdioFile file;
		UINT nOpenFlags = CFile::modeWrite | CFile::modeCreate | CFile::modeNoTruncate;
		if (!file.Open(filePath, nOpenFlags)) {
			return false;
		}	
		file.SeekToEnd();// 定位到文件末尾
		CString logEntry = message + _T("\r\n");// 构造带换行符的日志条目（Windows换行符\r\n）	
		file.WriteString(logEntry);// 写入日志内容
		file.Close();// 显式关闭文件（析构函数也会自动关闭）
		return true;
	}
	catch (CFileException* pEx) {
		// 错误处理（可扩展记录错误信息）
		pEx->Delete();  // 必须删除异常对象
		return false;
	}
}
CSerialPort Port1;//串口对象
CSerialPort Port2;//串口对象
Robot R1;//机器人对象

// ============================================================================
// 标定结果持久化 + 标定按钮统一询问
// ① 点击任一标定按钮先问“是否查看标定图？”，看图则结束；不看图再问“是否重新标定？”。
// ② 每次标定完成后把本次拟合系数和最新拟合图存到 exe 目录下的 CaliData\，
//    下次启动自动读回，竖直初始 / 水平初始 / 初始角度 / 初始焊点（初始复位）
//    直接沿用上一次的拟合方程，不必重新标定。
// 文件：CaliData\calibration.txt   三组拟合系数（各轴独立，标定哪轴只更新哪轴）
//       CaliData\fit_hori.png      水平标定最新拟合图
//       CaliData\fit_vert.png      竖直标定最新拟合图
//       CaliData\fit_angle.png     角度标定最新拟合图（另含 fit_angle_10.png 参考图）
// ============================================================================
static bool g_horiCaliValid = false;	// 本进程是否已有水平拟合系数（本次标定得到或上次遗留）
static bool g_vertiCaliValid = false;	// 同上，竖直
// 磁盘上是否已有一份可用的角度拟合数据。g_angleCaliValid 会在重新标定开始时被清掉，
// 用它单独记一份，避免一次失败的重标定把上次成功的角度数据在文件里标成无效。
static bool g_angleCaliStored = false;

// 水平标定的采样量版本：3 = 固定点到「y = 两交点连线中点纵坐标」的有符号像素距离，
// 2 = 固定点到 P1—P2 连线的垂直距离，1（无此键）= 旧版取 P1.x。
// 三者零点/量纲都不一样，旧系数不能沿用，载入时按这个值判掉。
static const int kHoriMetricDist = 3;

static const int kCaliAxisHori = 0;
static const int kCaliAxisVerti = 1;
static const int kCaliAxisAngle = 2;

// exe 所在目录：不依赖进程当前工作目录，从资源管理器或 VS 启动都指向同一份数据
static std::wstring GetExeDirW()
{
	wchar_t path[MAX_PATH] = { 0 };
	const DWORD n = ::GetModuleFileNameW(nullptr, path, MAX_PATH);
	if (n == 0 || n >= (DWORD)MAX_PATH) return std::wstring(L".");
	std::wstring full(path, n);
	const size_t pos = full.find_last_of(L"\\/");
	return (pos == std::wstring::npos) ? std::wstring(L".") : full.substr(0, pos);
}

static std::wstring GetCaliDirW()
{
	std::wstring dir = GetExeDirW() + L"\\CaliData";
	if (::CreateDirectoryW(dir.c_str(), nullptr) == FALSE &&
		::GetFileAttributesW(dir.c_str()) == INVALID_FILE_ATTRIBUTES)
	{
		// exe 目录不可写（例如放在只读共享目录）：退回进程当前目录，保证标定结果仍能落盘
		wchar_t cwd[MAX_PATH] = { 0 };
		if (::GetCurrentDirectoryW(MAX_PATH, cwd) > 0)
		{
			dir = std::wstring(cwd) + L"\\CaliData";
			::CreateDirectoryW(dir.c_str(), nullptr);
		}
	}
	return dir;
}

static std::wstring GetCaliFileW() { return GetCaliDirW() + L"\\calibration.txt"; }
static std::wstring GetCaliImageW(const wchar_t* name) { return GetCaliDirW() + L"\\" + name; }

// 去掉首尾空白（含 \r），用于解析 key=value
static std::string TrimAscii(const std::string& s)
{
	const size_t b = s.find_first_not_of(" \t\r\n");
	if (b == std::string::npos) return std::string();
	const size_t e = s.find_last_not_of(" \t\r\n");
	return s.substr(b, e - b + 1);
}

// 把 plotLinearFit 写在当前目录的拟合图复制一份到 CaliData\（同名覆盖，作为“最新拟合图”）
static bool PersistFitImage(const wchar_t* name)
{
	if (::CopyFileW(name, GetCaliImageW(name).c_str(), FALSE) == FALSE)
	{
		std::cout << "拟合图复制到 CaliData 失败（当前目录未生成拟合图）" << std::endl;
		return false;
	}
	return true;
}

// 启动时调用：把上次保存的拟合系数写回 R1，并置好各轴的有效标志
void CPage1Dlg::LoadCalibrationData()
{
	std::ifstream in(GetCaliFileW().c_str());
	if (!in.is_open())
	{
		std::cout << "没有历史标定数据(CaliData\\calibration.txt)，初始复位需先完成标定" << std::endl;
		return;
	}

	double ha = 0.0, hb = 0.0, va = 0.0, vb = 0.0, aa = 0.0, ab = 0.0;
	bool hValid = false, vValid = false, aValid = false;
	int hMetric = 0;	// 水平标定的采样量版本，见 kHoriMetricDist

	std::string line;
	while (std::getline(in, line))
	{
		line = TrimAscii(line);
		if (line.empty() || line[0] == '#') continue;
		const size_t eq = line.find('=');
		if (eq == std::string::npos) continue;
		const std::string key = TrimAscii(line.substr(0, eq));
		const std::string val = TrimAscii(line.substr(eq + 1));

		if (key == "hori_valid")       hValid = (std::atoi(val.c_str()) != 0);
		else if (key == "hori_a")      ha = std::atof(val.c_str());
		else if (key == "hori_metric") hMetric = std::atoi(val.c_str());
		else if (key == "hori_b")      hb = std::atof(val.c_str());
		else if (key == "verti_valid") vValid = (std::atoi(val.c_str()) != 0);
		else if (key == "verti_a")     va = std::atof(val.c_str());
		else if (key == "verti_b")     vb = std::atof(val.c_str());
		else if (key == "angle_valid") aValid = (std::atoi(val.c_str()) != 0);
		else if (key == "angle_a")     aa = std::atof(val.c_str());
		else if (key == "angle_b")     ab = std::atof(val.c_str());
	}
	in.close();

	// 采样量换过几版（P1.x → 连线垂距 → 连线中点水平线距离），旧系数不可比，直接作废
	if (hValid && hMetric != kHoriMetricDist)
	{
		std::cout << "水平标定数据是旧采样量拟合的，与当前(固定点到 y=两交点中点纵坐标 的距离)不兼容，已忽略，请重新做水平标定" << std::endl;
		hValid = false;
	}

	// 只有标定过的轴才覆盖：缺失的轴保持 0，界面行为与首次运行一致
	if (hValid) { R1.Hori_a = ha;  R1.Hori_b = hb;  g_horiCaliValid = true; }
	if (vValid) { R1.Verti_a = va; R1.Verti_b = vb; g_vertiCaliValid = true; }
	if (aValid) { R1.Angle_a = aa; R1.Angle_b = ab; g_angleCaliValid = true; }
	if (aValid) g_angleCaliStored = true;

	std::cout << "已载入上次标定数据: 水平" << (hValid ? "有效" : "无")
		<< "(a=" << R1.Hori_a << ", b=" << R1.Hori_b << ")"
		<< " 竖直" << (vValid ? "有效" : "无")
		<< "(a=" << R1.Verti_a << ", b=" << R1.Verti_b << ")"
		<< " 角度" << (aValid ? "有效" : "无")
		<< "(a=" << R1.Angle_a << ", b=" << R1.Angle_b << ")" << std::endl;
}

// 每次标定完成后调用：覆盖写入三轴拟合数据（未标定的轴沿用内存中的旧值）
void CPage1Dlg::SaveCalibrationData()
{
	std::ofstream out(GetCaliFileW().c_str(), std::ios::out | std::ios::trunc);
	if (!out.is_open())
	{
		std::cout << "标定数据保存失败（CaliData 目录不可写）" << std::endl;
		return;
	}

	const time_t now = ::time(nullptr);
	tm tmv = {};
	localtime_s(&tmv, &now);
	char stamp[32] = { 0 };
	std::strftime(stamp, sizeof(stamp), "%Y-%m-%d %H:%M:%S", &tmv);

	out << "# 18RobotControl 标定结果：每次标定完成后自动覆盖，程序启动时自动载入\n";
	out << "saved_at=" << stamp << "\n";
	out << std::setprecision(12);
	out << "hori_valid=" << (g_horiCaliValid ? 1 : 0) << "\n";
	out << "hori_metric=" << kHoriMetricDist << "\n";	// 采样量版本：3 = 固定点到连线中点水平线距离
	out << "hori_a=" << R1.Hori_a << "\n";
	out << "hori_b=" << R1.Hori_b << "\n";
	out << "hori_n=" << R1.HoriPoints.size() << "\n";
	out << "verti_valid=" << (g_vertiCaliValid ? 1 : 0) << "\n";
	out << "verti_a=" << R1.Verti_a << "\n";
	out << "verti_b=" << R1.Verti_b << "\n";
	out << "verti_n=" << R1.VertiPoints.size() << "\n";
	out << "angle_valid=" << ((g_angleCaliValid || g_angleCaliStored) ? 1 : 0) << "\n";
	out << "angle_a=" << R1.Angle_a << "\n";
	out << "angle_b=" << R1.Angle_b << "\n";
	out << "angle_n=" << R1.AnglePix.size() << "\n";
	out << "# 最新拟合图（与本文件同目录）\n";
	out << "hori_img=fit_hori.png\n";
	out << "verti_img=fit_vert.png\n";
	out << "angle_img=fit_angle.png\n";
	out << "# 本次参与拟合的数据点（x,y），只作留档，载入时忽略\n";
	for (size_t i = 0; i < R1.HoriPoints.size() && i < R1.HoriDis.size(); ++i)
		out << "hori_point=" << R1.HoriPoints[i] << "," << R1.HoriDis[i] << "\n";
	for (size_t i = 0; i < R1.VertiPoints.size() && i < R1.VertiDis.size(); ++i)
		out << "verti_point=" << R1.VertiPoints[i] << "," << R1.VertiDis[i] << "\n";
	for (size_t i = 0; i < R1.AnglePix.size() && i < R1.AngleRobot.size(); ++i)
		out << "angle_point=" << R1.AnglePix[i] << "," << R1.AngleRobot[i] << "\n";
	out.flush();

	std::cout << "标定数据已保存(" << stamp << "): Hori a=" << R1.Hori_a << " b=" << R1.Hori_b
		<< " | Verti a=" << R1.Verti_a << " b=" << R1.Verti_b
		<< " | Angle a=" << R1.Angle_a << " b=" << R1.Angle_b << std::endl;
}

// 显示该轴最新拟合图（从 CaliData 读回，支持中文安装路径）；没有图时返回 false
bool CPage1Dlg::ShowLatestFitImage(int axis)
{
	const wchar_t* file = L"fit_hori.png";
	const char*    title = "Hori Fit";
	if (axis == kCaliAxisVerti) { file = L"fit_vert.png";  title = "Verti Fit"; }
	else if (axis == kCaliAxisAngle) { file = L"fit_angle.png"; title = "Angle Fit"; }

	std::ifstream in(GetCaliImageW(file).c_str(), std::ios::binary);
	if (!in.is_open()) return false;
	in.seekg(0, std::ios::end);
	const std::streamoff len = in.tellg();
	if (len <= 0) { in.close(); return false; }
	in.seekg(0, std::ios::beg);
	std::vector<uchar> buf(static_cast<size_t>(len));
	in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(len));
	const bool readOk = (in.gcount() == len);
	in.close();
	if (!readOk) return false;

	cv::Mat img;
	try
	{
		img = cv::imdecode(buf, cv::IMREAD_COLOR);
		if (img.empty()) return false;

		// 窗口名与标定结束时 plotLinearFit 用的一致：再次查看只是在同一窗口刷新
		cv::imshow(title, img);
		cv::waitKey(1);
	}
	catch (const cv::Exception& e)
	{
		std::cout << "显示标定图失败: " << e.what() << std::endl;
		return false;
	}
	std::cout << "已显示最新标定图: " << title << " (" << img.cols << "x" << img.rows << ")" << std::endl;
	return true;
}

// 所有标定按钮的统一入口询问：
//   是否查看标定图？ 是 → 显示该轴最新拟合图，本次不标定
//                    否 → 是否重新标定？ 是 → 返回 true 继续原有标定流程；否 → 返回 false 直接退出
// 该轴还没有拟合图（首次标定）时先提示一句，再照常问“是否重新标定？”，避免按钮变成死路。
bool CPage1Dlg::AskCalibrationAction(int axis, LPCTSTR axisName)
{
	if (MessageBox(_T("是否查看标定图？"), axisName, MB_YESNO | MB_ICONQUESTION) == IDYES)
	{
		if (ShowLatestFitImage(axis))
			return false;
		MessageBox(_T("尚未生成该轴的标定图，请先完成一次标定。"),
			axisName, MB_OK | MB_ICONINFORMATION);
	}
	return MessageBox(_T("是否重新标定？"), axisName, MB_YESNO | MB_ICONQUESTION) == IDYES;
}

// CPage1Dlg 消息处理程序
void CPage1Dlg::OnBnClickedButton1(){
	UpdateData(1);	// 从控件读取数据到变量,读取控件数据
	CString str;
	if (!Port1.InitPort(5, 115200)) {//打开串口1,波特率921600
		AfxMessageBox(_T("打开串口失败"));
		return;
	}
	if (!Port2.InitPort(6,921600)) {//打开串口1,波特率921600
		AfxMessageBox(_T("打开串口失败"));
		return;
	}
	else {
		if (!Port2.OpenListenThread()) {//打开监听线程
			AfxMessageBox(_T("打开串口监听失败"));
			return;
		}
	}
	AfxMessageBox(_T("打开串口OK"));
	str.Format(_T("%s%d"), str, __cplusplus);
	//AfxMessageBox(str);
	QueryPerformanceFrequency(&m_frequency);  // 获取高精度计时器频率

	UpdateData(0);	// 从变量设置控件显示值,更新控件显示
}

int datCount = 0;
bool H_end_flag = false;//水平末端标志位
bool V_end_flag = false;//竖直末端标志位
bool H_over = false;//水平滑块初始位置调整完成标志位
void CPage1Dlg::RobotInit() {// 初始位置归零：先水平（撞后限位→伸出30mm），再竖直（升到上限位→向下回缩35mm）
	//防止串口断开
	if (Port1.InitPort(5, 115200)||Port2.InitPort(6, 921600)) {//判断串口是否打开
		AfxMessageBox(_T("打开串口失败"));
		return;
	}
	R1.ClearAllV();          //清空所有电机线速度
	if (!H_over)
	{
		R1.LinearV[Hori] = (H_end_flag ? 2.0 : -2.0);//mm/s
		if (!H_end_flag) {//没到末端，判断位置
						  //采样限位开关
			unsigned char LimitSwitch;//开关：（后，中，前，上，下）
			Port2.Sample(2);//采样限位开关
			while (!Port2.c_Recvd) Sleep(5);//等待采样完成
			Port2.c_Recvd = false;
			unsigned short UsDigital;//接收到的超声波数字量
			if (process_data(Port2.data, NULL, NULL, &UsDigital, &LimitSwitch)<1)//超声波数据为1
				return;//处理超声波及开关
			R1.Switch2Position(LimitSwitch);//获取位置信息
											//判断机器人位置
			if (!R1.Position[Back])// 水平滑块顶到后限位（Position[0] 即 Back）
			{
				H_end_flag = true;//末端标志位置为true
				R1.Position[Back] = true;
			}
		}
		else if (R1.updata_hori_status()) {// 已到后限位，判断定距伸出是否到达 TargetHoriOutInitial(30mm)
			H_end_flag = false;//末端标志位置为false
			R1.ClearAllV();          //清空所有电机线速度
			R1.V2PSC();              //更新速度到PSC
			Port1.MotorCtrl(R1.PSC);//发送控制信号
			//KillTimer(2);//关闭定时器
			//return;
			//修改成以下
			H_over = true;
		}
		UpdateData(TRUE);
		// 将 bool 和 double 类型转换为字符串
		CString strEndFlag = H_end_flag ? _T("True") : _T("False");
		CString strLinearV;
		strLinearV.Format(_T("%.2f"), R1.LinearV[Hori]);  // 格式化为小数点后两位
														  // 将它们拼接成一个字符串
		m_static1.Format(_T("H_end_flag: %s, R1.LinearV[Hori]: %s"), strEndFlag, strLinearV);

		UpdateData(FALSE);
		R1.V2PSC();              //更新速度到PSC
		Port1.MotorCtrl(R1.PSC);//发送控制信号
	}
	if(H_over)
	{
		// 竖直段两阶段：① 上升顶到上限位 ② 从上限位向下回缩 TargetVertOutInitial(35mm)
		// 方向约定（同 Verti_Move）：LinearV[Vert] 为负 => VertOut 增加 => 上升；
		//                         LinearV[Vert] 为正 => VertOut 减少 => 下降

		if (!V_end_flag) {// 阶段一：上升，等待上限位信号
			R1.LinearV[Vert] = -1;	//负速度 = 上升
			// 与旧版一致：第一阶段不积分 VertOut，到顶时的值作为第二阶段回缩的基准
			// 采样限位开关
			unsigned char LimitSwitch;//开关：（后，中，前，上，下）
			Port2.Sample(2);//采样限位开关
			while (!Port2.c_Recvd) Sleep(5);//等待采样完成
			Port2.c_Recvd = false;
			unsigned short UsDigital;//接收到的超声波数字量
			if (process_data(Port2.data, NULL, NULL, &UsDigital, &LimitSwitch)<1)//超声波数据为1
				return;//处理超声波及开关
			R1.Switch2Position(LimitSwitch);//获取位置信息
											//判断机器人位置
			if (!R1.Position[Up])// 竖直滑块顶到上位限位（Position[3] 即 Up，对应 PA4 / 原理图 UP）
			{
				V_end_flag = true;//末端标志位置为true
				R1.Position[Up] = true;
				m_vTopVertOut = R1.VertOut;// 记录到顶位置，作为向下回缩 35mm 的基准

				// 到顶后立即停机，避免本 tick 末尾再下发一次上升速度、继续顶住限位
				R1.ClearAllV();          //清空所有电机线速度
				R1.V2PSC();              //更新速度到PSC
				Port1.MotorCtrl(R1.PSC);//发送控制信号（全零）
				return;
			}
		}
		else {// 阶段二：从上限位向下回缩 TargetVertOutInitial(35mm)
			R1.LinearV[Vert] = 1;		//正速度 = 下降
			R1.updata_verti_status();	//仅用于推进 VertOut 积分；其返回值按绝对阈值判断，此处不采用
			// 相对到顶基准下降 25mm 即停。
			// 不能加 VertOut<=0 的兜底：到顶时基准仍是 0，第一拍积分到 -0.125 就会误判到位。
			if (R1.VertOut >= R1.TargetVertOutInitial) {
				V_end_flag = false;//末端标志位置为false
				R1.ClearAllV();          //清空所有电机线速度
				R1.V2PSC();              //更新速度到PSC
				Port1.MotorCtrl(R1.PSC);//发送控制信号
				KillTimer(2);//关闭定时器
				H_over = false;
				return;
			}
		}
		UpdateData(TRUE);
		// 将 bool 和 double 类型转换为字符串
		CString strEndFlag = V_end_flag ? _T("True") : _T("False");
		CString strLinearV;
		strLinearV.Format(_T("%.2f"), R1.LinearV[Vert]);  // 格式化为小数点后两位
														  // 将它们拼接成一个字符串
		m_static1.Format(_T("V_end_flag: %s, R1.LinearV[Vert]: %s"), strEndFlag, strLinearV);

		UpdateData(FALSE);
		R1.V2PSC();              //更新速度到PSC
		Port1.MotorCtrl(R1.PSC);//发送控制信号
	}
}
//急停
void CPage1Dlg::OnBnClickedButton3(){
	Port1.MotorCtrl(0, 0, 0, 0);  // 所有电机速度为0
	g_caliVertHoughOverlay.store(false);
	KillTimer(2);
	KillTimer(3);
	KillTimer(5);
	KillTimer(6);
	KillTimer(7);
	KillTimer(9);
	KillTimer(10);
	KillTimer(11);
	KillTimer(13);
	g_previewResumePending = false;	// 急停是用户主动停止：标定收尾时不要把预览再打开
	KillTimer(14);
	KillTimer(15);                                  // 限位测试监视一并停止
	KillTimer(16);                                  // 角度标定分段旋转
	KillTimer(17);                                  // 初始角度回零旋转
	KillTimer(18);                                  // 开始焊接行走
	g_weldRunning.store(false);                     // 复位焊接状态，按钮文字下次重新摆正
	g_weldRefLen = 0.0;
	g_weldShortCount = 0;
	g_weldLostCount = 0;
	SetDlgItemText(IDC_BUTTON_WELD_START, _T("开始焊接"));
	RestoreAngleCaliSpeed(m_speed);                 // 急停时恢复角度标定临时轮速
	CheckDlgButton(IDC_CHECK_LIMIT_TEST, BST_UNCHECKED);
	m_bLimitTest = FALSE;
	if (g_videoFileCap.isOpened())
		g_videoFileCap.release();
	// 急停：若已有视频帧缓存，之后“直线方程显示”使用急停瞬间的帧
	if (!g_lastVideoFrame.empty())
		g_useFrozenFrame = true;
	StopIntersectionRecord();
}

double X0 = 0.0;
double X0Target = 0.0;
//单电机控制
void CPage1Dlg::OnBnClickedButton4(){
	KillTimer(2);

	UpdateData(TRUE);
	unsigned short VertSpeed = 0, HorSpeed = 0, LeftSpeed = 0, RightSpeed = 0;
	//左轮
	if (m_edit1 >= 5.6 || m_edit1 <= -5.6)
	{
		MessageBox(TEXT("左轮速度超过设置范围"));
	}
	else if (m_edit1<0)
	{
		LeftSpeed = -R1.W2PSC(-m_edit1);
	}
	else
	{
		LeftSpeed = R1.W2PSC(m_edit1);
	}
	//右轮
	if (m_edit2 >= 5.6 || m_edit2 <= -5.6)
	{
		MessageBox(TEXT("右轮速度超过设置范围"));
	}
	else if (m_edit2 < 0)
	{
		RightSpeed = -R1.W2PSC(-m_edit2);
	}
	else
	{
		RightSpeed = R1.W2PSC(m_edit2);
	}
	//竖直
	if (m_edit3 >= 5.9 || m_edit3 <= -5.9)
	{
		MessageBox(TEXT("竖直速度超过设置范围"));
	}
	else if (m_edit3 < 0)
	{
		VertSpeed = -R1.W2PSC(m_edit3);
	}
	else
	{
		VertSpeed = R1.W2PSC(-m_edit3);
	}
	//水平
	if (m_edit4 >= 4.9 || m_edit4 <= -4.9)
	{
		MessageBox(TEXT("水平速度超过设置范围"));
	}
	else if (m_edit4 < 0)
	{
		HorSpeed = -R1.W2PSC(-m_edit4);
	}
	else
	{
		HorSpeed = R1.W2PSC(m_edit4);
	}
	Port1.MotorCtrl(VertSpeed, HorSpeed, LeftSpeed, RightSpeed);
	char dat[100];
	std::snprintf(dat, sizeof(dat), "Angle:%.2f\nVertDis:%.2f\nHoriDis:%.2f\nX0:%.2f", R1.AngleOut, R1.VertOut, R1.HoriOut, X0);
	m_static1 = dat;
	GetDlgItem(IDC_STATIC1)->SetWindowText(m_static1);
	UpdateData(FALSE);
}
//初始位置复位
void CPage1Dlg::OnBnClickedButton5(){
	// TODO: 在此添加控件通知处理程序代码

	R1.HoriOut = 0.0;	// 初始复位先清零，用于updata_hori_status()和updata_verti_status()
	R1.VertOut = 0.0;
	m_vTopVertOut = 0.0;	// 竖直段到顶基准复位

	SetTimer(2, 250, nullptr);  // 第一个参数是定时器 ID，第二个参数是间隔时间（毫秒）
	H_end_flag = false;
	V_end_flag = false;
	H_over = false;
}


double Wheel = 0.0;
// 写入日志
void UsLogWrite(char dat[], unsigned int num) {//log
	std::ofstream outputFile("CtrlLog.txt", std::ios::app);
	if (!outputFile.is_open()) {  // 检查文件是否成功打开
		return;  // 返回错误代码，表示打开文件失败
	}
	outputFile.write(dat, num);
	outputFile.close();  // 确保文件正常关闭
}
void Us() {
	if (Port1.InitPort(4, 115200) || Port2.InitPort(8, 921600)) {//判断串口是否打开
		AfxMessageBox(_T("打开串口失败"));
		return;
	}
	unsigned char LimitSwitch;//开关：（后，中，前，上，下）
	Port2.Sample(2);//采样限位开关
	while (!Port2.c_Recvd) Sleep(1);//等待采样完成
	Port2.c_Recvd = false;
	unsigned short UsDigital;//接收到的超声波数字量
	process_data(Port2.data, NULL, NULL, &UsDigital, &LimitSwitch);//处理超声波及开关
	double UsAnalog;
	UsAnalog = ADCToAnalog(UsDigital, 40.0 / 13.0);//转换超声波数据，需要输入超声波比值,此处转换为输出模拟电压
	//R1.Analog2Distance(UsAnalog);
	Wheel += R1.LinearV[Left] * R1.t;
	if (UsAnalog < 2.5) {
		R1.LinearV[Left] = 0.0;
		R1.LinearV[Right] = 0.0;
	}
	else {
		R1.LinearV[Left] = 4.0;
		R1.LinearV[Right] = 4.0;
	}
	R1.V2PSC();              //更新速度到PSC
	Port1.MotorCtrl(R1.PSC);
	char dat[100];
	unsigned int num;
	num = std::snprintf(dat, sizeof(dat), "AD: %d, Us: %.2f, Wh: %.2f\n"
		, UsDigital, UsAnalog, Wheel);
	UsLogWrite(dat,num);
}

// 调试用：把竖直标定实际使用的 75° 斜线画到画面上。
// 优先画 P1 的精修线（final_lines1[1]），精修失败时 task 已回填 Hough 线；
// 并标出它与参考行 y=kVertSampleY（图像底边）的交点横坐标。
static void DrawVertCali75DegLine(cv::Mat& img, const ImgData& data)
{
	LineEquation eq;
	if (!GetVertCali75Line(data, eq)) {
		cv::putText(img, "No 75deg line", cv::Point(8, 24),
			cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
		return;
	}

	// 蓝色粗线：标定实际使用的 75° 线（精修优先）
	if (eq.is_vertical) {
		cv::line(img, cv::Point(cvRound(eq.x0), 0),
			cv::Point(cvRound(eq.x0), img.rows - 1),
			cv::Scalar(255, 0, 0), 2, cv::LINE_AA);
	}
	else if (std::fabs(eq.a) > 1e-6) {
		const int yTop = 0, yBot = img.rows - 1;
		cv::Point pTop(cvRound((yTop - eq.b) / eq.a), yTop);
		cv::Point pBot(cvRound((yBot - eq.b) / eq.a), yBot);
		cv::line(img, pTop, pBot, cv::Scalar(255, 0, 0), 2, cv::LINE_AA);	// BGR 蓝
		cv::putText(img, "75deg final", cv::Point(8, 24),
			cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 0, 0), 1, cv::LINE_AA);
	}

	// 参考行 + 交点：y=480 在图像底边之外，画在最后一行并注明
	const int yRefRow = img.rows - 1;
	cv::line(img, cv::Point(0, yRefRow), cv::Point(img.cols - 1, yRefRow),
		cv::Scalar(0, 255, 255), 1, cv::LINE_AA);

	double x75 = 0.0;
	if (Get75DegXAtY(data, kVertSampleY, x75) &&
		x75 > -img.cols && x75 < 2.0 * img.cols) {
		const cv::Point pt(cvRound(x75), yRefRow);
		cv::circle(img, pt, 5, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
		char text[64];
		std::snprintf(text, sizeof(text), "x@y=480 = %.2f", x75);
		cv::putText(img, text, cv::Point(8, yRefRow - 8),
			cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
	}
}

// 用户固定点叠加层：画 y = 固定点 y 的水平参考线，并在 (x, y) 处标出固定点。
// 坐标为原图像素坐标（与识别、标定使用的是同一坐标系），超出画面时不画。
static void DrawFixedPointOverlay(cv::Mat& img)
{
	const int fx = g_fixedPointX.load(std::memory_order_relaxed);
	const int fy = g_fixedPointY.load(std::memory_order_relaxed);
	if (fy < 0 || fy >= img.rows)
		return;

	const cv::Scalar color(0, 165, 255);	// BGR 橙色，避免与 ROI(绿)/P1(黄)/P2(品红) 混淆
	cv::line(img, cv::Point(0, fy), cv::Point(img.cols - 1, fy),
		color, 1, cv::LINE_AA);

	char text[64];
	if (fx >= 0 && fx < img.cols) {
		cv::drawMarker(img, cv::Point(fx, fy), color, cv::MARKER_CROSS,
			16, 1, cv::LINE_AA);
		std::snprintf(text, sizeof(text), "fixed (%d, %d)", fx, fy);
	}
	else {
		std::snprintf(text, sizeof(text), "fixed y=%d", fy);
	}
	const int ty = (fy > 14) ? (fy - 6) : (fy + 16);
	cv::putText(img, text, cv::Point(8, ty), cv::FONT_HERSHEY_SIMPLEX,
		0.5, color, 1, cv::LINE_AA);
}

// 固定点到「y = 两交点连线中点纵坐标」的水平像素距离（有符号）。水平标定 / 水平初始都用它：
// 相机固定、工件水平移动时，两个交点整体平移，连线中点的 y 随位移线性变化；
// 只取纵向距离，焊缝自身的倾角变化不会再像垂距那样摊进采样量里。
// 符号取 fixed.y - midY：正值表示固定点在连线中点下方（图像 y 向下）。
// 不能取绝对值 —— 绝对距离在过零点折返，没法做线性拟合。
static bool FixedPointMidYDist(const cv::Point2d& p1, const cv::Point2d& p2,
	const cv::Point2d& fixed, int imgW, int imgH, double& dist)
{
	if (!(p1.x > 0 && p1.y > 0 && p1.x < imgW && p1.y < imgH)) return false;
	if (!(p2.x > 0 && p2.y > 0 && p2.x < imgW && p2.y < imgH)) return false;

	dist = fixed.y - (p1.y + p2.y) * 0.5;	// 固定点 y 到连线中点 y 的有符号差
	return std::isfinite(dist);
}

// 调试用：画出两交点连线，并标出固定点到「y = 连线中点纵坐标」的竖直距离（就是水平标定的采样量）。
// 由「两交点连线」按钮切换，只在预览叠加层里画，不参与任何计算。
static void DrawIntersectionConnLine(cv::Mat& img, const ImgData& data)
{
	const cv::Point2d p1 = data.intersection;
	const cv::Point2d p2 = data.intersection2;
	if (!(p1.x > 0 && p1.y > 0 && p1.x < img.cols && p1.y < img.rows) ||
		!(p2.x > 0 && p2.y > 0 && p2.x < img.cols && p2.y < img.rows))
	{
		cv::putText(img, "No P1/P2 line", cv::Point(8, 44),
			cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
		return;
	}

	const cv::Scalar color(255, 255, 0);	// BGR 青色：避开 ROI 绿 / P1 黄 / P2 品红 / 固定点橙
	const cv::Point a(cvRound(p1.x), cvRound(p1.y));
	const cv::Point b(cvRound(p2.x), cvRound(p2.y));
	cv::line(img, a, b, color, 2, cv::LINE_AA);

	// 两端加短横标记，缩略图下也能看清连线端点
	const int tick = 6;
	cv::line(img, a + cv::Point(-tick, 0), a + cv::Point(tick, 0), color, 1, cv::LINE_AA);
	cv::line(img, b + cv::Point(-tick, 0), b + cv::Point(tick, 0), color, 1, cv::LINE_AA);

	const double dx = p2.x - p1.x;
	const double dy = p2.y - p1.y;
	const double len2 = dx * dx + dy * dy;
	if (len2 > 1e-9)
	{
		// 中点标倾角：确认这条线就是角度标定用的那条
		const cv::Point mid(cvRound((p1.x + p2.x) * 0.5), cvRound((p1.y + p2.y) * 0.5));
		const double ang = std::atan2(dy, dx) * 180.0 / CV_PI;
		char angText[64];
		std::snprintf(angText, sizeof(angText), "P1-P2 %.2f deg", ang);
		cv::putText(img, angText, mid + cv::Point(8, -8), cv::FONT_HERSHEY_SIMPLEX,
			0.5, color, 1, cv::LINE_AA);
	}

	// 固定点 → 连线中点水平线：直接把水平标定的采样量显示出来
	const int fx = g_fixedPointX.load(std::memory_order_relaxed);
	const int fy = g_fixedPointY.load(std::memory_order_relaxed);
	double dist = 0.0;
	if (fx >= 0 && fy >= 0 &&
		FixedPointMidYDist(p1, p2, cv::Point2d(fx, fy), img.cols, img.rows, dist))
	{
		const int midY = cvRound((p1.y + p2.y) * 0.5);

		// 中点水平线：横跨整幅图，一眼看出固定点在这条线的上面还是下面
		cv::line(img, cv::Point(2, midY), cv::Point(img.cols - 3, midY), color, 1, cv::LINE_AA);
		cv::circle(img, cv::Point(cvRound((p1.x + p2.x) * 0.5), midY), 3, color, -1, cv::LINE_AA);

		// 固定点到这条水平线的竖直连线，长度就是采样距离
		cv::line(img, cv::Point(fx, fy), cv::Point(fx, midY), color, 1, cv::LINE_AA);
		cv::circle(img, cv::Point(fx, midY), 3, color, -1, cv::LINE_AA);

		char distText[96];
		std::snprintf(distText, sizeof(distText), "d(midY) = %+.2f px", dist);
		const int ty2 = (fy > 20) ? (fy - 10) : (fy + 20);
		cv::putText(img, distText, cv::Point(fx + 8, ty2), cv::FONT_HERSHEY_SIMPLEX,
			0.5, color, 1, cv::LINE_AA);
	}
}

// 前置声明：定义在角度标定代码段（IntersectionPairAngle 之后），这里先引用
static void DrawIntersectionAngle(cv::Mat& img, const ImgData& data);

// 在图像上标记两个交点，并画出跟踪 ROI 条带与每个交点最终对应的两条直线
// P1：-86 度与 75 度直线的交点；P2：86 度与 -75 度直线的交点
static void DrawVideoOverlay(cv::Mat& img, const ImgData& data)
{
	// ROI：未锁定时是整幅图，两个交点都检出后由 ImgData::clear() 锁定成条带，这里画出并标注
	for (size_t i = 0; i < data.roi_region.size(); ++i) {
		const cv::Rect rr = data.roi_region[i];
		const bool isCurrent = (i + 1 == data.roi_region.size());
		cv::rectangle(img, rr, cv::Scalar(0, 255, 0), isCurrent ? 2 : 1, cv::LINE_AA);
		// 把本帧真正画在图像上的 ROI 打到日志（坐标口径与 createRoiMasks 一致）
		std::cout << "显示ROI" << (isCurrent ? "(当前帧)" : "(上一帧)")
			<< ": x范围 [" << rr.x << ", " << rr.x + rr.width << "]"
			<< "  y范围 [" << rr.y << ", " << rr.y + rr.height << "]"
			<< (data.roi_locked ? "  已锁定" : "  未锁定(整图)") << std::endl;
		if (isCurrent) {
			char roiText[64];
			std::snprintf(roiText, sizeof(roiText), "ROI x=%d w=%d%s", rr.x, rr.width,
				data.roi_locked ? "" : " (未锁定)");
			const int tx = (rr.x > 0 ? rr.x : 0) + 4;
			cv::putText(img, roiText, cv::Point(tx, 16), cv::FONT_HERSHEY_SIMPLEX,
				0.45, cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
		}
	}

	// -------- 与交点相关的两条直线：用本帧 Hough 检测到的线段，截 120 像素叠加到原图 --------
	// 数据来源是 task.cpp 里 findHoughIntersections 选出来的 4 条线段（HoughLinesP 端点形式
	// (x1,y1,x2,y2)）：P1 = vertical_line（近垂直线）+ inclined_line（75° 斜线），
	// P2 = vertical_line2（近垂直线）+ inclined_line2（-75° 斜线）。四个分量全 0 表示该线本帧没检到。
	// 为什么只画 120 像素：Hough 线段往往几百像素长，整条画上去会把画面糊满；
	// 截成交点附近的短线，既能看清两条线各自的方向，又能看出它们是否真的交于这个点。
	/*const cv::Vec4i* const houghSegs[2][2] = {
		{ &data.vertical_line,  &data.inclined_line  },	// P1：近垂直线 / 斜线
		{ &data.vertical_line2, &data.inclined_line2 }	// P2：近垂直线 / 斜线
	};
	const cv::Scalar houghColors[2][2] = {
		{ cv::Scalar(0, 255, 0),   cv::Scalar(255, 0, 0)   },	// P1：绿 / 蓝
		{ cv::Scalar(255, 255, 0), cv::Scalar(0, 165, 255) }	// P2：青 / 橙
	};
	const cv::Point2d houghPts[2] = { data.intersection, data.intersection2 };
	const double kOverlayLen = 120.0;	// 叠加短线的总长度（像素），以交点为中心左右各 60
	for (int k = 0; k < 2; ++k) {
		for (int i = 0; i < 2; ++i) {
			const cv::Vec4i& seg = *houghSegs[k][i];
			if (seg[0] == 0 && seg[1] == 0 && seg[2] == 0 && seg[3] == 0)
				continue;	// 这条线本帧没检测到，跳过

			// 线段方向归一化，后面用它把长度固定成 120 像素
			const double dx = seg[2] - seg[0];
			const double dy = seg[3] - seg[1];
			const double len = std::hypot(dx, dy);
			if (len < 1e-6)
				continue;	// 退化成一个点，画不出来
			const double ux = dx / len;
			const double uy = dy / len;

			// 短线中心：优先取交点到该直线的垂足（两点就是由这两条线算出来的，垂足基本等于交点），
			// 这样 120 像素正好横跨交点；交点无效时退回 Hough 线段自身的中点，线仍然画得出来
			double cx = (seg[0] + seg[2]) * 0.5;
			double cy = (seg[1] + seg[3]) * 0.5;
			const cv::Point2d& ip = houghPts[k];
			if (ip.x > 0 && ip.y > 0 && ip.x < img.cols && ip.y < img.rows) {
				const double tt = (ip.x - seg[0]) * ux + (ip.y - seg[1]) * uy;	// 投影参数
				cx = seg[0] + ux * tt;
				cy = seg[1] + uy * tt;
			}

			// 以中心为中点，沿方向向两端各取一半长度，得到总长 120 像素的短线段
			const cv::Point hp1(cvRound(cx - ux * kOverlayLen * 0.5),
				cvRound(cy - uy * kOverlayLen * 0.5));
			const cv::Point hp2(cvRound(cx + ux * kOverlayLen * 0.5),
				cvRound(cy + uy * kOverlayLen * 0.5));
			cv::line(img, hp1, hp2, houghColors[k][i], 2, cv::LINE_AA);
		}
	}*/

	// -------- 交点精修框：roiProcess 里每个交点用来做 RANSAC 重拟合的上、下两块搜索区域 --------
	// 每帧 roiProcess 用 lastIntersection / lastIntersection2 当中心，按固定偏移表（kRefineOffset）
	// 划出两块矩形：上区域套交点上方那段近垂直线，下区域套交点下方那段斜线；
	// 两块里的骨架点各自 RANSAC_fitLine，两条拟合直线求交就是精修后的交点。
	// 把框画出来是为了肉眼确认：框有没有真的套住焊缝、偏移量（cx±20 / cy±150 这类）调得对不对。
	// 数据来自 data.refine_box[2]，由 roiProcess 填，与传进 createRoiMasks 的是同一组值；
	// valid == false 说明该点本帧没精修（没有精修中心，沿用 Hough 结果），此时不画。
	const cv::Scalar kRefineColor[2][2] = {
		{ cv::Scalar(0, 255, 0),   cv::Scalar(255, 0, 0)   },	// P1：上区域绿 / 下区域蓝
		{ cv::Scalar(255, 255, 0), cv::Scalar(0, 165, 255) }	// P2：上区域青 / 下区域橙
	};
	for (int k = 0; k < 2; ++k) {
		const ImgData::RefineBox& rb = data.refine_box[k];
		if (!rb.valid)
			continue;	// 这个点本帧没建精修框

		// 上、下各一个矩形。Rect(x, y, w, h) 要求宽高为正，
		// 偏移量写反（起始 > 结束）时宽高会 <= 0，这种框直接跳过不画；
		// 框超出图像边界的部分不用自己裁：cv::rectangle 会自动裁到图内，
		// 效果与 createRoiMasks 里把边界钳到图像范围内一致
		const cv::Rect upBox(rb.up_x0, rb.up_y0, rb.up_x1 - rb.up_x0, rb.up_y1 - rb.up_y0);
		const cv::Rect loBox(rb.lo_x0, rb.lo_y0, rb.lo_x1 - rb.lo_x0, rb.lo_y1 - rb.lo_y0);
		if (upBox.width > 0 && upBox.height > 0)
			cv::rectangle(img, upBox, kRefineColor[k][0], 1, cv::LINE_AA);
		if (loBox.width > 0 && loBox.height > 0)
			cv::rectangle(img, loBox, kRefineColor[k][1], 1, cv::LINE_AA);

		// 上框左上角标 P1 / P2：两个点的框常常挨在一起，标一下才分得清谁是谁
		if (upBox.width > 0 && upBox.height > 0) {
			char tag[8];
			std::snprintf(tag, sizeof(tag), "P%d", k + 1);
			cv::putText(img, tag, cv::Point(upBox.x + 2, upBox.y + 12),
				cv::FONT_HERSHEY_SIMPLEX, 0.4, kRefineColor[k][0], 1, cv::LINE_AA);
		}
	}

	// 第一交点：InterPointUpdate 已把它更新为最终值（含精修和单点回退）
	cv::Point2d point = data.intersection;
	bool hasPoint = point.x > 0 && point.y > 0 &&
		point.x < img.cols && point.y < img.rows;
	if (hasPoint) {
		const cv::Point pt(cvRound(point.x), cvRound(point.y));
		cv::circle(img, pt, 5, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
		char text[64];
		std::snprintf(text, sizeof(text), "P1 (%.1f, %.1f)", point.x, point.y);
		cv::putText(img, text, pt + cv::Point(8, -8), cv::FONT_HERSHEY_SIMPLEX,
			0.5, cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
	}

	// 第二组直线的交点：86 度和 -75 度
	if (data.intersection2.x > 0 && data.intersection2.y > 0 &&
		data.intersection2.x < img.cols && data.intersection2.y < img.rows) {
		const cv::Point pt2(cvRound(data.intersection2.x), cvRound(data.intersection2.y));
		cv::circle(img, pt2, 5, cv::Scalar(255, 0, 255), 2, cv::LINE_AA);
		char text2[64];
		std::snprintf(text2, sizeof(text2), "P2 (%.1f, %.1f)",
			data.intersection2.x, data.intersection2.y);
		cv::putText(img, text2, pt2 + cv::Point(8, -8), cv::FONT_HERSHEY_SIMPLEX,
			0.5, cv::Scalar(255, 0, 255), 1, cv::LINE_AA);
	}

	if (g_showVertHoughLine.load(std::memory_order_relaxed) ||
	    g_caliVertHoughOverlay.load(std::memory_order_relaxed))
		DrawVertCali75DegLine(img, data);

	if (g_showInterConnLine.load(std::memory_order_relaxed))
		DrawIntersectionConnLine(img, data);	// 调试：P1—P2 连线 + 固定点到中点水平线距离

	if (g_showInterAngle.load(std::memory_order_relaxed))
		DrawIntersectionAngle(img, data);	// 调试：P1—P2 连线倾角标注

	DrawFixedPointOverlay(img);	// 固定点：y = 固定点 y 的水平参考线

	// 焊接行走中：把停判用的 87° 直线长度和首帧标准画在左下角，红色 = 已经短于首帧标准
	if (g_weldRunning.load(std::memory_order_relaxed))
	{
		double wlen = 0.0;
		const bool wok = GetVert87LineLength(data, wlen);
		char wtext[128];
		const bool haveRef = (g_weldRefLen > 0.5);
		const bool reached = (!wok || (haveRef && wlen < g_weldRefLen - kWeldRefTol));
		if (!wok && haveRef)
			std::snprintf(wtext, sizeof(wtext), "weld len=none (ref %.1fpx)", g_weldRefLen);
		else if (!wok)
			std::snprintf(wtext, sizeof(wtext), "weld len=none (ref pending)");
		else if (!haveRef)
			std::snprintf(wtext, sizeof(wtext), "weld len=%.1fpx (adopting ref...)", wlen);
		else
			std::snprintf(wtext, sizeof(wtext), "weld len=%.1fpx / ref %.1fpx (%d/%d)",
				wlen, g_weldRefLen, g_weldShortCount, kWeldRefConfirm);
		cv::putText(img, wtext, cv::Point(8, img.rows - 12), cv::FONT_HERSHEY_SIMPLEX,
			0.5, reached ? cv::Scalar(0, 0, 255) : cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
	}
}

// 把 cv::Mat 按比例居中绘制到 MFC 的图片控件上
static void ShowMatOnPicture(CWnd* pPic, const cv::Mat& src)
{
	if (pPic == NULL || !::IsWindow(pPic->GetSafeHwnd()) || src.empty())
		return;

	cv::Mat bgr;
	if (src.channels() == 4)
		cv::cvtColor(src, bgr, cv::COLOR_BGRA2BGR);
	else if (src.channels() == 1)
		cv::cvtColor(src, bgr, cv::COLOR_GRAY2BGR);
	else
		bgr = src;

	const int width = bgr.cols;
	const int height = bgr.rows;
	const int stride = ((width * 3 + 3) / 4) * 4;
	std::vector<uchar> buffer(static_cast<size_t>(stride) * height);
	for (int y = 0; y < height; ++y)
		memcpy(&buffer[static_cast<size_t>(y) * stride], bgr.ptr<uchar>(y),
			static_cast<size_t>(width) * 3);

	BITMAPINFO bmi = {};
	bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
	bmi.bmiHeader.biWidth = width;
	bmi.bmiHeader.biHeight = -height; // 负值表示图像从上到下存储
	bmi.bmiHeader.biPlanes = 1;
	bmi.bmiHeader.biBitCount = 24;
	bmi.bmiHeader.biCompression = BI_RGB;

	CRect rc;
	pPic->GetClientRect(&rc);
	CDC* pDC = pPic->GetDC();
	if (pDC == NULL)
		return;

	pDC->FillSolidRect(&rc, RGB(0, 0, 0));
	if (rc.Width() > 0 && rc.Height() > 0) {
		const double scale = std::min(static_cast<double>(rc.Width()) / width,
			static_cast<double>(rc.Height()) / height);
		const int drawW = std::max(1, static_cast<int>(width * scale));
		const int drawH = std::max(1, static_cast<int>(height * scale));
		const int x = (rc.Width() - drawW) / 2;
		const int y = (rc.Height() - drawH) / 2;
		::SetStretchBltMode(pDC->GetSafeHdc(), COLORONCOLOR);
		::StretchDIBits(pDC->GetSafeHdc(), x, y, drawW, drawH,
			0, 0, width, height, buffer.data(), &bmi, DIB_RGB_COLORS, SRCCOPY);
	}
	pPic->ReleaseDC(pDC);
}

void CPage1Dlg::OnTimer(UINT_PTR nIDEvent) {
	if (nIDEvent == 2)
	{
		RobotInit();
	}
	if (nIDEvent == 3)
	{
		Us();
		if(R1.LinearV[Left]<1) KillTimer(3);
	}
	if (nIDEvent == 5) {
		if (R1.califlag == 1) 
		{ 
			CalibrateHori(); 
		}
		if (R1.califlag == 2)
		{
			CalibrateVerti();
		}
		if (R1.califlag == 3)
		{
			CalibrateAngle();
		}
	}
	//if (nIDEvent == 6) {
	//	StartLineSequence(LineDistance);
	//}
	if (nIDEvent == 7) {
		SelfRotate(selfrotateangle, true);
	}
	if (nIDEvent == 9) {
		FindInitial();
	}
	if (nIDEvent == 10) {
		static DWORD s_horiStart = 0;
		if (s_horiStart == 0) s_horiStart = GetTickCount();
		bool done = Hori_Move(horitemp);
		if (done) {
			s_horiStart = 0;
			if (g_intersectionRecordAxis == 1)
				StopIntersectionRecord();
		}
		else if (GetTickCount() - s_horiStart > 20000) {
			// 兜底：20 秒仍未到位就强制停车
			std::cout << "timer10: 水平移动超时未到位，强制停车" << std::endl;
			R1.ClearAllV();
			R1.V2PSC();
			Port1.MotorCtrl(R1.PSC);
			KillTimer(10);
			R1.HoriMoveCpFlag = true;
			s_horiStart = 0;
		}
	}
	if (nIDEvent == 11) {
		static DWORD s_vertiStart = 0;
		if (s_vertiStart == 0) s_vertiStart = GetTickCount();
		bool done = Verti_Move(vertitemp);
		if (done) {
			s_vertiStart = 0;
			if (g_intersectionRecordAxis == 2)
				StopIntersectionRecord();
		}
		else if (GetTickCount() - s_vertiStart > 20000) {
			// 兜底：20 秒仍未到位就强制停车，避免 UI 卡顿导致电机一直转
			std::cout << "timer11: 竖直移动超时未到位，强制停车" << std::endl;
			R1.ClearAllV();
			R1.V2PSC();
			Port1.MotorCtrl(R1.PSC);
			KillTimer(11);
			R1.VertiMoveCpFlag = true;
			s_vertiStart = 0;
		}
	}
	if (nIDEvent == 13) {
		if (!g_captureRunning.load()) {
			KillTimer(13);
			return;
		}

		cv::Mat frame;
		if (!GetLatestFrame(frame)) {
			// 采集线程刚启动时可能还没产出帧；连续失败足够多次才停止显示
			if (++g_captureFailCount >= 25) {
				KillTimer(13);
				g_captureFailCount = 0;
				StopIntersectionRecord();
				AfxMessageBox(_T("摄像头读取失败，已停止采集！"));
			}
			return;
		}
		g_captureFailCount = 0;

		// 只投递，不计算：预处理 / 细化 / Hough / ROI / 拟合都在图像处理线程里跑
		SubmitProcessFrame(frame);

		// 有新结果才贴图；这一帧还没算完就保持上一帧，UI 线程不会被计算拖住
		cv::Mat display;
		cv::Point2d p1, p2;
		if (TakeProcessResult(display, p1, p2)) {
			WriteIntersectionRecord(p1, p2);
			ShowMatOnPicture(GetDlgItem(IDC_PICTURE), display);
		}
	}
	if (nIDEvent == 14) {
		if (!g_videoFileCap.isOpened()) {
			KillTimer(14);
			return;
		}

		cv::Mat frame;
		if (!g_videoFileCap.read(frame) || frame.empty()) {
			// 视频播放结束：停止播放并回到第一帧
			KillTimer(14);
			g_videoFileCap.set(cv::CAP_PROP_POS_FRAMES, 0);
			return;
		}

		// 缓存当前视频帧，急停后“直线方程显示”使用这一帧
		g_lastVideoFrame = frame.clone();

		// 视频帧同样只投递：识别在工作线程，播放节奏不受单帧耗时影响
		SubmitProcessFrame(frame);

		// 结果与所处理的帧是同一张（叠加层在投递的那一帧上画好），只是晚一个 tick 显示
		cv::Mat display;
		cv::Point2d p1, p2;
		if (TakeProcessResult(display, p1, p2)) {
			WriteIntersectionRecord(p1, p2);
			ShowMatOnPicture(GetDlgItem(IDC_PICTURE), display);
		}
	}
	if (nIDEvent == 15) {	// 限位测试模式：定时采样限位开关
		LimitTestTick();
	}
	if (nIDEvent == 16) {	// 角度标定：2° 分段旋转，SelfRotate 返回 true 表示到位
		if (SelfRotate(R1.SetAngle, false))
		{
			KillTimer(16);
			R1.isSelfRotate = false;
			g_angleRotateDone = true;
		}
	}
	if (nIDEvent == 17) {	// 初始角度回零旋转（不录像）
		if (SelfRotate(R1.SetAngle, false))
		{
			KillTimer(17);
			R1.isSelfRotate = false;
		}
	}
	if (nIDEvent == 18) {	// 开始焊接：直线行走 + 87° 直线长度停判
		WeldWalkTick();
	}
	CDialogEx::OnTimer(nIDEvent);  // 调用基类的 OnTimer
}

// 限位测试模式：勾选后每 100ms 采样一次限位开关，实时刷新状态并在触发时弹窗
void CPage1Dlg::OnBnClickedCheckLimitTest()
{
	// 直接读控件状态，不用 UpdateData(TRUE)：后者会连带校验所有编辑框，
	// 一旦有编辑框内容非法就整体失败，复选框状态反而读不到
	m_bLimitTest = (IsDlgButtonChecked(IDC_CHECK_LIMIT_TEST) == BST_CHECKED);
	if (m_bLimitTest) {
		m_lastLimitMask = 0xFF;   // 置为「未记录」，保证进入测试后首次读到触发就提示
		SetTimer(15, 100, nullptr);
	}
	else {
		KillTimer(15);
		m_lastLimitMask = 0xFF;
		SetDlgItemText(IDC_STATIC_LIMIT, _T("限位: -"));
	}
}

// 一次限位采样：读串口 -> 解析开关字节 -> 刷新状态文本 -> 触发时弹窗
void CPage1Dlg::LimitTestTick()
{
	// 采样超声波及限位开关（与 RobotInit 相同的取数方式）
	Port2.c_Recvd = false;
	Port2.Sample(2);// 注意：Sample 成功时也返回 false，只能靠 c_Recvd 判断是否收到回包

	// 带超时等待回包：串口无响应时最多等 200ms 就跳过本 tick，避免卡死 UI 线程
	int waited = 0;
	while (!Port2.c_Recvd && waited < 200) {
		Sleep(5);
		waited += 5;
	}
	if (!Port2.c_Recvd) return;	// 本次无回包，保持上次显示
	Port2.c_Recvd = false;

	unsigned short UsDigital = 0;
	unsigned char LimitSwitch = 0xFF;
	if (process_data(Port2.data, NULL, NULL, &UsDigital, &LimitSwitch) < 1)
		return;

	// 位序：bit4=后, bit3=中, bit2=前, bit1=上, bit0=下；该位为 0 表示限位已触发
	static const TCHAR* kLimitName[5] = { _T("后"), _T("中"), _T("前"), _T("上"), _T("下") };
	CString status, hit;
	unsigned char mask = 0;
	for (int i = 0; i < 5; i++) {
		bool triggered = ((LimitSwitch >> (4 - i)) & 1) == 0;
		CString item;
		item.Format(_T("%s:%d"), kLimitName[i], triggered ? 1 : 0);
		status += item;
		if (i < 4) status += _T(" ");
		if (triggered) {
			mask |= (1 << i);
			if (!hit.IsEmpty()) hit += _T("、");
			hit += kLimitName[i];
		}
	}
	SetDlgItemText(IDC_STATIC_LIMIT, _T("限位: ") + status);

	// 只在触发集合发生变化时弹窗，避免限位持续触发期间每 100ms 反复弹
	if (mask == m_lastLimitMask) return;
	m_lastLimitMask = mask;
	if (mask == 0) return;		// 全部松开，只更新显示，不弹窗

	CString msg;
	msg.Format(_T("已到限位：%s"), hit);
	AfxMessageBox(msg);
}

vector<double> sumx, sumx_rmv, pointx, horidis;
vector<double> sumy, sumy_rmv, pointy, vertidis, a, b;	// sumy: 竖直标定采样（75°线在 y=480 的 x）
void CPage1Dlg::OnBnClickedButton9()	// 水平标定
{
	// 统一流程：先问是否查看最新标定图，不看图再问是否重新标定
	if (!AskCalibrationAction(kCaliAxisHori, _T("水平标定"))) return;

	// TODO: 在此添加控件通知处理程序代码
	R1.califlag = 1;	//	水平标定标志，定时器5里用于判定执行水平还是竖直标定
	g_caliVertHoughOverlay.store(false);
	R1.Hcaliflag = 0;
	R1.calicnt = 0;
	sumx.clear();		//	清空数据
	sumx_rmv.clear();
	R1.HoriDis.clear();
	R1.HoriPoints.clear();
	R1.HoriOut = 30.0;
	SetTimer(5, 1000, nullptr);	//定时器5执行水平标定程序
}

void CPage1Dlg::CalibrateHori()
{
	switch (R1.Hcaliflag)
	{
	case 0:
	{
		if (!g_captureRunning.load()) return;
		if (!EnsureCaptureReady(3000))	// 相机刚打开还没出首帧时，等下一轮 timer5 重试
		{
			ReportCaptureNotReady("CalibrateHori");
			if (++g_caliWaitRetry <= 3) return;	// 约 12 秒仍无首帧就提示，不要无限等
			g_caliWaitRetry = 0;
			std::cout << "CalibrateHori: 连续多次采集未就绪，终止本次水平标定" << std::endl;
			KillTimer(5);
			R1.califlag = 0;
			R1.Hcaliflag = 0;
			AfxMessageBox(_T("摄像头没有输出图像，水平标定已终止（请检查相机是否被其他程序占用）"));
			return;
		}
		g_caliWaitRetry = 0;
		cv::Mat frame;
		const DWORD settleMs = 150;	// 每次取帧前等待固定时长，与帧率解耦（原 8 帧@30fps约267ms）
		Log.OpenFile("HORICALIBRATE", Log.HoriCalibrateFile);
		std::cout << "CalibrateHori 采集帧率(fps)=" << MeasureCaptureFps(400) << std::endl;

		// 采样量是「固定点到 y = 连线中点纵坐标 的有符号像素距离」，没有固定点就无从取数
		const int fixX = g_fixedPointX.load(std::memory_order_relaxed);
		const int fixY = g_fixedPointY.load(std::memory_order_relaxed);
		if (fixX < 0 || fixY < 0)
		{
			Log.HoriCalibrateFile << "fixed point not set, abort" << "\n";
			Log.CloseFile(Log.HoriCalibrateFile);
			KillTimer(5);
			R1.califlag = 0;
			R1.Hcaliflag = 0;
			AfxMessageBox(_T("水平标定现在用「固定点到 y=两交点连线中点纵坐标 的像素距离」作采样量，\n")
				_T("请先在界面左下角填写固定点 X / Y，并点一下「设置固定点」。"));
			return;
		}
		const cv::Point2d fixPt(fixX, fixY);

		for (int i = 0; i < 10; ++i)
		{
			if (!WaitSettleFrame(frame, settleMs))
			{
				Log.HoriCalibrateFile << "wait fresh frame timeout, abort" << "\n";
				break;
			}
			// 采样量：固定点到「y = 两交点连线中点纵坐标」的有符号像素距离（旧版取 P1 的 x 坐标）
			const vector<Point2d> pts = task.getIntersection(framedata, frame, Point2d(0, 0));
			double d_temp = 0.0;
			if (pts.size() < 2 ||
				!FixedPointMidYDist(pts[0], pts[1], fixPt, frame.cols, frame.rows, d_temp))
			{
				Log.HoriCalibrateFile << "no valid P1/P2 line, skip" << "\n";
				continue;	// 本帧两个交点不全，不能算连线；丢掉，别拿 0 当样本
			}
			sumx.push_back(d_temp);
			Log.HoriCalibrateFile << d_temp << "\n";
		}
		if (sumx.size() < 3)
		{
			// 取帧失败：终止本次标定，避免用空样本继续做拟合
			Log.HoriCalibrateFile << "not enough samples, abort" << "\n";
			Log.CloseFile(Log.HoriCalibrateFile);
			KillTimer(5);
			R1.califlag = 0;
			R1.Hcaliflag = 0;
			AfxMessageBox(_T("水平标定取帧失败，已终止（详见 HORICALIBRATE 日志）"));
			return;
		}
		sumx_rmv = removeOutliersIQRSmallSample(sumx);
		std::cout << "CalibrateHori 本轮有效样本 " << sumx_rmv.size() << " 个" << std::endl;

		for (int i = 0; i < sumx_rmv.size(); i++)
		{
			R1.HoriPoints.push_back(sumx_rmv[i]);
			R1.HoriDis.push_back(30.0 - R1.HoriOut);
		}

		Log.HoriCalibrateFile << "-----------------------" << "\n";
		for (int i = 0; i < size(sumx_rmv); i++)
		{
			Log.HoriCalibrateFile << sumx_rmv[i] << "\t";
			Log.HoriCalibrateFile << 30.0 - R1.HoriOut << "\n";
		}
		//pointx.push_back(accumulate(sumx_rmv.begin(), sumx_rmv.end(), 0.0) / sumx_rmv.size());
		//horidis.push_back(30.0 - R1.HoriOut);
		
		sumx.clear();
		sumx_rmv.clear();

		horitemp = -2.0;
		R1.isHoriMove = false;// 重置水平移动状态
		R1.HoriMoveCpFlag = false;
		SetTimer(10, 1, nullptr);	//	触发水平移动函数定时器	
		R1.Hcaliflag = 1;	//	切换到状态1等待水平移动执行完
		Log.CloseFile(Log.HoriCalibrateFile);
		break;
	}
	case 1:
	{
		if (R1.HoriMoveCpFlag)	//	等待水平移动执行完
		{
			R1.Hcaliflag = 0;	//	切换到状态0获取点x和对应的距离
			R1.calicnt++;
			if (R1.calicnt >= 10)	//	测得10组数据
			{
				R1.Hcaliflag = 2;
			}
		}
		break;
	}
	case 2:
	{
		//auto coefficients = LinearFit(pointx, horidis, 'x');	//	拟合系数并绘图
		//auto coefficients = LinearFit(a, b, 'x');	//	拟合系数并绘图
		if (R1.HoriPoints.size() < 2 || R1.HoriPoints.size() != R1.HoriDis.size()) {
			std::cout << "CalibrateHori: 样本不足或长度不一致，跳过拟合" << std::endl;
			KillTimer(5);
			R1.califlag = 0;
			break;
		}
		auto coefficients = LinearFit(R1.HoriPoints, R1.HoriDis, 'x');	//	拟合系数并绘图
		R1.Hori_a = coefficients.first;
		R1.Hori_b = coefficients.second;
		std::cout << "CalibrateHori 拟合完成: a=" << R1.Hori_a << ", b=" << R1.Hori_b << std::endl;
		// 本次拟合结果落盘（拟合图 + 系数）：关掉程序再启动，水平初始/初始复位直接用这次的结果
		g_horiCaliValid = true;
		PersistFitImage(L"fit_hori.png");
		SaveCalibrationData();
		KillTimer(5);
		R1.califlag = 0;
		break;
	}
	default:
		break;
	}
}

void CPage1Dlg::OnBnClickedButton18()	//	竖直标定
{
	// 统一流程：先问是否查看最新标定图，不看图再问是否重新标定
	if (!AskCalibrationAction(kCaliAxisVerti, _T("竖直标定"))) return;

	// TODO: 在此添加控件通知处理程序代码
	R1.califlag = 2;
	R1.Vcaliflag = 0;
	g_caliVertHoughOverlay.store(true);	// 竖直标定期间自动显示 75° Hough 直线
	R1.calicnt = 0;
	sumy.clear();
	sumy_rmv.clear();
	//pointy.clear();
	//vertidis.clear();
	R1.VertiDis.clear();
	R1.VertiPoints.clear();
	R1.VertOut = 20.0;
	// 标定开始先停预览；case 0 取样本期间独占定时器 13，竖直移动阶段会恢复预览以便实时显示
	PausePreviewTimer(this);
	SetTimer(5, 1000, nullptr);	//定时器5执行标定程序
}

// 两交点连线的倾角（图像像素坐标，度）。任一点不在画面内或两点重合时返回 false。
// 直线无方向，结果归一到 (-90, 90]。
static bool IntersectionPairAngle(const cv::Point2d& p1, const cv::Point2d& p2,
	int imgW, int imgH, double& deg)
{
	if (!(p1.x > 0 && p1.y > 0 && p1.x < imgW && p1.y < imgH))
		return false;
	if (!(p2.x > 0 && p2.y > 0 && p2.x < imgW && p2.y < imgH))
		return false;

	const double dx = p2.x - p1.x;
	const double dy = p2.y - p1.y;
	if (std::hypot(dx, dy) < 1e-6)
		return false;

	deg = std::atan2(dy, dx) * 180.0 / CV_PI;
	if (deg > 90.0)  deg -= 180.0;
	if (deg <= -90.0) deg += 180.0;
	return true;
}

// 调试用：只标注两交点连线的倾角 —— 中点处的方向线 + 水平参考线 + 角度弧 + 数值。
// 倾角口径与角度标定一致（IntersectionPairAngle，归一到 (-90, 90]，y 向下为正）。
// 由「两点倾角」按钮切换，只在预览叠加层里画，不参与任何计算。
static void DrawIntersectionAngle(cv::Mat& img, const ImgData& data)
{
	const cv::Point2d p1 = data.intersection;
	const cv::Point2d p2 = data.intersection2;
	double deg = 0.0;
	if (!IntersectionPairAngle(p1, p2, img.cols, img.rows, deg))
	{
		cv::putText(img, "No P1/P2 angle", cv::Point(8, 64),
			cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
		return;
	}

	const cv::Scalar color(255, 255, 255);	// 白色：与连线青色、ROI 绿、P1 黄区分
	const cv::Point mid(cvRound((p1.x + p2.x) * 0.5), cvRound((p1.y + p2.y) * 0.5));
	const double rad = deg * CV_PI / 180.0;
	const double halfLen = 70.0;

	// 方向线：以中点为锚沿 P1→P2 方向画固定长度，两点拉得很远时也不会画出画面
	const cv::Point d1(cvRound(mid.x - std::cos(rad) * halfLen), cvRound(mid.y - std::sin(rad) * halfLen));
	const cv::Point d2(cvRound(mid.x + std::cos(rad) * halfLen), cvRound(mid.y + std::sin(rad) * halfLen));
	cv::line(img, d1, d2, color, 1, cv::LINE_AA);

	// 水平参考线：和方向线的夹角就是倾角，肉眼可核对
	cv::line(img, cv::Point(mid.x - cvRound(halfLen), mid.y),
		cv::Point(mid.x + cvRound(halfLen), mid.y), cv::Scalar(160, 160, 160), 1, cv::LINE_AA);
	cv::circle(img, mid, 2, color, -1, cv::LINE_AA);

	// 角度弧：图像坐标 y 向下，deg > 0 表示向右下倾斜
	const double a0 = (deg >= 0.0) ? 0.0 : deg;
	const double a1 = (deg >= 0.0) ? deg : 0.0;
	cv::ellipse(img, mid, cv::Size(30, 30), 0.0, a0, a1, color, 1, cv::LINE_AA);

	char angText[112];
	std::snprintf(angText, sizeof(angText), "angle %.2f deg  (dx %+.0f, dy %+.0f)",
		deg, p2.x - p1.x, p2.y - p1.y);
	int tx = mid.x + 36;
	if (tx > img.cols - 250) tx = mid.x - 250;
	if (tx < 2) tx = 2;
	const int ty = (mid.y > 24) ? (mid.y - 12) : (mid.y + 30);
	cv::putText(img, angText, cv::Point(tx, ty), cv::FONT_HERSHEY_SIMPLEX,
		0.5, color, 1, cv::LINE_AA);
}

// 角度标定按钮：转 2° 停一次，每段采集 10 帧，共 10 段；每段取中间两帧参与拟合。
void CPage1Dlg::OnBnClickedButtonAngleCali()
{
	// 统一流程：先问是否查看最新标定图，不看图再问是否重新标定
	if (!AskCalibrationAction(kCaliAxisAngle, _T("角度标定"))) return;

	UpdateData(TRUE);

	// 先确认相机可用，避免采集失败时机器人已经白转 2°
	if (!g_captureRunning.load())
	{
		AfxMessageBox(_T("摄像头采集未启动，请先点击“加载图像”"));
		return;
	}
	if (!EnsureCaptureReady(3000))
	{
		ReportCaptureNotReady("CalibrateAngle");
		AfxMessageBox(_T("摄像头没有输出图像，角度标定未开始（请检查相机是否被其他程序占用）"));
		return;
	}

	// 角速度 1°/s：SelfRotate 按 ω=2v/Tread 积分，反算轮速 v=ω·Tread/2
	if (!g_angleCaliSpeedActive)
	{
		g_angleCaliSavedSpeed = m_speed;	// 只保存一次，避免重复点击时把临时值当原值
		g_angleCaliSpeedActive = true;
	}
	m_speed = (CV_PI / 180.0) * Tread / 2.0;	// 1°/s

	R1.califlag = 3;	// 定时器 5 中分派到 CalibrateAngle
	R1.Acaliflag = 3;	// 先转 2° 停下，再采第一组
	g_angleCaliValid = false;	// 标定重新开始，旧系数作废
	R1.calicnt = 0;
	g_caliWaitRetry = 0;
	g_anglePix.clear();
	g_angleRobot.clear();
	g_anglePixAll.clear();
	g_angleRobotAll.clear();
	g_angleRotateDone = false;
	R1.AnglePix.clear();
	R1.AngleRobot.clear();
	R1.isSelfRotate = false;
	KillTimer(16);

	if (g_angleCaliLog.is_open())
		g_angleCaliLog.close();
	g_angleCaliLog.open("ANGLECALIBRATE.txt", std::ios::out | std::ios::trunc);
	if (g_angleCaliLog.is_open())
		g_angleCaliLog << "group\trobotAngleDeg\tpixelAngleDeg\tselected\n";

	// 先转 2° 停下，再采集第一组（之后每组之间同样转 2°）
	R1.SetAngle = kAngleCaliStepDeg;
	g_angleRotateDone = false;
	SetTimer(16, 10, nullptr);
	SetTimer(5, 200, nullptr);	// 角度标定状态机
}

void CPage1Dlg::CalibrateAngle()
{
	switch (R1.Acaliflag)
	{
	case 0:
	{
		if (!g_captureRunning.load()) { ResumePreviewTimer(this); return; }
		PausePreviewTimer(this);	// 取帧阶段独占预览定时器 13

		if (!EnsureCaptureReady(3000))	// 相机刚打开还没出首帧时，等下一轮 timer5 重试
		{
			ReportCaptureNotReady("CalibrateAngle");
			if (++g_caliWaitRetry <= 3) return;
			g_caliWaitRetry = 0;
			std::cout << "CalibrateAngle: 连续多次采集未就绪，终止本次角度标定" << std::endl;
			ResumePreviewTimer(this);
			KillTimer(16);
			KillTimer(5);
			if (g_angleCaliLog.is_open()) g_angleCaliLog.close();
			R1.califlag = 0;
			R1.Acaliflag = 0;
			R1.isSelfRotate = false;
			RestoreAngleCaliSpeed(m_speed);
			AfxMessageBox(_T("摄像头没有输出图像，角度标定已终止（请检查相机是否被其他程序占用）"));
			return;
		}
		g_caliWaitRetry = 0;

		cv::Mat frame;
		const DWORD settleMs = 150;	// 与竖直标定一致：每次取帧前固定等待时长
		g_anglePix.clear();
		g_angleRobot.clear();

		for (int i = 0; i < 10; ++i)	// 一组 10 帧
		{
			if (!WaitSettleFrame(frame, settleMs))
			{
				std::cout << "CalibrateAngle: 等待新帧超时，跳过本帧" << std::endl;
				continue;
			}
			const long long jobId = SubmitProcessFrame(frame);
			cv::Point2d p1(0, 0), p2(0, 0);
			cv::Mat display;
			if (!WaitProcessIntersection(jobId, p1, p2, 2000, &display))
			{
				std::cout << "CalibrateAngle: 等待识别结果超时，跳过本帧" << std::endl;
				continue;
			}
			if (!display.empty())
				ShowMatOnPicture(GetDlgItem(IDC_PICTURE), display);

			const int w = display.empty() ? frame.cols : display.cols;
			const int h = display.empty() ? frame.rows : display.rows;
			double pixDeg = 0.0;
			if (!IntersectionPairAngle(p1, p2, w, h, pixDeg))
			{
				std::cout << "CalibrateAngle: 本帧两交点无效，跳过" << std::endl;
				continue;
			}
			g_anglePix.push_back(pixDeg);	// 两交点连线倾角
			g_angleRobot.push_back(R1.AngleOut);	// 当前帧机器人角度
			g_anglePixAll.push_back(pixDeg);	// 全部帧也留一份，供附加拟合
			g_angleRobotAll.push_back(R1.AngleOut);
		}

		if (g_anglePix.size() < 2)
		{
			std::cout << "CalibrateAngle: 第 " << (R1.calicnt + 1)
				<< " 组有效帧不足 2 帧，终止本次角度标定" << std::endl;
			ResumePreviewTimer(this);
			KillTimer(16);
			KillTimer(5);
			if (g_angleCaliLog.is_open()) g_angleCaliLog.close();
			R1.califlag = 0;
			R1.Acaliflag = 0;
			R1.isSelfRotate = false;
			RestoreAngleCaliSpeed(m_speed);
			AfxMessageBox(_T("角度标定取帧失败，已终止（详见 ANGLECALIBRATE 日志）"));
			return;
		}

		// 按采集顺序取中间两帧（偶数取正中两帧，奇数取中位数及其前一帧）
		const size_t mid = g_anglePix.size() / 2;
		const size_t sel1 = mid - 1;
		const size_t sel2 = mid;
		R1.AnglePix.push_back(g_anglePix[sel1]);
		R1.AngleRobot.push_back(g_angleRobot[sel1]);
		R1.AnglePix.push_back(g_anglePix[sel2]);
		R1.AngleRobot.push_back(g_angleRobot[sel2]);

		if (g_angleCaliLog.is_open())
		{
			for (size_t k = 0; k < g_anglePix.size(); ++k)
				g_angleCaliLog << (R1.calicnt + 1) << "\t" << g_angleRobot[k]
					<< "\t" << g_anglePix[k] << "\t"
					<< ((k == sel1 || k == sel2) ? 1 : 0) << "\n";
			g_angleCaliLog.flush();
		}

		std::cout << "CalibrateAngle 第 " << (R1.calicnt + 1) << " 组完成: 机器人角度 "
			<< g_angleRobot[sel2] << " deg，中间两帧倾角 "
			<< g_anglePix[sel1] << " / " << g_anglePix[sel2]
			<< " deg（有效帧 " << g_anglePix.size() << "）" << std::endl;

		++R1.calicnt;
		if (R1.calicnt >= 10)
		{
			R1.Acaliflag = 2;	// 10 组采完，进入拟合
		}
		else
		{
			// 下一段：再转 2°，由定时器 16 驱动 SelfRotate
			R1.isSelfRotate = false;
			R1.SetAngle = kAngleCaliStepDeg;
			g_angleRotateDone = false;
			ResumePreviewTimer(this);	// 旋转阶段恢复预览
			SetTimer(16, 10, nullptr);
			R1.Acaliflag = 1;
		}
		break;
	}
	case 3:
	{
		// 第一组之前先转 2°（与之后每段一致），到位后开始取帧
		if (g_angleRotateDone)
		{
			g_angleRotateDone = false;
			R1.Acaliflag = 0;
		}
		break;
	}
	case 1:
	{
		// 等待 2° 旋转到位（定时器 16 在 SelfRotate 返回 true 时置位标志）
		if (g_angleRotateDone)
		{
			g_angleRotateDone = false;
			R1.Acaliflag = 0;	// 回到取帧状态
		}
		break;
	}
	case 2:
	{
		if (R1.AnglePix.size() < 2 || R1.AnglePix.size() != R1.AngleRobot.size())
		{
			std::cout << "CalibrateAngle: 样本不足或长度不一致，跳过拟合" << std::endl;
		}
		else
		{
			// x = 两交点连线像素倾角，y = 机器人角度：用于把像素倾角换算成实际转角
			auto coefficients = LinearFit(R1.AnglePix, R1.AngleRobot, 'a');
			R1.Angle_a = coefficients.first;
			R1.Angle_b = coefficients.second;
			g_angleCaliValid = true;
			std::cout << "CalibrateAngle 拟合完成: a=" << R1.Angle_a
				<< ", b=" << R1.Angle_b << "（样本 " << R1.AnglePix.size() << " 个）" << std::endl;
		}
		// 附加：用每组全部有效帧（最多 10 点/组）再拟合一次，
		// 只保存图片、不弹窗，方便和“中间两帧”的结果对比。
		if (g_anglePixAll.size() >= 2 && g_anglePixAll.size() == g_angleRobotAll.size())
		{
			auto coefAll = LinearFit(g_anglePixAll, g_angleRobotAll, 'n');	// 'n'：只算系数不绘图
			plotLinearFit(g_anglePixAll, g_angleRobotAll, coefAll,
				"Angle Fit 10", 800, 600, false, "fit_angle_10.png");
			std::cout << "CalibrateAngle 全部帧拟合: a=" << coefAll.first
				<< ", b=" << coefAll.second << "（样本 " << g_anglePixAll.size()
				<< " 个，已保存 fit_hori_10.png）" << std::endl;
			PersistFitImage(L"fit_angle_10.png");	// 参考图一并留档，方便下次对比
		}

		// 本次拟合结果落盘（拟合图 + 系数）：关掉程序再启动，初始角度/初始焊点直接用这次的结果
		// 拟合失败时不动磁盘上的旧数据，避免把上一套可用系数作废
		if (g_angleCaliValid)
		{
			g_angleCaliStored = true;
			PersistFitImage(L"fit_angle.png");
			SaveCalibrationData();
		}

		ResumePreviewTimer(this);
		KillTimer(16);
		KillTimer(5);
		if (g_angleCaliLog.is_open()) g_angleCaliLog.close();
		R1.califlag = 0;
		R1.Acaliflag = 0;
		R1.isSelfRotate = false;
		RestoreAngleCaliSpeed(m_speed);
		break;
	}
	default:
		break;
	}
}

void CPage1Dlg::CalibrateVerti()
{
	switch (R1.Vcaliflag)
	{
	case 0:
	{
		if (!g_captureRunning.load()) { ResumePreviewTimer(this); return; }	// 采集没在跑，别占着预览
		if (!EnsureCaptureReady(3000))	// 相机刚打开还没出首帧时，等下一轮 timer5 重试
		{
			ReportCaptureNotReady("CalibrateVerti");
			if (++g_caliWaitRetry <= 3) return;	// 约 12 秒仍无首帧就提示，不要无限等
			g_caliWaitRetry = 0;
			std::cout << "CalibrateVerti: 连续多次采集未就绪，终止本次竖直标定" << std::endl;
			ResumePreviewTimer(this);	// 中止也要把预览还回去
			g_caliVertHoughOverlay.store(false);
			KillTimer(5);
			R1.califlag = 0;
			R1.Vcaliflag = 0;
			AfxMessageBox(_T("摄像头没有输出图像，竖直标定已终止（请检查相机是否被其他程序占用）"));
			return;
		}
		g_caliWaitRetry = 0;
		PausePreviewTimer(this);	// 取样本阶段独占预览定时器，避免和标定抢帧
		cv::Mat frame;
		const DWORD settleMs = 150;	// 每次取帧前等待固定时长，与帧率解耦（原 8 帧@30fps约267ms）
		Log.OpenFile("VERTICALIBRATE", Log.VertiCalibrateFile);
		std::cout << "CalibrateVerti 采集帧率(fps)=" << MeasureCaptureFps(400) << std::endl;

		for (int i = 0; i < 10; ++i)
		{
			if (!WaitSettleFrame(frame, settleMs))
			{
				Log.VertiCalibrateFile << "wait fresh frame timeout, abort" << "\n";
				break;
			}
			// 不再另起 task 重算：这一帧交给图像处理线程（与实时预览共用 g_videoTask），
			// 等它算完直接取交点，标定与预览用的就是同一套 ROI / 历史点状态。
			// 因为 timer13 已停，这里投的每一帧都是「唯一」的，不会被预览帧覆盖。
			const long long jobId = SubmitProcessFrame(frame);
			cv::Point2d p1(0, 0), p2(0, 0);
			cv::Mat display;
			double x75 = 0.0;
			bool x75_valid = false;
			if (!WaitProcessIntersection(jobId, p1, p2, 2000, &display, &x75, &x75_valid))
			{
				Log.VertiCalibrateFile << "wait intersection timeout, skip this sample" << "\n";
				continue;
			}
			// 标定期间 timer13 已停：画面由标定自己贴，贴的就是这一帧和它上面的叠加层
			if (!display.empty())
				ShowMatOnPicture(GetDlgItem(IDC_PICTURE), display);
			// 竖直标定采样量：75 度直线与 y=480 的交点横坐标（旧版取 P1 的 y）
			if (!x75_valid || !std::isfinite(x75))
			{
				Log.VertiCalibrateFile << "75deg line invalid, skip" << "\n";
				continue;
			}
			double x_temp = x75;
			sumy.push_back(x_temp);
			Log.VertiCalibrateFile << x_temp << "\n";
		}
		if (sumy.size() < 3)
		{
			// 取帧失败：终止本次标定，避免用空样本继续做拟合
			Log.VertiCalibrateFile << "not enough samples, abort" << "\n";
			Log.CloseFile(Log.VertiCalibrateFile);
			ResumePreviewTimer(this);
			g_caliVertHoughOverlay.store(false);
			KillTimer(5);
			R1.califlag = 0;
			R1.Vcaliflag = 0;
			AfxMessageBox(_T("竖直标定取帧失败，已终止（详见 VERTICALIBRATE 日志）"));
			return;
		}
		sumy_rmv = removeOutliersIQRSmallSample(sumy);
		std::cout << "CalibrateVerti 本轮有效样本 " << sumy_rmv.size() << " 个" << std::endl;

		// 只取本轮正常数据（sumy_rmv 保持采集顺序）中间的两个参与拟合；
		// 其余正常数据只用于 IQR 判定，不再作为拟合点。
		// 偶数个取正中两个；奇数个取中位数及其前一个。
		std::vector<double> fitVals;
		if (sumy_rmv.size() >= 2)
		{
			const size_t mid = sumy_rmv.size() / 2;
			fitVals.push_back(sumy_rmv[mid - 1]);
			fitVals.push_back(sumy_rmv[mid]);
			std::cout << "CalibrateVerti 本轮取中间两个正常数据: "
				<< sumy_rmv[mid - 1] << ", " << sumy_rmv[mid]
				<< "（正常样本 " << sumy_rmv.size() << " 个）" << std::endl;
		}
		else
		{
			fitVals = sumy_rmv;	// 正常样本不足两个时只能全部保留
		}

		for (size_t i = 0; i < fitVals.size(); ++i)
		{
			R1.VertiPoints.push_back(fitVals[i]);
			R1.VertiDis.push_back(R1.VertOut - 20.0);
		}

		Log.VertiCalibrateFile << "-----------------------" << "\n";
		for (int i = 0; i < size(sumy_rmv); i++)
		{
			Log.VertiCalibrateFile << sumy_rmv[i] << "\t";
			Log.VertiCalibrateFile << R1.VertOut - 20.0 << "\n";
		}
		if (fitVals.size() == 2)
		{
			Log.VertiCalibrateFile << "middle2\t" << fitVals[0] << "\t"
				<< fitVals[1] << "\tdist=" << R1.VertOut - 20.0 << "\n";
		}
		//pointy.push_back(accumulate(sumy_rmv.begin(), sumy_rmv.end(), 0.0) / sumy_rmv.size());
		//vertidis.push_back(R1.VertOut - 20.0);
		
		sumy.clear();
		sumy_rmv.clear();

		vertitemp = 1.0;
		R1.isVertiMove = false;// 重置竖直移动状态
		R1.VertiMoveCpFlag = false;
		SetTimer(11, 1, nullptr);	//	触发竖直移动函数定时器
		R1.Vcaliflag = 1;	//	切换到状态1等待竖直移动执行完
		ResumePreviewTimer(this);	// 移动阶段恢复预览，实时显示 Hough 直线
		Log.CloseFile(Log.VertiCalibrateFile);
		break;
	 }
	case 1:
	{
		if (R1.VertiMoveCpFlag)	//	等待水平移动执行完
		{
			R1.Vcaliflag = 0;	//	切换到状态0获取点x和对应的距离
			R1.calicnt++;
			if (R1.calicnt >= 10)	//	测得10组数据
			{
				R1.Vcaliflag = 2;
			}
		}
		break;
	}
	case 2:
	{
		//auto coefficients = LinearFit(pointy, vertidis, 'y');
		//auto coefficients = LinearFit(a, b, 'y');
		if (R1.VertiPoints.size() < 2 || R1.VertiPoints.size() != R1.VertiDis.size()) {
			std::cout << "CalibrateVerti: 样本不足或长度不一致，跳过拟合" << std::endl;
			ResumePreviewTimer(this);
			g_caliVertHoughOverlay.store(false);
			KillTimer(5);
			R1.califlag = 0;
			break;
		}
		{
			// 诊断：像素值若 10 次完全相同（span==0），说明测量没变化，标定数据本身无效
			double pmin = 1e300, pmax = -1e300;
			for (size_t i = 0; i < R1.VertiPoints.size(); ++i) {
				if (R1.VertiPoints[i] < pmin) pmin = R1.VertiPoints[i];
				if (R1.VertiPoints[i] > pmax) pmax = R1.VertiPoints[i];
			}
			std::cout << "CalibrateVerti: 像素范围 " << pmin << " ~ " << pmax
				<< "（跨度 " << (pmax - pmin) << "）" << std::endl;
		}
		auto coefficients = LinearFit(R1.VertiPoints, R1.VertiDis, 'y');
		R1.Verti_a = coefficients.first;
		R1.Verti_b = coefficients.second;
		std::cout << "CalibrateVerti 拟合完成: a=" << R1.Verti_a << ", b=" << R1.Verti_b << std::endl;
		// 本次拟合结果落盘（拟合图 + 系数）：关掉程序再启动，竖直初始/初始复位直接用这次的结果
		g_vertiCaliValid = true;
		PersistFitImage(L"fit_vert.png");
		SaveCalibrationData();
		ResumePreviewTimer(this);	// 标定结束，按原周期恢复预览
		g_caliVertHoughOverlay.store(false);
		KillTimer(5);
		R1.califlag = 0;
		break;
	}
	default:
		break;
	}
}

//double Angle0 = 0.0;
//double Angle0Target = 0.0;
//double CurrentAngle = 0.0;
//double H1dis = 125.0;
//double H1Target = 0;
//double L2dis = 240.0;
//double L2Target = 0;
//double X0 = 0.0;
//double X0Target = 0.0;
//double tempdistance = 0.0;
bool LineFlag = false;
void CPage1Dlg::StartLineSequence(double distance)
{
	UpdateData(TRUE);
	if (!LineFlag && distance > 0.05)
	{
		LineFlag = true;
		R1.distance = distance;
		X0Target = X0 + distance;
		if (distance > 0)
		{
			R1.LinearV[Left] = 2.0; // 左轮速度
			R1.LinearV[Right] = 2.0; // 右轮速度
		}
		if (distance < 0)
		{
			R1.LinearV[Left] = -2.0; // 左轮速度
			R1.LinearV[Right] = -2.0; // 右轮速度
		}
		// 应用速度控制
		R1.V2PSC();	// 线速度均转换为PSC数据
		Port1.MotorCtrl(R1.PSC[0], R1.PSC[1], R1.PSC[2], R1.PSC[3]);
		QueryPerformanceCounter(&m_lastTime10);  // 记录启动时刻,只执行一次
	}
	LARGE_INTEGER currentTime;
	QueryPerformanceCounter(&currentTime);
	// 计算精确时间间隔（秒）
	double elapsed = static_cast<double>(currentTime.QuadPart - m_lastTime10.QuadPart) / static_cast<double>(m_frequency.QuadPart);
	m_lastTime10 = currentTime;  // 更新上次触发时间
	X0 = X0 + R1.LinearV[Left] * elapsed;
	if (abs(X0Target - X0)  <= 0.05)
	{
		KillTimer(6);
		R1.ClearAllV();          //清空所有电机线速度
		R1.V2PSC();              //更新速度到PSC
		Port1.MotorCtrl(R1.PSC);  // 所有电机速度为0
	}
	char dat[100];
	std::snprintf(dat, sizeof(dat), "Angle:%.2f\nVertDis:%.2f\nHoriDis:%.2f\nX0:%.2f", R1.AngleOut, R1.VertOut, R1.HoriOut, X0);
	m_static1 = dat;
	GetDlgItem(IDC_STATIC1)->SetWindowText(m_static1);
	//UpdateData(FALSE);
}

void CPage1Dlg::OnBnClickedButton10()	// 直线行走
{
	// TODO: 在此添加控件通知处理程序代码
	UpdateData(TRUE);

	//// 设置定时器6用于处理图像
	//SetTimer(6, 10, nullptr); // 1ms控制周期
	//LineFlag = false;
	unsigned short VertSpeed = 0, HorSpeed = 0, LeftSpeed = 0, RightSpeed = 0;
	//左轮//右轮
	if (LineDistance < 0)
	{
		LeftSpeed = -R1.W2PSC(1.0);
		RightSpeed = -R1.W2PSC(1.0);
	}
	else
	{
		LeftSpeed = R1.W2PSC(1.0);
		RightSpeed = R1.W2PSC(1.0);
	}
	Port1.MotorCtrl(VertSpeed, HorSpeed, LeftSpeed, RightSpeed);

	X0 = X0 + LineDistance;
	char dat[100];
	std::snprintf(dat, sizeof(dat), "Angle:%.2f\nVertDis:%.2f\nHoriDis:%.2f\nX0:%.2f", R1.AngleOut, R1.VertOut, R1.HoriOut, X0);
	m_static1 = dat;
	GetDlgItem(IDC_STATIC1)->SetWindowText(m_static1);

	UpdateData(FALSE);
}

// ============================================================================
// 开始焊接：按下后轮子直线前进，首帧 87° 近垂直线长度立为标准，
// 之后连续 10 帧都比它短就停车
// 按钮是开关式的：再按一次 = 手动停车（临时收工不用去点急停）
// ============================================================================
void CPage1Dlg::OnBnClickedButtonWeldStart()
{
	if (g_weldRunning.load())
	{
		StopWeldWalk();
		AfxMessageBox(_T("已手动停止焊接行走。"));
		return;
	}

	if (R1.califlag != 0)
	{
		AfxMessageBox(_T("标定正在运行，请等标定结束后再开始焊接"));
		return;
	}
	// 停判完全靠图像：没有实时画面就没有终点条件，不允许开走
	if (!g_captureRunning.load() || g_videoSourceFlag == 1)
	{
		AfxMessageBox(_T("开始焊接要用图像判断终点：请先点「加载图像」打开摄像头"));
		return;
	}

	// 停判要靠首帧长度立标准：按下这一刻就必须已经量到，否则开走后几拍就会被判「检不到」
	double startLen = 0.0;
	if (!GetLatestVert87Len(startLen))
	{
		AfxMessageBox(_T("当前没测到 87° 直线，无法判断终点。\n请先打开图像预览，确认画面里能看到 87° 直线再开始焊接。"));
		return;
	}

	// 先把可能还在跑的轴停掉，别和焊接行走抢电机（回零 / 水平 / 竖直 / 旋转）
	KillTimer(7);
	KillTimer(9);
	KillTimer(10);
	KillTimer(11);
	KillTimer(17);
	R1.isSelfRotate = false;
	R1.isHoriMove = false;
	R1.isVertiMove = false;
	R1.VertiMoveCpFlag = false;
	R1.HoriMoveCpFlag = false;

	g_weldRefLen = 0.0;	// 首帧标准在第一个 tick 里取，取到之前不判停
	g_weldShortCount = 0;
	g_weldLostCount = 0;

	// 前进：两轮同向同速。LinearV 用 mm/s，导程换算回 rps 正好与「直线行走」的 W2PSC(1.0) 一致
	R1.ClearAllV();
	R1.LinearV[Left] = R1.Lead[Left] * kWeldWalkRps;
	R1.LinearV[Right] = R1.Lead[Right] * kWeldWalkRps;
	R1.V2PSC();
	Port1.MotorCtrl(R1.PSC[0], R1.PSC[1], R1.PSC[2], R1.PSC[3]);

	m_weldLastTick = GetTickCount();	// 从这一刻开始积分行走距离
	{
		long long seq = 0;
		double tmpLen = 0.0;
		GetLatestVert87Len(tmpLen, &seq);
		g_weldSeq = seq;
		g_weldFrameMs = m_weldLastTick;
	}
	g_weldRunning.store(true);
	SetDlgItemText(IDC_BUTTON_WELD_START, _T("停止焊接"));
	SetTimer(18, 20, nullptr);	// 20ms：积分和停判都够细，又不是每拍都刷界面
	std::cout << "开始焊接: 直线行走开始，起点 87° 直线长度 " << startLen
		<< " px；首帧长度取到后作为标准，连续 " << kWeldRefConfirm
		<< " 帧短于标准即停车" << std::endl;
}

// 定时器 18：累计行走距离 + 停判
void CPage1Dlg::WeldWalkTick()
{
	if (!g_weldRunning.load())
	{
		KillTimer(18);
		return;
	}

	DWORD now = GetTickCount();
	double elapsed = (double)(DWORD)(now - m_weldLastTick) / 1000.0;	// 无符号相减，49.7 天回绕也安全
	m_weldLastTick = now;
	if (elapsed > 0.5) elapsed = 0.5;	// 消息队列卡顿时别把 X0 一下跳很远
	X0 += R1.LinearV[Left] * elapsed;	// 与 StartLineSequence 同一口径，只用于状态栏显示

	// 画面没在更新（预览没开 / 被别的流程停掉）：不能按「检不到线到头」处理，单独停
	long long seq = 0;
	double len = 0.0;
	const bool haveLen = GetLatestVert87Len(len, &seq);
	if (seq != g_weldSeq)
	{
		g_weldSeq = seq;
		g_weldFrameMs = now;
	}
	else if ((DWORD)(now - g_weldFrameMs) > 3000)
	{
		StopWeldWalk();
		AfxMessageBox(_T("焊接停止：3 秒没有新的识别结果（图像预览没在跑？），\n已停止行走以免盲走。"));
		return;
	}

	if (haveLen)
	{
		g_weldLostCount = 0;
		if (g_weldRefLen <= 0.5)
		{
			// 首帧：作为本次行走的标准，这一帧不参与判停
			g_weldRefLen = len;
			g_weldShortCount = 0;
			std::cout << "开始焊接: 首帧 87° 直线长度 " << g_weldRefLen
				<< " px，作为本次行走的标准" << std::endl;
		}
		else
		{
			g_weldShortCount = (len < g_weldRefLen - kWeldRefTol)
				? (g_weldShortCount + 1) : 0;
		}
	}
	else
	{
		if (g_weldRefLen > 0.5) g_weldShortCount = 0;	// 首帧还没取到时不重置，继续等
		++g_weldLostCount;	// 检不到也算「到头」，同样要连续确认
	}

	if (g_weldShortCount >= kWeldRefConfirm || g_weldLostCount >= kWeldLostConfirm)
	{
		const bool lost = (g_weldLostCount >= kWeldLostConfirm);
		const double lastLen = len;
		const double refLen = g_weldRefLen;
		const int shortCount = g_weldShortCount;
		StopWeldWalk();
		if (lost)
		{
			AfxMessageBox(_T("焊接结束：连续多帧检不到 87° 直线，已停止行走。"));
		}
		else
		{
			CString msg;
			msg.Format(_T("焊接结束：87° 直线长度连续 %d 帧短于首帧的 %.1f px")
				_T("（当前 %.1f px），已停止行走。"),
				shortCount, refLen, lastLen);
			AfxMessageBox(msg);
		}
		return;
	}

	char dat[100];
	std::snprintf(dat, sizeof(dat), "Angle:%.2f\nVertDis:%.2f\nHoriDis:%.2f\nX0:%.2f",
		R1.AngleOut, R1.VertOut, R1.HoriOut, X0);
	m_static1 = dat;
	GetDlgItem(IDC_STATIC1)->SetWindowText(m_static1);
}

// 停车：清速度 / 关定时器 / 复位按钮文字（手动停和自动停都走这里）
void CPage1Dlg::StopWeldWalk()
{
	g_weldRunning.store(false);
	g_weldRefLen = 0.0;
	g_weldShortCount = 0;
	g_weldLostCount = 0;
	KillTimer(18);
	R1.ClearAllV();
	R1.V2PSC();
	Port1.MotorCtrl(R1.PSC[0], R1.PSC[1], R1.PSC[2], R1.PSC[3]);
	SetDlgItemText(IDC_BUTTON_WELD_START, _T("开始焊接"));
	std::cout << "开始焊接: 已停车，X0=" << X0 << std::endl;
}

void CPage1Dlg::OnBnClickedButton11()
{
	// TODO: 在此添加控件通知处理程序代码
	UpdateData(TRUE);	// 从控件读取数据

	// 重置旋转状态
	R1.isSelfRotate = false;
	SetTimer(7, 1, nullptr);
	//UpdateData(FALSE);
}

/*若要单独使用这个旋转功能，按照以下步骤
1、重置旋转状态
2、开启1个定时器
3、在定时器里面调用SelfRotate函数
*/
bool CPage1Dlg::SelfRotate(double SetAngle, bool enableCamera)	//以小车轮距中心为中心旋转
{
	UpdateData(TRUE);

	if(!R1.isSelfRotate && abs(SetAngle) >= 0.05)
	{
		R1.isSelfRotate = true;	
		R1.TargetAngleOut = R1.AngleOut + SetAngle;

		// 【已注释：录制视频】旋转时不再打开 AVI 写入器
		//if (enableCamera)	// 是否录视频可选，默认不录
		//camera.OpenFile(R1.AngleOut, R1.TargetAngleOut);

		Log.OpenFile("selfrotation", Log.SelfRotationFile);

		R1.LinearV[Left] = m_speed; // 左轮速度
		R1.LinearV[Right] = m_speed; // 右轮速度
		R1.V2PSC();	// 应用速度控制										 // 线速度均转换为PSC数据
		if (SetAngle >= 0)
		{
			Port1.MotorCtrl(R1.PSC[0], R1.PSC[1], R1.PSC[2], -R1.PSC[3]);
		}
		else
		{
			Port1.MotorCtrl(R1.PSC[0], R1.PSC[1], -R1.PSC[2], R1.PSC[3]);
		}
		QueryPerformanceCounter(&m_lastTime7);  // 记录启动时刻
	}

	// 【已注释：录制视频】不再逐帧写入视频
	//if (enableCamera) CameraRecordSharedFrame();

	LARGE_INTEGER currentTime;
	QueryPerformanceCounter(&currentTime);
	// 计算精确时间间隔（秒）
	double elapsed = static_cast<double>(currentTime.QuadPart - m_lastTime7.QuadPart) / static_cast<double>(m_frequency.QuadPart);
	m_lastTime7 = currentTime;  // 更新上次触发时间
	if (SetAngle > 0) {
		R1.AngleOut = R1.AngleOut + ((2.0 * m_speed) / Tread)*elapsed/ M_PI*180.0;
	}
	else
	{
		R1.AngleOut = R1.AngleOut - ((2.0 * m_speed) / Tread)*elapsed / M_PI*180.0;
	}

	FileUtils::LogDataStruct LogData;
	LogData = R1.GetData();
	LogData.SysTime = GetCurrentTime();
	LogData.point = cv::Point2d(0,0);
	double ms = (double)currentTime.QuadPart * 1000.0 / m_frequency.QuadPart; // 相对值，ms
	//LogData.currentTime = currentTime;
	LogData.currentTime = ms;
	Log.FileSaveData(Log.SelfRotationFile, LogData);

	char dat[100];
	std::snprintf(dat, sizeof(dat), "Angle:%.2f\nVertDis:%.2f\nHoriDis:%.2f\nX0:%.2f", R1.AngleOut, R1.VertOut, R1.HoriOut, X0);
	m_static1 = dat;
	GetDlgItem(IDC_STATIC1)->SetWindowText(m_static1);
	//UpdateData(FALSE);

	if ((SetAngle > 0 && R1.AngleOut >= R1.TargetAngleOut) || (SetAngle < 0 && R1.AngleOut <= R1.TargetAngleOut) || (abs(R1.AngleOut - R1.TargetAngleOut)<0.05))
	{
		KillTimer(7);	// 结束定时器
		R1.ClearAllV();          //清空所有电机线速度
		R1.V2PSC();              //更新速度到PSC
		Port1.MotorCtrl(R1.PSC);  // 所有电机速度为0
		// 【已注释：录制视频】不再关闭/重命名 AVI 文件
		//if (enableCamera) {
		//	camera.CloseFile();
		//	camera.NewName(R1.AngleOut);
		//}
		Log.CloseFile(Log.SelfRotationFile);
		return true;
	}
	return false;
}


// 加载图像按钮：启动摄像头采集，每 100 ms 取一帧，处理后显示在 IDC_PICTURE 上
void CPage1Dlg::OnBnClickedButtonLoadVideo()
{
	KillTimer(13);
	KillTimer(14);
	StopIntersectionRecord();
	g_videoSourceFlag = 0;
	g_useFrozenFrame = false;
	g_lastVideoFrame.release();
	if (g_videoFileCap.isOpened())
		g_videoFileCap.release();

	bool camOpened = true;
	{
		std::lock_guard<std::mutex> lk(g_capLock);	// 与采集线程串行化，避免重复 open
		if (!cap.isOpened())
			camOpened = cap.open(0) != 0;
	}
	if (!camOpened) {
		AfxMessageBox(_T("无法打开摄像头！"));
		return;
	}

	// 重新开始采集时，图像处理从首帧状态开始
	RequestProcessReset();	// 交由图像处理线程清空 ROI / 交点状态
	g_captureFailCount = 0;

	// 100 ms 定时器：每秒处理 10 帧
	g_previewTimerMs = 200;
	SetTimer(13, 200, nullptr);
}

// 按视频标志位获取一帧：标志位为 1 读取视频帧，为 0 读取摄像头帧
static bool GetProcessFrame(cv::Mat& frame)
{
	if (g_videoSourceFlag == 1) {
		if (!g_videoFileCap.isOpened()) {
			if (g_videoFilePath.empty() || !g_videoFileCap.open(g_videoFilePath)) {
				AfxMessageBox(_T("无法打开视频文件！"));
				return false;
			}
		}
		if (!g_videoFileCap.read(frame) || frame.empty()) {
			// 读到视频末尾时回到第一帧再读
			g_videoFileCap.set(cv::CAP_PROP_POS_FRAMES, 0);
			if (!g_videoFileCap.read(frame) || frame.empty()) {
				AfxMessageBox(_T("读取视频帧失败！"));
				return false;
			}
		}
		return true;
	}

	if (!GetLatestFrame(frame))	// 采集线程产出最新帧后取一份副本，摄像头由采集线程负责打开
		return false;
	return true;
}

// 将 CString 转换为 UTF-8，便于写入 txt
static std::string ToUtf8(const CString& text)
{
	if (text.IsEmpty())
		return std::string();
	int len = WideCharToMultiByte(CP_UTF8, 0, text, -1, NULL, 0, NULL, NULL);
	if (len <= 0)
		return std::string();
	std::string out(len, '\0');
	WideCharToMultiByte(CP_UTF8, 0, text, -1, &out[0], len, NULL, NULL);
	out.resize(len - 1);
	return out;
}

// 停止交点记录
static void StopIntersectionRecord()
{
	if (g_intersectionLog.is_open()) {
		g_intersectionLog.flush();
		g_intersectionLog.close();
	}
	g_intersectionRecordAxis = 0;
	g_intersectionFrameIndex = 0;
}

// 将当前帧处理得到的两个交点写入 txt
static void WriteIntersectionRecord(const cv::Point2d& p1In, const cv::Point2d& p2In)
{
	if (g_intersectionRecordAxis == 0 || !g_intersectionLog.is_open())
		return;

	// 入参只读：下面要按 x 排序做交换，这里拷一份
	cv::Point2d p1 = p1In;
	cv::Point2d p2 = p2In;

	// 只有两个交点都有效时才记录
	if (p1.x <= 0 || p1.y <= 0 || p2.x <= 0 || p2.y <= 0)
		return;

	// 按 x 坐标区分左点和右点
	if (p1.x > p2.x)
		std::swap(p1, p2);

	++g_intersectionFrameIndex;

	SYSTEMTIME st;
	GetLocalTime(&st);

	CString line;
	line.Format(_T("（%.1f，%.1f）\t（%.1f，%.1f）\t%02d:%02d:%02d.%03d\t第%d帧\r\n"),
		p1.x, p1.y, p2.x, p2.y,
		st.wHour, st.wMinute, st.wSecond, st.wMilliseconds,
		g_intersectionFrameIndex);

	g_intersectionLog << ToUtf8(line);
	g_intersectionLog.flush();
}



// 图像处理测试：已加载视频时读取视频帧，否则读取摄像头帧，显示预处理和 Hough 直线检测的中间结果
void CPage1Dlg::OnBnClickedButton6()
{
	cv::Mat frame;
	if (g_useFrozenFrame && !g_lastVideoFrame.empty())
		frame = g_lastVideoFrame;
	else if (!GetProcessFrame(frame))
		return;

	// testData 独立于 framedata/g_videoData，避免影响正常识别状态
	ImgData testData;
	g_showImageDebug = true;
	task.HoughgetIntersection(testData, frame, cv::Point2d(0, 0));
	g_showImageDebug = false;

	// 构造最终 Hough 检测结果图像，仅用于 OpenCV 调试窗口显示
	cv::Mat display = frame.clone();

	// 先画出 HoughLinesP 检测到的所有长直线
	for (const auto& l : testData.long_lines) {
		cv::line(display,
			cv::Point(l[0], l[1]), cv::Point(l[2], l[3]),
			cv::Scalar(255, 0, 0), 1, cv::LINE_AA);
	}

	// 再叠加筛选后的目标直线、ROI 和交点
	DrawVideoOverlay(display, testData);

	cv::imshow("result", display);
	cv::waitKey(30);
}

// 调试：只走 ROI 预处理那一条分支（roipreprocessImage），把它的中间结果全弹出来。
// 关键点：g_showImageDebug 是 thread_local，「图像处理」工作线程里恒为 false，
// 所以正常预览时不会弹窗；本函数在 UI 线程执行，这里置 true 只影响本次调用。
// HighGUI 的窗口靠 waitKey 泵消息才会真正绘制，末尾必须泵一小会儿，否则窗口是白块。
void CPage1Dlg::OnBnClickedButtonRoiDebug()
{
	cv::Mat frame;
	if (g_useFrozenFrame && !g_lastVideoFrame.empty())
		frame = g_lastVideoFrame;
	else if (!GetProcessFrame(frame))
		return;

	ImgData data;
	data.inputcolor = frame;

	// 优先沿用主流程已锁定的 ROI 条带（锁定后 ROI 不再变化）；取不到就用整图，
	// 保证这段链路一定能跑通，不依赖当前是否已经检出两个交点。
	cv::Rect roi(0, 0, frame.cols, frame.rows);
	bool has_roi = false;
	{
		std::lock_guard<std::mutex> rk(g_procResultLock);
		if (!g_videoData.roi_region.empty())
		{
			const cv::Rect r = g_videoData.roi_region.back();
			if (r.x >= 0 && r.y >= 0 && r.width > 0 && r.height > 0 &&
				r.x + r.width <= frame.cols && r.y + r.height <= frame.rows)
			{
				roi = r;
				has_roi = true;
			}
		}
	}

	data.roi_region.push_back(roi);
	data.input_roicolor = data.inputcolor(roi);
	std::cout << "ROI 调试: " << (has_roi ? "使用已锁定条带" : "ROI 未锁定, 改用整图")
		<< " x=" << roi.x << " w=" << roi.width << " h=" << roi.height << std::endl;

	g_showImageDebug = true;
	ImgProcess process;
	process.roipreprocessImage(data);
	g_showImageDebug = false;

	// 最多泵 300ms，用户按键可提前结束
	for (int i = 0; i < 20 && cv::waitKey(10) < 0; ++i) {}
}

// 直线方程显示：按视频标志位读取视频帧或摄像头帧，执行 Hough 检测并显示全部直线方程和倾角
void CPage1Dlg::OnBnClickedButton7()
{
	cv::Mat frame;
	if (g_useFrozenFrame && !g_lastVideoFrame.empty())
		frame = g_lastVideoFrame;
	else if (!GetProcessFrame(frame))
		return;

	// 与 FrameProcess 使用相同的 Hough 检测流程，但不影响正常识别状态
	ImgData data;
	data.inputcolor = frame;

	ImgProcess process;
	img_lines lines;
	process.preprocessImage(data);
	lines.detectLongLines(data.skeleton, data.inputcolor, data.long_lines, 30, 30, 100);

	// 按直线长度从长到短排序，长度相同的先保留
	std::vector<cv::Vec4i> allLines = data.long_lines;
	std::sort(allLines.begin(), allLines.end(),
		[](const cv::Vec4i& a, const cv::Vec4i& b) {
			return norm(Point(a[0], a[1]) - Point(a[2], a[3])) >
			       norm(Point(b[0], b[1]) - Point(b[2], b[3]));
		});

	// 计算直线倾角。直线无方向，按 0～180° 的最小夹角比较
	auto lineAngle = [&lines](cv::Vec4i l) {
		LineEquation eq = lines.getLineEquation(l);
		return eq.is_vertical ? 90.0 : atan(eq.a) * 180.0 / CV_PI;
	};
	auto angleDiff = [](double a, double b) {
		double d = std::fabs(a - b);
		if (d > 180.0) d = std::fmod(d, 180.0);
		return std::min(d, 180.0 - d);
	};

	// 角度相差 2° 以内、且到原点距离相差 50 像素以内的直线只保留最长的那一条
	std::vector<cv::Vec4i> displayLines;
	cv::Point origin(0, 0);
	for (const auto& line : allLines) {
		const double angle = lineAngle(line);
		LineEquation eqLine = lines.getLineEquation(line);
		const double dist = lines.pointToLineDistance(origin, eqLine);
		bool hasSimilar = false;
		for (const auto& kept : displayLines) {
			LineEquation eqKept = lines.getLineEquation(kept);
			const double distKept = lines.pointToLineDistance(origin, eqKept);
			if (angleDiff(angle, lineAngle(kept)) <= 2.0 &&
				std::fabs(dist - distKept) < 50.0) {
				hasSimilar = true;
				break;
			}
		}
		if (!hasSimilar)
			displayLines.push_back(line);
	}

	CString msg;
	msg.Format(_T("Hough 变换共检测到 %d 条直线，角度去重后显示 %d 条：\r\n\r\n"),
		(int)data.long_lines.size(), (int)displayLines.size());

	CString info;
	for (size_t i = 0; i < displayLines.size(); ++i) {
		LineEquation eq = lines.getLineEquation(displayLines[i]);
		double angle = eq.is_vertical ? 90.0 : atan(eq.a) * 180.0 / CV_PI;
		if (eq.is_vertical)
			info.Format(_T("%d. x = %.2f，倾角：%.2f°\r\n"), (int)(i + 1), eq.x0, angle);
		else
			info.Format(_T("%d. y = %.4fx + %.4f，倾角：%.2f°\r\n"), (int)(i + 1), eq.a, eq.b, angle);
		msg += info;
	}

	if (displayLines.empty())
		msg += _T("未检测到直线");
	else
		msg += _T("\r\n（倾角为图像坐标系下相对水平方向的夹角）");

	AfxMessageBox(msg);
}

// 视频加载：选择视频文件，逐帧执行与“加载图像”按钮相同的图像处理并显示
void CPage1Dlg::OnBnClickedButton21()
{
	CFileDialog dlg(TRUE, NULL, NULL,
		OFN_HIDEREADONLY | OFN_FILEMUSTEXIST,
		_T("视频文件 (*.avi;*.mp4;*.mov;*.mkv;*.wmv)|*.avi;*.mp4;*.mov;*.mkv;*.wmv|所有文件 (*.*)|*.*||"),
		this);
	if (dlg.DoModal() != IDOK)
		return;

	KillTimer(13);
	KillTimer(14);
	StopIntersectionRecord();
	if (g_videoFileCap.isOpened())
		g_videoFileCap.release();

	// OpenCV 在 Windows 下使用窄字符路径，这里按系统 ANSI 代码页转换
	CStringA pathA(dlg.GetPathName());
	g_videoFilePath = std::string(pathA.GetString());
	if (!g_videoFileCap.open(g_videoFilePath)) {
		g_videoSourceFlag = 0;
		AfxMessageBox(_T("无法打开视频文件！"));
		return;
	}
	g_videoSourceFlag = 1;
	g_useFrozenFrame = false;
	g_lastVideoFrame.release();

	RequestProcessReset();	// 交由图像处理线程清空 ROI / 交点状态

	// 100 ms 定时器：每秒处理 10 帧
	SetTimer(14, 200, nullptr);
}

//水平滑块移动指定距离
void CPage1Dlg::OnBnClickedButton13()
{
	// TODO: 在此添加控件通知处理程序代码
	UpdateData(TRUE);	// 从控件读取数据


	R1.isHoriMove = false;// 重置水平移动状态
	R1.HoriMoveCpFlag = false;
	SetTimer(10, 1, nullptr);
	//UpdateData(FALSE);
}

bool CPage1Dlg::Hori_Move(double distance, bool enableCamera)
{
	UpdateData(TRUE);
	if (!R1.isHoriMove && abs(distance) > 0.05)
	{
		R1.isHoriMove = true;
		//R1.TargetHoriOut = R1.HoriOut + horitemp;
		R1.TargetHoriOut = R1.HoriOut + distance;

		// 【已注释：录制视频】水平移动时不再打开 AVI 写入器
		//if (enableCamera)	// 是否录视频可选，默认不录制
		//camera.OpenFile(R1.HoriOut, R1.TargetHoriOut);

		//if (horitemp >= 0) {
		if (distance > 0) {
			R1.LinearV[Hori] = 1.5; // 水平滑块速度
		}
		if (distance < 0) {
			R1.LinearV[Hori] = -1.5; // 水平滑块速度
		}
		R1.V2PSC();// 线速度均转换为PSC数据
		Port1.MotorCtrl(R1.PSC[0], R1.PSC[1], R1.PSC[2], R1.PSC[3]);// 应用速度控制
		QueryPerformanceCounter(&m_lastTime13);  // 记录启动时刻
	}

	// 【已注释：录制视频】不再逐帧写入视频
	//if (enableCamera) CameraRecordSharedFrame();

	LARGE_INTEGER currentTime;
	QueryPerformanceCounter(&currentTime);
	// 计算精确时间间隔（秒）
	double elapsed = static_cast<double>(currentTime.QuadPart - m_lastTime13.QuadPart) / static_cast<double>(m_frequency.QuadPart);
	m_lastTime13 = currentTime;  // 更新上次触发时间
	R1.HoriOut = R1.HoriOut + elapsed*R1.LinearV[Hori];

	char dat[100];
	std::snprintf(dat, sizeof(dat), "Angle:%.2f\nVertDis:%.2f\nHoriDis:%.2f\nX0:%.2f", R1.AngleOut, R1.VertOut, R1.HoriOut, X0);
	m_static1 = dat;
	GetDlgItem(IDC_STATIC1)->SetWindowText(m_static1);
	//UpdateData(FALSE);

	if ((distance > 0 && R1.HoriOut >= R1.TargetHoriOut) || (distance < 0 && R1.HoriOut <= R1.TargetHoriOut) || (abs(R1.HoriOut - R1.TargetHoriOut) <= 0.05))
	{
		R1.ClearAllV();          //清空所有电机线速度
		R1.V2PSC();              //更新速度到PSC
		Port1.MotorCtrl(R1.PSC);  // 所有电机速度为0
		KillTimer(10);
		R1.HoriMoveCpFlag = true;
		// 【已注释：录制视频】不再关闭/重命名 AVI 文件
		//if (enableCamera) {
		//	camera.CloseFile();
		//	camera.NewName(R1.HoriOut);		// 更新保存.avi文件的名称
		//}
		return true;
	}
	return false;

}

//竖直滑块移动指定距离
void CPage1Dlg::OnBnClickedButton14()
{
	// TODO: 在此添加控件通知处理程序代码
	UpdateData(TRUE);	// 从控件读取数据

	
	R1.isVertiMove = false;// 重置水平移动状态
	R1.VertiMoveCpFlag = false;
	SetTimer(11, 1, nullptr);

	//UpdateData(FALSE);
}

bool CPage1Dlg::Verti_Move(double distance, bool enableCamera)
{
	// TODO: 在此添加控件通知处理程序代码
	UpdateData(TRUE);	// 从控件读取数据
	if (!R1.isVertiMove && abs(distance) > 0.05)
	{
		R1.isVertiMove = true;
		//R1.TargetVertOut = R1.VertOut + vertitemp;
		R1.TargetVertOut = R1.VertOut - distance;

		// 【已注释：录制视频】竖直移动时不再打开 AVI 写入器
		//if (enableCamera)	// 是否录视频可选，默认不录
		//camera.OpenFile(R1.VertOut, R1.TargetVertOut);

		if (distance > 0) {
			R1.LinearV[Vert] = -1.0; // 竖直滑块速度
		}
		if (distance < 0) {
			R1.LinearV[Vert] = 1.0; // 竖直滑块速度
		}
		R1.V2PSC();// 线速度均转换为PSC数据
		Port1.MotorCtrl(R1.PSC[0], R1.PSC[1], R1.PSC[2], R1.PSC[3]);// 应用速度控制
		QueryPerformanceCounter(&m_lastTime13);  // 记录启动时刻
	}

	// 【已注释：录制视频】不再逐帧写入视频
	//if (enableCamera) CameraRecordSharedFrame();

	LARGE_INTEGER currentTime;
	QueryPerformanceCounter(&currentTime);
	// 计算精确时间间隔（秒）
	double elapsed = static_cast<double>(currentTime.QuadPart - m_lastTime13.QuadPart) / static_cast<double>(m_frequency.QuadPart);
	m_lastTime13 = currentTime;  // 更新上次触发时间
	R1.VertOut = R1.VertOut + elapsed*R1.LinearV[Vert];

	char dat[100];
	std::snprintf(dat, sizeof(dat), "Angle:%.2f\nVertDis:%.2f\nHoriDis:%.2f\nX0:%.2f", R1.AngleOut, R1.VertOut, R1.HoriOut, X0);//将格式化字符串写入数组dat
	m_static1 = dat;
	GetDlgItem(IDC_STATIC1)->SetWindowText(m_static1);
	//UpdateData(FALSE);

	if ((distance > 0 && R1.VertOut <= R1.TargetVertOut) || (distance < 0 && R1.VertOut >= R1.TargetVertOut) || abs(R1.VertOut - R1.TargetVertOut) < 0.05)
	{
		R1.ClearAllV();          //清空所有电机线速度
		R1.V2PSC();              //更新速度到PSC
		Port1.MotorCtrl(R1.PSC);  // 所有电机速度为0
		KillTimer(11);
		R1.VertiMoveCpFlag = true;
		// 【已注释：录制视频】不再关闭/重命名 AVI 文件
		//if (enableCamera) {
		//	camera.CloseFile();
		//	camera.NewName(R1.VertOut);
		//}
		return true;
	}
	return false;
}

// ---- 初始回零闭环参数 ----
// 四个入口（初始角度 / 竖直初始 / 水平初始 / 初始焊点）走同一套逻辑：
//   用图像测一次残差 → 移动 → 到位后再测一次 → 残差仍 > 容差就再移动，≤ 容差就停。
// 容差按需求取 1（角度 1°、竖直/水平 1 mm），比原来的 0.05 宽松，避免在测量噪声上反复微调；
// 同一轴累计移动 kInitMaxIter 次仍不收敛也会停下并打印日志。
static const double kInitTolAngle = 1.0;	// 度：偏离角 ≤ 1° 不再旋转
static const double kInitTolVerti = 1.0;	// mm：竖直残差 ≤ 1 mm 不再移动
static const double kInitTolHori = 1.0;		// mm：水平残差 ≤ 1 mm 不再移动
static const int    kInitMaxIter = 5;		// 同一轴最多移动 5 次
static const DWORD  kInitMoveTimeoutMs = 60000;	// 单次移动超时（与原来 timer10/11 的兜底一致）

// 图像测量是否成功：CalculateHori/Verti/AngleOffset 失败时也返回 0，
// 和“残差正好是 0”分不开，闭环里必须靠这个标志区分，否则会把失败当成已到位
static bool g_initMeasureOk = false;

enum InitScope
{
	kInitScopeAngle = 1,	// 初始角度
	kInitScopeVerti = 2,	// 竖直初始
	kInitScopeHori = 4,		// 水平初始
	kInitScopeAll = 7		// 初始焊点：角度 → 竖直 → 水平
};

// 初始焊点：角度 → 竖直 → 水平，每一轴都是「测一次→移动→复测」，残差 > 1 再动
void CPage1Dlg::OnBnClickedButton15()
{
	StartInitSequence(kInitScopeAll);
}

// 解析「偏差角度」编辑框：允许正负小数（度），空串、带杂字符、超范围都算无效
static bool ParseAngleDeg(const CString& text, double& value)
{
	CString s = text;
	s.Trim();
	if (s.IsEmpty())
		return false;

	TCHAR* end = nullptr;
	const double v = _tcstod(s, &end);
	if (end == (LPCTSTR)s || *end != _T('\0'))
		return false;
	if (!(v == v) || v > 360.0 || v < -360.0)	// NaN 或明显不合理的值
		return false;

	value = v;
	return true;
}

// 回零入口：按 scope 校验标定数据、清标志，把状态机放到第一个要做的轴。
// 之后全部由 FindInitial（定时器 9）推进，按钮 handler 不再自己启动移动定时器。
void CPage1Dlg::StartInitSequence(int scope)
{
	UpdateData(TRUE);

	if (R1.califlag != 0)
	{
		AfxMessageBox(_T("标定正在运行，请等标定结束后再做初始回零"));
		return;
	}
	if (!g_captureRunning.load())
	{
		AfxMessageBox(_T("摄像头未启动：初始回零要用图像测距离，请先点「加载图像」"));
		return;
	}
	if ((scope & kInitScopeAngle) && !g_angleCaliValid)
	{
		AfxMessageBox(_T("尚未完成角度标定，无法回零（请先做「角度标定」）"));
		return;
	}
	if ((scope & kInitScopeVerti) && !g_vertiCaliValid)
	{
		AfxMessageBox(_T("尚未完成竖直标定，无法竖直回零（请先做「竖直标定」）"));
		return;
	}
	if ((scope & kInitScopeHori) && !g_horiCaliValid)
	{
		AfxMessageBox(_T("尚未完成水平标定，无法水平回零（请先做「水平标定」）"));
		return;
	}
	if ((scope & kInitScopeHori) &&
		(g_fixedPointX.load(std::memory_order_relaxed) < 0 ||
			g_fixedPointY.load(std::memory_order_relaxed) < 0))
	{
		AfxMessageBox(_T("水平初始需要固定点：请先填固定点 X / Y 并点「设置固定点」"));
		return;
	}

	// 角度偏差修正：启用时必须先有一个可用的偏差角，否则宁可中止也不带着垃圾值跑完整套回零
	m_angleCorrDone = false;
	m_angleCorrDeg = 0.0;
	if (g_angleCorrEnabled.load(std::memory_order_relaxed))
	{
		CString corrText;
		GetDlgItemText(IDC_EDIT_ANGLE_CORR, corrText);
		if (!ParseAngleDeg(corrText, m_angleCorrDeg))
		{
			AfxMessageBox(_T("已启用角度偏差修正，但「偏差角度」不是有效数字。\n请先填入角度值（度，可正可负），或取消角度修正。"));
			return;
		}
		if (std::fabs(m_angleCorrDeg) < 0.05)
			std::cout << "StartInitSequence: 角度偏差修正已启用，但偏差角 < 0.05°，本次不做额外旋转" << std::endl;
		else
			std::cout << "StartInitSequence: 角度偏差修正已启用，角度阶段结束后旋转 "
				<< m_angleCorrDeg << "°" << std::endl;
	}

	// 停掉可能还在跑的移动定时器，避免和状态机抢同一个轴（已在标定中就前面就退出了）
	KillTimer(9);
	KillTimer(10);
	KillTimer(11);
	KillTimer(17);

	m_initScope = scope;
	m_initIterAngle = 0;
	m_initIterVerti = 0;
	m_initIterHori = 0;
	m_initMoveStart = 0;

	R1.isSelfRotate = false;
	R1.isVertiMove = false;
	R1.isHoriMove = false;
	R1.VertiMoveCpFlag = false;
	R1.HoriMoveCpFlag = false;

	if (scope & kInitScopeAngle)      R1.FindInitialState = Robot::State::AngleInitPrev;
	else if (scope & kInitScopeVerti) R1.FindInitialState = Robot::State::VertiInitPrev;
	else                              R1.FindInitialState = Robot::State::HoriInitPrev;

	std::cout << "StartInitSequence: scope=" << scope
		<< "（1=角度 2=竖直 4=水平），容差 角度" << kInitTolAngle
		<< "deg / 竖直" << kInitTolVerti << "mm / 水平" << kInitTolHori << "mm，单轴最多 "
		<< kInitMaxIter << " 次" << std::endl;

	SetTimer(9, 10, nullptr);	// 10ms：与原来 timer10/11/17 的驱动节奏一致，移动曲线不变粗
}

void CPage1Dlg::FindInitial()	// 初始回零状态机（定时器 9）：测残差 → 移动 → 复测，收敛或到上限才进下一轴
{
	UpdateData(TRUE);

	// 角度阶段结束后该进哪个轴：竖直 → 水平 → 结束
	auto nextAfterAngle = [this]() -> Robot::State {
		return (m_initScope & kInitScopeVerti) ? Robot::State::VertiInitPrev
			: (m_initScope & kInitScopeHori) ? Robot::State::HoriInitPrev
			: Robot::State::End;
	};

	// 满足条件时启动一次偏差旋转：只有启用、还没做过、且偏差角非 0 才动
	auto startAngleCorr = [this]() -> bool {
		if (!g_angleCorrEnabled.load(std::memory_order_relaxed) || m_angleCorrDone)
			return false;
		// SelfRotate 内部低于 0.05° 不启动（会原地累计 AngleOut 却不转轮子），这里门槛保持一致
		if (std::fabs(m_angleCorrDeg) < 0.05)
			return false;

		m_angleCorrDone = true;	// 每次回零只补一次
		selfrotateangle = m_angleCorrDeg;
		R1.SetAngle = m_angleCorrDeg;
		R1.isSelfRotate = false;
		m_initMoveStart = GetTickCount();

		CString deg_text;	// 「绕中心旋转」输入框跟着显示这次修正的角度，方便现场核对
		deg_text.Format(_T("%f"), m_angleCorrDeg);
		GetDlgItem(IDC_EDIT8)->SetWindowText(deg_text);

		std::cout << "FindInitial[角度修正] 初始角度已就位，绕中心旋转偏差角 "
			<< m_angleCorrDeg << "°" << std::endl;
		return true;
	};

	switch (R1.FindInitialState)
	{
	case Robot::State::AngleInitPrev:
	{
		// 每进这个状态就重新测一次：第一次是首测，移动完回来就是复测
		const double devDeg = CalculateAngleOffset();
		if (!g_initMeasureOk)
		{
			std::cout << "FindInitial[角度] 图像测量失败（没有可用的两交点/倾角），中止回零" << std::endl;
			AfxMessageBox(_T("角度测量失败：本帧没有可用的两交点，回零已中止。\n请检查相机画面后重试。"));
			R1.FindInitialState = Robot::State::End;
			break;
		}
		selfrotateangle = -devDeg;
		R1.SetAngle = selfrotateangle;
		R1.isSelfRotate = false;

		CString deg_text;	// 更新“绕中心旋转”输入框
		deg_text.Format(_T("%f"), selfrotateangle);
		GetDlgItem(IDC_EDIT8)->SetWindowText(deg_text);

		std::cout << "FindInitial[角度] 第 " << (m_initIterAngle + 1) << " 次测量: 残差 "
			<< selfrotateangle << " deg" << std::endl;

		const bool done = (std::fabs(selfrotateangle) <= kInitTolAngle);
		const bool giveUp = (!done && m_initIterAngle >= kInitMaxIter);
		if (done || giveUp)
		{
			if (done)
				std::cout << "FindInitial[角度] 残差 ≤ " << kInitTolAngle << "°，停止旋转" << std::endl;
			else
				std::cout << "FindInitial[角度] 已旋转 " << m_initIterAngle << " 次仍 > "
					<< kInitTolAngle << "°，停止（请检查角度标定）" << std::endl;
			// 角度已收敛（或到迭代上限）：先补一次偏差修正，再进下一轴
			R1.FindInitialState = startAngleCorr() ? Robot::State::AngleCorrMove : nextAfterAngle();
		}
		else
		{
			++m_initIterAngle;
			m_initMoveStart = GetTickCount();
			R1.FindInitialState = Robot::State::AngleInitMove;
		}
		break;
	}
	case Robot::State::AngleInitMove:
		// 旋转到位后回到 Prev 复测；残差还大于容差就会再进一次 Move
		if (SelfRotate(R1.SetAngle, false))
		{
			Sleep(200);	// 停稳再测，别把残余抖动当残差
			R1.FindInitialState = Robot::State::AngleInitPrev;
		}
		else if (GetTickCount() - m_initMoveStart > kInitMoveTimeoutMs)
		{
			std::cout << "FindInitial[角度] 旋转超时未到位，强制停车" << std::endl;
			R1.ClearAllV();
			R1.V2PSC();
			Port1.MotorCtrl(R1.PSC);
			R1.isSelfRotate = false;
			R1.FindInitialState = nextAfterAngle();
		}
		break;
	case Robot::State::AngleCorrMove:
		// 偏差修正只是一次额外叠加的旋转：到位就进下一轴，不再回头复测角度
		if (SelfRotate(R1.SetAngle, false))
		{
			Sleep(200);
			R1.isSelfRotate = false;	// 停止后立刻清标志，避免下次回零前残留
			std::cout << "FindInitial[角度修正] 偏差旋转完成，进入下一阶段" << std::endl;
			R1.FindInitialState = nextAfterAngle();
		}
		else if (GetTickCount() - m_initMoveStart > kInitMoveTimeoutMs)
		{
			std::cout << "FindInitial[角度修正] 旋转超时未到位，强制停车" << std::endl;
			R1.ClearAllV();
			R1.V2PSC();
			Port1.MotorCtrl(R1.PSC);
			R1.isSelfRotate = false;
			R1.FindInitialState = nextAfterAngle();
		}
		break;
	case Robot::State::VertiInitPrev:
	{
		// 与“竖直初始”按钮同一取数：CalculateVerti 返回值在按钮里取反，这里保持一致
		R1.SetVertiDis = -CalculateVerti();
		if (!g_initMeasureOk)
		{
			std::cout << "FindInitial[竖直] 图像测量失败（未检出 75° 直线），中止回零" << std::endl;
			AfxMessageBox(_T("竖直测量失败：本帧没有可用的 75° 直线，回零已中止。\n请检查相机画面后重试。"));
			R1.FindInitialState = Robot::State::End;
			break;
		}
		CString mm_text;	// 更新控件值
		mm_text.Format(_T("%f"), R1.SetVertiDis);
		GetDlgItem(IDC_EDIT10)->SetWindowText(mm_text);
		R1.isVertiMove = false;
		R1.VertiMoveCpFlag = false;

		std::cout << "FindInitial[竖直] 第 " << (m_initIterVerti + 1) << " 次测量: 残差 "
			<< R1.SetVertiDis << " mm" << std::endl;

		const bool done = (std::fabs(R1.SetVertiDis) <= kInitTolVerti);
		const bool giveUp = (!done && m_initIterVerti >= kInitMaxIter);
		if (done || giveUp)
		{
			if (done)
				std::cout << "FindInitial[竖直] 残差 ≤ " << kInitTolVerti << " mm，停止移动" << std::endl;
			else
				std::cout << "FindInitial[竖直] 已移动 " << m_initIterVerti << " 次仍 > "
					<< kInitTolVerti << " mm，停止（请检查竖直标定）" << std::endl;
			R1.FindInitialState = (m_initScope & kInitScopeHori) ? Robot::State::HoriInitPrev
				: Robot::State::End;
		}
		else
		{
			++m_initIterVerti;
			m_initMoveStart = GetTickCount();
			R1.FindInitialState = Robot::State::VertiInitMove;
		}
		break;
	}
	case Robot::State::VertiInitMove:
		if (Verti_Move(R1.SetVertiDis))
		{
			Sleep(200);	// 停稳再测，别把滑块的余振当残差
			R1.FindInitialState = Robot::State::VertiInitPrev;
		}
		else if (GetTickCount() - m_initMoveStart > kInitMoveTimeoutMs)
		{
			std::cout << "FindInitial[竖直] 移动超时未到位，强制停车" << std::endl;
			R1.ClearAllV();
			R1.V2PSC();
			Port1.MotorCtrl(R1.PSC);
			R1.isVertiMove = false;
			R1.FindInitialState = (m_initScope & kInitScopeHori) ? Robot::State::HoriInitPrev
				: Robot::State::End;
		}
		break;
	case Robot::State::HoriInitPrev:
	{
		R1.SetHoriDis = CalculateHori();
		if (!g_initMeasureOk)
		{
			std::cout << "FindInitial[水平] 图像测量失败（未检出两交点），中止回零" << std::endl;
			AfxMessageBox(_T("水平测量失败：本帧没有可用的两交点，回零已中止。\n请检查相机画面后重试。"));
			R1.FindInitialState = Robot::State::End;
			break;
		}
		CString mm_text;	// 更新控件值
		mm_text.Format(_T("%f"), R1.SetHoriDis);
		GetDlgItem(IDC_EDIT9)->SetWindowText(mm_text);
		R1.isHoriMove = false;
		R1.HoriMoveCpFlag = false;

		std::cout << "FindInitial[水平] 第 " << (m_initIterHori + 1) << " 次测量: 残差 "
			<< R1.SetHoriDis << " mm" << std::endl;

		const bool done = (std::fabs(R1.SetHoriDis) <= kInitTolHori);
		const bool giveUp = (!done && m_initIterHori >= kInitMaxIter);
		if (done || giveUp)
		{
			if (done)
				std::cout << "FindInitial[水平] 残差 ≤ " << kInitTolHori << " mm，停止移动" << std::endl;
			else
				std::cout << "FindInitial[水平] 已移动 " << m_initIterHori << " 次仍 > "
					<< kInitTolHori << " mm，停止（请检查水平标定）" << std::endl;
			R1.FindInitialState = Robot::State::End;
		}
		else
		{
			++m_initIterHori;
			m_initMoveStart = GetTickCount();
			R1.FindInitialState = Robot::State::HoriInitMove;
		}
		break;
	}
	case Robot::State::HoriInitMove:
		if (Hori_Move(R1.SetHoriDis))
		{
			Sleep(200);	// 停稳再测，别把滑块的余振当残差
			R1.FindInitialState = Robot::State::HoriInitPrev;
		}
		else if (GetTickCount() - m_initMoveStart > kInitMoveTimeoutMs)
		{
			std::cout << "FindInitial[水平] 移动超时未到位，强制停车" << std::endl;
			R1.ClearAllV();
			R1.V2PSC();
			Port1.MotorCtrl(R1.PSC);
			R1.isHoriMove = false;
			R1.FindInitialState = Robot::State::End;
		}
		break;
	case Robot::State::End:
	default:
		KillTimer(9);
		std::cout << "FindInitial: 回零流程结束" << std::endl;
		break;
	}
}





double CPage1Dlg::CalculateHori()
{
	UpdateData(TRUE);
	g_initMeasureOk = false;
	if (!g_captureRunning.load()) return 0;
	if (!EnsureCaptureReady(5000))
	{
		ReportCaptureNotReady("CalculateHori");
		return 0;
	}
	std::cout << "CalculateHori 采集帧率(fps)=" << MeasureCaptureFps(400) << std::endl;

	// 采样量与 CalibrateHori 完全一致：固定点到「y = 两交点连线中点纵坐标」的有符号像素距离，
	// 直接代进水平拟合式反推实际需要移动的距离
	const int fixX = g_fixedPointX.load(std::memory_order_relaxed);
	const int fixY = g_fixedPointY.load(std::memory_order_relaxed);
	if (fixX < 0 || fixY < 0)
	{
		AfxMessageBox(_T("水平初始需要固定点：请先在界面左下角填写固定点 X / Y，并点一下「设置固定点」。"));
		return 0;
	}
	const cv::Point2d fixPt(fixX, fixY);
	cv::Mat frame;
	const DWORD settleMs = 150;	// 每次取帧前等待固定时长，与帧率解耦（原 8 帧@30fps约267ms）
	vector<double> sumx, sumx1;
	for (int i = 0; i < 10; ++i)
	{
		if (!WaitSettleFrame(frame, settleMs))
		{
			std::cout << "CalculateHori: 等待新帧超时，终止本次取帧" << std::endl;
			break;
		}
		const vector<Point2d> pts = task.getIntersection(framedata, frame, Point2d(0, 0));
		double d_temp = 0.0;
		if (pts.size() < 2 ||
			!FixedPointMidYDist(pts[0], pts[1], fixPt, frame.cols, frame.rows, d_temp))
			continue;	// 两个交点不全，本帧没有可用的连线
		sumx.push_back(d_temp);
	}
	if (sumx.size() < 3)
	{
		std::cout << "CalculateHori: 有效样本不足(" << sumx.size() << ")，返回 0" << std::endl;
		return 0;
	}
	sumx1 = removeOutliersIQRSmallSample(sumx);
	if (sumx1.empty()) return 0;
	double x1 = accumulate(sumx1.begin(), sumx1.end(), 0.0) / sumx1.size();
	double mm1 = R1.Hori_a*x1 + R1.Hori_b;
	g_initMeasureOk = true;
	return mm1;
}

//竖直初始
// 竖直初始：测残差 → 移动 → 复测，残差 > 1mm 再移动
void CPage1Dlg::OnBnClickedButton16()
{
	StartInitSequence(kInitScopeVerti);
}


double CPage1Dlg::CalculateVerti()
{
	UpdateData(TRUE);	// 从控件读取数据
	g_initMeasureOk = false;
	if (!g_captureRunning.load()) return 0;
	if (!EnsureCaptureReady(5000))
	{
		ReportCaptureNotReady("CalculateVerti");
		return 0;
	}
	std::cout << "CalculateVerti 采集帧率(fps)=" << MeasureCaptureFps(400) << std::endl;
	cv::Mat frame;
	const DWORD settleMs = 150;	// 每次取帧前等待固定时长，与帧率解耦（原 8 帧@30fps约267ms）
	vector<double> sumy, sumy1;	// 存 75 度直线在 y=480 处的 x（变量名沿用旧版）
	for (int i = 0; i < 10; ++i)
	{
		if (!WaitSettleFrame(frame, settleMs))
		{
			std::cout << "CalculateVerti: 等待新帧超时，终止本次取帧" << std::endl;
			break;
		}
		// 同 CalibrateVerti：不另起 task 重算，交给图像处理线程（共用 g_videoTask 的 ROI 状态）
		const long long jobId = SubmitProcessFrame(frame);
		cv::Point2d p1(0, 0), p2(0, 0);
		double x75 = 0.0;
		bool x75_valid = false;
		if (!WaitProcessIntersection(jobId, p1, p2, 2000, nullptr, &x75, &x75_valid))
		{
			std::cout << "CalculateVerti: 等待识别结果超时，跳过本次采样" << std::endl;
			continue;
		}
		// 竖直初始采样量：75 度直线与 y=480 的交点横坐标（旧版取 P1 的 y）
		if (!x75_valid || !std::isfinite(x75))
		{
			std::cout << "CalculateVerti: 本帧未检出 75 度直线，跳过" << std::endl;
			continue;
		}
		double x_temp = x75;
		sumy.push_back(x_temp);
	}
	if (sumy.size() < 3)
	{
		std::cout << "CalculateVerti: 有效样本不足(" << sumy.size() << ")，返回 0" << std::endl;
		return 0;
	}
	sumy1 = removeOutliersIQRSmallSample(sumy);
	if (sumy1.empty()) return 0;
	double x1 = accumulate(sumy1.begin(), sumy1.end(), 0.0) / sumy1.size();
	double mm1 = R1.Verti_a *x1 + R1.Verti_b;
	g_initMeasureOk = true;
	return -mm1;
}

// 初始角度取数：采集 10 帧，用角度标定方程把“两交点连线倾角”换算成机器人当前角度。
// 返回值为当前角度（度）；取数失败返回 0。
double CPage1Dlg::CalculateAngleOffset()
{
	UpdateData(TRUE);	// 从控件读取数据
	g_initMeasureOk = false;
	if (!g_captureRunning.load()) return 0;
	if (!EnsureCaptureReady(5000))
	{
		ReportCaptureNotReady("CalculateAngleOffset");
		return 0;
	}
	std::cout << "CalculateAngleOffset 采集帧率(fps)=" << MeasureCaptureFps(400) << std::endl;
	cv::Mat frame;
	const DWORD settleMs = 150;	// 与水平/竖直初始一致
	std::vector<double> sumAng, sumAngRmv;
	for (int i = 0; i < 10; ++i)
	{
		if (!WaitSettleFrame(frame, settleMs))
		{
			std::cout << "CalculateAngleOffset: 等待新帧超时，终止本次取帧" << std::endl;
			break;
		}
		// 与角度标定一致：交给图像处理线程，取同一帧的 P1/P2
		const long long jobId = SubmitProcessFrame(frame);
		cv::Point2d p1(0, 0), p2(0, 0);
		cv::Mat display;
		if (!WaitProcessIntersection(jobId, p1, p2, 2000, &display))
		{
			std::cout << "CalculateAngleOffset: 等待识别结果超时，跳过本次采样" << std::endl;
			continue;
		}
		const int w = display.empty() ? frame.cols : display.cols;
		const int h = display.empty() ? frame.rows : display.rows;
		double pixDeg = 0.0;
		if (!IntersectionPairAngle(p1, p2, w, h, pixDeg))
		{
			std::cout << "CalculateAngleOffset: 本帧两交点无效，跳过" << std::endl;
			continue;
		}
		sumAng.push_back(pixDeg);
	}
	if (sumAng.size() < 3)
	{
		std::cout << "CalculateAngleOffset: 有效样本不足(" << sumAng.size() << ")，返回 0" << std::endl;
		return 0;
	}
	sumAngRmv = removeOutliersIQRSmallSample(sumAng);
	if (sumAngRmv.empty()) return 0;
	double x1 = accumulate(sumAngRmv.begin(), sumAngRmv.end(), 0.0) / sumAngRmv.size();
	double deg = R1.Angle_a * x1 + R1.Angle_b;
	g_initMeasureOk = true;
	std::cout << "CalculateAngleOffset: 像素倾角均值=" << x1
		<< " deg，按拟合方程得当前角度=" << deg << " deg" << std::endl;
	return deg;
}

//水平初始
// 水平初始：测残差 → 移动 → 复测，残差 > 1mm 再移动
void CPage1Dlg::OnBnClickedButton17()
{
	StartInitSequence(kInitScopeHori);
}


// 初始角度：测残差 → 旋转 → 复测，残差 > 1° 再旋转
void CPage1Dlg::OnBnClickedButton19()
{
	StartInitSequence(kInitScopeAngle);
}


// 发脉冲旋转
void CPage1Dlg::OnBnClickedButton20()
{
	// TODO: 在此添加控件通知处理程序代码
	UpdateData(TRUE);
	double mm = (selfrotateangle * M_PI * Tread) / 360.0; //将角度转为弧长

	unsigned short VertSpeed = 0, HorSpeed = 0, LeftSpeed = 0, RightSpeed = 0;
	//左轮//右轮
	if (mm < 0)
	{
		LeftSpeed = -R1.W2PSC(1.0);
		RightSpeed = R1.W2PSC(1.0);
	}
	else
	{
		LeftSpeed = R1.W2PSC(1.0);
		RightSpeed = -R1.W2PSC(1.0);
	}
	Port1.MotorCtrl(VertSpeed, HorSpeed, LeftSpeed, RightSpeed);
	R1.AngleOut = R1.AngleOut + selfrotateangle;
	char dat[100];
	std::snprintf(dat, sizeof(dat), "Angle:%.2f\nVertDis:%.2f\nHoriDis:%.2f\nX0:%.2f", R1.AngleOut, R1.VertOut, R1.HoriOut, X0);
	m_static1 = dat;
	GetDlgItem(IDC_STATIC1)->SetWindowText(m_static1);
	UpdateData(FALSE);
}




void CPage1Dlg::OnEnChangeEdit2()
{
	// TODO:  如果该控件是 RICHEDIT 控件，它将不
	// 发送此通知，除非重写 CDialogEx::OnInitDialog()
	// 函数并调用 CRichEditCtrl().SetEventMask()，
	// 同时将 ENM_CHANGE 标志“或”运算到掩码中。

	// TODO:  在此添加控件通知处理程序代码
}


void CPage1Dlg::OnEnChangeEdit7()
{
	// TODO:  如果该控件是 RICHEDIT 控件，它将不
	// 发送此通知，除非重写 CDialogEx::OnInitDialog()
	// 函数并调用 CRichEditCtrl().SetEventMask()，
	// 同时将 ENM_CHANGE 标志“或”运算到掩码中。

	// TODO:  在此添加控件通知处理程序代码
}


void CPage1Dlg::OnStnClickedStatic1()
{
	// TODO: 在此添加控件通知处理程序代码
}

// 将图片控件固定为 1280x720 像素，并始终放置在页面客户区的正中央
void CPage1Dlg::OnSize(UINT nType, int cx, int cy)
{
	//CDialogEx::OnSize(nType, cx, cy);


}


void CPage1Dlg::OnEnChangeEdit4()
{
	// TODO:  如果该控件是 RICHEDIT 控件，它将不
	// 发送此通知，除非重写 CDialogEx::OnInitDialog()
	// 函数并调用 CRichEditCtrl().SetEventMask()，
	// 同时将 ENM_CHANGE 标志“或”运算到掩码中。

	// TODO:  在此添加控件通知处理程序代码
}


void CPage1Dlg::OnEnChangeEdit3()
{
	// TODO:  如果该控件是 RICHEDIT 控件，它将不
	// 发送此通知，除非重写 CDialogEx::OnInitDialog()
	// 函数并调用 CRichEditCtrl().SetEventMask()，
	// 同时将 ENM_CHANGE 标志“或”运算到掩码中。

	// TODO:  在此添加控件通知处理程序代码
}


void CPage1Dlg::OnEnChangeEdit9()
{
	// TODO:  如果该控件是 RICHEDIT 控件，它将不
	// 发送此通知，除非重写 CDialogEx::OnInitDialog()
	// 函数并调用 CRichEditCtrl().SetEventMask()，
	// 同时将 ENM_CHANGE 标志“或”运算到掩码中。

	// TODO:  在此添加控件通知处理程序代码
}

// 竖直测试：弹出（已弹出则前置）一个非模态窗口，实时显示 R1.VertOut
// 用非模态而不是 DoModal：模态窗口会禁用父窗口，竖直运动由父窗口的定时器 2 推进，
// 不希望观察窗口影响正在跑的流程
void CPage1Dlg::OnBnClickedButtonVertTest()
{
	if (m_vertTestDlg.GetSafeHwnd() == NULL) {// 还没创建过，先创建
		if (!m_vertTestDlg.Create(IDD_VERT_TEST, this)) {
			AfxMessageBox(_T("创建竖直测试窗口失败"));
			return;
		}
	}
	m_vertTestDlg.ShowWindow(SW_SHOW);
	m_vertTestDlg.SetForegroundWindow();
}

// 调试按钮：在预览画面上叠加/取消竖直标定使用的 75° Hough 直线
void CPage1Dlg::OnBnClickedButtonHoughLine()
{
	g_showVertHoughLine.store(!g_showVertHoughLine.load());	// 取反切换
	if (m_testDlg.GetSafeHwnd() != NULL)
		m_testDlg.SyncButtonText();	// 按钮现在在「测试界面」窗口里，文字交给它自己刷新

	// 立即刷新一帧，保证按下按钮就能看到效果。
	// 标定进行中不抢它的帧（标定自己的画面也会带上这个叠加层）。
	if (R1.califlag == 0)
	{
		cv::Mat frame;
		if (!GetProcessFrame(frame))
		{
			AfxMessageBox(_T("没有可用的图像帧，请先点击“加载图像”或“视频加载”。"));
			return;
		}
		const long long jobId = SubmitProcessFrame(frame);
		cv::Mat display;
		cv::Point2d p1(0, 0), p2(0, 0);
		if (WaitProcessIntersection(jobId, p1, p2, 2000, &display) && !display.empty())
			ShowMatOnPicture(GetDlgItem(IDC_PICTURE), display);
	}
}

// 「两交点连线」调试按钮：切换 P1—P2 连线的叠加显示（含固定点到连线中点水平线的像素距离）。
// 交互与「竖直标定直线」一致：按一次显示、再按一次隐藏，按钮文字跟着变。
void CPage1Dlg::OnBnClickedButtonInterLine()
{
	g_showInterConnLine.store(!g_showInterConnLine.load());	// 取反切换
	if (m_testDlg.GetSafeHwnd() != NULL)
		m_testDlg.SyncButtonText();	// 按钮现在在「测试界面」窗口里，文字交给它自己刷新

	// 立即刷新一帧，按下去就能看到效果；标定进行中不抢它的帧
	// （标定自己的画面也会带上这个叠加层，因为开关在 DrawVideoOverlay 里）
	if (R1.califlag == 0)
	{
		cv::Mat frame;
		if (!GetProcessFrame(frame))
		{
			AfxMessageBox(_T("没有可用的图像帧，请先点击“加载图像”或“视频加载”。"));
			return;
		}
		const long long jobId = SubmitProcessFrame(frame);
		cv::Mat display;
		cv::Point2d p1(0, 0), p2(0, 0);
		if (WaitProcessIntersection(jobId, p1, p2, 2000, &display) && !display.empty())
			ShowMatOnPicture(GetDlgItem(IDC_PICTURE), display);
	}
}

// 「两点倾角」调试按钮：只叠加 P1—P2 连线的倾角标注（不含固定点距离）。
// 交互同「两交点连线」：按一次显示、再按一次隐藏，按钮文字跟着变。
void CPage1Dlg::OnBnClickedButtonInterAngle()
{
	g_showInterAngle.store(!g_showInterAngle.load());	// 取反切换
	if (m_testDlg.GetSafeHwnd() != NULL)
		m_testDlg.SyncButtonText();	// 按钮现在在「测试界面」窗口里，文字交给它自己刷新

	// 立即刷新一帧，按下去就能看到效果；标定进行中不抢它的帧
	if (R1.califlag == 0)
	{
		cv::Mat frame;
		if (!GetProcessFrame(frame))
		{
			AfxMessageBox(_T("没有可用的图像帧，请先点击“加载图像”或“视频加载”。"));
			return;
		}
		const long long jobId = SubmitProcessFrame(frame);
		cv::Mat display;
		cv::Point2d p1(0, 0), p2(0, 0);
		if (WaitProcessIntersection(jobId, p1, p2, 2000, &display) && !display.empty())
			ShowMatOnPicture(GetDlgItem(IDC_PICTURE), display);
	}
}

// 解析编辑框中的像素坐标：空串、非数字或带多余字符都视为无效
static bool ParsePixelCoord(const CString& text, int& value)
{
	CString s = text;
	s.Trim();
	if (s.IsEmpty())
		return false;

	TCHAR* end = nullptr;
	const long n = _tcstol(s, &end, 10);
	if (end == (LPCTSTR)s || *end != _T('\0'))
		return false;

	value = static_cast<int>(n);
	return true;
}

// 两个编辑框任何一个变化，都重新读取 x/y，并刷新叠加层使用的坐标
static void RefreshFixedPointFromControls(CWnd* pDlg)
{
	CString sx, sy;
	pDlg->GetDlgItemText(IDC_EDIT_FIXED_X, sx);
	pDlg->GetDlgItemText(IDC_EDIT_FIXED_Y, sy);

	int x = -1, y = -1;
	if (!ParsePixelCoord(sx, x)) x = -1;
	if (!ParsePixelCoord(sy, y)) y = -1;

	g_fixedPointX.store(x, std::memory_order_relaxed);
	g_fixedPointY.store(y, std::memory_order_relaxed);
}

void CPage1Dlg::OnEnChangeEditFixedX()
{
	RefreshFixedPointFromControls(this);
}

void CPage1Dlg::OnEnChangeEditFixedY()
{
	RefreshFixedPointFromControls(this);
}

// ---------------------------------------------------------------------------
// 固定点持久化：CaliData\fixed_point.txt（与标定数据同目录、同格式 key=value）
//   「设置固定点」按钮按下时写入，程序启动时由 OnInitDialog 读回并回填编辑框。
//   只决定叠加层那条水平参考线和十字标记，不参与识别 / 标定计算。
//   文件缺失或 fixed_y < 0 时按“未设置”处理，画面不画固定点。
// ---------------------------------------------------------------------------
static std::wstring GetFixedPointFileW() { return GetCaliDirW() + L"\\fixed_point.txt"; }

void CPage1Dlg::LoadFixedPointData()
{
	std::ifstream in(GetFixedPointFileW().c_str());
	if (!in.is_open())
		return;		// 没有历史固定点：保持未设置状态

	int fx = -1, fy = -1;
	std::string line;
	while (std::getline(in, line))
	{
		line = TrimAscii(line);
		if (line.empty() || line[0] == '#') continue;
		const size_t eq = line.find('=');
		if (eq == std::string::npos) continue;
		const std::string key = TrimAscii(line.substr(0, eq));
		const std::string val = TrimAscii(line.substr(eq + 1));

		if (key == "fixed_x")      fx = std::atoi(val.c_str());
		else if (key == "fixed_y") fy = std::atoi(val.c_str());
	}
	in.close();

	if (fy < 0)
		return;

	// 先回填编辑框：SetDlgItemInt 会触发 EN_CHANGE，RefreshFixedPointFromControls 顺带把坐标刷进叠加层
	if (fx >= 0)
		SetDlgItemInt(IDC_EDIT_FIXED_X, static_cast<UINT>(fx), FALSE);
	SetDlgItemInt(IDC_EDIT_FIXED_Y, static_cast<UINT>(fy), FALSE);

	// 再兜一次，保证 x 留空时叠加层拿到的是 -1（只画水平线）
	g_fixedPointX.store(fx, std::memory_order_relaxed);
	g_fixedPointY.store(fy, std::memory_order_relaxed);

	std::cout << "已载入固定点: (" << fx << ", " << fy << ")" << std::endl;
}

void CPage1Dlg::SaveFixedPointData(int fx, int fy)
{
	std::ofstream out(GetFixedPointFileW().c_str(), std::ios::out | std::ios::trunc);
	if (!out.is_open())
	{
		std::cout << "固定点保存失败（CaliData 目录不可写）" << std::endl;
		return;
	}

	const time_t now = ::time(nullptr);
	tm tmv = {};
	localtime_s(&tmv, &now);
	char stamp[32] = { 0 };
	std::strftime(stamp, sizeof(stamp), "%Y-%m-%d %H:%M:%S", &tmv);

	out << "# 18RobotControl 固定点：界面「设置固定点」按钮写入，启动时自动载入\n";
	out << "saved_at=" << stamp << "\n";
	out << "fixed_x=" << fx << "\n";		// -1 表示只设了 Y（不标十字，只画水平参考线）
	out << "fixed_y=" << fy << "\n";
	out.flush();
	out.close();

	std::cout << "固定点已保存(" << stamp << "): (" << fx << ", " << fy << ")" << std::endl;
}

// 「设置固定点」：校验编辑框里的坐标 → 写入 CaliData\fixed_point.txt → 立刻作用于叠加层。
// X 允许留空（只画 y = 固定点 的水平参考线），Y 必须填且在画面高度范围内。
void CPage1Dlg::OnBnClickedButtonFixedSet()
{
	CString sx, sy;
	GetDlgItemText(IDC_EDIT_FIXED_X, sx);
	GetDlgItemText(IDC_EDIT_FIXED_Y, sy);
	sx.Trim();
	sy.Trim();

	int fx = -1, fy = -1;
	const bool hasX = ParsePixelCoord(sx, fx);
	const bool hasY = ParsePixelCoord(sy, fy);

	if (!hasY || fy < 0)
	{
		AfxMessageBox(_T("请先在「固定点Y」里填写水平参考线的行号（像素坐标，非负整数）。"),
			MB_ICONWARNING | MB_OK);
		GetDlgItem(IDC_EDIT_FIXED_Y)->SetFocus();
		return;
	}
	if (hasX && fx < 0)
	{
		AfxMessageBox(_T("「固定点X」不能为负数。留空表示只画水平参考线、不标十字。"),
			MB_ICONWARNING | MB_OK);
		GetDlgItem(IDC_EDIT_FIXED_X)->SetFocus();
		return;
	}

	// 有当前帧时按实际画面尺寸校验，避免存进一个永远画不出来的坐标（没开视频则跳过）
	int cols = 0, rows = 0;
	{
		std::lock_guard<std::mutex> rk(g_procResultLock);
		if (!g_procDisplay.empty())
		{
			cols = g_procDisplay.cols;
			rows = g_procDisplay.rows;
		}
	}
	if (rows > 0 && fy >= rows)
	{
		CString msg;
		msg.Format(_T("固定点Y = %d 超出画面高度 %d，请重新填写。"), fy, rows);
		AfxMessageBox(msg, MB_ICONWARNING | MB_OK);
		GetDlgItem(IDC_EDIT_FIXED_Y)->SetFocus();
		return;
	}
	if (cols > 0 && hasX && fx >= cols)
	{
		CString msg;
		msg.Format(_T("固定点X = %d 超出画面宽度 %d，请重新填写。"), fx, cols);
		AfxMessageBox(msg, MB_ICONWARNING | MB_OK);
		GetDlgItem(IDC_EDIT_FIXED_X)->SetFocus();
		return;
	}

	const int saveX = hasX ? fx : -1;
	SaveFixedPointData(saveX, fy);

	// 立即生效：叠加层读的就是这两个原子量，下一帧就能看到
	g_fixedPointX.store(saveX, std::memory_order_relaxed);
	g_fixedPointY.store(fy, std::memory_order_relaxed);

	CString msg;
	if (hasX)
		msg.Format(_T("固定点已保存：X = %d，Y = %d。\n\n文件：CaliData\\fixed_point.txt\n叠加层下一帧生效，程序下次启动会自动载入。"), saveX, fy);
	else
		msg.Format(_T("固定点已保存：只设了 Y = %d（X 未设置，只画水平参考线）。\n\n文件：CaliData\\fixed_point.txt\n程序下次启动会自动载入。"), fy);
	AfxMessageBox(msg, MB_ICONINFORMATION | MB_OK);
}


// 「测试界面」按钮：打开（或前置）集中放置调试按钮的非模态小窗口。
// 用非模态而不是 DoModal：里面的按钮要操作主界面的图片控件和叠加层，
// 模态窗口会把主界面禁用掉。
void CPage1Dlg::OnBnClickedButtonTestDlg()
{
	if (m_testDlg.GetSafeHwnd() == NULL) {// 还没创建过，先创建
		if (!m_testDlg.Create(IDD_TEST_DLG, this)) {
			AfxMessageBox(_T("创建测试界面失败"));
			return;
		}
	}
	m_testDlg.SyncButtonText();
	m_testDlg.ShowWindow(SW_SHOW);
	m_testDlg.SetForegroundWindow();
}

// 下面是三个叠加开关的只读状态，给测试界面刷新按钮文字用
bool CPage1Dlg::IsVertLineOverlayOn() const
{
	return g_showVertHoughLine.load(std::memory_order_relaxed);
}

bool CPage1Dlg::IsInterLineOverlayOn() const
{
	return g_showInterConnLine.load(std::memory_order_relaxed);
}

bool CPage1Dlg::IsInterAngleOverlayOn() const
{
	return g_showInterAngle.load(std::memory_order_relaxed);
}

// 「角度偏差修正」开关：默认不启用。按下第一次启用（按钮显示“取消角度修正”），
// 再按下取消（按钮恢复“启用角度修正”）。启用后，初始角度/初始焊点的角度阶段
// 收敛时，会再绕中心旋转「偏差角度」输入框里的值。
void CPage1Dlg::OnBnClickedButtonAngleCorr()
{
	const bool on = !g_angleCorrEnabled.load();
	g_angleCorrEnabled.store(on);
	SetDlgItemText(IDC_BUTTON_ANGLE_CORR, on ? _T("取消角度修正") : _T("启用角度修正"));

	if (!on)
	{
		std::cout << "角度偏差修正：已取消" << std::endl;
		return;
	}

	// 启用时只提示一下当前偏差角，真正的校验放在 StartInitSequence（那时才真正用到）
	CString corrText;
	GetDlgItemText(IDC_EDIT_ANGLE_CORR, corrText);
	double deg = 0.0;
	if (!ParseAngleDeg(corrText, deg))
		std::cout << "角度偏差修正：已启用，但「偏差角度」还不是有效数字，点初始前请先填好" << std::endl;
	else
		std::cout << "角度偏差修正：已启用，偏差角 " << deg << "°（角度阶段结束后生效）" << std::endl;
}
