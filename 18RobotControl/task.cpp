#include "task.h"
#include <opencv2/opencv.hpp>
#include <cmath>
#include <iostream>
#include "particlefilter.h"
#include "KalmanFilter.h"

using namespace cv;
using namespace std;

particlefilter tracker;

// 交点帧间跳变阈值（像素）：精修点与上一帧交点、ROI 区 Hough 交点与上一帧交点、
// InterPointUpdate 里的兜底判断都用这一个，口径保持一致
static const double kPointJumpMax = 10.0;

// 重置视频处理状态：重新加载视频时从第一帧开始
void ImgTask::Reset()
{
	m_count = 0;
	m_countKF = 0;
}

// 从当前 long_lines 中寻找直线并分别计算交点（新规则）：
//   两条近垂直线都在 87 度左右、角度相近，无法靠角度区分，
//   改由 findTargetLinesByAngle 用“到图像原点距离的平均值”把它们分成远/近两组，
//   每组各取最长的一条输出：
//     nearVertical[0] = 远组（距离大于平均值）中最长的直线 -> 与  75 度直线求交点（intersection）
//     nearVertical[1] = 近组（距离小于等于平均值）中最长的直线 -> 与 -75 度直线求交点（intersection2）
//   这里不再重复计算和比较距离。
bool ImgTask::findHoughIntersections(ImgData& data)
{
    img_lines lines;
    data.intersection = Point2d();
    data.intersection2 = Point2d();
    data.inclined_line = Vec4i();
    data.vertical_line = Vec4i();
    data.inclined_line2 = Vec4i();
    data.vertical_line2 = Vec4i();

    // 1. 找两条 87 度左右的近垂直线：函数内部已按平均距离分好组，[0] 远组、[1] 近组（均为组内最长）
    vector<Vec4i> nearVertical;
    lines.findTargetLinesByAngle(data.long_lines, 87.0, nearVertical, 2);

    // 2. 75 / -75 度直线：找法不变
    const bool has75 = lines.findTargetLines(data.long_lines, 75.0, data.inclined_line);
    const bool hasNeg75 = lines.findTargetLines(data.long_lines, -75.0, data.inclined_line2);

    bool pair1 = false;
    bool pair2 = false;
    if (nearVertical.size() >= 2 && has75 && hasNeg75) {
        // 3. 远的配 75 度，近的配 -75 度，直接用现成顺序
        data.vertical_line = nearVertical[0];        // 距离最大
        pair1 = lines.calculateIntersectionHough(data.inclined_line, data.vertical_line,
            data.intersection, data.lineEquation_vertical, data.lineEquation_incline);

        data.vertical_line2 = nearVertical[1];       // 距离最小
        pair2 = lines.calculateIntersectionHough(data.inclined_line2, data.vertical_line2,
            data.intersection2, data.lineEquation_vertical2, data.lineEquation_incline2);
    }

    // 备份本帧 Hough 交点：roiProcess 的精修会用拟合结果覆盖 intersection / intersection2，
    // 备份留着做「精修跳变 -> 比 ROI 区 Hough -> 还跳才退全图 Hough」这条判断链
    data.hough_intersection = data.intersection;
    data.hough_intersection2 = data.intersection2;

    return pair1 || pair2;
}

// ================= 两个交点的公用工具 =================

// 交点是否落在图像有效区域内（绘制、控制都要求正坐标且在画面内）
bool ImgTask::isPointValid(const Point2d& p, const Mat& img)
{
    return !img.empty() && p.x > 0 && p.y > 0 && p.x < img.cols && p.y < img.rows;
}

// 把本帧生效的两个交点按固定顺序打包，无效的位置填 default_point
vector<Point2d> ImgTask::collectPoints(const ImgData& data, const Point2d& default_point) const
{
    vector<Point2d> pts(2, default_point);
    if (isPointValid(data.intersection, data.inputcolor)) {
        pts[0] = data.intersection;
    }
    if (isPointValid(data.intersection2, data.inputcolor)) {
        pts[1] = data.intersection2;
    }
    return pts;
}

// Hough 线段 (x1,y1,x2,y2) 换成 fitLine 形式 (vx,vy,x0,y0)：
// 两种来源统一成同一格式，绘制时只处理一种数据结构
static Vec4f houghToFitLine(const Vec4i& seg)
{
    return Vec4f((float)(seg[2] - seg[0]), (float)(seg[3] - seg[1]),
                 (float)seg[0], (float)seg[1]);
}

// 记录某个交点最终使用的两条直线，顺序固定：0 = 近垂直线，1 = 斜线
// 方向为零的条目表示该线本帧没检测到，绘制时会跳过
static void setFinalLines(vector<Vec4f>& dst, const Vec4f& nearVertical, const Vec4f& incline)
{
    dst.clear();
    dst.push_back(nearVertical);
    dst.push_back(incline);
}

// 用当前 Hough 结果填两个交点的直线（精修成功的位置随后会被拟合结果覆盖）
static void fillFinalLinesFromHough(ImgData& data)
{
    // 顺序固定：0 = 近垂直线，1 = 斜线（与 roiProcess 的精修路径一致）
    setFinalLines(data.final_lines1, houghToFitLine(data.vertical_line),  houghToFitLine(data.inclined_line));
    setFinalLines(data.final_lines2, houghToFitLine(data.vertical_line2), houghToFitLine(data.inclined_line2));
}

// 首帧：整帧预处理后检测两组直线，求两个交点（原单点版本的 firstFrameProcess，改成两个点）
bool ImgTask::firstFrameProcess(ImgData& data)//处理彩色图像
{
    if (data.inputcolor.empty()) {
        cerr << "No Image Input" << endl;
        return false;
    }
    img_lines lines;
    ImgProcess process;
    process.preprocessImage(data);
    data.global_skeleton = data.skeleton;   // 后续 FrameProcess 兜底时要用
    lines.detectLongLines(data.skeleton, data.inputcolor, data.long_lines, 30, 30, 100);
    findHoughIntersections(data);
    fillFinalLinesFromHough(data);   // 首帧没有精修, 直接用 Hough 的两条线

    // 两个交点分别保存并可视化，drawHoughPoint 内部只收落在图像内的点
    data.current_interPoint.clear();
    lines.drawHoughPoint(data.inputcolor, data.intersection, data.inclined_line, data.vertical_line, data.current_interPoint);
    lines.drawHoughPoint(data.inputcolor, data.intersection2, data.inclined_line2, data.vertical_line2, data.current_interPoint);
    if (!data.current_interPoint.empty()) {
        data.previous_interPoint = data.current_interPoint;
    }
    return data.current_interPoint.size() >= 1;
}

// 用 global_skeleton 再做一次 Hough 检测，覆盖 intersection / intersection2
// 对应原单点版本里 roiProcess 失败、交点异常时的兜底路径
bool ImgTask::FrameProcess(ImgData& data)
{
    if (data.inputcolor.empty() || data.global_skeleton.empty()) {
        cerr << "FrameProcess: 图像或骨架为空" << endl;
        return false;
    }
    img_lines lines;
    lines.detectLongLines(data.global_skeleton, data.inputcolor, data.long_lines, 10, 10, 50);
    findHoughIntersections(data);
    fillFinalLinesFromHough(data);   // 兜底路径同样只有 Hough 结果

    data.current_interPoint.clear();
    lines.drawHoughPoint(data.inputcolor, data.intersection, data.inclined_line, data.vertical_line, data.current_interPoint);
    lines.drawHoughPoint(data.inputcolor, data.intersection2, data.inclined_line2, data.vertical_line2, data.current_interPoint);
    if (!data.current_interPoint.empty()) {
        data.previous_interPoint = data.current_interPoint;
    }
    return data.current_interPoint.size() >= 2;   // 两个交点都检测到才算成功
}

// 全图 Hough 重检：跳变/越界的兜底。链路与首帧一致（整图预处理），
// 但不碰 current_interPoint / previous_interPoint —— 这些由 InterPointUpdate 统一刷新。
bool ImgTask::HoughRedetect(ImgData& data)
{
    if (data.inputcolor.empty()) {
        cerr << "HoughRedetect: 图像为空" << endl;
        return false;
    }
    img_lines lines;
    ImgProcess process;
    data.hough_redetected = true;             // 本帧已经跑过全图重检，InterPointUpdate 不必再跑一次
    process.preprocessImage(data);            // 整图预处理，忽略 ROI 锁定
    data.global_skeleton = data.skeleton;     // 整图骨架，覆盖锁定的 ROI 骨架
    lines.detectLongLines(data.global_skeleton, data.inputcolor, data.long_lines, 30, 30, 100);
    const bool ok = findHoughIntersections(data);
    fillFinalLinesFromHough(data);
    return ok;
}

// 拟合直线 (vx, vy, x0, y0) 的方向角（度，-90~90，近垂直约 ±90）。
// 零向量表示这次没拟合出结果（骨架点不足），返回 false。
static bool fitLineAngleDeg(const Vec4f& line, double& deg)
{
    // 用 .val[] 而不是 operator[]：Vec 只提供了非 const 的 operator[]，const 引用取不到
    const double vx = line.val[0], vy = line.val[1];
    const double len = std::sqrt(vx * vx + vy * vy);
    if (len < 1e-6) {
        return false;
    }
    deg = std::atan2(vy, vx) * 180.0 / CV_PI;
    if (deg > 90.0)  deg -= 180.0;
    if (deg < -90.0) deg += 180.0;
    return true;
}

// 后续帧：按上一帧两个交点算出的 ROI 做局部预处理，再对两个交点分别做 RANSAC 精修
// 精修失败的那个点保留 Hough 结果，交给 InterPointUpdate 决定是否回退
// 精修成功也要过一道跳变检查（阈值 kPointJumpMax）：
//   精修点离上一帧交点太远 -> 看 ROI 区 Hough 交点 -> 它不跳就退 ROI Hough -> 它也跳才退全图 Hough
void ImgTask::roiProcess(ImgData& data)
{
    img_roi roi;
    img_lines lines;
    ImgProcess process;

    // ROI 只在锁定后使用；未锁定时 ROI 关闭，整图按正常流程处理（与首帧一致）
    if (data.inputcolor.empty()) {
        cout << "roiProcess: 无图像, 本帧不做检测" << endl;
        return;
    }
    const bool use_roi = !data.roi_region.empty();
    if (use_roi) {
        const cv::Rect rr = data.roi_region.back();
        if (rr.x < 0 || rr.y < 0 || rr.width <= 0 || rr.height <= 0 ||
            rr.x + rr.width  > data.inputcolor.cols ||
            rr.y + rr.height > data.inputcolor.rows) {
            cout << "roiProcess: ROI 越界, 本帧不做检测" << endl;
            return;
        }
    }

    // 精修中心：每个槽位只用自己的「最近一次有效值」lastIntersection / lastIntersection2，
    // 索引与 P1/P2 严格对应。
    // 原来还拿 current_interPoint 兜底，但它是「本帧有效的点」按 push 顺序压进去的，
    // 元素下标并不对应 P1/P2：一旦 P1 无效而 P2 有效，current_interPoint[0] 拿到的其实是
    // P2，会把 P1 的精修框建到 P2 的位置上，精修结果直接跑偏。
    // 这里不再跨槽位借用：last 无效（初值 (0,0)，isPointValid 判为假）就不精修，
    // 由下面的循环 continue 后沿用 Hough 结果。
    const Point2d centers[2] = { data.lastIntersection, data.lastIntersection2 };

    if (use_roi) {
        // 已锁定：只处理 ROI 条带
        cout << "roi" << data.roi_region.back() << endl;
        data.input_roicolor = data.inputcolor(data.roi_region.back());
        process.roipreprocessImage(data);//预处理
        lines.detectLongLines(data.global_skeleton, data.inputcolor, data.long_lines, 10, 10, 50);
    }
    else {
        // 未锁定：ROI 关闭，整图正常预处理，检测参数与首帧 firstFrameProcess 保持一致
        cout << "roiProcess: ROI 未锁定, 整图处理" << endl;
        data.input_roicolor = data.inputcolor;
        process.preprocessImage(data);
        data.global_skeleton = data.skeleton;
        lines.detectLongLines(data.global_skeleton, data.inputcolor, data.long_lines, 30, 30, 100);
    }
    findHoughIntersections(data);   // 先拿到本帧两个 Hough 交点，精修失败时就沿用它
    fillFinalLinesFromHough(data);  // 先按 Hough 填, 精修成功的点下面再覆盖

    // 精修结果覆盖 data.intersection / intersection2 之前，先把 ROI 区 Hough 交点留一份备份
    // （findHoughIntersections 已写进 data.hough_intersection / hough_intersection2）。
    // 判断链：精修点跳变 -> 比 ROI 区 Hough 交点 -> 它也跳才退到全图 Hough
    const Point2d hough_bak[2] = { data.hough_intersection, data.hough_intersection2 };
    bool need_global[2] = { false, false };   // 需要退到全图 Hough 的点

    // 精修框偏移量（相对交点 P1 / P2，单位像素）：两个点分开设计，各自独立可调。
    //   上区域：y 向上 up_y0 ~ up_y1，x 方向 up_x0 ~ up_x1
    //   下区域：y 向下 lo_y0 ~ lo_y1，x 方向 lo_x0 ~ lo_x1
    // 每组都必须满足起始 < 结束（createRoiMasks 内部会校验，反了就当失败）。
    struct RefineBoxOffset {
        int up_x0, up_x1, up_y0, up_y1;
        int lo_x0, lo_x1, lo_y0, lo_y1;
    };
    static const RefineBoxOffset kRefineOffset[2] = {
        // P1：下区域偏交点右侧（cx+5 ~ cx+25）
        { -10, 20, -150,  -5,    5,  25,   5, 150 },
        // P2：上区域左侧多留 10px，下区域偏交点左侧（cx-25 ~ cx）
        { -20,  10, -150,  -5,  -25,  -5,   5, 150 },
    };

    Point2d* targets[2] = { &data.intersection, &data.intersection2 };
    for (int k = 0; k < 2; ++k) {
        const Point2d center = centers[k];
        if (!isPointValid(center, data.inputcolor)) {
            cout << "第" << (k + 1) << "个交点: 无精修中心, 沿用 Hough 结果" << endl;
            continue;
        }
        const int cx = (int)cvRound(center.x);
        const int cy = (int)cvRound(center.y);

        // 精修框边界：按交点编号取各自的偏移表（第 1、第 2 个点分开设计，
        // 传进 createRoiMasks 的与存进 data 供画面叠加的是同一组值）
        const RefineBoxOffset& off = kRefineOffset[(k == 0) ? 0 : 1];
        const int up_x0 = cx + off.up_x0, up_x1 = cx + off.up_x1;
        const int up_y0 = cy + off.up_y0, up_y1 = cy + off.up_y1;
        const int lo_x0 = cx + off.lo_x0, lo_x1 = cx + off.lo_x1;
        const int lo_y0 = cy + off.lo_y0, lo_y1 = cy + off.lo_y1;

        // 把这两块框记进 data，供 DrawVideoOverlay 画到画面上；
        // 与下面传进 createRoiMasks 的是同一组值，画出来的一定是真正参与拟合的区域。
        // 放在建掩膜之前置 valid：掩膜创建失败时框照样能画出来，便于看偏移量调得对不对
        data.refine_box[k].up_x0 = up_x0;
        data.refine_box[k].up_x1 = up_x1;
        data.refine_box[k].up_y0 = up_y0;
        data.refine_box[k].up_y1 = up_y1;
        data.refine_box[k].lo_x0 = lo_x0;
        data.refine_box[k].lo_x1 = lo_x1;
        data.refine_box[k].lo_y0 = lo_y0;
        data.refine_box[k].lo_y1 = lo_y1;
        data.refine_box[k].valid = true;

        const bool masks_ok = roi.createRoiMasks(data.inputcolor, data.global_skeleton,
                           up_y0, up_y1,      // 上区域 y 范围
                           lo_y0, lo_y1,      // 下区域 y 范围
                           up_x0, up_x1,      // 上区域 x 范围
                           lo_x0, lo_x1,      // 下区域 x 范围
                           data.upper_mask, data.lower_mask,
                           data.upper_roi, data.lower_roi);
        if (!masks_ok) {
            cout << "第" << (k + 1) << "个交点: ROI 掩膜创建失败, 沿用 Hough 结果" << endl;
            continue;
        }

        lines.RANSAC_fitLine(data.upper_roi, data.upper_line);
        lines.RANSAC_fitLine(data.lower_roi, data.lower_line);

        // 拟合结果可信度检查：上区域取的是近垂直线（应 >70 度），下区域取的是斜线（应 >30 度），
        // 而且两者角度必须拉得开。零向量（骨架点不足）或角度异常，说明框里没有目标焊缝，
        // 这时直接沿用 Hough 结果，比拿一个错斜率去硬算交点安全。
        double up_deg = 0.0, lo_deg = 0.0;
        const bool fit_angled = fitLineAngleDeg(data.upper_line, up_deg) &&
                                fitLineAngleDeg(data.lower_line, lo_deg);
        if (!fit_angled || std::fabs(up_deg) < 70.0 || std::fabs(lo_deg) < 30.0 ||
            std::fabs(std::fabs(up_deg) - std::fabs(lo_deg)) < 5.0) {
            cout << "第" << (k + 1) << "个交点: 拟合结果不可信 (上 " << up_deg
                 << " 度, 下 " << lo_deg << " 度), 沿用 Hough 结果" << endl;
            continue;
        }

        Point2d refined;
        LineEquation eq_upper, eq_lower;
        if (!lines.calculateIntersectionFitline(data.upper_line, data.lower_line,
                refined, eq_upper, eq_lower) ||
            !isPointValid(refined, data.inputcolor)) {
            cout << "第" << (k + 1) << "个交点: 拟合失败, 沿用 Hough 结果" << endl;
            continue;
        }
        // 精修结果跳变检查：精修点应该落在上一帧交点附近（精修框就是以它为圆心建的）。
        // 跳得远说明框里串进了别的线、拟合斜率跑偏，这时先看 ROI 区 Hough 交点：
        //   它没跳 -> 判定是精修跑偏，退 ROI 区 Hough 交点；
        //   它也跳 -> 判定是真跳变/真位移，标记下来，循环结束后做一次全图 Hough 重检。
        const double refine_jump = norm(refined - center);
        if (refine_jump > kPointJumpMax) {
            const bool hough_ok = isPointValid(hough_bak[k], data.inputcolor);
            const double hough_jump = hough_ok ? norm(hough_bak[k] - center) : 0.0;
            if (hough_ok && hough_jump <= kPointJumpMax) {
                cout << "第" << (k + 1) << "个交点: 精修跳变 " << refine_jump
                     << " > " << kPointJumpMax << ", 改用 ROI 区 Hough 交点 (它只偏 "
                     << hough_jump << ")" << endl;
                // 不清 targets[k]：它还是 Hough 交点；直线也保持 fillFinalLinesFromHough
                // 填的那一套，拟合出的两条线不画、不采用
                continue;
            }
            if (!use_roi) {
                // ROI 没锁定时本帧 Hough 本来就是全图结果，不必再花一次整图预处理重检
                cout << "第" << (k + 1) << "个交点: 精修跳变 " << refine_jump
                     << " > " << kPointJumpMax << ", 本帧 Hough 已是全图结果, 直接沿用它" << endl;
                continue;
            }
            cout << "第" << (k + 1) << "个交点: 精修跳变 " << refine_jump
                 << " > " << kPointJumpMax << ", ROI 区 Hough 交点"
                 << (hough_ok ? "同样跳变" : "未检出") << ", 改用全图 Hough" << endl;
            need_global[k] = true;
            continue;
        }

        vector<Point2d> dummy;   // 可视化只画图，不写进 current_interPoint
        lines.drawFitlinePoint(data.inputcolor, refined, data.upper_line, data.lower_line, dummy);
        *targets[k] = refined;
        // 这个点最终用的是两条拟合直线，覆盖掉前面填的 Hough 结果
        if (k == 0) {
            setFinalLines(data.final_lines1, data.upper_line, data.lower_line);
        }
        else {
            setFinalLines(data.final_lines2, data.upper_line, data.lower_line);
        }
        cout << "第" << (k + 1) << "个交点: 精修 (" << refined.x << ", " << refined.y
             << "), 上 " << up_deg << " 度 / 下 " << lo_deg << " 度" << endl;
    }

    // 精修和 ROI 区 Hough 都跳变的点：统一做一次全图 Hough 重检再取结果。
    // HoughRedetect 会把两个交点和两套直线整体覆盖，所以先把本帧已经算好的结果扣下来，
    // 重检之后只把「需要退全图」的那个点换成全图结果，另一个点原样放回，免得被顺手顶掉。
    if (need_global[0] || need_global[1]) {
        const Point2d keep_pt[2] = { data.intersection, data.intersection2 };
        const vector<Vec4f> keep_lines[2] = { data.final_lines1, data.final_lines2 };

        cout << "交点跳变且 ROI 区 Hough 同样跳变, 改用全图 Hough 重新检测" << endl;
        HoughRedetect(data);

        const Point2d glob_pt[2] = { data.intersection, data.intersection2 };
        const vector<Vec4f> glob_lines[2] = { data.final_lines1, data.final_lines2 };

        data.intersection  = need_global[0] ? glob_pt[0] : keep_pt[0];
        data.intersection2 = need_global[1] ? glob_pt[1] : keep_pt[1];
        data.final_lines1  = need_global[0] ? glob_lines[0] : keep_lines[0];
        data.final_lines2  = need_global[1] ? glob_lines[1] : keep_lines[1];

        for (int k = 0; k < 2; ++k) {
            if (need_global[k] && isPointValid(glob_pt[k], data.inputcolor)) {
                cout << "第" << (k + 1) << "个交点: 采用全图 Hough (" << glob_pt[k].x
                     << ", " << glob_pt[k].y << ")" << endl;
            }
        }
    }
}

// 两个交点各自检查：越界或跳变超过 kPointJumpMax 时先做一次全图 Hough 重检，仍无效就回退该点上一帧的值
// 原单点版本的判断（越界 / 跳变 / 兜底 / 回退上一帧），改成对两个点各做一遍；兜底改为不受 ROI 限制的全图重检
// roiProcess 本帧已经退过全图 Hough 时，这里不再重复重检（见 data.hough_redetected）
void ImgTask::InterPointUpdate(ImgData& data)
{
    if (data.inputcolor.empty()) {
        return;
    }

    Point2d pts[2] = { data.intersection, data.intersection2 };
    const Point2d last[2] = { data.lastIntersection, data.lastIntersection2 };

    // 1. 先看有没有点需要兜底
    bool need_hough = false;
    for (int k = 0; k < 2; ++k) {
        if (!isPointValid(pts[k], data.inputcolor)) {
            cout << "第" << (k + 1) << "个交点: 越界或未检出" << endl;
            need_hough = true;
        }
        else if (isPointValid(last[k], data.inputcolor) && norm(pts[k] - last[k]) > kPointJumpMax) {
            cout << "第" << (k + 1) << "个交点跳变过大: " << norm(pts[k] - last[k]) << endl;
            need_hough = true;
        }
    }

    // 2. 跳变/越界：全图 Hough 重新检测一次（不看 ROI，避免重检被条带限制住）
    //    roiProcess 里已经因为「精修和 ROI 区 Hough 都跳变」退过一次全图 Hough 的话，
    //    这里不再重复：同一帧同一张图结果一样，白跑一次整图预处理 + Hough
    if (need_hough && data.hough_redetected) {
        cout << "本帧已做过全图 Hough 重检, 不再重复" << endl;
        need_hough = false;
    }
    if (need_hough) {
        cout << "交点跳变/越界, 改用全图 Hough 重新检测" << endl;
        HoughRedetect(data);
        pts[0] = data.intersection;
        pts[1] = data.intersection2;
        // 重检后仍然跳变也照常采用（目标快速移动时硬拦会把点卡死在上一帧）
        for (int k = 0; k < 2; ++k) {
            if (isPointValid(pts[k], data.inputcolor) && isPointValid(last[k], data.inputcolor)
                && norm(pts[k] - last[k]) > kPointJumpMax) {
                cout << "第" << (k + 1) << "个交点重检后仍跳变: " << norm(pts[k] - last[k]) << " (仍采用)" << endl;
            }
        }
    }

    // 3. Hough 兜底后仍无效的点，回退到它自己上一帧的值
    //    注意：兜底成功就直接采纳新点，不再重复判跳变，否则目标快速移动时点会被卡住
    for (int k = 0; k < 2; ++k) {
        if (isPointValid(pts[k], data.inputcolor)) {
            continue;
        }
        if (isPointValid(last[k], data.inputcolor)) {
            pts[k] = last[k];
            // 本帧检测到的直线与回退后的旧点不对应，这个点不再画线，避免误导
            if (k == 0) {
                data.final_lines1.clear();
            }
            else {
                data.final_lines2.clear();
            }
            cout << "第" << (k + 1) << "个交点: 回退上一帧 (" << pts[k].x << ", " << pts[k].y << ")" << endl;
        }
        else {
            pts[k] = Point2d();
            cout << "第" << (k + 1) << "个交点: 无效且无上一帧可回退" << endl;
        }
    }

    data.intersection = pts[0];
    data.intersection2 = pts[1];

    // 4. 刷新状态：current_interPoint 为本帧生效的点，previous/last 留给下一帧
    data.current_interPoint.clear();
    if (isPointValid(data.intersection, data.inputcolor)) {
        data.current_interPoint.push_back(data.intersection);
        data.lastIntersection = data.intersection;
    }
    if (isPointValid(data.intersection2, data.inputcolor)) {
        data.current_interPoint.push_back(data.intersection2);
        data.lastIntersection2 = data.intersection2;
    }
    data.previous_interPoint = data.current_interPoint;
}

//需要在循环外预先创建类ImgData的对象data,data：图像输入对象
//返回值：两个交点，pts[0] 第一交点、pts[1] 第二交点，无效的位置为 default_point
vector<Point2d> ImgTask::getIntersection(ImgData& data, Mat input, Point2d default_point)
{
    if (input.empty()) {
        cerr << "No Image Input" << endl;
        return vector<Point2d>(2, default_point);
    }

    if (m_count == 0) {
        data.inputcolor = input;
        if (firstFrameProcess(data)) {
            m_count = 1;
            // 首帧的两个交点作为后续帧的回退基准
            if (isPointValid(data.intersection, data.inputcolor)) {
                data.lastIntersection = data.intersection;
            }
            if (isPointValid(data.intersection2, data.inputcolor)) {
                data.lastIntersection2 = data.intersection2;
            }
        }
        return collectPoints(data, default_point);
    }

    data.clear();               // 先按上一帧两点更新 roi_region，再清空其余字段
    data.inputcolor = input;
    roiProcess(data);
    InterPointUpdate(data);
    return collectPoints(data, default_point);
}

//需要在循环外预先创建类ImgData的对象data
vector<Point2d> ImgTask::getIntersectionKF(ImgData& data, Mat input, Point2d default_point)
{
    if (input.empty()) {
        cerr << "No Image Input" << endl;
        return vector<Point2d>(2, default_point);
    }

    if (m_countKF == 0) {
        data.inputcolor = input;
        if (firstFrameProcess(data)) {
            m_countKF = 1;
            if (isPointValid(data.intersection, data.inputcolor)) {
                data.lastIntersection = data.intersection;
            }
            if (isPointValid(data.intersection2, data.inputcolor)) {
                data.lastIntersection2 = data.intersection2;
            }
        }
        return collectPoints(data, default_point);
    }

    data.clear();
    data.inputcolor = input;
    roiProcess(data);

    // 两个点各用一个滤波器，避免两个点的状态互相污染
    // thread_local：滤波器是有状态的，按线程各留一套，避免跨线程共用
    static thread_local KalmanFilter1D kf1(0, 0, 0.8, 0.1, 0.5);
    static thread_local KalmanFilter1D kf2(0, 0, 0.8, 0.1, 0.5);
    if (isPointValid(data.intersection, data.inputcolor)) {
        kf1.KalmanFilter1D_2(data.intersection);     // 原地滤波
    }
    if (isPointValid(data.intersection2, data.inputcolor)) {
        kf2.KalmanFilter1D_2(data.intersection2);
    }
    cout << "Kalman Filter: " << data.intersection << " | " << data.intersection2 << endl;

    InterPointUpdate(data);
    return collectPoints(data, default_point);
}

// 纯 Hough 检测一次（调试按钮用），不影响正常跟踪状态
vector<Point2d> ImgTask::HoughgetIntersection(ImgData& data, Mat input, Point2d default_point)
{
    if (input.empty()) {
        cerr << "No Image Input" << endl;
        return vector<Point2d>(2, default_point);
    }
    data.clear();
    data.inputcolor = input;
    firstFrameProcess(data);
    return collectPoints(data, default_point);
}
