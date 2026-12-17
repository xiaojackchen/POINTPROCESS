#include "img_lines.h"

img_lines::img_lines(){}
img_lines::~img_lines(){}


// 检测长直线
bool img_lines::detectLongLines(Mat& skeleton, Mat& inputImg, vector<Vec4i>& long_lines, int threshold = 50, int minLineLength = 50, int maxLineGap = 100) {
    // HoughLinesP(skeleton, lines, 1, CV_PI / 180, 50, 20, 10);
    // HoughLinesP(skeleton, lines, 1, CV_PI / 180, 50, 50, 100);
	cv::Mat houghMat;
	HoughLinesP(skeleton, houghMat, 1, CV_PI / 180, threshold, minLineLength, maxLineGap);
	long_lines.clear();
	if (!houghMat.empty()) {
		const size_t houghCount = houghMat.total();
		const Vec4i* houghPtr = houghMat.ptr<Vec4i>();
		long_lines.reserve(houghCount);
		for (size_t i = 0; i < houghCount; ++i)
			long_lines.push_back(houghPtr[i]);
	}
    cout << "检测到" << long_lines.size() << "条直线" << endl;
    bool found_lines = false;
    if(long_lines.size() > 2){
        found_lines = true;
    }

    //输出lines里的所有直线方程
    /*for(Vec4i l : long_lines)
    {
        LineEquation eq = getLineEquation(l);
        if(eq.is_vertical == true){
            cout << "line: x = " << eq.x0 << endl;
        }
        else{
            cout << "line: y = " << eq.a << "x + " << eq.b << endl;
        }
    }*/

    // 新增绘制功能 ==========
    Mat lines_img = inputImg.clone();
    for (auto& l : long_lines) { // auto关键字自动推导变量类型，&表示引用
        line(lines_img, Point(l[0], l[1]), Point(l[2], l[3]), Scalar(0, 0, 255), 1);
    }
    if (g_showImageDebug) imshow("Long Lines", lines_img);
    // ======================
    return found_lines;
}

/**
 * @brief 从排序后的直线列表中寻找目标直线（垂直直线和倾斜直线）
 * 
 * @param long_lines 已按长度降序排序的直线列表
 * @param[out] vertical_line 输出的垂直直线
 * @param[out] incline_line 输出的倾斜直线
 * @return bool 是否成功找到两条目标直线
 */
bool img_lines::findTargetLines(vector<Vec4i>& long_lines, double angle, Vec4i& line) {
    if (long_lines.size() < 2) {
        cout << "检测到的直线不足2条,尝试下一帧..." << endl;
        return false;
    }

    // 按长度排序直线（从长到短）
    sort(long_lines.begin(), long_lines.end(),
        [](const Vec4i& a, const Vec4i& b) {
            double len_a = norm(Point(a[0], a[1]) - Point(a[2], a[3]));
            double len_b = norm(Point(b[0], b[1]) - Point(b[2], b[3]));
            return len_a > len_b; // 降序排序
        });

    // 寻找角度接近目标angle的直线
    double line_angle = angle;
    bool found_line = false;
    const double angle_min = line_angle - 5.0;
    const double angle_max = line_angle + 5.0;

    // 记录垂直直线的索引
    size_t line_index = -1;

    // 在已排序的长直线列表中寻找接近垂直的直线
    for (size_t i = 0; i < long_lines.size(); ++i) {
        LineEquation eq_temp = getLineEquation(long_lines[i]);
        double angle = eq_temp.is_vertical ? 90.0 : atan(eq_temp.a) * 180 / CV_PI;

        // 检查是否在目标角度范围内
        if (angle >= angle_min && angle <= angle_max) {
            line = long_lines[i];
            found_line = true;
            line_index = i; // 记录索引
            cout << "找到接近目标angle的直线: " << angle << "度" << endl;
            break;
        }
    }

    if (!found_line) {
        cout << "找不到接近目标angle的直线，结束处理..." << endl;
        return false;
    }

    return found_line;
}

// 在 long_lines 中寻找角度接近 angle 的直线，按"到图像原点的距离"分组后各组取最长，返回实际输出的条数
//   1) 角度筛选：只保留**角度绝对值**落在 |angle|±5 度内的直线，并算出每条直线到图像原点 (0,0) 的距离；
//      Hough 线段的两个端点谁在前是随机的，同一条 87 度竖线可能被算成 +87 或 -87 度，
//      只比带符号的值会漏掉一半候选，所以这里统一按绝对值比较。
//   2) 分组：以所有候选直线距离的**平均值**为界，
//        距离 >  平均值 的为"远"组（画面外侧的那条边），
//        距离 <= 平均值 的为"近"组（靠近原点的那条边）；
//      等于平均值时归入近组，保证每条候选都有归属；只有一条候选时它自己就在近组。
//   3) 组内取最长：两组各挑出本组里长度最大的一条作为输出直线。
// 输出顺序沿用原约定：outLines[0] = 远组直线（距离大），outLines[1] = 近组直线（距离小）。
int img_lines::findTargetLinesByAngle(vector<Vec4i>& long_lines, double angle, vector<Vec4i>& outLines, int count) {
    outLines.clear();
    if (long_lines.size() < 2 || count <= 0) {
        return 0;
    }

    // 1. 先按长度降序排序，日志和候选顺序都可读（组内取最长时仍是显式比较，不依赖这个顺序）
    sort(long_lines.begin(), long_lines.end(),
        [](const Vec4i& a, const Vec4i& b) {
            double len_a = norm(Point(a[0], a[1]) - Point(a[2], a[3]));
            double len_b = norm(Point(b[0], b[1]) - Point(b[2], b[3]));
            return len_a > len_b;
        });

    // 2. 收集角度符合的直线，同时计算每条直线到图像原点 (0,0) 的距离
    //    阈值取目标角的绝对值，比较的也是候选角的绝对值（±87 度视为同一条 87 度线）
    double angle_min = fabs(angle) - 5.0;
    double angle_max = fabs(angle) + 5.0;
    if (angle_min < 0.0) {
        angle_min = 0.0;   // 0 度附近时下限不该是负数
    }
    Point origin(0, 0);

    struct Candidate {
        Vec4i  line;
        double dist;    // 直线到图像原点的距离
        double len;     // 线段长度，组内取最长时用
    };
    vector<Candidate> candidates;

    for (size_t i = 0; i < long_lines.size(); ++i) {
        LineEquation eq = getLineEquation(long_lines[i]);
        double line_angle = eq.is_vertical ? 90.0 : atan(eq.a) * 180.0 / CV_PI;
        const double line_abs_angle = fabs(line_angle);   // 按绝对值筛选，正负方向都算
        if (line_abs_angle < angle_min || line_abs_angle > angle_max) {
            continue;
        }
        Candidate c;
        c.line = long_lines[i];
        c.dist = pointToLineDistance(origin, eq);
        c.len  = norm(Point(c.line[0], c.line[1]) - Point(c.line[2], c.line[3]));
        candidates.push_back(c);
        //cout << "候选直线: " << line_angle << " 度 (|角度| " << line_abs_angle
        //     << " 度), 到原点距离 " << c.dist << ", 长度 " << c.len << endl;
    }

    if (candidates.empty()) {
        cout << "没有 |角度| 在 " << angle_min << "~" << angle_max << " 度范围内的直线" << endl;
        return 0;
    }

    // 3. 以所有候选距离的平均值作为分组阈值
    double dist_sum = 0.0;
    for (size_t i = 0; i < candidates.size(); ++i) {
        dist_sum += candidates[i].dist;
    }
    const double mean_dist = dist_sum / (double)candidates.size();

    vector<Candidate> farGroup;     // 距离大于平均值
    vector<Candidate> nearGroup;    // 距离小于等于平均值
    for (size_t i = 0; i < candidates.size(); ++i) {
        if (candidates[i].dist > mean_dist) {
            farGroup.push_back(candidates[i]);
        }
        else {
            nearGroup.push_back(candidates[i]);
        }
    }

    // 4. 每组内部按长度取最长的一条
    auto longestOf = [](const vector<Candidate>& group) -> const Candidate* {
        const Candidate* best = NULL;
        for (size_t i = 0; i < group.size(); ++i) {
            if (best == NULL || group[i].len > best->len) {
                best = &group[i];
            }
        }
        return best;
    };

    const Candidate* far_best  = longestOf(farGroup);
    const Candidate* near_best = longestOf(nearGroup);

    cout << "近垂直线分组: 距离平均值 " << mean_dist
         << ", 远组 " << farGroup.size() << " 条, 近组 " << nearGroup.size() << " 条" << endl;

    // 5. 输出：先远组后近组，最多 count 条；某一组为空（例如候选太少、距离都相等）就少输出一条
    if (far_best != NULL && (int)outLines.size() < count) {
        outLines.push_back(far_best->line);
        cout << "远组最长直线: 距离 " << far_best->dist << ", 长度 " << far_best->len << endl;
    }
    if (near_best != NULL && (int)outLines.size() < count) {
        outLines.push_back(near_best->line);
        cout << "近组最长直线: 距离 " << near_best->dist << ", 长度 " << near_best->len << endl;
    }

    cout << "按平均距离分组后输出 " << outLines.size() << " 条直线" << endl;
    return (int)outLines.size();
}

// 新增：计算点到直线方程的距离
double img_lines::pointToLineDistance(Point& p, LineEquation& eq) {
    if (eq.is_vertical) {
        return abs(p.x - eq.x0);
    }
    return abs(eq.a * p.x - p.y + eq.b) / sqrt(eq.a * eq.a + 1);
}

// RANSAC拟合直线,upper_line和lower_line为输出,是以点表示直线，不是直线方程。
void img_lines::RANSAC_fitLine(cv::Mat& upper_roi, cv::Mat& lower_roi, Vec4f& upper_line, Vec4f& lower_line){
    // 提取上区域的点
    vector<Point> upper_points;
    for (int y = 0; y < upper_roi.rows; ++y) {
        for (int x = 0; x < upper_roi.cols; ++x) {
            if (upper_roi.at<uchar>(y, x) != 0) {
                upper_points.push_back(Point(x, y));
            }
        }
    }

    if (!upper_points.empty()) {
        // 使用RANSAC进行初始拟合
        cv::fitLine(upper_points, upper_line, cv::DIST_L2, 0, 0.01, 0.01);
        //cout << "上区域拟合的直线方程为: " << upper_line << endl;

        // 计算点到直线的距离
        LineEquation eq = getLineEquation(upper_line);
        vector<double> distances;
        for (auto& p : upper_points) {
            distances.push_back(pointToLineDistance(p, eq));
        }

        // 计算中位数绝对偏差(MAD)
        vector<double> sorted_distances = distances;
        sort(sorted_distances.begin(), sorted_distances.end());
        double median_distance = sorted_distances[distances.size() / 2];

        vector<double> abs_deviations;
        for (double d : distances) {
            abs_deviations.push_back(fabs(d - median_distance));
        }
        sort(abs_deviations.begin(), abs_deviations.end());
        double mad = abs_deviations[abs_deviations.size() / 2];

        // 设定阈值（使用3倍MAD）
        const double threshold = median_distance + 3 * 1.4826 * mad; // 1.4826是正态分布常数

        // 过滤离群点
        vector<Point> filtered_upper_points;
        for (size_t i = 0; i < upper_points.size(); ++i) {
            if (distances[i] < threshold) {
                filtered_upper_points.push_back(upper_points[i]);
            }
        }

        // 使用过滤后的点重新拟合
        if (!filtered_upper_points.empty() && filtered_upper_points.size() >= 2) {
            cv::fitLine(filtered_upper_points, upper_line, cv::DIST_L2, 0, 0.01, 0.01);
            // // 更新lineEquation_vertical
            // lineEquation_vertical = getLineEquation(upper_line); 
        }
    }


    // 提取下区域的点
    vector<Point> lower_points;
    for (int y = 0; y < lower_roi.rows; ++y) {
        for (int x = 0; x < lower_roi.cols; ++x) {
            if (lower_roi.at<uchar>(y, x) != 0) {
                lower_points.push_back(Point(x, y));
            }
        }
    }

    if (!lower_points.empty()) {
        // 使用RANSAC进行初始拟合
        cv::fitLine(lower_points, lower_line, cv::DIST_L2, 0, 0.01, 0.01);
        //cout << "下区域拟合的直线方程为: " << lower_line << endl;
        //cv::waitKey(0);

        // 计算点到直线的距离
        LineEquation eq = getLineEquation(lower_line);
        vector<double> distances;
        for (auto& p : lower_points) {
            distances.push_back(pointToLineDistance(p, eq));
        }

        // 计算中位数绝对偏差(MAD)
        vector<double> sorted_distances = distances;
        sort(sorted_distances.begin(), sorted_distances.end());
        double median_distance = sorted_distances[distances.size() / 2];

        vector<double> abs_deviations;
        for (double d : distances) {
            abs_deviations.push_back(fabs(d - median_distance));
        }
        sort(abs_deviations.begin(), abs_deviations.end());
        double mad = abs_deviations[abs_deviations.size() / 2];

        // 设定阈值（使用3倍MAD）
        const double threshold = median_distance + 3 * 1.4826 * mad; // 1.4826是正态分布常数

        // 过滤离群点
        vector<Point> filtered_lower_points;
        for (size_t i = 0; i < lower_points.size(); ++i) {
            if (distances[i] < threshold) {
                filtered_lower_points.push_back(lower_points[i]);
            }
        }

        // 使用过滤后的点重新拟合
        if (!filtered_lower_points.empty() && filtered_lower_points.size() >= 2) {
            cv::fitLine(filtered_lower_points, lower_line, cv::DIST_L2, 0, 0.01, 0.01);
            //cout << "下区域拟合的直线方程为: " << lower_line << endl;
            // // 更新lineEquation_incline
            // lineEquation_incline = getLineEquation(lower_line);
        }
    }
}


// RANSAC拟合直线: src 只含目标框内的骨架点（框外必须为 0），line 输出 (vx,vy,x0,y0)。
// 点数不足时输出零向量，表示"这次没有可信结果"，由调用方跳过精修。
void img_lines::RANSAC_fitLine(cv::Mat& src, Vec4f& line) {
    // 取区域内的点
    vector<Point> points;
    for (int y = 0; y < src.rows; ++y) {
        for (int x = 0; x < src.cols; ++x) {
            if (src.at<uchar>(y, x) != 0) {
                points.push_back(Point(x, y));
            }
        }
    }

    // 骨架点太少时不要硬拟：两三个点算出来的斜率没有统计意义，
    // 会把两条本来不平行的线拟成近似平行线，交点直接跑到图像外（表现为"拟合失败"）。
    const size_t min_points = 20;
    if (points.size() < min_points) {
        line = Vec4f();
        cout << "RANSAC_fitLine: 有效骨架点不足 (" << points.size()
             << " < " << min_points << "), 不做拟合" << endl;
        return;
    }

    // 使用RANSAC进行初始拟合
    cv::fitLine(points, line, cv::DIST_L2, 0, 0.01, 0.01);

    // 计算点到直线的距离
    // 这里必须用 fitLineToEquation：(vx,vy,x0,y0) 是"方向 + 经过点"的组合，
    // 原来误用 getLineEquation 会把 (vx,vy) 当成线段端点，算出的距离完全不对，
    // 后面的 MAD 过滤就会把真正的骨架点当离群点删掉，第二次拟合只剩零星几个点。
    LineEquation eq = fitLineToEquation(line);
    vector<double> distances;
    for (auto& p : points) {
        distances.push_back(pointToLineDistance(p, eq));
    }

    // 计算中位数绝对偏差(MAD)
    vector<double> sorted_distances = distances;
    sort(sorted_distances.begin(), sorted_distances.end());
    double median_distance = sorted_distances[distances.size() / 2];

    vector<double> abs_deviations;
    for (double d : distances) {
        abs_deviations.push_back(fabs(d - median_distance));
    }
    sort(abs_deviations.begin(), abs_deviations.end());
    double mad = abs_deviations[abs_deviations.size() / 2];

    // 设定阈值（使用3倍MAD）
    const double threshold = median_distance + 3 * 1.4826 * mad; // 1.4826是正态分布常数

    // 过滤离群点
    vector<Point> filtered_points;
    for (size_t i = 0; i < points.size(); ++i) {
        if (distances[i] < threshold) {
            filtered_points.push_back(points[i]);
        }
    }

    // 使用过滤后的点重新拟合；过滤后点数不够就保留第一次的结果，避免用零星几点重拟
    if (filtered_points.size() >= min_points) {
        cv::fitLine(filtered_points, line, cv::DIST_L2, 0, 0.01, 0.01);
    }

    // 输出点数与角度，便于和 Hough 的角度对照排查
    LineEquation fitted = fitLineToEquation(line);
    const double deg = fitted.is_vertical ? 90.0 : atan(fitted.a) * 180.0 / CV_PI;
   /* cout << "RANSAC_fitLine: 点数 " << points.size() << " (过滤后 "
         << filtered_points.size() << "), 拟合角度 " << deg << " 度" << endl;*/
}
