#pragma once
// CPage1Dlg 对话框
#include "Page2Dlg.h"
#include "VertTestDlg.h"
#include "TestDlg.h"
#include "afxwin.h"

#include <fstream>
#include <vector>
#include <opencv2/opencv.hpp>

using namespace cv;
using namespace std;

class CPage1Dlg : public CDialogEx
{
	DECLARE_DYNAMIC(CPage1Dlg)

public:
	CPage1Dlg(CWnd* pParent = NULL);   // 标准构造函数
	virtual ~CPage1Dlg();

	// 新增禁止拷贝------------------------------------------
    CPage1Dlg(const CPage1Dlg&) = delete;
    CPage1Dlg& operator=(const CPage1Dlg&) = delete;
	//------------------------------------------------------

// 对话框数据
#ifdef AFX_DESIGN_TIME
	enum { IDD = IDD_Page1 };
#endif

protected:
	virtual void DoDataExchange(CDataExchange* pDX);    // DDX/DDV 支持
	virtual BOOL OnInitDialog();							// 建立控件后载入上次保存的固定点
	CPage2Dlg m_page2;
	CVertTestDlg m_vertTestDlg;	// 「竖直测试」非模态弹窗（实时显示 R1.VertOut）
	CTestDlg m_testDlg;			// 「测试界面」非模态弹窗：五个调试按钮集中在这里
	DECLARE_MESSAGE_MAP()
public:
	afx_msg void OnBnClickedButton1();
	afx_msg void OnTimer(UINT_PTR nIDEvent);  // 定时器消息处理
	float m_edit1;
	float m_edit2;
	float m_edit3;
	float m_edit4;
	afx_msg void OnBnClickedButton3();
	afx_msg void OnBnClickedButton4();
	void RobotInit();
	afx_msg void OnBnClickedButton5();
	CString m_static1;

	BOOL m_bLimitTest;		// 限位测试模式复选框（IDC_CHECK_LIMIT_TEST）状态
private:
	LARGE_INTEGER m_frequency;   // 计时器频率

    // 添加函数声明	
	void StartLineSequence(double distance);
	// ---- 开始焊接：直线行走，87° 直线检测长度 < 160px 自动停车（定时器 18）----
	void WeldWalkTick();	// 每个 tick 积分行走距离并做停判
	void StopWeldWalk();	// 停车：清速度 / 关定时器 / 复位按钮文字
	// ---- 模拟焊接：用视频文件跑 87° 直线识别，不驱动任何电机（定时器 19）----
	void WeldSimTick();		// 每个 tick 比较 87° 直线长度与首 5 帧最小值
	void StopWeldSim(bool reached);	// 停止模拟焊接与视频回放
	bool Hori_Move(double distance, bool enableCamera = false);
	bool Verti_Move(double distance, bool enableCamera = false);
	bool SelfRotate(double SetAngle, bool enableCamera = false);
	double CalculateHori();
	double CalculateVerti();
	double CalculateAngleOffset();	// 初始角度：按角度标定方程计算当前偏离角度
	void FindInitial();
	// ---- 初始回零闭环：测一次 → 移动 → 复测，|残差| > 容差就再动一次 ----
	void StartInitSequence(int scope);	// 回零入口：scope 按位 1=角度 2=竖直 4=水平
	int  m_initScope = 0;			// 本次回零范围
	int  m_initIterAngle = 0;		// 角度已移动次数
	int  m_initIterVerti = 0;		// 竖直已移动次数
	int  m_initIterHori = 0;			// 水平已移动次数
	DWORD m_initMoveStart = 0;		// 本次移动开始时刻，用于 20s 超时兜底
	// ---- 角度偏差修正：角度阶段收敛后追加一次绕中心旋转（每次回零最多一次）----
	bool   m_angleCorrDone = false;	// 本次回零是否已做过偏差修正
	double m_angleCorrDeg  = 0.0;	// 本次回零使用的偏差角（度，正负与「绕中心旋转」同向）
	void CalibrateHori();
	void CalibrateVerti();
	void CalibrateAngle();			// 角度标定状态机（定时器 5 / 16）
	void LimitTestTick();			// 限位测试模式：定时读取限位开关并刷新状态
	unsigned char m_lastLimitMask;	// 上次已提示过的限位触发掩码，bit0..4 = 后/中/前/上/下
	double m_vTopVertOut;			// 竖直段顶到上限位时的 VertOut，作为向下回缩 35mm 的基准

	// ---- 标定流程询问 + 标定结果持久化（exe 目录下 CaliData\）----
	void LoadCalibrationData();								// 启动时载入上次标定结果，供初始复位使用
	void SaveCalibrationData();								// 每次标定完成后保存拟合数据
	bool AskCalibrationAction(int axis, LPCTSTR axisName);	// 统一询问：是否查看标定图 → 是否重新标定
	bool ShowLatestFitImage(int axis);						// 显示该轴最新拟合图；没有图时返回 false

	LARGE_INTEGER m_lastTime7;   // 机器人旋转时定时器的上次触发时间
	double m_speed;
	double Tread;		// 轮距（mm）
	LARGE_INTEGER m_lastTime13;
	LARGE_INTEGER m_lastTime14;
	LARGE_INTEGER m_lastTime10;
	DWORD m_weldLastTick = 0;	// 开始焊接：上一次积分行走距离的时刻(ms)
public:
	afx_msg void OnBnClickedButton10();
	afx_msg void OnBnClickedButtonWeldStart();	// 开始焊接：直线行走，87° 直线长度 < 160px 自动停车
	afx_msg void OnBnClickedButtonWeldSim();	// 模拟焊接：回放视频检测 87° 直线，到流水孔附近停视频（不控小车）
	afx_msg void OnBnClickedButtonRecord();		// 录制视频：按一下开始、再按一下结束（文件写到 exe 目录 = Debug）
	afx_msg void OnBnClickedButton9();
	double selfrotateangle;		//控件IDC_EDIT8 (Edit Control)对应的变量，绕中心旋转角度
	afx_msg void OnBnClickedButton11();
	afx_msg void OnBnClickedButton13();
	double horitemp;	//控件IDC_EDIT9 (Edit Control)对应的变量	
	double vertitemp;	//控件IDC_EDIT10 (Edit Control)对应的变量
	afx_msg void OnBnClickedButton14();
	afx_msg void OnBnClickedButton15();
	afx_msg void OnBnClickedButton16();
	afx_msg void OnBnClickedButton17();
	afx_msg void OnBnClickedButton18();
	double LineDistance;//控件IDC_EDIT7 (Edit Control)对应的变量
	afx_msg void OnBnClickedButton19();
	afx_msg void OnBnClickedButton20();
	afx_msg void OnBnClickedButton6();  // 图像处理测试
	afx_msg void OnBnClickedButton7();  // 直线方程显示
	afx_msg void OnBnClickedButton21();  // 视频加载
	afx_msg void OnBnClickedButtonLoadVideo();  // 加载视频文件并在图片控件中播放
	afx_msg void OnEnChangeEdit2();
	afx_msg void OnEnChangeEdit7();
	afx_msg void OnStnClickedStatic1();
	afx_msg void OnSize(UINT nType, int cx, int cy);  // 调整图片控件大小并居中
	afx_msg void OnEnChangeEdit4();
	afx_msg void OnEnChangeEdit3();
	afx_msg void OnEnChangeEdit9();
	afx_msg void OnBnClickedCheckLimitTest();	// 限位测试模式勾选/取消
	afx_msg void OnBnClickedButtonVertTest();	// 竖直测试：弹出实时显示 R1.VertOut 的窗口
	afx_msg void OnBnClickedButtonHoughLine();	// 调试：显示竖直标定用的 75° Hough 直线
	afx_msg void OnBnClickedButtonAngleCali();	// 角度标定：转 2° 停一次，采集拟合
	afx_msg void OnBnClickedButtonRoiDebug();	// 调试：跑一遍 ROI 预处理链，弹出 roipreprocessImage 的中间结果
	afx_msg void OnEnChangeEdit10();
	afx_msg void OnEnChangeEditFixedX();	// 固定点 X 像素坐标（Edit Control）
	afx_msg void OnEnChangeEditFixedY();	// 固定点 Y 像素坐标（Edit Control）
	afx_msg void OnBnClickedButtonFixedSet();	// 设置固定点：把编辑框坐标校验后写入 CaliData 并刷新叠加层
	afx_msg void OnBnClickedButtonInterLine();	// 调试：叠加/取消两交点连线（含固定点垂足与像素距离）
	afx_msg void OnBnClickedButtonInterAngle();	// 调试：只叠加两交点连线的倾角标注
	afx_msg void OnBnClickedButtonTestDlg();	// 测试界面：打开集中了六个调试按钮的非模态窗口
	afx_msg void OnBnClickedButtonAngleCorr();	// 角度偏差修正：启用/取消（默认不启用）
	// 三个叠加开关的当前状态，供测试界面同步按钮文字
	bool IsVertLineOverlayOn() const;
	bool IsInterLineOverlayOn() const;
	bool IsInterAngleOverlayOn() const;
	// 实时取本帧 87° 沿直线向上的长度（口径与「开始焊接」的停判完全相同：
	// 同方向 ±3 度聚合 + 端点连接 + 从交点量到上端点），测试界面用
	// seqOut 带出结果序号：序号不再变化说明画面没在更新，别把冻结值当成实时值
	// 返回 false = 本帧没测到（没有 87° 直线，或画面从没跑起来过）
	bool GetVert87LenNow(double& len, long long* seqOut = nullptr) const;
	void LoadFixedPointData();			// 启动时读回上次保存的固定点，回填编辑框
	void SaveFixedPointData(int fx, int fy);	// 覆盖写入 CaliData\fixed_point.txt
};
