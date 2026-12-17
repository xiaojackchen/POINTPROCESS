#pragma once

// CPage3Dlg 对话框
// 第三个选项卡页面，绑定的对话框资源为 IDD_DIALOG1（图像显示界面）。
// 「实时图像处理」按下后，本页用定时器从图像处理线程的结果槽里取「骨架图」，
// 按原图像素 1:1 贴到 IDC_PICTURE 上：不缩放、不拼接，图像不会被压缩。
// 图比控件大时按住鼠标左键拖动平移；图比控件小时控件就贴着图大小、四周留黑。
// 这样完全不新建任何窗口，也不依赖 HighGUI，显示方式和主界面预览完全一样。

#include <opencv2/opencv.hpp>

class CPage3Dlg : public CDialogEx
{
	DECLARE_DYNAMIC(CPage3Dlg)

public:
	CPage3Dlg(CWnd* pParent = NULL);   // 标准构造函数
	virtual ~CPage3Dlg();

// 对话框数据
#ifdef AFX_DESIGN_TIME
	enum { IDD = IDD_DIALOG1 };
#endif

protected:
	virtual void DoDataExchange(CDataExchange* pDX);    // DDX/DDV 支持
	virtual BOOL OnInitDialog();

	BOOL m_liveOn;			// 「实时图像处理」是否已按下
	BOOL m_show87; 			// 「显示87度直线」开关：打开时把聚合出的 87° 直线叠成绿色
	BOOL m_lnValid;			// 本帧取到的 87° 直线是否有效
	cv::Point2d m_lnA, m_lnB;	// 87° 直线两个端点（全帧像素坐标，与 m_view 同一坐标系）
	int  m_noDataTicks;		// 连续多少拍没取到新图（区分「刚开」和「真没数据」）

	cv::Mat m_view;			// 最近一张骨架图（原图尺寸，贴图时只做 1:1，绝不缩放）
	int  m_offX, m_offY;	// 图像左上角在控件客户区里的偏移（负数 = 图像超出控件被裁掉）
	BOOL m_dragging;		// 正在拖动平移
	CPoint m_dragOrg;		// 拖动起点（页面客户区坐标）
	int  m_dragOffX, m_dragOffY;	// 拖动开始时的偏移
	BOOL m_centerNext;		// 下一张图重新居中

	void LayoutControls();	// 让 IDC_PICTURE 贴着骨架图大小、居中铺在右侧，跟着页面大小走
	void RefreshLiveView();	// 取一张新图贴到 IDC_PICTURE
	void DrawCurrentView();	// 把 m_view 按 1:1 贴出去（偏移在这里夹紧）
	void SyncButtonText();	// 按钮文字跟着状态走

	DECLARE_MESSAGE_MAP()

public:
	afx_msg void OnBnClickedButtonLiveProc();
	afx_msg void OnBnClickedButtonShow87();	// 显示/隐藏 87° 直线（绿色叠加）
	afx_msg void OnTimer(UINT_PTR nIDEvent);
	afx_msg void OnDestroy();
	afx_msg void OnSize(UINT nType, int cx, int cy);
	afx_msg void OnLButtonDown(UINT nFlags, CPoint point);
	afx_msg void OnLButtonUp(UINT nFlags, CPoint point);
	afx_msg void OnMouseMove(UINT nFlags, CPoint point);
	afx_msg void OnBnClickedBtnShow87line();
};
