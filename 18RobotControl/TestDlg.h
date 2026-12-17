#pragma once

#include "afxdialogex.h"
#include "VertTestDlg.h"

class CPage1Dlg;

// CTestDlg 对话框：把所有只用于调试/观察的按钮集中到一个独立窗口（标题「测试界面」）。
// 非模态窗口，按钮本身不做任何图像或运动处理，只是把点击转发给 CPage1Dlg 里原有的
// 处理函数（竖直监控 / 竖直标定直线 / ROI 预处理 / 两交点连线 / 两点倾角 /
// 87 度直线长度），
// 因此叠加层、刷新帧、弹窗行为都和以前从主界面点按钮时完全一致。
class CTestDlg : public CDialogEx
{
	DECLARE_DYNAMIC(CTestDlg)

public:
	CTestDlg(CWnd* pParent = NULL);	// 标准构造函数
	virtual ~CTestDlg();

	// 按页面里三个叠加开关的实际状态刷新本窗口的按钮文字
	// （打开窗口时调用一次；每个开关按钮点完也调用一次）
	void SyncButtonText();

	// 「87度直线长度」的实时显示：开定时器后每 100ms 取一次 CPage1Dlg 里的
	// 87° 直线长度（与开始焊接同一套检测），显示在窗口下方的静态文字上
	void RefreshWeldLen();		// 立即刷新一次显示
	void StopWeldLenRefresh();	// 停止刷新并把按钮/文字复位

protected:
	virtual void DoDataExchange(CDataExchange* pDX);	// DDX/DDV 支持
	virtual BOOL OnInitDialog();
	virtual void OnOK();		// 非模态窗口：确定键只隐藏，不销毁
	virtual void OnCancel();	// 非模态窗口：关闭键/ESC/X 只隐藏，不销毁

	CPage1Dlg* m_pOwner;	// 宿主页面（Create 时的父窗口），其余按钮转发的目标
	CVertTestDlg m_vertMonDlg;	// 「竖直监控」弹窗：本窗口自己持有一份，不经过 m_pOwner 转发
	bool m_weldLenOn;		// 「87度直线长度」是否正在实时刷新
	long long m_weldLenSeq;	// 上一次看到的识别结果序号
	DWORD m_weldLenMs;		// 上一次序号发生变化（= 画面有更新）的时刻

	// 本窗口专用的刷新定时器编号：刻意避开 CVertTestDlg 的 0x101 和主面板的 1~15
	enum { TIMER_WELD_LEN = 0x102 };

	DECLARE_MESSAGE_MAP()

public:
	afx_msg void OnBnClickedTestVertMon();		// 竖直监控：弹出实时显示 R1.VertOut 的窗口
	afx_msg void OnBnClickedTestVertLine();	// 竖直标定直线：叠加/取消 75° Hough 直线
	afx_msg void OnBnClickedTestRoi();			// ROI 预处理测试：弹出中间结果
	afx_msg void OnBnClickedTestInterLine();	// 两交点连线：叠加/取消 P1—P2 连线与固定点距离
	afx_msg void OnBnClickedTestInterAngle();	// 两点倾角：叠加/取消 P1—P2 连线倾角标注
	afx_msg void OnBnClickedTestWeldLen();		// 87度直线长度：开/关实时显示
	afx_msg void OnTimer(UINT_PTR nIDEvent);	// 定时刷新 87° 长度
};
