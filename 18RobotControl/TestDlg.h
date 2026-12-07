#pragma once

#include "afxdialogex.h"

class CPage1Dlg;

// CTestDlg 对话框：把所有只用于调试/观察的按钮集中到一个独立窗口（标题「测试界面」）。
// 非模态窗口，按钮本身不做任何图像或运动处理，只是把点击转发给 CPage1Dlg 里原有的
// 处理函数（竖直监控 / 竖直标定直线 / ROI 预处理 / 两交点连线 / 两点倾角），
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

protected:
	virtual void DoDataExchange(CDataExchange* pDX);	// DDX/DDV 支持
	virtual BOOL OnInitDialog();
	virtual void OnOK();		// 非模态窗口：确定键只隐藏，不销毁
	virtual void OnCancel();	// 非模态窗口：关闭键/ESC/X 只隐藏，不销毁

	CPage1Dlg* m_pOwner;	// 宿主页面（Create 时的父窗口），按钮转发的目标

	DECLARE_MESSAGE_MAP()

public:
	afx_msg void OnBnClickedTestVertMon();		// 竖直监控：弹出实时显示 R1.VertOut 的窗口
	afx_msg void OnBnClickedTestVertLine();	// 竖直标定直线：叠加/取消 75° Hough 直线
	afx_msg void OnBnClickedTestRoi();			// ROI 预处理测试：弹出中间结果
	afx_msg void OnBnClickedTestInterLine();	// 两交点连线：叠加/取消 P1—P2 连线与固定点距离
	afx_msg void OnBnClickedTestInterAngle();	// 两点倾角：叠加/取消 P1—P2 连线倾角标注
};
