#pragma once

#include "afxdialogex.h"

// CVertTestDlg 对话框：实时显示 R1.VertOut（竖直滑块当前伸长量）
// 这是一个非模态窗口，只读取 R1 的数据用于观察，不参与任何运动控制；
// 定时器使用本对话框专用的 TIMER_REFRESH(0x101)：Win32 定时器按窗口隔离，
// 与 CPage1Dlg 的 1~15 号本不冲突，但单独编号可避免调试时与主面板定时器 1 混淆。

class CVertTestDlg : public CDialogEx
{
	DECLARE_DYNAMIC(CVertTestDlg)

public:
	CVertTestDlg(CWnd* pParent = NULL);// 标准构造函数
	virtual ~CVertTestDlg();

	void Refresh();// 立即刷新一次显示内容

protected:
	virtual void DoDataExchange(CDataExchange* pDX);// DDX/DDV 支持
	virtual BOOL OnInitDialog();
	virtual void OnOK();// 非模态窗口：确定键直接销毁窗口
	virtual void OnCancel();// 非模态窗口：取消/关闭键直接销毁窗口
	virtual void OnDestroy();

	// 本对话框专用的刷新定时器编号，刻意避开 CPage1Dlg 使用的 1~15
	enum { TIMER_REFRESH = 0x101 };

	DECLARE_MESSAGE_MAP()
public:
	afx_msg void OnTimer(UINT_PTR nIDEvent);
};
