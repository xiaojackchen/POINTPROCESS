#pragma once

#include "afxdialogex.h"

// CVertTestDlg 对话框：实时显示 R1.VertOut（竖直滑块当前伸长量）
// 这是一个非模态窗口，只读取 R1 的数据用于观察，不参与任何运动控制；
// 定时器编号 1 属于本对话框自己的窗口，与 CPage1Dlg 的 1~15 号定时器互不影响。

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

	DECLARE_MESSAGE_MAP()
public:
	afx_msg void OnTimer(UINT_PTR nIDEvent);
};
