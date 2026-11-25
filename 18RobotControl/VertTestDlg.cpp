// VertTestDlg.cpp : 实现文件
// 竖直测试窗口：实时显示 R1.VertOut，仅供观察，不影响运动

#include "stdafx.h"
#include "18RobotControl.h"
#include "robot.h"
#include "VertTestDlg.h"

// R1 定义在 Page1Dlg.cpp 中，这里引用的是同一个全局对象
extern Robot R1;

IMPLEMENT_DYNAMIC(CVertTestDlg, CDialogEx)

CVertTestDlg::CVertTestDlg(CWnd* pParent /*=NULL*/)
	: CDialogEx(IDD_VERT_TEST, pParent)
{
}

CVertTestDlg::~CVertTestDlg()
{
}

void CVertTestDlg::DoDataExchange(CDataExchange* pDX)
{
	CDialogEx::DoDataExchange(pDX);
}

BEGIN_MESSAGE_MAP(CVertTestDlg, CDialogEx)
	ON_WM_TIMER()
	ON_WM_DESTROY()
END_MESSAGE_MAP()

BOOL CVertTestDlg::OnInitDialog()
{
	CDialogEx::OnInitDialog();

	Refresh();// 先显示一次，避免刚弹出时还是模板里的占位文字
	KillTimer(TIMER_REFRESH);	// 防止窗口重建时重复挂载同一编号的定时器
	SetTimer(TIMER_REFRESH, 100, nullptr);// 100ms 刷新一次（10Hz），读取的是 CPage1Dlg 推进的同一个 VertOut
	return TRUE;
}

// 直接 SetDlgItemText，不走 DDX：这里只做显示，不需要 UpdateData
void CVertTestDlg::Refresh()
{
	if (GetSafeHwnd() == NULL)
		return;

	CString s;
	s.Format(_T("%.3f mm"), R1.VertOut);
	SetDlgItemText(IDC_STATIC_VERT_VALUE, s);

	s.Format(_T("%+.2f mm/s"), R1.LinearV[Vert]);
	SetDlgItemText(IDC_STATIC_VERT_SPEED, s);
}

void CVertTestDlg::OnTimer(UINT_PTR nIDEvent)
{
	if (nIDEvent == TIMER_REFRESH) {
		Refresh();
		return;
	}
	CDialogEx::OnTimer(nIDEvent);
}

// 窗口销毁时显式释放刷新定时器，避免残留定时器在窗口失效后继续投递 WM_TIMER
void CVertTestDlg::OnDestroy()
{
	KillTimer(TIMER_REFRESH);
	CDialogEx::OnDestroy();
}

// 非模态窗口必须自己销毁：CDialogEx::OnOK/OnCancel 走的是 EndDialog，对非模态窗口无效
void CVertTestDlg::OnOK()
{
	DestroyWindow();
}

void CVertTestDlg::OnCancel()
{
	DestroyWindow();
}
