// TestDlg.cpp : 实现文件
// 「测试界面」：把竖直监控、竖直标定直线、ROI 预处理、两交点连线、两点倾角
// 五个调试按钮集中到一个非模态小窗口，按钮逻辑全部转交给 CPage1Dlg。

#include "stdafx.h"
#include "18RobotControl.h"
#include "Page1Dlg.h"
#include "TestDlg.h"

IMPLEMENT_DYNAMIC(CTestDlg, CDialogEx)

CTestDlg::CTestDlg(CWnd* pParent /*=NULL*/)
	: CDialogEx(IDD_TEST_DLG, pParent)
	, m_pOwner(nullptr)
{
}

CTestDlg::~CTestDlg()
{
}

void CTestDlg::DoDataExchange(CDataExchange* pDX)
{
	CDialogEx::DoDataExchange(pDX);
}

BEGIN_MESSAGE_MAP(CTestDlg, CDialogEx)
	ON_BN_CLICKED(IDC_TEST_BTN_VERT_MON, &CTestDlg::OnBnClickedTestVertMon)
	ON_BN_CLICKED(IDC_TEST_BTN_VERT_LINE, &CTestDlg::OnBnClickedTestVertLine)
	ON_BN_CLICKED(IDC_TEST_BTN_ROI, &CTestDlg::OnBnClickedTestRoi)
	ON_BN_CLICKED(IDC_TEST_BTN_INTER_LINE, &CTestDlg::OnBnClickedTestInterLine)
	ON_BN_CLICKED(IDC_TEST_BTN_INTER_ANGLE, &CTestDlg::OnBnClickedTestInterAngle)
END_MESSAGE_MAP()

BOOL CTestDlg::OnInitDialog()
{
	CDialogEx::OnInitDialog();

	// 父窗口就是 CPage1Dlg（在主界面按钮里 Create(IDD_TEST_DLG, this)）
	m_pOwner = static_cast<CPage1Dlg*>(GetParent());
	SyncButtonText();	// 先按当前开关状态把文字摆正，避免刚打开时显示默认文字
	return TRUE;
}

// 三个叠加开关是全局原子量，本窗口不自己记状态，直接问页面
void CTestDlg::SyncButtonText()
{
	if (GetSafeHwnd() == NULL || m_pOwner == NULL)
		return;

	SetDlgItemText(IDC_TEST_BTN_VERT_LINE,
		m_pOwner->IsVertLineOverlayOn() ? _T("隐藏直线") : _T("竖直标定直线"));
	SetDlgItemText(IDC_TEST_BTN_INTER_LINE,
		m_pOwner->IsInterLineOverlayOn() ? _T("隐藏连线") : _T("两交点连线"));
	SetDlgItemText(IDC_TEST_BTN_INTER_ANGLE,
		m_pOwner->IsInterAngleOverlayOn() ? _T("隐藏倾角") : _T("两点倾角"));
}

// 非模态窗口不能走 EndDialog：X / ESC / 关闭都只隐藏，下次点「测试界面」直接再显示
void CTestDlg::OnOK()
{
	ShowWindow(SW_HIDE);
}

void CTestDlg::OnCancel()
{
	ShowWindow(SW_HIDE);
}

void CTestDlg::OnBnClickedTestVertMon()
{
	if (m_pOwner != NULL)
		m_pOwner->OnBnClickedButtonVertTest();
}

void CTestDlg::OnBnClickedTestVertLine()
{
	if (m_pOwner != NULL)
		m_pOwner->OnBnClickedButtonHoughLine();	// 页面里会把按钮文字同步回本窗口
}

void CTestDlg::OnBnClickedTestRoi()
{
	if (m_pOwner != NULL)
		m_pOwner->OnBnClickedButtonRoiDebug();
}

void CTestDlg::OnBnClickedTestInterLine()
{
	if (m_pOwner != NULL)
		m_pOwner->OnBnClickedButtonInterLine();	// 页面里会把按钮文字同步回本窗口
}

void CTestDlg::OnBnClickedTestInterAngle()
{
	if (m_pOwner != NULL)
		m_pOwner->OnBnClickedButtonInterAngle();	// 页面里会把按钮文字同步回本窗口
}
