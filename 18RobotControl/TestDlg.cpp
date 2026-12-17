// TestDlg.cpp : 实现文件
// 「测试界面」：把竖直监控、竖直标定直线、ROI 预处理、两交点连线、两点倾角、
// 87 度直线长度六个调试按钮集中到一个非模态小窗口。
// 除竖直监控外，其余按钮逻辑转交给 CPage1Dlg；竖直监控由本窗口自己弹出
// CVertTestDlg，避免 owner 转发链出问题时弹不出来。

#include "stdafx.h"
#include "18RobotControl.h"
#include "Page1Dlg.h"
#include "TestDlg.h"

IMPLEMENT_DYNAMIC(CTestDlg, CDialogEx)

CTestDlg::CTestDlg(CWnd* pParent /*=NULL*/)
	: CDialogEx(IDD_TEST_DLG, pParent)
	, m_pOwner(nullptr)
	, m_weldLenOn(false)
	, m_weldLenSeq(-1)
	, m_weldLenMs(0)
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
	ON_BN_CLICKED(IDC_TEST_BTN_WELD_LEN, &CTestDlg::OnBnClickedTestWeldLen)
	ON_WM_TIMER()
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
	StopWeldLenRefresh();	// 窗口隐藏后没必要继续刷
	ShowWindow(SW_HIDE);
}

void CTestDlg::OnCancel()
{
	StopWeldLenRefresh();
	ShowWindow(SW_HIDE);
}

void CTestDlg::OnBnClickedTestVertMon()
{
	// 竖直监控直接在这里创建并显示，不再经过 CPage1Dlg::OnBnClickedButtonVertTest 转发。
	// 原来这条转发链依赖 m_pOwner（由 GetParent() 取得）恰好是 CPage1Dlg；测试界面本身是
	// WS_POPUP 弹窗，owner 链一旦发生变化，按钮就会调用不到正确对象，表现就是「用不了」。
	if (m_vertMonDlg.GetSafeHwnd() == NULL) {
		// owner 用主页面而不是测试界面：这样关掉/隐藏测试界面不会带走监控窗口
		CWnd* pOwner = (m_pOwner != NULL) ? static_cast<CWnd*>(m_pOwner)
		                                  : static_cast<CWnd*>(this);
		if (!m_vertMonDlg.Create(IDD_VERT_TEST, pOwner)) {
			DWORD err = ::GetLastError();
			CString msg;
			msg.Format(_T("创建竖直监控窗口失败（错误码 %lu）"), err);
			AfxMessageBox(msg);
			return;
		}
	}
	m_vertMonDlg.ShowWindow(SW_SHOW);
	// 不用 SetForegroundWindow：Windows 的前台锁定策略经常让它失败，
	// 结果就是窗口开了却被压在主界面后面，看起来像「点了没反应」。
	m_vertMonDlg.BringWindowToTop();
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

// ---------------------------------------------------------------------------
// 87 度直线长度：实时显示
//   取数完全交给 CPage1Dlg::GetVert87LenNow()，它读的就是图像处理线程每帧算好的
//   g_procVertLen —— 和「开始焊接」停判用的是同一个数（从 P2 交点沿 87° 往上，
//   用 1×5 横向网格逐行数骨架点，一直数到图像顶部为止），
//   所以这里看到的长度就是焊接时判停用的那个长度。
//   100ms 刷一次：既跟得上行走，又不至于把 UI 线程压满。
// ---------------------------------------------------------------------------
void CTestDlg::OnBnClickedTestWeldLen()
{
	if (m_weldLenOn)
	{
		StopWeldLenRefresh();
		return;
	}

	m_weldLenOn = true;
	m_weldLenSeq = -1;		// 重新开始：序号清掉，第一个结果会被当成「有更新」
	m_weldLenMs = GetTickCount();
	SetDlgItemText(IDC_TEST_BTN_WELD_LEN, _T("停止显示长度"));
	RefreshWeldLen();					// 先立刻显示一次，不用等第一个定时器
	KillTimer(TIMER_WELD_LEN);			// 防止重复挂载同一编号的定时器
	SetTimer(TIMER_WELD_LEN, 100, nullptr);
}

void CTestDlg::RefreshWeldLen()
{
	if (GetSafeHwnd() == NULL || m_pOwner == NULL)
		return;

	// 序号一变说明图像处理线程又算完了一帧；长时间不变就是预览没在跑，
	// 这时显示的只是上一次的旧值，得标出来，否则调试时容易把冻结值当实时值
	long long seq = 0;
	double len = 0.0;
	const bool ok = m_pOwner->GetVert87LenNow(len, &seq);
	const DWORD now = GetTickCount();
	if (seq != m_weldLenSeq)
	{
		m_weldLenSeq = seq;
		m_weldLenMs = now;
	}
	const bool stale = ((DWORD)(now - m_weldLenMs) > 500);	// 500ms 没新结果 = 画面没更新

	CString s;
	if (!ok)
		s = _T("87度直线长度：未检测到 87 度直线");
	else if (stale)
		s.Format(_T("87度直线长度：%.1f px（画面未更新，旧值）"), len);
	else
		s.Format(_T("87度直线长度：%.1f px"), len);
	SetDlgItemText(IDC_TEST_STATIC_WELD_LEN, s);
}

void CTestDlg::StopWeldLenRefresh()
{
	if (!m_weldLenOn && GetSafeHwnd() == NULL)
		return;

	m_weldLenOn = false;
	KillTimer(TIMER_WELD_LEN);
	if (GetSafeHwnd() != NULL)
	{
		SetDlgItemText(IDC_TEST_BTN_WELD_LEN, _T("87度直线长度"));
		SetDlgItemText(IDC_TEST_STATIC_WELD_LEN, _T("87度直线长度：-- px"));
	}
}

void CTestDlg::OnTimer(UINT_PTR nIDEvent)
{
	if (nIDEvent == TIMER_WELD_LEN)
	{
		RefreshWeldLen();
		return;
	}
	CDialogEx::OnTimer(nIDEvent);
}
