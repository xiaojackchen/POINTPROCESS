// Page3Dlg.cpp : 实现文件
// 第三个选项卡「图像显示」：IDD_DIALOG1 里一块图片控件 + 一个「实时图像处理」按钮。
//
// 显示规则：
//   1. 只显示骨架：工作线程只拼一张骨架图（黑底白骨架），不再拼 gray|binary|skeleton 三联图；
//   2. 不压缩：按原图像素 1:1 贴到 IDC_PICTURE，全程不缩放、不重采样；
//      显示框固定 640×480（摄像头原始分辨率，1:1 正好填满）；图比框大时按住左键拖动平移。
//

#include "stdafx.h"
#include "18RobotControl.h"
#include "Page3Dlg.h"
#include "afxdialogex.h"
#include "LiveProcShare.h"

#include <vector>
#include <algorithm>


// 把 cv::Mat 按 1:1 像素贴到静态控件上：不缩放、不重采样，背景填黑。
// offX/offY 为图像左上角在控件客户区里的位置，负数表示图像超出控件、左上角被裁掉。
static void BlitMat1To1(CWnd* pPic, const cv::Mat& src, int offX, int offY)
{
	if (pPic == NULL || !::IsWindow(pPic->GetSafeHwnd()) || src.empty())
		return;

	cv::Mat bgr;
	if (src.channels() == 4)
		cv::cvtColor(src, bgr, cv::COLOR_BGRA2BGR);
	else if (src.channels() == 1)
		cv::cvtColor(src, bgr, cv::COLOR_GRAY2BGR);
	else
		bgr = src;
	if (bgr.channels() != 3 || bgr.cols <= 0 || bgr.rows <= 0)
		return;

	const int width = bgr.cols;
	const int height = bgr.rows;
	const int stride = ((width * 3 + 3) / 4) * 4;
	std::vector<uchar> buffer(static_cast<size_t>(stride) * height);
	for (int y = 0; y < height; ++y)
		memcpy(&buffer[static_cast<size_t>(y) * stride], bgr.ptr<uchar>(y),
			static_cast<size_t>(width) * 3);

	BITMAPINFO bmi = {};
	bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
	bmi.bmiHeader.biWidth = width;
	bmi.bmiHeader.biHeight = -height;	// 负值表示图像从上到下存储
	bmi.bmiHeader.biPlanes = 1;
	bmi.bmiHeader.biBitCount = 24;
	bmi.bmiHeader.biCompression = BI_RGB;

	CRect rc;
	pPic->GetClientRect(&rc);
	CDC* pDC = pPic->GetDC();
	if (pDC == NULL)
		return;

	pDC->FillSolidRect(&rc, RGB(0, 0, 0));
	// 源尺寸 == 目标尺寸：一个像素对一个像素，等价于原样拷贝，不做任何压缩/拉伸。
	// （和主界面预览同一套 StretchDIBits 口径，负 biHeight 表示自上而下，方向不会翻。）
	::SetStretchBltMode(pDC->GetSafeHdc(), COLORONCOLOR);
	::StretchDIBits(pDC->GetSafeHdc(), offX, offY, width, height,
		0, 0, width, height, buffer.data(), &bmi, DIB_RGB_COLORS, SRCCOPY);
	pPic->ReleaseDC(pDC);
}


// 偏移夹紧：图比控件大 -> 可在 [控件-图, 0] 之间拖动；图比控件小 -> 只居中，不平移
static int ClampOff(int off, int client, int img)
{
	if (client <= 0 || img <= 0)
		return 0;
	if (img <= client)
		return (client - img) / 2;
	const int minOff = client - img;
	if (off > 0) off = 0;
	if (off < minOff) off = minOff;
	return off;
}


// CPage3Dlg 对话框

IMPLEMENT_DYNAMIC(CPage3Dlg, CDialogEx)

CPage3Dlg::CPage3Dlg(CWnd* pParent /*=NULL*/)
	: CDialogEx(IDD_DIALOG1, pParent)
	, m_liveOn(FALSE)
	, m_show87(FALSE)
	, m_lnValid(FALSE)
	, m_noDataTicks(0)
	, m_offX(0)
	, m_offY(0)
	, m_dragging(FALSE)
	, m_dragOrg(0, 0)
	, m_dragOffX(0)
	, m_dragOffY(0)
	, m_centerNext(TRUE)
{
}

CPage3Dlg::~CPage3Dlg()
{
}

void CPage3Dlg::DoDataExchange(CDataExchange* pDX)
{
	CDialogEx::DoDataExchange(pDX);
}


BEGIN_MESSAGE_MAP(CPage3Dlg, CDialogEx)
	ON_BN_CLICKED(IDC_BTN_LIVE_PROC, &CPage3Dlg::OnBnClickedButtonLiveProc)
	ON_BN_CLICKED(IDC_BTN_SHOW_87LINE, &CPage3Dlg::OnBnClickedButtonShow87)
	ON_WM_TIMER()
	ON_WM_DESTROY()
	ON_WM_SIZE()
	ON_WM_LBUTTONDOWN()
	ON_WM_LBUTTONUP()
	ON_WM_MOUSEMOVE()
	ON_BN_CLICKED(IDC_BTN_SHOW_87LINE, &CPage3Dlg::OnBnClickedBtnShow87line)
END_MESSAGE_MAP()


// CPage3Dlg 消息处理程序

BOOL CPage3Dlg::OnInitDialog()
{
	CDialogEx::OnInitDialog();

	m_liveOn = FALSE;
	m_show87 = FALSE;
	m_lnValid = FALSE;
	m_lnA = m_lnB = cv::Point2d(0.0, 0.0);
	m_noDataTicks = 0;
	m_view.release();
	m_offX = m_offY = 0;
	m_dragging = FALSE;
	m_centerNext = TRUE;

	LayoutControls();
	SyncButtonText();
	SetDlgItemText(IDC_LIVE_INFO, _T("未开始：按「实时图像处理」开始显示骨架"));
	return TRUE;
}

// 图片控件大小固定 640×480（摄像头原始分辨率，1:1 正好填满）；
// 位置完全沿用资源编辑器里放置的坐标，不移动、不居中、不随页面变化。
// 图比控件大或页面太小时靠拖动平移看图。
void CPage3Dlg::LayoutControls()
{
	CWnd* pPic = GetDlgItem(IDC_PICTURE);
	if (pPic == NULL || !::IsWindow(pPic->GetSafeHwnd()))
		return;

	CRect rcClient;
	GetClientRect(&rcClient);
	if (rcClient.Width() <= 0 || rcClient.Height() <= 0)
		return;

	// 左栏宽度：取「实时图像处理」按钮右边界，至少留 320px 给说明文字
	int left = 8;
	if (CWnd* pBtn = GetDlgItem(IDC_BTN_LIVE_PROC))
	{
		CRect rcBtn;
		pBtn->GetWindowRect(&rcBtn);
		ScreenToClient(&rcBtn);
		left = rcBtn.right + 16;
	}
	if (left < 320) left = 320;

	// 说明文字跟着左栏变宽，长句不再被截断（高度沿用资源里的）
	if (CWnd* pInfo = GetDlgItem(IDC_LIVE_INFO))
	{
		CRect rcInfo;
		pInfo->GetWindowRect(&rcInfo);
		ScreenToClient(&rcInfo);
		const int infoW = left - 24;
		if (infoW > 40 && infoW != rcInfo.Width())
			pInfo->SetWindowPos(NULL, 0, 0, infoW, rcInfo.Height(),
				SWP_NOMOVE | SWP_NOZORDER | SWP_NOACTIVATE);
	}

	// 显示框固定 640×480，位置沿用资源里放好的坐标（第一次 SetWindowPos 前读到的就是资源位置）。
	// 用一个静态标记只在首次进入时记下资源摆放的 x/y，之后重排都回到这个位置，不随页面变化。
	static bool s_posCaptured = false;
	static int  s_designX = 0, s_designY = 0;
	CRect rcNow;
	pPic->GetWindowRect(&rcNow);
	ScreenToClient(&rcNow);
	if (!s_posCaptured)
	{
		s_designX = rcNow.left;
		s_designY = rcNow.top;
		s_posCaptured = true;
	}

	const int picW = 640;
	const int picH = 480;
	if (rcNow.Width() != picW || rcNow.Height() != picH ||
		rcNow.left != s_designX || rcNow.top != s_designY)
		pPic->SetWindowPos(NULL, s_designX, s_designY, picW, picH,
			SWP_NOZORDER | SWP_NOACTIVATE);
}

void CPage3Dlg::SyncButtonText()
{
	SetDlgItemText(IDC_BTN_LIVE_PROC,
		m_liveOn ? _T("停止图像处理") : _T("实时图像处理"));
	SetDlgItemText(IDC_BTN_SHOW_87LINE,
		m_show87 ? _T("隐藏87度直线") : _T("显示87度直线"));
}

// 「显示87度直线」：只切换叠加开关，不动任何检测结果。
// 直线是图像处理线程每帧用「开始焊接」那套聚合算法算出来放进结果槽的，这里只负责画。
void CPage3Dlg::OnBnClickedButtonShow87()
{
	m_show87 = m_show87 ? FALSE : TRUE;
	SyncButtonText();

	// 打开时顺手取一次最新的线，不必等下一拍；画面没在跑时取不到，保持「未检出」
	if (m_show87)
		m_lnValid = LiveProc_Get87Line(m_lnA, m_lnB);

	DrawCurrentView();
}

void CPage3Dlg::OnBnClickedButtonLiveProc()
{
	m_liveOn = m_liveOn ? FALSE : TRUE;
	LiveProc_SetOn(m_liveOn != FALSE);	// 开着时工作线程才拼图，关着等于零开销
	m_noDataTicks = 0;
	SyncButtonText();

	if (m_liveOn)
	{
		m_view.release();
		m_centerNext = TRUE;	// 重新开始：第一张图回到居中
		LayoutControls();
		SetTimer(1, 150, NULL);	// 150ms 一拍，比主预览的 200ms 稍快
		SetDlgItemText(IDC_LIVE_INFO, _T("已开始：等待骨架图像..."));
	}
	else
	{
		KillTimer(1);
		SetDlgItemText(IDC_LIVE_INFO, _T("已停止"));
	}
}

void CPage3Dlg::OnTimer(UINT_PTR nIDEvent)
{
	if (nIDEvent == 1)
	{
		RefreshLiveView();
	}
	CDialogEx::OnTimer(nIDEvent);
}

void CPage3Dlg::OnSize(UINT nType, int cx, int cy)
{
	CDialogEx::OnSize(nType, cx, cy);
	LayoutControls();
	DrawCurrentView();
}

void CPage3Dlg::OnDestroy()
{
	if (m_dragging)
	{
		::ReleaseCapture();
		m_dragging = FALSE;
	}
	KillTimer(1);
	if (m_liveOn)
	{
		LiveProc_SetOn(false);	// 页面销毁后不要再让工作线程白拼图
		m_liveOn = FALSE;
	}
	CDialogEx::OnDestroy();
}

// 拖动平移：只有图比控件大时才吃鼠标；静态控件对鼠标是透明的，
// 所以 WM_LBUTTONDOWN 会落到页面本身，这里按图片控件的矩形过滤。
void CPage3Dlg::OnLButtonDown(UINT nFlags, CPoint point)
{
	CWnd* pPic = GetDlgItem(IDC_PICTURE);
	if (m_liveOn && pPic != NULL && !m_view.empty())
	{
		CRect rcPic;
		pPic->GetWindowRect(&rcPic);
		ScreenToClient(&rcPic);
		if (rcPic.PtInRect(point))
		{
			CRect rcCli;
			pPic->GetClientRect(&rcCli);
			if (m_view.cols > rcCli.Width() || m_view.rows > rcCli.Height())
			{
				m_dragging = TRUE;
				m_dragOrg = point;
				m_dragOffX = m_offX;
				m_dragOffY = m_offY;
				SetCapture();
			}
		}
	}
	CDialogEx::OnLButtonDown(nFlags, point);
}

void CPage3Dlg::OnMouseMove(UINT nFlags, CPoint point)
{
	if (m_dragging)
	{
		// 每次都从拖动起点重算，夹紧过的偏移不会越拖越偏
		m_offX = m_dragOffX + (point.x - m_dragOrg.x);
		m_offY = m_dragOffY + (point.y - m_dragOrg.y);
		DrawCurrentView();
	}
	CDialogEx::OnMouseMove(nFlags, point);
}

void CPage3Dlg::OnLButtonUp(UINT nFlags, CPoint point)
{
	if (m_dragging)
	{
		::ReleaseCapture();
		m_dragging = FALSE;
	}
	CDialogEx::OnLButtonUp(nFlags, point);
}

void CPage3Dlg::DrawCurrentView()
{
	CWnd* pPic = GetDlgItem(IDC_PICTURE);
	if (pPic == NULL || !::IsWindow(pPic->GetSafeHwnd()))
		return;
	if (m_view.empty())
		return;

	CRect rcPic;
	pPic->GetClientRect(&rcPic);

	// 换图（尺寸变了）或刚打开时重新居中，其余情况保留用户拖出来的位置
	if (m_centerNext)
	{
		m_offX = (rcPic.Width() - m_view.cols) / 2;
		m_offY = (rcPic.Height() - m_view.rows) / 2;
		m_centerNext = FALSE;
	}
	m_offX = ClampOff(m_offX, rcPic.Width(), m_view.cols);
	m_offY = ClampOff(m_offY, rcPic.Height(), m_view.rows);

	// 87° 直线：开关打开且本帧有这条线时，先在一片副本上画绿线再贴出去，
	// 原图 m_view 不动 —— 关掉开关能立刻回到干净骨架，不必等下一帧。
	const cv::Mat* pSrc = &m_view;
	cv::Mat withLine;
	if (m_show87 && m_lnValid && m_view.channels() == 3 && cv::norm(m_lnA - m_lnB) > 1.0)
	{
		withLine = m_view.clone();
		const cv::Point pa(cvRound(m_lnA.x), cvRound(m_lnA.y));
		const cv::Point pb(cvRound(m_lnB.x), cvRound(m_lnB.y));
		cv::line(withLine, pa, pb, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
		cv::circle(withLine, pa, 3, cv::Scalar(0, 255, 0), -1, cv::LINE_AA);
		cv::circle(withLine, pb, 3, cv::Scalar(0, 255, 0), -1, cv::LINE_AA);
		pSrc = &withLine;
	}
	BlitMat1To1(pPic, *pSrc, m_offX, m_offY);
}

void CPage3Dlg::RefreshLiveView()
{
	if (!m_liveOn)
	{
		KillTimer(1);
		return;
	}

	cv::Mat view;
	cv::Rect roi;
	int rw = 0, rh = 0, lines = 0;
	if (LiveProc_TakeView(view, roi, rw, rh, lines))
	{
		m_noDataTicks = 0;
		// 本帧聚合出的 87° 直线（与「开始焊接」停判同一条），开关打开时叠成绿线
		m_lnValid = LiveProc_Get87Line(m_lnA, m_lnB);

		// 尺寸变了（换视频源 / 重新锁定 ROI）就重排控件并重新居中，否则沿用原来的偏移
		const bool sizeChanged = (m_view.empty() || m_view.cols != view.cols || m_view.rows != view.rows);
		m_view = view;
		if (sizeChanged)
		{
			m_centerNext = TRUE;
			LayoutControls();
		}
		DrawCurrentView();

		CString info;
		if (roi.width > 0 && roi.height > 0)
		{
			info.Format(_T("骨架视图：1:1 显示，不缩放\r\n")
				_T("原图 %dx%d\r\n")
				_T("ROI %d,%d  %dx%d\r\n")
				_T("处理区域 %dx%d，长直线 %d 条\r\n")
				_T("图比控件大时按住左键拖动"),
				m_view.cols, m_view.rows,
				roi.x, roi.y, roi.width, roi.height, rw, rh, lines);
		}
		else
		{
			info.Format(_T("骨架视图：1:1 显示，不缩放\r\n")
				_T("原图 %dx%d\r\n")
				_T("整幅图像处理（ROI 未锁定）\r\n")
				_T("处理区域 %dx%d，长直线 %d 条\r\n")
				_T("图比控件大时按住左键拖动"),
				m_view.cols, m_view.rows, rw, rh, lines);
		}
		if (m_show87)
			info += m_lnValid ? _T("\r\n87度直线：已叠加(绿)")
			                : _T("\r\n87度直线：本帧未检出");
		SetDlgItemText(IDC_LIVE_INFO, info);
		return;
	}

	// 约 1 秒还没有新图才提示一次，避免每拍都刷文字造成闪烁
	if (++m_noDataTicks == 7)
	{
		SetDlgItemText(IDC_LIVE_INFO,
			_T("没有新的处理结果：\r\n确认图像预览在跑（加载图像/视频、开启通信）\r\n且本帧已检出两个交点（ROI 才会锁定）"));
	}
}


void CPage3Dlg::OnBnClickedBtnShow87line()
{
	// TODO: 在此添加控件通知处理程序代码
}
