
// 18RobotControl.cpp : 定义应用程序的类行为。
//

#include "stdafx.h"
#include "18RobotControl.h"
#include "18RobotControlDlg.h"
#include <crtdbg.h>
#include <stdlib.h>

#ifdef _DEBUG
#define new DEBUG_NEW
#endif


// CMy18RobotControlApp

BEGIN_MESSAGE_MAP(CMy18RobotControlApp, CWinApp)
	ON_COMMAND(ID_HELP, &CWinApp::OnHelp)
END_MESSAGE_MAP()


// CMy18RobotControlApp 构造

CMy18RobotControlApp::CMy18RobotControlApp()
{
	// 支持重新启动管理器
	m_dwRestartManagerSupportFlags = AFX_RESTART_MANAGER_SUPPORT_RESTART;

	// TODO: 在此处添加构造代码，
	// 将所有重要的初始化放置在 InitInstance 中
}


// 唯一的一个 CMy18RobotControlApp 对象

CMy18RobotControlApp theApp;


// CMy18RobotControlApp 初始化

BOOL CMy18RobotControlApp::InitInstance()
{
	// 如果一个运行在 Windows XP 上的应用程序清单指定要
	// 使用 ComCtl32.dll 版本 6 或更高版本来启用可视化方式，
	//则需要 InitCommonControlsEx()。  否则，将无法创建窗口。
	INITCOMMONCONTROLSEX InitCtrls;
	InitCtrls.dwSize = sizeof(InitCtrls);
	// 将它设置为包括所有要在应用程序中使用的
	// 公共控件类。
	InitCtrls.dwICC = ICC_WIN95_CLASSES;
	InitCommonControlsEx(&InitCtrls);

	CWinApp::InitInstance();

#ifdef _DEBUG
	// 可选调试开关：设置环境变量 ROBOT_HEAP_CHECK=1 后，CRT 会在每次 new/delete 时校验整个堆，
	// 哪里越界写就立刻在本次分配/释放处断下。非常慢，只在排查堆断言（__acrt_first_block == header）时打开。
	{
		char* heapCheckEnv = nullptr;
		size_t heapCheckLen = 0;
		if (_dupenv_s(&heapCheckEnv, &heapCheckLen, "ROBOT_HEAP_CHECK") == 0 && heapCheckEnv != nullptr)
		{
			const bool heapCheckOn = (heapCheckEnv[0] == '1');
			free(heapCheckEnv);
			if (heapCheckOn)
			{
				int dbgFlag = _CrtSetDbgFlag(_CRTDBG_REPORT_FLAG);
				_CrtSetDbgFlag(dbgFlag | _CRTDBG_ALLOC_MEM_DF | _CRTDBG_CHECK_ALWAYS_DF);
			}
		}
	}
#endif


	AfxEnableControlContainer();

	// 创建 shell 管理器，以防对话框包含
	// 任何 shell 树视图控件或 shell 列表视图控件。
	CShellManager *pShellManager = new CShellManager;

	// 激活“Windows Native”视觉管理器，以便在 MFC 控件中启用主题
	CMFCVisualManager::SetDefaultManager(RUNTIME_CLASS(CMFCVisualManagerWindows));

	// 标准初始化
	// 如果未使用这些功能并希望减小
	// 最终可执行文件的大小，则应移除下列
	// 不需要的特定初始化例程
	// 更改用于存储设置的注册表项
	// TODO: 应适当修改该字符串，
	// 例如修改为公司或组织名
	SetRegistryKey(_T("应用程序向导生成的本地应用程序"));

	CMy18RobotControlDlg dlg;
	m_pMainWnd = &dlg;
	INT_PTR nResponse = dlg.DoModal();
	if (nResponse == IDOK)
	{
		// TODO: 在此放置处理何时用
		//  “确定”来关闭对话框的代码
	}
	else if (nResponse == IDCANCEL)
	{
		// TODO: 在此放置处理何时用
		//  “取消”来关闭对话框的代码
	}
	else if (nResponse == -1)
	{
		TRACE(traceAppMsg, 0, "警告: 对话框创建失败，应用程序将意外终止。\n");
		TRACE(traceAppMsg, 0, "警告: 如果您在对话框上使用 MFC 控件，则无法 #define _AFX_NO_MFC_CONTROLS_IN_DIALOGS。\n");
	}

	// 删除上面创建的 shell 管理器。
	if (pShellManager != NULL)
	{
		delete pShellManager;
	}

	// 由于对话框已关闭，所以将返回 FALSE 以便退出应用程序，
	//  而不是启动应用程序的消息泵。
	return FALSE;
}

