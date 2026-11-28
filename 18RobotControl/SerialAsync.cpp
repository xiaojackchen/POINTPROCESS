//////////////////////////////////////////////////////////////////////////  
/* COPYRIGHT NOTICE  
 Copyright （版权声明）2025，南昌大学  
 All rights reserved.    
 @file    SerialPort.cpp    
 @brief   串口通信类的实现文件*/       
//  @date    2025/02/10
//  2.0修订说明：修改了两个串口接收线程函数，其中一个使用事件接收，修改了串口初始化函数
//  根据机器人增加了采样函数、电机控制函数、数据处理函数、ADC处理函数、日志写入函数
/*
版本3修订
2025年8月23日，李发园
修订说明:对代码进行了优化
1.将一些函数改为引用传递
2.将串口接收改为异步：在openPort中，将串口改为异步，在线程函数中更改了接收逻辑
*/
//////////////////////////////////////////////////////////////////////////  
#include "StdAfx.h"  
#include <tchar.h>
#include <process.h>  
#include <iostream>  
#include "SerialAsync.h"
#include "string.h"
#include <fstream>  // 需要包含文件流头文件
#include <vector>
#include <sstream>
using namespace std;
double ADCToAnalog(unsigned short adcValue, const double& Rate) {
	const double V_ref = 3.3; // 参考电压
	const double maxADC = 4096.0; // ADC最大值
	// 将12位ADC数值转换为模拟量
	return Rate * adcValue * V_ref / maxADC;
}
char process_data(const char *data, unsigned short *arr1,
	unsigned short *arr2, unsigned short *val16, unsigned char *val8) {
	// 使用 std::string 替代手动内存分配，简化操作
	std::string copy(data);
	int nums[600];
	int count = 0;
	char *context = nullptr; // 用于 strtok_s 的上下文
	char *token = strtok_s(&copy[0], ",", &context);  // 使用可修改的字符数组
	while (token != NULL) {
		if (strlen(token) == 0) {
			token = strtok_s(NULL, ",", &context);
			continue;
		}
		char *endptr;
		long num = strtol(token, &endptr, 10);
		if (*endptr != '\0') {
			return -2; // 非法字符
		}
		nums[count++] = (int)num;
		token = strtok_s(NULL, ",", &context);
	}
	// 处理数据格式
	if (count == 513 && nums[0] == 2) {
		if (!arr1 || !arr2) return -3;
		for (int i = 0; i < 256; i++) {
			arr1[i] = (unsigned short)nums[i + 1];
			arr2[i] = (unsigned short)nums[i + 257];
		}
		return 0;
	}
	if (count == 3 && nums[0] == 1) {
		if (!val16 || !val8) return -4;
		*val16 = (unsigned short)nums[1];
		*val8 = (unsigned char)nums[2];
		return 1;
	}
	return -5; // 无效数据格式
}
bool CSerialAsync::s_bExit = false;/** 线程退出标志 */
CSerialAsync::CSerialAsync(void)//构造函数 
	: m_hListenThread(INVALID_HANDLE_VALUE) {
	m_hComm = INVALID_HANDLE_VALUE;
	m_hListenThread = INVALID_HANDLE_VALUE;
	InitializeCriticalSection(&m_cs);
	c_Recvd = false;
	s_bExit = false;/** 线程退出标志 */
}
CSerialAsync::~CSerialAsync(void) {
	CloseListenTread();
	ClosePort();
	DeleteCriticalSection(&m_cs);
}
bool CSerialAsync::InitPort(UINT portNo /*= 1*/, UINT baud /*= CBR_9600*/, char parity /*= 'N'*/,
	UINT databits /*= 8*/, UINT stopsbits /*= 1*/, DWORD dwCommEvents /*= EV_RXCHAR*/) {
	/** 临时变量,将制定参数转化为字符串形式,以构造DCB结构 */
	char szDCBparam[50];
	sprintf_s(szDCBparam, "baud=%d parity=%c data=%d stop=%d", baud, parity, databits, stopsbits);
	/** 打开指定串口,该函数内部已经有临界区保护,上面请不要加保护 */
	if (!openPort(portNo))	//打开串口失败 
		return false;
	/** 进入临界段 */
	EnterCriticalSection(&m_cs);
	/** 是否有错误发生 */
	BOOL bIsSuccess = TRUE;
	/** 在此可以设置输入输出的缓冲区大小,如果不设置,则系统会设置默认值.
	*  自己设置缓冲区大小时,要注意设置稍大一些,避免缓冲区溢出
	*/
	if (bIsSuccess)
		bIsSuccess = SetupComm(m_hComm, 2048, 512);//输入2048B，输出512B
												   /** 设置串口的超时时间,均设为0,表示不使用超时限制 */
	COMMTIMEOUTS  CommTimeouts;
	//CommTimeouts.ReadIntervalTimeout = 0;       //串口接收到一个字节后，系统立即返回，
	//而不再等待后续字节。它适用于读取单个字节或者数据流中的每个字节都快速处理的场景。
	CommTimeouts.ReadIntervalTimeout = MAXDWORD;//设置一个极长的时间间隔，
												//意味着在接收到第一个字节后，系统会继续等待下一个字节的到来，直到有数据可用，不会因等待超时而中断。
	CommTimeouts.ReadTotalTimeoutMultiplier = 0;
	CommTimeouts.ReadTotalTimeoutConstant = 0;
	CommTimeouts.WriteTotalTimeoutMultiplier = 0;
	CommTimeouts.WriteTotalTimeoutConstant = 0;
	if (bIsSuccess)
		bIsSuccess = SetCommTimeouts(m_hComm, &CommTimeouts);
	DCB  dcb;
	if (bIsSuccess) {
		// 将ANSI字符串转换为UNICODE字符串  
		/*	DWORD dwNum = MultiByteToWideChar(CP_ACP, 0, szDCBparam, -1, NULL, 0);
		wchar_t *pwText = new wchar_t[dwNum];
		if (!MultiByteToWideChar(CP_ACP, 0, szDCBparam, -1, pwText, dwNum))
		{
		bIsSuccess = TRUE;
		}
		*/
		GetCommState(m_hComm, &dcb);
		dcb.BaudRate = baud;
		dcb.ByteSize = 8;
		dcb.Parity = NOPARITY;
		dcb.StopBits = 0;
		bIsSuccess = SetCommState(m_hComm, &dcb);
		/** 获取当前串口配置参数,并且构造串口DCB参数 */
		//		bIsSuccess = GetCommState(m_hComm, &dcb) && BuildCommDCB((LPCSTR)pwText, &dcb);
		/** 开启RTS flow控制 */
		dcb.fRtsControl = RTS_CONTROL_ENABLE;
		/** 释放内存空间 */
		//		delete[] pwText;
	}
	if (bIsSuccess) {
		/** 使用DCB参数配置串口状态 */
		bIsSuccess = SetCommState(m_hComm, &dcb);
	}
	/**  清空串口缓冲区 */
	PurgeComm(m_hComm, PURGE_RXCLEAR | PURGE_TXCLEAR | PURGE_RXABORT | PURGE_TXABORT);
	/** 离开临界段 */
	LeaveCriticalSection(&m_cs);
	return bIsSuccess == TRUE;
}
bool CSerialAsync::InitPort(UINT portNo, const LPDCB& plDCB) {
	/** 打开指定串口,该函数内部已经有临界区保护,上面请不要加保护 */
	if (!openPort(portNo))
		return false;
	/** 进入临界段 */
	EnterCriticalSection(&m_cs);
	/** 配置串口参数 */
	if (!SetCommState(m_hComm, plDCB))
		return false;
	/**  清空串口缓冲区 */
	PurgeComm(m_hComm, PURGE_RXCLEAR | PURGE_TXCLEAR | PURGE_RXABORT | PURGE_TXABORT);
	/** 离开临界段 */
	LeaveCriticalSection(&m_cs);
	return true;
}
void CSerialAsync::ClosePort() {
	/** 如果有串口被打开，关闭它 */
	if (m_hComm != INVALID_HANDLE_VALUE) {
		CloseHandle(m_hComm);
		m_hComm = INVALID_HANDLE_VALUE;
	}
}
// 打开指定串口，异步模式，如果已经打开提前返回，没有则打开
bool CSerialAsync::openPort(UINT portNo) {//
	/** 进入临界段 */
	EnterCriticalSection(&m_cs);
	/** 如果已经打开串口，释放资源并返回 */
	if (m_hComm != INVALID_HANDLE_VALUE) {
		LeaveCriticalSection(&m_cs);
		return false;
	}
	/** 把串口的编号转换为设备名 */
	TCHAR szPort[50];
	_stprintf_s(szPort, _T("COM%d"), portNo);
	m_hComm = CreateFile(szPort,      /** 设备名,COM1,COM2等 */
		GENERIC_READ | GENERIC_WRITE, /** 访问模式,可同时读写 */
		0,                            /** 共享模式,0表示不共享 */
		NULL,                         /** 安全性设置,一般使用NULL */
		OPEN_EXISTING,                /** 该参数表示设备必须存在,否则创建失败 */
		FILE_FLAG_OVERLAPPED,		  /** 该参数表示异步模式 */
		NULL);
	/** 如果打开失败，释放资源并返回 */
	if (m_hComm == INVALID_HANDLE_VALUE) {
		LeaveCriticalSection(&m_cs);
		return false;
	}
	m_wEvent = CreateEvent(nullptr, TRUE, FALSE, nullptr);//打开发送事件
	/** 退出临界区 */
	LeaveCriticalSection(&m_cs);
	return true;
}
// 打开数据处理线程
bool CSerialAsync::OpenListenThread() {
	/** 检测线程是否已经开启了 */
	if (m_hListenThread != INVALID_HANDLE_VALUE)/** 线程已经开启 */
		return false;
	s_bExit = false;
	UINT threadId;/** 线程ID */
				  /** 开启串口数据监听线程 */
	m_hListenThread = (HANDLE)_beginthreadex(NULL, 0, ListenThread, this, 0, &threadId);
	if (!m_hListenThread)
		return false;
	/** 设置线程的优先级,普通线程 */
	if (!SetThreadPriority(m_hListenThread, THREAD_PRIORITY_NORMAL))
		return false;
	return true;
}
bool CSerialAsync::CloseListenTread() {
	if (m_hListenThread != INVALID_HANDLE_VALUE) {
		s_bExit = true;/** 通知线程退出 */
		Sleep(10);/** 等待线程退出 */
		CloseHandle(m_hListenThread);/** 置线程句柄无效 */
		m_hListenThread = INVALID_HANDLE_VALUE;
	}
	return true;
}
// 获取错误码
UINT CSerialAsync::GetBytesInCOM() {
	DWORD dwError = 0;  /** 错误码 */
	COMSTAT  comstat;   /** COMSTAT结构体,记录通信设备的状态信息 */
	memset(&comstat, 0, sizeof(COMSTAT));
	UINT BytesInQue = 0;
	/** 在调用ReadFile和WriteFile之前,通过本函数清除以前遗留的错误标志 */
	if (ClearCommError(m_hComm, &dwError, &comstat))
		BytesInQue = comstat.cbInQue; /** 获取在输入缓冲区中的字节数 */
	return BytesInQue;
}
// 异步写入数据
bool CSerialAsync::WriteDataAsync(const char* pData, unsigned int length) {
	if (m_hComm == INVALID_HANDLE_VALUE ||length == 0 || length > sizeof(m_txBuf))
		return false;
	// 原子 CAS 避免并发重入
	bool expected = false;
	if (!m_writeBusy.compare_exchange_strong(expected, true)) return false; // 正忙
	ZeroMemory(&m_wov, sizeof(m_wov));
	memcpy(m_txBuf, pData, length);
	m_wov.hEvent = m_wEvent;
	if (!WriteFile(m_hComm, m_txBuf, length, nullptr, &m_wov))	{
		if (GetLastError() != ERROR_IO_PENDING)		{
			m_writeBusy = false;            // 立即失败
			return false;
		}
	}
	// 清空标志位
	ResetEvent(m_wEvent);     // 复用前复位
	m_writeBusy = false;
	LeaveCriticalSection(&m_cs);//离开临界区
	return true;
}
////查询发送状态
//bool CSerialAsync::PollWriteDone(){
//	if (!m_writeBusy.load()) return true;
//	DWORD sent = 0;
//	BOOL ok = GetOverlappedResult(m_hComm, &m_wov, &sent, FALSE);
//	if (!ok && GetLastError() == ERROR_IO_INCOMPLETE)
//		return false;                       // 还没完
//	ResetEvent(m_wEvent);                   // 复用前复位
//	m_writeBusy = false;                    // ★ 关键：真正完成后复位
//	return true;
//}
// 写入日志
void LogWrite(char dat[], unsigned int num) {//log
	std::ofstream outputFile("RecvLog.txt", std::ios::app);
	if (!outputFile.is_open()) {  // 检查文件是否成功打开
		std::cerr << "无法打开文件1.txt" << std::endl;
		return;  // 返回错误代码，表示打开文件失败
	}
	outputFile.write(dat, num);
	outputFile.close();  // 确保文件正常关闭
}
// 线程函数，异步处理数据
UINT WINAPI CSerialAsync::ListenThread(void* pParam) {
	CSerialAsync* This = static_cast<CSerialAsync*>(pParam);
	OVERLAPPED ovWait = { 0 }, ovRead = { 0 };
	ovWait.hEvent = CreateEvent(nullptr, TRUE, FALSE, nullptr);
	ovRead.hEvent = CreateEvent(nullptr, TRUE, FALSE, nullptr);
	// 先置位要监视的事件
	SetCommMask(This->m_hComm, EV_RXCHAR);
	for (;;) {
		DWORD evtMask = 0;
		if (!WaitCommEvent(This->m_hComm, &evtMask, &ovWait)) {
			if (GetLastError() == ERROR_IO_PENDING)
				WaitForSingleObject(ovWait.hEvent, INFINITE);
			else break;         // 端口异常
		}
		ResetEvent(ovWait.hEvent);  // 必须重置
		if (This->s_bExit) break;
		if (evtMask & EV_RXCHAR) {
			for (;;) {
				char  buf[512];
				DWORD bytesRead = 0;
				if (!ReadFile(This->m_hComm, buf, sizeof(buf), &bytesRead, &ovRead)) {
					if (GetLastError() == ERROR_IO_PENDING)
						GetOverlappedResult(This->m_hComm, &ovRead, &bytesRead, TRUE);
					else break;      // 端口异常
				}
				ResetEvent(ovRead.hEvent);  // ← 必须重置
				if (bytesRead == 0)   break;// 缓冲已空				
				// 处理数据
				for (DWORD i = 0; i < bytesRead; ++i) {
					char c = buf[i];
					if (This->dataIndex < This->MAX_DATA_SIZE - 1)	{
						This->data[This->dataIndex++] = c;
						if (c == '\r')	{
							This->data[--This->dataIndex] = '\0';
							LogWrite(This->data, This->dataIndex);
							This->c_Recvd = true;// 标记数据已接收
							This->dataIndex = 0; // 重置数据索引
						}
					}
				}
			}
		}
	}
	CloseHandle(ovWait.hEvent);
	CloseHandle(ovRead.hEvent);
	return 0;
}
// 采样命令函数
bool CSerialAsync::Sample(unsigned char category, unsigned int frequency, unsigned int data2) {
	char buffer[32]; // 最长: "4,4294967295,4294967295,\r\n\0" = 28
	buffer[1] = '\r'; buffer[2] = '\n'; buffer[3] = '\0';
	switch (category) {
	case 0://停止起弧
		buffer[0] = '0';
		break;
	case 1:// 起弧信号
		buffer[0] = '1';
		break;
	case 2:	//超声波及限位开关	
		buffer[0] = '2';
		break;
	case 3:// 硬启动: 写入频率和数据个数
		snprintf(buffer, sizeof(buffer), "3,%u,%u,\r\n", 1000000 / frequency, data2);
		break;
	case 4://软启动: 写入频率和数据个数
		snprintf(buffer, sizeof(buffer), "4,%u,%u,\r\n", 1000000 / frequency, data2);
		break;
	default:
		//std::cout << "Unknown category!" << std::endl;
		return true;
	}
	// 调用 WriteData 函数将数据写入
	unsigned int length = static_cast<unsigned int>(strlen(buffer));
	WriteDataAsync(buffer, length-1);
	LogWrite(buffer, length-1);
	return false;
}
bool CSerialAsync::MotorCtrl(short Vert, short Hor, short Left, short Right) {
	char buffer[50];
	snprintf(buffer, sizeof(buffer), "%hd,%hd,%hd,%hd,\r\n", Vert, Hor, Left, Right);
	// 调用 WriteData 函数将数据写入
	unsigned int length = static_cast<unsigned int>(strlen(buffer));
	WriteDataAsync(buffer, length-1);
	LogWrite(buffer, length-1);
	return 0;
}
// 重载版本，接受一个数组作为输入
bool CSerialAsync::MotorCtrl(const short(&motorParams)[4]) {
	char buffer[32];// 32 字节足够：4×(5位数字+"-")+3×逗号+"\r\n\0"=26
	// 使用数组中的数据填充字符串
	snprintf(buffer, sizeof(buffer), "%hd,%hd,%hd,%hd,\r\n", motorParams[0], motorParams[1], motorParams[2], motorParams[3]);
	// 调用 WriteData 函数将数据写入
	unsigned int length = static_cast<unsigned int>(strlen(buffer));
	WriteDataAsync(buffer, length-1);
	LogWrite(buffer, length-1);
	return false;
}