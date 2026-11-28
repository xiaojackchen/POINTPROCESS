#pragma once
#include <Windows.h> 
#include <atomic>
// AD值，转换比率：电流16000/13,电压200/3，超声波400/13
double ADCToAnalog(unsigned short adcValue, const double& Rate = 1.0);
// 待处理数据，电压256个，电流256个，超声波数据变量指针，开关数据变量指针
char process_data(const char *data, unsigned short *arr1,
	unsigned short *arr2, unsigned short *val16, unsigned char *val8);
class CSerialAsync
{
public:
	CSerialAsync();
	~CSerialAsync();
public:
	bool InitPort(UINT  portNo = 1, UINT  baud = CBR_115200, char  parity = 'N', UINT  databits = 8, UINT  stopsbits = 1, DWORD dwCommEvents = EV_RXCHAR);
	bool InitPort(UINT  portNo, const LPDCB& plDCB);
	bool Sample(unsigned char category, unsigned int frequency = 0, unsigned int data2 = 0);//采样命令函数
	//电机速度函数：竖直电机，水平电机，左轮，右轮，（速度，正负表示方向）
	bool MotorCtrl(short Vert, short Hor, short Left, short Right);
	//电机速度函数：竖直电机，水平电机，左轮，右轮，（速度，正负表示方向）
	bool MotorCtrl(const short(&motorParams)[4]);
	bool OpenListenThread();					//开启监听线程
	bool CloseListenTread();					//关闭线程，自动
	UINT GetBytesInCOM();
	void ClosePort();			//关闭串口，自动执行
	bool c_Recvd = false;		//接收到数据标志位
	int dataIndex = 0;          // 当前数据缓冲区索引
	static const int MAX_DATA_SIZE = 2048; // 缓冲区大小
	char data[MAX_DATA_SIZE];//接收到数据
private:
	bool openPort(UINT  portNo);
	static UINT WINAPI ListenThread(void* pParam);
	HANDLE  m_hComm;/** 串口句柄 */
	static bool s_bExit;/** 线程退出标志变量 */
	volatile HANDLE  m_hListenThread;/** 线程句柄 */
	/** 同步互斥,临界区保护 */
	CRITICAL_SECTION   m_cs;       //!< 互斥操作串口 
// 异步发送与接收
public:
	bool WriteDataAsync(const char* pData, unsigned int length); // 写 N 字节
	bool IsWriteBusy() const { return m_writeBusy; }
private:	// 读写各用独立的 OVERLAPPED + 缓冲区
	OVERLAPPED m_wov = { 0 };
	char       m_txBuf[512];       // 最大发送块
	HANDLE     m_wEvent = nullptr;     // 可复用
	std::atomic<bool> m_writeBusy{ false };
};
