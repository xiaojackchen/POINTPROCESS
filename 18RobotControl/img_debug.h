#pragma once

// 图像处理调试显示开关。
// 只有“图像处理测试”按钮执行期间才置为 true，
// 正常摄像头/视频处理时保持 false，避免弹出大量 OpenCV 窗口。
// 改成 thread_local：这条开关只在“当前线程”有效。
// 图像处理测试按钮在 UI 线程置 true，只有 UI 线程自己看得到；
// 图像处理工作线程始终是 false，不会在预览时从后台线程弹 OpenCV 窗口。
extern thread_local bool g_showImageDebug;
