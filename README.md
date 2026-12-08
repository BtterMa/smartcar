# 智能车图像巡线与 TC264 车端工程

四轮智能车的图像巡线与车端控制源码。PC 工程可回放 188×120 灰度帧，显示左右边线、中线、十字路口状态、斑马线计数与丢道保护状态。

| 目录 | 用途 |
| --- | --- |
| [pc/baseline](pc/baseline) | Visual Studio 巡线基准版 |
| [pc/optimized](pc/optimized) | 巡线优化版，使用道路掩码查询和轮廓采样缓存 |
| [firmware/one_battle](firmware/one_battle) | TC264 图像处理、电机与舵机控制、菜单、参数存储和 AURIX 工程配置 |
| [experiments/binarize](experiments/binarize) | 独立的 C++17 二值化实验与示例 |
| [experiments/curve_tracking_improvements.cpp](experiments/curve_tracking_improvements.cpp) | 弯道跟踪实验代码 |

## PC 构建与回放

使用 Windows x64、Visual Studio 的 MSVC v145 和 Windows SDK，以及 [OpenCV 3.4.1 的 Windows 包](https://github.com/opencv/opencv/releases/tag/3.4.1)。`OpenCV.props` 默认读取 `%USERPROFILE%\opencv\build`。如果安装在其他位置，在启动构建前设置 `$env:OpenCVDir` 指向 OpenCV 的 `build` 目录。

从仓库根目录执行以下命令可构建优化版并回放。

```powershell
.\pc\optimized\build.ps1 -Configuration Release
.\pc\optimized\bin\x64\Release\SmartCarImageOptimized.exe --data 'D:\track-frames'
```

基准版在 `pc/baseline` 构建，输出为 `SmartCarImage.exe`。两个目录都提供 `SmartCarImage.sln`，支持 `Debug | x64` 与 `Release | x64`。

`--data` 指向本地帧目录。文件名形如 `frame_000000.gray`，每帧 22,560 字节，按行排列的 188×120、8 位灰度像素。可选的 `sequence_starts.txt` 每行记录一段录像的起始帧号。空格播放或暂停，A/D 逐帧，G 跳帧，M 切换显示模式。命令行加 `--check` 可批量检查，加 `--export 0,10` 可导出指定帧。

## 算法测试

安装 Windows 版 LLVM，将 `clang` 和 `lld-link` 加入 PATH。以下命令运行两个版本的五组测试，覆盖边界、弯道、十字路口、出口重建及斑马线和丢道保护。测试使用程序生成的灰度帧。

```powershell
.\pc\test.ps1
```

## 车端工程

TC264 工程的 SDK 版本、目录和构建步骤见 [车端 README](firmware/one_battle/README.md)。PC 回放与车端固件分别构建。
