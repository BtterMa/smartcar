# 二值化代码交付（2026-11-05）

这是 LAB023 二值化实验台里**只包含二值化**的部分，不含循迹、边线、中线、十字、OLED、控制或 ADS 工程。

## 文件

| 文件 | 说明 |
|---|---|
| `binarize.h` | 对外接口 `Config` / `Result` / `Stats` / `process()`，以及顶部所有可调参数 |
| `binarize.cpp` | 二值化实现，无外部依赖，不用 OpenCV |
| `demo.cpp` | 读取 188×120 原始灰度 `.gray`，输出 PGM 二值图 |
| `CMakeLists.txt` | 可选，生成 demo |

## 接口

```cpp
bool binarylab::process(const uint8_t* gray, int stride,
                        const Config& config, Result& result);
```

- `gray`：188×120，8 位灰度，0～255；`stride >= 188`。
- `result.binary`：188×120，值为 `0` 或 `255`。
- `result.threshold`：实际使用的阈值场，便于调试。
- `result.stats`：大津阈值、白占比、补洞数、删块数、左右固定阈值覆盖数等。
- 参数非法时返回 `false`，不会读写越界。

## 当前算法

- 上半部分：
  - 左右固定阈值；
  - 中间曝光块删除；
  - 上带黑场 + 上带独立大津（暗场景自动降低黑场）；
  - 孤立小白块删除；
  - 上带补洞（面积/宽度受限）。
- 下半部分：
  - 下带独立大津 + `BIAS`；
  - `WHITE FLOOR` 白场下限。
- 上下大津各自统计直方图，不共用。

所有参数集中在 `binarize.h` 顶部 `tuning` 命名空间；`Config` 默认值引用这些常量。文档里的数值只是快照，**以代码为准**。

## 编译

### Visual Studio

新建空 C++ 控制台工程，加入：

```
binarize.cpp
demo.cpp
```

C++ 语言标准选 **C++17**，平台 x64，Release 编译。

### CMake

```powershell
cmake -S . -B build
cmake --build build --config Release
```

### 单条命令（MSVC 开发者命令行）

```powershell
cl /std:c++17 /O2 /EHsc demo.cpp binarize.cpp /Fe:binarize_demo.exe
```

## 运行 demo

```powershell
.\binarize_demo.exe frame_000419.gray out.pgm
```

`out.pgm` 是 188×120 的 PGM，可直接用常见看图工具打开。

## 注意

- 这是 PC 实验代码，未做 TC264 静态内存移植；`std::vector` 只在补洞/连通域内部使用。
- 不含任何循迹、中线、边线、十字或控制代码。
- `far_white` 目前是关闭的测试钩子（255），正常使用保持 255。
- 参数默认值来自当前 LAB023 版本；换相机/换场地后需要重新标定和调参。
