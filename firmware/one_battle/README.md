# TC264 车端工程

本目录为 `one_battle1` 的 AURIX Development Studio 工程。车端图像处理实现位于 `code/image.c`，双核入口和中断位于 `user/`，编译开关由 `.cproject` 配置，同时可在 `BUILD_DEFINES.json` 中查阅。

1. 获取逐飞 Seekfree TC264 开源库 V3.4.1，将其 `libraries/` 放在本目录下。该目录应包含 `infineon_libraries/`、`zf_common/`、`zf_components/`、`zf_driver/` 和 `zf_device/`，以及工程链接所需的 `zf_device/zf_device_config.a`。SDK 获取渠道见 [逐飞科技](https://seekfree.taobao.com/)。
2. 安装带 TASKING 工具链的 [AURIX Development Studio](https://www.infineon.com/design-resources/development-tools/sdk/aurix-development-studio)。
3. 在 IDE 中选择 **File → Import → Existing Projects into Workspace**，选择本目录。选中 `one_battle1` 的 `Debug` 配置，执行 **Project → Clean** 后构建。

逐飞模板文件保留 GPL 条款与版权声明，Infineon 链接脚本保留原文件中的条款。逐飞许可声明与 GPLv3 全文见 [licenses/](licenses/)。
