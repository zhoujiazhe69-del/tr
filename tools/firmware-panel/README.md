# Robocon 固件烧录

打开 Robocon 的 Code 工作区，在活动栏点击芯片图标。展开 F407 或 H723，
点击程序名称即可预览、生成 HEX、使用串口或 DAPLink 烧录。每个板子的串口和复位方式分别记忆。

侧栏读取根目录的 CMake 预设。已生成的文件、历史构建目录和 `build/ai/` 不参与列表生成。
烧录操作在确认窗口显示实际构建配置、固件路径和下载方式。
详细编译和烧录输出在面板右上的日志按钮中查看。

## 打包

在本目录用 VS Code 扩展打包工具生成 VSIX：

```bash
npx --yes @vscode/vsce package --no-dependencies --allow-missing-repository --skip-license
```

在 VS Code 的扩展界面使用 **Install from VSIX** 安装。
