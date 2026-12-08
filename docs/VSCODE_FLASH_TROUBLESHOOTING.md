# VS Code 烧录问题处理报告

## 本次问题

- 工程：`RoboMaster_S27-main`
- 现象：在 VS Code 按 F5 启动 **PowerDebugger (自动选择系统)** 时，弹出“未能找到设置 `cortex-debug.pyocdPath`，因此无法解析变量 `${config:cortex-debug.pyocdPath}`”。
- 影响：VS Code 无法解析调试配置及其预启动烧录任务的 pyOCD 路径，因此烧录流程还没有正常开始。

## 原因和修复结果

`.vscode/launch.json` 和 `.vscode/tasks.json` 会读取 `cortex-debug.pyocdPath`、`cortex-debug.gdbPath`、`cortex-debug.armToolchainPath` 等工作区设置。当前机器的 `.vscode/settings.json` 原本只有 ROS 2 / Python 路径，没有这些 Cortex-Debug 设置。

运行项目提供的配置脚本后，本机设置已补齐。脚本保留了已有设置，并检测到 ARM GDB、pyOCD 0.46.1 和 Cortex-Debug 扩展可用。修复写入本机 `.vscode/settings.json`，其中包含本机绝对路径，不应复制到其他电脑。

下一步需要在 VS Code 执行 **Developer: Reload Window**，让窗口重新读取设置，再按 F5 选择 **PowerDebugger (自动选择系统)**。

## 下次遇到相同弹窗时的操作流程

1. 在 VS Code 终端打开工程根目录，确认当前目录是 `RoboMaster_S27-main`。

   ```bash
   cd /home/yaq/RoboMaster_S27-main
   ```

2. 运行 Linux 调试工具配置脚本。

   ```bash
   bash tools/setup-linux-debug.sh
   ```

   该脚本会检查或安装 pyOCD 和 Cortex-Debug，探测 ARM GDB，并把本机可执行文件路径合并到 `.vscode/settings.json`。首次安装依赖可能需要网络。

3. 如果工具已安装，只需重新探测并更新本机路径，可运行：

   ```bash
   bash tools/setup-linux-debug.sh --configure-only
   ```

4. 确认配置脚本输出了 GDB、pyOCD 路径，并提示 Cortex-Debug 已安装、依赖检查通过。也可以在 `.vscode/settings.json` 确认存在以下设置：

   ```json
   "cortex-debug.gdbPath": "本机 arm-none-eabi-gdb 的路径",
   "cortex-debug.pyocdPath": "本机 pyocd 的路径",
   "cortex-debug.armToolchainPath": "本机 ARM 工具链 bin 目录"
   ```

5. 在 VS Code 命令面板运行 **Developer: Reload Window**。

6. 打开“运行和调试”，选择 **PowerDebugger (自动选择系统)**，按 F5。烧录期间查看“终端”中的阶段提示，正常流程依次为工具检查、编译、烧录，随后启动调试。

## 如果设置弹窗消失但仍不能烧录

设置变量可解析只代表 VS Code 找到了工具路径，不能证明开发板和探针已经连接。先运行项目任务 **Linux: Probe (PowerDebugger)**，或在工程根目录手动检查：

```bash
bash tools/setup-linux-debug.sh --check
python3 tools/check-powerdebugger.py --pyocd "$(command -v pyocd)"
```

如果使用项目专用虚拟环境中的 pyOCD，可改用脚本配置的路径：

```bash
python3 tools/check-powerdebugger.py \
  --pyocd "$HOME/.local/share/robomaster-s27/pyocd-venv/bin/pyocd"
```

- **依赖检查失败**：按输出安装缺少的 ARM GDB、pyOCD 或 Cortex-Debug，再运行配置脚本并重载窗口。
- **USB 设备节点不可见或无读写权限**：先检查 PowerDebugger 接收器的连接，以及当前 VS Code 所在环境是否能访问 USB。Linux 本机可按 `docs/LINUX_DEBUG.md` 安装 `tools/udev/60-powerdebugger.rules`，重载 udev 规则后拔插接收器，再运行探针检查。
- **探针检查通过但烧录失败**：查看 F5 任务终端和 `build/Linux-Debug/flash.log`。编译失败先处理编译错误；pyOCD 报连接或目标芯片错误时，检查开发板供电、SWD 连接和目标配置。

## 本次验证范围

- 已运行 `bash tools/setup-linux-debug.sh --configure-only`，成功更新本机 VS Code 设置。
- 已检测到 ARM GDB、pyOCD 0.46.1 和 Cortex-Debug 扩展，调试工具依赖检查通过。
- 探针检查在当前执行环境提示 USB 设备节点不可访问，因此没有验证开发板实际烧录。重载 VS Code 后仍需在可访问 PowerDebugger 的本机环境按 F5 完成验证。
