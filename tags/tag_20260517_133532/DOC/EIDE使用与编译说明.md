# EIDE 使用与编译说明

本仓库的权威编译方式是 **Keil uVision(ARMCC5)**（可通过脚本调用），EIDE 侧建议以“编辑器/终端”为主，不建议直接用 EIDE 自己的工程编译链路（除非你已完全对齐 Keil 的工具链与宏定义/包含路径）。

## 1. 推荐方式：在 EIDE 里“打开文件夹”，用脚本编译

1. 在 EIDE 中打开仓库根目录文件夹。
2. 打开终端，执行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\generate_project.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File .\build_keil.ps1
```

说明：
- `generate_project.ps1` 会把工程需要的文件恢复/同步到可编译状态。
- `build_keil.ps1` 会自动查找本机 `UV4.exe` 路径并编译 `Project/MDK-ARM/Color_Filter_Turntable.uvprojx`。

## 2. 可选方式：在 EIDE 里“导入 Keil 工程”，但仍优先用脚本编译

如果你希望在 EIDE 中有工程树、跳转等体验，可以导入：
- `Project/MDK-ARM/Color_Filter_Turntable.uvprojx`

注意：
- 导入后如果你点击 EIDE 的“编译”，EIDE 可能会使用自己的工具链/Pack 路径，导致与 Keil 不一致从而报错。
- 建议导入仅用于浏览与编辑，编译仍使用第 1 节脚本。

## 3. 如果坚持用 EIDE 的“编译”按钮：需要对齐的关键项

若你一定要让 EIDE 的“编译”按钮通过，必须保证：

1. 工具链是 **Keil MDK(ARMCC5)**，不是 GCC / AC6。
2. 预定义宏中包含器件选择宏（至少包含）：
   - `STM32F407xx`
3. 头文件包含路径包含仓库的兼容层目录：
   - `${workspaceRoot}\cmsis_driver_legacy`

否则典型报错会是：
- `stm32f4xx.h` 提示 “Please select first the target STM32F4xx device...”
- `rl_usbd_lib.h` 提示找不到 `Driver_USBD.h`

## 4. 导入时报 “Import compile options failed / TypeError” 怎么办

现象示例：
- “Import compile options failed! Please complete the setup...”
- “TypeError: Cannot read properties of undefined ...”

原因通常是：EIDE 在解析 `.uvprojx` 时，需要先知道你本机的 Keil 安装路径与 Pack 根目录；当路径未配置或版本不匹配时，导入流程会在“提取编译选项”阶段失败，随后触发脚本异常。

推荐处理顺序：

1. 不阻塞你开发：先用第 1 节方式“打开文件夹 + 脚本编译”，确保工程可编译与可迭代。
2. 在 EIDE 的设置里补齐 Keil/Pack 路径（名称可能类似：Keil 根目录 / MDK 安装目录 / Pack Root）。
   - Keil 安装目录通常类似：`C:\Keil_v5\`
   - Pack 根目录通常类似：`C:\Keil_v5\ARM\Pack\`
   - 如果 EIDE 弹出 “安装 CMSIS Pack（From Repo / From Disk）”，建议直接选 From Disk 并选择本机已下载的 `.pack` 文件，通常在：`C:\Keil_v5\ARM\Pack\.Download\`
     - `ARM.CMSIS.4.2.0.pack`
     - `Keil.STM32F4xx_DFP.1.0.8.pack`
     - `Keil.MDK-Middleware.6.2.0.pack`
3. 清理 EIDE 导入缓存后重新导入（EIDE 一般会在工程下生成 `.eide` 目录）。
4. 升级到最新版本的 EIDE 插件/本体后重试（该 TypeError 常见于旧版本解析器对某些 `.uvprojx` 字段兼容性不足）。

如果仍失败：
- 打开 EIDE 的 “输出/日志（Output）-> Embedded IDE” 把完整日志贴出来（要包含第一条 `Import compile options failed` 前后的几行）。

附：仓库提供了一键清理脚本（会删除 EIDE 缓存构建目录与导入缓存，不会删除代码）：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\clean_eide_cache.ps1
```
