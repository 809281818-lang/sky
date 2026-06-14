# EIDE 使用与编译说明

本仓库的权威编译方式仍是 **Keil uVision(ARMCC5)**（可通过脚本调用）；同时，当前 `trunk\Project\EIDE` 的 EIDE 工程也已经修复到可编译状态，可作为辅助编辑与备用构建入口使用。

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

如果你希望在 EIDE 中有工程树、跳转等体验，当前优先建议直接打开：
- `trunk\Project\EIDE\Color_Filter_Turntable.code-workspace`

也可以导入：
- `Project/MDK-ARM/Color_Filter_Turntable.uvprojx`

注意：
- 若直接打开 `Project\EIDE` 工作区，当前已经可以使用 EIDE 的“编译”按钮进行构建。
- 若重新导入 `uvprojx`，仍可能因为本机 EIDE/Pack 配置差异导致工程参数被覆盖，因此导入后建议先核对第 3 节和第 5 节的关键项。
- 对最终发布版本，仍建议至少再用一次第 1 节脚本走 `Keil` 主链路复核。

## 3. 如果坚持用 EIDE 的“编译”按钮：需要对齐的关键项

若你要让 EIDE 的“编译”按钮稳定通过，必须保证：

1. 工具链是 **Keil MDK(ARMCC5)**，不是 GCC / AC6。
2. 预定义宏中包含器件选择宏（至少包含）：
   - `STM32F407xx`
3. 头文件包含路径包含仓库的兼容层目录：
   - `${workspaceRoot}\cmsis_driver_legacy`
4. `EIDE` 工程的内存布局必须与 `STM32F407IG` 一致：
   - `IROM1 = 0x08000000 / 0x00100000`
   - `IRAM1 = 0x20000000 / 0x00020000`

否则典型报错会是：
- `stm32f4xx.h` 提示 “Please select first the target STM32F4xx device...”
- `rl_usbd_lib.h` 提示找不到 `Driver_USBD.h`
- 链接阶段提示 `L6406E: No space in execution regions`

## 5. 如果出现 `L6406E No space in execution regions` 怎么办

若 `EIDE` 构建时出现大量 `L6406E`，并且 `Color_Filter_Turntable.sct` 中看到所有 ROM/RAM 地址和大小都是 `0x00000000`，通常不是程序真的超了，而是 `EIDE` 工程的内存布局丢失了。

本项目已确认过的根因特征如下：

1. `Project\EIDE\.eide\eide.yml` 中 `deviceName` 变成 `null`。
2. `storageLayout` 里的 `IROM/IRAM` 被清成 `0x00000000`。
3. `build\STM32F407 Flash\builder.params` 中 `rom` 和 `ram` 也变成 `0`。
4. 随后生成的 `build\STM32F407 Flash\Color_Filter_Turntable.sct` 全部变成零地址零大小。

修复原则：

1. 把 `deviceName` 恢复为 `STM32F407IG`。
2. 把内存布局恢复为：
   - `IROM1 = 0x08000000 / 0x00100000`
   - `IRAM1 = 0x20000000 / 0x00020000`
3. 若 `builder.params` 已经生成过，也要同步修正其中的 `rom`、`ram` 和 `ChipName`。
4. 重新构建后，正常情况下应看到类似：
   - `RAM: 10.0KB/128.0KB`
   - `ROM: 37.2KB/1024.0KB`

当前 `trunk` 主线已按上述方式修复，命令行 `unify_builder` 重建已通过。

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
