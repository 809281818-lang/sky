# SSCOM字符串文本宏清单

## 1. 文档目的

本文档用于整理本项目在 `SSCOM` 中联调字符串协议时常用的文本命令，方便直接复制到发送框、发送历史或自定义发送项中使用。

本文重点是：

- 给上位机串口（`CH340`）+ 字符串协议提供一份可直接复制的文本宏库
- 让字符串侧具备与 [SSCOM发送宏清单.md](file:///d:/BaiduNetdiskWorkspace/Color_Filter_Turntable_with_wuShuaMT/trunk/DOC/SSCOM%E5%8F%91%E9%80%81%E5%AE%8F%E6%B8%85%E5%8D%95.md) 对称的命令分组
- 让第一次上板时可按同一套顺序完成查询、动作、恢复和脚本联调

## 2. 使用前提

使用本清单前，建议先确认：

- 已打开 `SSCOM`
- 已选中 `CH340` 对应串口
- 已设置 `115200 8N1`
- 未勾选“十六进制发送”
- 已开启“发送新行”，或每条命令末尾会自动补换行
- 当前设备使用字符串协议

若还未完成这些步骤，请先参考 [上位机串口字符串协议SSCOM联调说明.md](file:///d:/BaiduNetdiskWorkspace/Color_Filter_Turntable_with_wuShuaMT/trunk/DOC/%E4%B8%8A%E4%BD%8D%E6%9C%BA%E4%B8%B2%E5%8F%A3%E5%AD%97%E7%AC%A6%E4%B8%B2%E5%8D%8F%E8%AE%AESSCOM%E8%81%94%E8%B0%83%E8%AF%B4%E6%98%8E.md)。

## 3. 推荐首轮宏顺序

建议第一次联调按以下顺序发送：

1. `STAT`
2. `ERRR`
3. `GSTN`
4. `HOME`
5. `GSTN 3`
6. `STOP`

这样最容易区分：

- 串口设置与换行问题
- 最小查询链路问题
- 回零闭环问题
- 普通切孔问题
- 停止与异常恢复边界问题

### 3.1 第一次上板推荐宏分组

若当前目标不是全量联调，而是先打通最小闭环，建议把宏分成以下 4 组依次发送。

#### A 组：基线查询

建议顺序：

1. `STAT_SUMMARY`
2. `FAULT_READ`
3. `SLOT_READ`

用途：

- 先确认设备在线
- 先确认 `state / slot_valid / current_slot / fault_code`
- 先确认当前是否已经处于 `REHOME_REQUIRED` 或 `FAULT`

#### B 组：最小动作

建议顺序：

1. `HOME`
2. `MOVE_SLOT_3`
3. `STOP`

用途：

- 先确认回零链路能完成
- 再确认普通切孔能完成
- 最后确认停止链路可打断且不残留旧完成回复

#### C 组：异常恢复

建议顺序：

1. `STAT_SUMMARY`
2. `STAT_FAULT`
3. `FAULT_READ`
4. `FAULT_CLEAR`
5. `HOME`
6. `MOVE_SLOT_3`

用途：

- 处理 `FAULT`
- 处理 `REHOME_REQUIRED`
- 验证 `STOP` 或 `ERRR 1` 后旧挂起回复是否被清掉

#### D 组：配置与脚本

建议顺序：

1. `IPWD_UNLOCK`
2. `CRC_READ`
3. `CRC_ENABLE`
4. `SCFG_1_3_5_2_C3_REPLY_DELAY500`
5. `SSTP_2`
6. `SRUN`
7. `STOP`

用途：

- 在最小闭环打通后，再进入配置、脚本和过程上报联调

## 4. 查询类宏

### 4.1 状态摘要查询

宏名称：

```text
STAT_SUMMARY
```

发送内容：

```text
STAT
```

用途：

- 查询当前 `state`
- 查询当前 `slot_valid`
- 查询当前 `current_slot`
- 查询当前 `fault_code`

典型正常回复：

```text
R 6 0 1 0
```

说明：

- 返回格式为 `R state slot_valid current_slot fault_code`
- `state=6` 表示 `REHOME_REQUIRED`
- `state=7` 表示 `FAULT`

### 4.2 故障码单项查询

宏名称：

```text
STAT_FAULT
```

发送内容：

```text
STAT 4
```

用途：

- 单独查询当前 `fault_code`

典型正常回复：

```text
R 0
```

说明：

- 应与 `ERRR` 的返回一致

### 4.3 故障码读取

宏名称：

```text
FAULT_READ
```

发送内容：

```text
ERRR
```

用途：

- 读取当前 `fault_code`

典型正常回复：

```text
R 0
```

当前最小故障码约定：

- `0`：无故障
- `1`：回零超时
- `2`：光电边沿顺序异常
- `3`：回零中心过冲

### 4.4 当前孔位读取

宏名称：

```text
SLOT_READ
```

发送内容：

```text
GSTN
```

用途：

- 读取当前孔位

典型回复：

```text
R 3
```

或：

```text
ERR-0
```

说明：

- `ERR-0` 表示当前位置无效或孔位异常

## 5. 动作类宏

### 5.1 回零

宏名称：

```text
HOME
```

发送内容：

```text
HOME
```

替代写法：

```text
GHOM
```

用途：

- 触发回零流程

联调关注点：

- 默认完成后回复模式下，回零完成后返回 `R 1`
- 即时模式下先回 `R ACK`，真实完成后再上报 `R 1`
- 当前主线 `HOME` 独立等待窗口为 `1000 ms`

### 5.2 切到 3 号孔位

宏名称：

```text
MOVE_SLOT_3
```

发送内容：

```text
GSTN 3
```

用途：

- 控制设备切换到 `3` 号孔位

联调关注点：

- 默认完成后回复模式下，到位后返回 `R 3`
- 即时模式下先回 `R ACK`，真实到位后再上报 `R 3`
- 若当前处于 `REHOME_REQUIRED`，内部会先执行一次 `HOME` 再继续切孔

### 5.3 立即停止

宏名称：

```text
STOP
```

发送内容：

```text
STOP
```

用途：

- 打断当前动作

典型正常回复：

```text
0
```

说明：

- `STOP` 后不应再看到旧动作完成回复或旧 `ERR-10`

### 5.4 清故障

宏名称：

```text
FAULT_CLEAR
```

发送内容：

```text
ERRR 1
```

用途：

- 清除当前故障

典型正常回复：

```text
0
```

说明：

- 清故障成功后，系统应从 `FAULT` 返回 `REHOME_REQUIRED`

## 6. 配置与脚本类宏

### 6.1 密码授权

宏名称：

```text
IPWD_UNLOCK
```

发送内容：

```text
IPWD 3C3C3C3C
```

用途：

- 发送默认密码，开放配置命令权限

典型回复：

```text
0
```

错误时可能返回：

```text
ERR-4
```

### 6.2 CRC 读取与设置

宏名称：

```text
CRC_READ
```

发送内容：

```text
CRC
```

用途：

- 读取当前字符串协议 `CRC16` 开关

典型回复：

```text
0
```

或：

```text
1
```

宏名称：

```text
CRC_ENABLE
```

发送内容：

```text
CRC 1
```

用途：

- 将字符串协议 `CRC16` 开关置为 `1`

典型回复：

```text
0
```

### 6.3 脚本参数设置

宏名称：

```text
SCFG_1_3_5_2_C3_REPLY_DELAY500
```

发送内容：

```text
SCFG 1,3,5,2 3 1 1 1 500
```

用途：

- 将脚本参数设置为：序列 `1,3,5,2`
- 循环次数 `3`
- 开启过程回复
- 开启到位脉冲标志
- 开启到位延时
- 延时 `500 ms`

说明：

- 配置命令前应先执行 `IPWD_UNLOCK`

### 6.4 启动脚本

宏名称：

```text
SRUN
```

发送内容：

```text
SRUN
```

用途：

- 启动当前脚本

联调关注点：

- 启动成功后先回复当前脚本状态
- 若过程回复已启用，到达每个孔位后继续上报过程状态
- 全部脚本完成后回复 `R0`

### 6.5 指定循环停止次数

宏名称：

```text
SSTP_2
```

发送内容：

```text
SSTP 2
```

用途：

- 设置循环到第 `2` 次后停止

读取宏：

```text
SSTP_READ
```

发送内容：

```text
SSTP
```

## 7. 建议复制方式

在 `SSCOM` 中建议这样维护这些内容：

- 把每个“发送内容”单独保存为一条发送历史
- 宏名称可写到备注栏或单独保存到文本文件
- 首轮联调不要一次粘贴多条命令

推荐保存格式：

```text
宏名称 | 发送内容
```

示例：

```text
STAT_SUMMARY | STAT
FAULT_READ | ERRR
SLOT_READ | GSTN
HOME | HOME
MOVE_SLOT_3 | GSTN 3
STOP | STOP
```

## 8. 首轮最小发送清单

如果你现在就想直接照着发，建议只保留下面这 6 条：

```text
STAT
ERRR
GSTN
HOME
GSTN 3
STOP
```

若要补完整恢复链路，再追加：

```text
ERRR 1
STAT 4
```

## 9. 当前建议

建议你第一次实际联调时：

- 先只复制 `STAT`
- 确认有正确回复后，再复制 `ERRR`
- 再复制 `GSTN`
- 动作类命令 `HOME` 与 `GSTN 3` 放到查询类都通过之后再测
- `STOP` 放到一次真实动作中途再测
- `IPWD / CRC / SCFG / SRUN / SSTP` 放到最小闭环跑通后再测
