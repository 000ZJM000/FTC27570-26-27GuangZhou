# Pedro 自动路线

项目使用 PedroPathing 3.0.2。当前比赛入口为 **BIOBUZZ Pedro V2-2T4S**，构建时由 `TeamCode/build.gradle` 的 `copyPedroRoute` 自动将 [V2-2T4S.pp.json](V2-2T4S.pp.json) 打包为 `assets/pedro/v2-2t4s-route.json`，运行时由 [PedroRoute.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/opmode/PedroRoute.java) 直接解析（已支持 `piecewise` 分段航向）。**以后只需替换 `PP/V2-2T4S.pp.json` 并重新编译安装 APK，即可自动同步自动路径**，无需再手动导出修改 `V2TwoT4SPaths.java`。运行结束或 STOP 后可直接切手动，保留 Pinpoint 位姿和 Hub IMU 航向对齐。

| 阶段 | 动作 |
| --- | --- |
| 新增第 1 段后 | 原地自瞄，飞轮达速后供弹 1 s |
| 第 2 段后 | 开启 Intake，前向 0.4 冲刺 1.5 s，后退 0.3 功率 0.3 s，再前向 0.4 冲刺 0.5 s，全程保持约 0.2 右移分量 |
| 第 3 段后 | 原地自瞄，达速后供弹 1 s |
| 第 4 段 | 路径进度 0.3 时放下花铲 FR/FL，段后开启 Intake，前进 0.2 功率 0.8 s，原地等待 0.2 s，后退 0.15 功率 0.3 s，再前进 0.2 功率 0.7 s，随后开始射击，冲刺结束 1 s 后关闭吸取请求 |
| 第 5 段后 | 开启 Intake，前进 0.2 功率 0.8 s，原地等待 0.2 s，后退 0.15 功率 0.3 s，再前进 0.2 功率 0.7 s，随后衔接第 6 段，冲刺结束 1 s 后关闭吸取请求 |
| 第 6 段 | 路径进度 0.3 时抬起花铲 FR/FL，段后自瞄，达速后供弹 1 s |
| 第 7 段 | 停靠 |

四次射击共用手动的自动瞄准和长按 RT 供弹逻辑，首次放行前需连续达到发射转速至少 0.10 s，累计供弹满 1 s 才继续路线。等待放行无超时跳过。自动模式在电池高于 13.0 V 时，每高 1 V 将射击目标降低 50 RPM。第 2 段后的冲刺使用右向速度反馈和航向闭环，其他冲刺使用横向位置和航向闭环。路径未到位且实测平移速度连续 1 s 低于 5 in/s 时结束该段。冲刺或路径超时后从 Pinpoint 实测位姿衔接下一条路径。非射击阶段通道 m-5 保持 0.6 怠速，收集时开启吸取滚筒 m-6，射击时由 RT 供弹控制。

INIT 优先加载 Control Hub 上 AutoTune 保存的 `pedro_foresight.json`，标定操作见 [上车指南](../BIOBUZZ-上车指南.md#pedro-autotune-底盘标定)。

## BIOBUZZ Pedro 3T5S

Driver Station 可单独选择 **BIOBUZZ Pedro 3T5S**。起点和 V2-2T4S 一致，航向 180°。路线来自 [3T5S.pp.json](3T5S.pp.json)，打包为 `assets/pedro/3t5s-route.json`。

| 路径 | 动作 |
| --- | --- |
| 1 | 到位后射击 |
| 2 | 进度 0.8 放下花铲。结束后短冲刺，随后射击 |
| 3 | 进度 0.2 收起花铲。结束后长冲刺，横移输出为零 |
| 4 | 到位后射击 |
| 5 | 结束后长冲刺，全程带约 0.2 的车身右移分量 |
| 6 | 到位后射击 |
| 7 | 进度 0.2 放下花铲。结束后短冲刺，随后接第 8 段 |
| 8 | 进度 0.2 收起花铲。结束后射击 |
| 9 | 停靠 |

短冲刺以 0.2 功率前进 0.8 s，原地等待 0.2 s，以 0.15 功率后退 0.3 s，再以 0.2 功率前进 0.7 s。短冲刺结束 1 s 后关闭吸取请求。长冲刺以 0.4 功率前进 1.5 s，以 0.3 功率后退 0.3 s，再以 0.4 功率前进 0.5 s。收集期间 Intake 开启，通道 m-5 以 0.6 怠速运行。

## 旧版路线（历史记录）

以下四个入口的程序仍在项目中，原路线文件已移除。

| Driver Station 名称 | 源文件 | 段数 | APK 路径 |
| --- | --- | ---: | --- |
| BIOBUZZ Pedro 吸两组设三组2T | [吸两组设三组2T-3.json](吸两组设三组2T-3.json) | 9 | `pedro/two-group-route.json` |
| BIOBUZZ Pedro 等待后打预制Park | [等待后打预制park.json](等待后打预制park.json) | 2 | `pedro/wait-shoot-park-route.json` |
| BIOBUZZ Pedro 直接停近 (PARK-SHORT) | [PARK-SHORT.pp.json](PARK-SHORT.pp.json) | 1 | `pedro/direct-park-near-route.json`（跑完自动停程序） |
| BIOBUZZ Pedro 直接停远 (PARK-LONG) | [PARK-LONG.pp.json](PARK-LONG.pp.json) | 1 | `pedro/direct-park-far-route.json`（跑完自动停程序） |
| 手动 Y 键自动识别校准点 | [resetPOINT.pp.json](resetPOINT.pp.json) | 5 点 | `pedro/reset-points.json`（自动放大至 `144×144 in` 并吸附 CAD 贴墙坐标） |

[吸两组设三组2T-2.json](吸两组设三组2T-2.json) 和 [吸两组设三组2T.json](吸两组设三组2T.json) 是各 7 段的存档，当前未打包。旧 `-2.pp.json` 已移除。

## 修改与构建

`TeamCode/build.gradle` 的 `copyPedroRoute` 将两条比赛路线、现存的旧版路线及 `测点/shot_model.json` 一起自动打包进 APK。替换源文件后重新构建、安装 APK 即可同步生效。全车坐标统一为 **`144 × 144 in`**（操作手视角：红箭头 **前 = `+X`**，蓝箭头 **右 = `144 - Y`**，`0°` 朝前、`180°` 朝后）。导入 PP JSON 时会自动从 `shapes` 检测源场地尺寸（如 `141.5 in`）并等比放大至 `144.0 in`（`×1.0177`；若无 `shapes` 则使用 `RobotConfig.PP_SOURCE_FIELD_INCHES`），且若文件已是 `144 in` 则自动按 `×1.0` 原样导入。

支持直线、Bezier、`constant` / `linear` / `tangential` / `piecewise`（分段）航向和段前后等待，按 `sequence` 顺序执行。主路线的段数和顺序与机构动作绑定，修改时同步调整 [BioBuzzPedroAuto.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/opmode/BioBuzzPedroAuto.java)。

## 模式行为

主路线第 1、4、8 段后射击。第 2 段吸取，段末默认以 0.60 输出前推 0.80 秒，再由实测位姿衔接。第 5 段后放下 FR/FL 并至少等 0.45 秒。第 6 段吸取及往复前推，第 7 段后收 FR/FL，第 8 段前停吸、射击后停射，第 9 段停靠。参数使用 Dashboard 的 `AUTO_*` 与 `PEDRO_*` 字段。

等待后 Park 当前第 1 段等待合计 10 秒，到位后先静候 8 秒，最后 2 秒请求射击，再执行 Park。实际供弹受达速条件与供弹截止时间控制。

直接停近 / 停远各执行一条路径，不启用自动射击，START 时 FR/FL 保留 INIT 位置。两套新入口分别为 [BioBuzzDirectParkNearAuto.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/opmode/BioBuzzDirectParkNearAuto.java) 和 [BioBuzzDirectParkFarAuto.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/opmode/BioBuzzDirectParkFarAuto.java)。

各模式共用 Pinpoint 定位、超时处理和状态接续。摆位与操作见 [项目 README](../README.md) 和 [上车指南](../BIOBUZZ-上车指南.md)。
