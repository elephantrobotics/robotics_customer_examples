# myCobot Pro 450 — 2x2 魔方自动复原

## 一、项目概述

本项目使用 **myCobot Pro 450 六轴机械臂 + myGripper F100 力控夹爪** 自动完成二阶魔方的扫描、求解与复原。

**核心流程：**
1. 扫描（Web UI + 摄像头识别 / 手动标记 6 面颜色，推荐使用手动标记6面颜色）
2. 求解（双向 BFS 搜索）
3. 规划（PDDL + Fast Downward 生成机械动作序列）
4. 执行（按序调用 `scripts/` 下的 Python 脚本，由机械臂实际抓放翻转）

---

## 二、目录结构

```
450-2x2-rubiks-cube-solver/
├── scripts/                # 机械动作脚本（取/放/翻/转 + 底层 API）
│   ├── mycobot_helper.py       # TCP 连接、夹爪控制、关节运动、重连
│   ├── mycobot_config.py       # IP / 速度 / 夹爪参数 / 全部 POSE
│   ├── pick_x.py / pick_y.py   # 分别沿 X / Y 轴取件
│   ├── place.py / go_home.py   # 放件 / 回家
│   ├── tilt_x.py / tilt_y.py   # 绕 X / Y 轴翻转
│   ├── turn_clockwise.py       # 顶层顺时针 90°
│   ├── turn_counterclockwise.py# 顶层逆时针 90°
│   ├── turn_180.py             # 顶层旋转 180°（2×90° 分段）
│   └── turn_j6_util.py         # wrist（j6）旋转底层实现
├── robot/                  # 求解 + 规划 + 执行脚本生成
│   ├── solver.py               # 双向 BFS 求解器
│   ├── generate_taskfile.py    # PDDL problem 生成 + Fast Downward 调用
│   ├── orchestrator.py         # 根据规划结果生成 execute_plan.py
│   └── execute_plan.py         # 由 orchestrator 生成，按序执行各动作
├── scan/                   # 扫描 UI + 后端
│   ├── index.html              # 扫描页面（6 面颜色标记）
│   ├── 2x2scaner.py            # 扫描后端（接收颜色 → 调 solver → 调 generate_taskfile）
│   ├── cube-interp.js          # 颜色到字符的映射
│   └── calibrate.html          # 摄像头色彩校准
└── README.md
```

---

## 三、快速开始

### 1. 硬件连接

| 项目 | 说明 |
|---|---|
| 机械臂 | myCobot Pro 450 |
| 夹爪 | myGripper F100（CAN id 14） |
| 连接方式 | **强烈建议使用有线网口**（WiFi 丢包会导致 TCP 服务崩溃、指令被固件静默丢弃） |
| 控制箱 IP | 在 `scripts/mycobot_config.py` 的 `ROBOT_IP` 中配置 |
| 端口 | TCP 4500（固定） |
| 魔方 | 2×2 二阶魔方（标准 6 色） |
| 夹具 | 自研，固定在机械臂工作空间前方 |

### 2. 依赖安装

```bash
pip install pymycobot==4.0.7b7+p1
```

PDDL 求解器需要单独安装 **Fast Downward**（或把可执行文件路径写入 `robot/generate_taskfile.py`）。

### 3. 验证连接

```bash
python scripts/mycobot_helper.py --test
```

输出应包含 `Conectado OK. Angulos actuales: [...]` 和夹爪角度/力矩读取。如果报 `No pude leer angulos`，检查 IP 和网线。

### 4. 验证机械臂动作

建议单独试一个取放动作：

```bash
python scripts/pick_x.py    # 机械臂抬臂 → 下降夹取 → 合拢
python scripts/tilt_x.py    # 翻转（需要上面已夹住魔方）
python scripts/place.py     # 松开 → 回家
```

### 5. 启动扫描服务

```bash
python scan/2x2scaner.py
```

默认监听 `http://localhost:8000`，浏览器打开即可扫描。

### 6. 完整复原流程

1. 启动扫描服务；
2. 按顺序标记魔方 6 面（**顺序必须是 U → F → R → B → L → D**，见下方"扫描顺序"）；
3. 点击 **Solve**；
4. 后端返回解法，orchestrator 生成 `robot/execute_plan.py`；
5. 后端调用 execute_plan，机械臂自动执行。

---

## 四、扫描顺序

前端按以下顺序标记，每面 4 个格子，点击选择颜色：

| 序号 | 面名 | 含义 |
|---|---|---|
| 1 | **U** | 顶面（White 白） |
| 2 | **F** | 前面（Green 绿） |
| 3 | **R** | 右面（Red 红） |
| 4 | **B** | 后面（Blue 蓝） |
| 5 | **L** | 左面（Orange 橙） |
| 6 | **D** | 底面（Yellow 黄） |

**严格要求：U=白、D=黄、F=绿、B=蓝、L=橙、R=红。** 求解器的 `SOLVED_STATE` 里硬编码了这个对应，只有你扫描时面→颜色关系与之一致，解出来的序列才能让实物魔方真正还原。

每面内部 4 格颜色自由标记（按实际混乱状态），但**每种颜色总共只能出现 4 次**。

---

## 五、配置文件（scripts/mycobot_config.py）

### 1.IP 与速度

```python
ROBOT_IP     = "192.168.0.232"   # 改成你机械臂的实际 IP
ROBOT_PORT   = 4500
MOVE_SPEED    = 50    # 关节运动
TILT_SPEED    = 25    # 翻转（稍慢）
TURN_SPEED    = 25    # wrist 旋转
GRIPPER_SPEED = 50    # 夹爪
USE_POWER_ON  = True  # 是否每次 TCP 重连后 power_on
```

### 2.POSE —— 必须真机示教

所有角度为 `[j1, j2, j3, j4, j5, j6]`（单位：度）。**如果你换了夹具位置或机械臂安装位置，全部 POSE 都要重新示教！**

| POSE | 用途 | 示教要点 |
|---|---|---|
| `HOME_POSE` | 安全休息位，运动起点 | 夹爪张开，远离夹具 |
| `PICK_X_POSE` | 夹爪沿 X 轴垂直对准夹具中的魔方 | 下降高度必须让夹指刚好卡住魔方两条竖缝；合拢后夹爪停在 ~45°（不是 30°）才算对准 |
| `PICK_Y_POSE` | 夹爪沿 Y 轴对准（j6 比 pick_x 多转 90°） | 同上 |
| `TILT_X_POSE` | 绕 X 轴翻转姿态 | 到达后夹爪松开，顶层靠重力落回夹具归位 |
| `TILT_Y_POSE_DEFAULT` | 绕 Y 轴翻转（上一步非转向时） | j6 = -143° |
| `TILT_Y_POSE_AFTER_CW` | 上一步是 turn_clockwise 时的 tilt_y | j6 = 36.1°（沿用上一转的 wrist 朝向） |
| `TILT_Y_POSE_AFTER_CCW` | 上一步是 turn_counterclockwise 时的 tilt_y | j6 = -143° |

### 3.POSE位置示例

#### 3.1`HOME_POSE`

![](.\image\1.png)

#### 3.2`PICK_X_POSE`

![](.\image\2.png)

#### 3.3`PICK_Y_POSE`

![](.\image\3.png)

#### 3.4`TILT_X_POSE`

![](.\image\4.png)

#### 3.5TILT_Y_POSE_DEFAULT`和`TILT_Y_POSE_AFTER_CCW`

![](.\image\5.png)

#### 3.6TILT_Y_POSE_AFTER_CW`

![](.\image\6.png)

### 4.夹爪参数

```python
GRIPPER_ID           = 14
GRIPPER_OPEN_ANGLE   = 90     # 进入抓取位前先全张开
GRIPPER_HOLD_ANGLE   = 30     # 夹持指令目标（实际会被方块顶到 ~45°）
GRIPPER_RELEASE_ANGLE = 60    # 放置时松开
GRIPPER_TORQUE       = 50     # 力矩 0~100，越大夹得越紧
```

---

## 六、重要注意事项

### 1. 优先使用有线网口

Pro 450 的 TCP 服务在 WiFi 丢包下会被打崩（服务进程退出、4500 端口没人监听），只有断电重启才能恢复。有线基本消除这个问题。

### 2. 单独执行脚本 vs 完整计划

所有 `scripts/` 下的脚本都支持独立运行。在排错时，可以：

```bash
# 先让机械臂移动到 HOME，夹爪张开
python scripts\go_home.py

# 再单独调一个 tilt，调试 TILT_X_POSE 姿态
python scripts\tilt_x.py

# 查看夹爪当前角度和力矩
python scripts\mycobot_helper.py --test
```

### 3. 计划失败后如何恢复

`execute_plan.py` 按序执行，任何一步抛 `RuntimeError` 都会中断并退出。恢复方式取决于中断位置：

| 中断位置 | 恢复方式 |
|---|---|
| **抓取前**（机械臂已 HOME 或 SAFE_POSE） | 直接整份重跑 `execute_plan.py`（计划开头会先 place 再 pick，等于从头来） |
| **已夹住魔方** | 手动把夹爪松开（或断电再上电让力矩归零）→ 重跑整份 |
| **执行到中途** | **不要整份重跑**，从下一步开始手动 `python scripts\xxx.py`；但这要求你知道自己当前处于计划第几步、魔方现在处于什么状态，出错成本高，通常建议把魔方重新打乱重扫 |

---

## 七、常见问题排查

### Q: solve 返回空（求解器返回 None）

- 检查每种颜色是否恰好出现 4 次
- 检查 U/F/R/B/L/D 的面→颜色对应是否正确（U=白、F=绿、R=红、B=蓝、L=橙、D=黄）
- 二阶魔方有 3,674,160 种合法状态，非法输入会返回 None

### Q: 机械臂执行中 `RuntimeError: move_to[...]`

关节指令被固件丢弃，3 次重发均失败。可能原因：
- WiFi 丢包 → 换有线
- 机械臂撞限位 → 检查 POSE 角度是否在 ±165°（j6）范围内
- 控制箱 TCP 服务崩溃 → 断电重启控制箱

### Q: 扫描后 Solve 按钮无反应 / 报 404

检查 `scan/2x2scaner.py` 是否还在运行：
```bash
netstat -ano | findstr :5000
```

### Q: TCP 服务崩溃，4500 端口拒绝连接

控制箱的 TCP 服务进程已经退出（常见于 WiFi 丢包后），只有断电重启控制箱才能恢复。这也是推荐有线连接的根本原因。

---

## 八、文件生成规则

| 文件 | 生成方 | 是否应手动编辑 |
|---|---|---|
| `robot/execute_plan.py` | `orchestrator.py` | **否** — 每次 solve 都会覆盖 |
| `scripts/.last_turn` | turn_* 脚本写入 | 清理时手动删 |
| `scripts/mycobot_config.py` | 手工维护 | **是** — IP、POSE、速度参数 |

---

## 九、安全提示

1. **首次试跑时手放在急停开关旁**。虽然所有 POSE 都是手工示教的，但 PDDL 规划器的动作展开方式可能有你没预料到的组合。
2. **不要让机械臂夹着魔方长时间悬空**。翻转过程中夹具会对魔方施加压力，长时间停在 TILT 姿态可能让魔方变形或脱落。
3. **断电前先托住魔方或松开夹爪**。`Power ON` 会把夹爪力矩归零，夹着的魔方会掉下来。
4. **机械臂周围不要放杂物**，特别是翻转和旋转动作的扫掠范围。
