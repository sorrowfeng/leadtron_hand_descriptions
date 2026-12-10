# DH2116 Joint README

## 概述

适用范围：

- 目录 `DH2116_URDF_Files`
- 左手 `DH2116_L_Description`
- 右手 `DH2116_R_Description`

模型概况：

- 共 **27 个 link、26 个 joint**，每根手指 5 个可动关节（每只手 25 个可动关节）、5 个锁死关节。
- 与 DH116 / DH116S / DH116V2.0 的三关节结构不同，DH2116 每根手指是 **5 段串联**：
  侧摆、MCP、PIP、DIP、以及末端一个量程为 0 的锁定关节。
- 5 个从动关节全部是 **1:1 联动**（DIP 跟随 PIP），不是 DH116 那种二次曲线联动。
- 左右手的 link/joint 命名、行程、联动关系完全一致，只有**关节轴方向**不同（见[左右手差异](#左右手差异)）。

约定：

- URDF 文件内角度一律为**弧度**，本文档表格按**度**书写。
- 关节名 `fingerXY`：`X` = 第几根手指（1 拇指、2 食指、3 中指、4 无名指、5 小拇指），`Y` = 该手指第几个关节。

## 关节命名与分类

### 拇指（finger1x）

| 关节 | 类型 | 描述 | 范围（度） |
|---|---|---|---|
| `finger11` | 主动 | 拇指根部（CM） | 0 … 110.0 |
| `finger12` | 主动 | 拇指 MCP | 0 … 71.6 |
| `finger13` | 主动 | 拇指侧向摆动 | −20.0 … 20.0 |
| `finger14` | 主动 | 拇指 IP | 0 … 76.5 |
| `finger15` | 从动 | 拇指指尖，1:1 跟随 `finger14` | 0 … 66.6 |
| `finger16` | 锁定 | 量程 0，占位 | 0 |

### 四指（finger2x … finger5x，以食指为例）

| 关节 | 类型 | 描述 | 范围（度） |
|---|---|---|---|
| `finger21` | 主动 | MCP 侧摆（外展/内收） | −20.0 … 20.0 |
| `finger22` | 主动 | MCP 屈伸 | 0 … 89.2 |
| `finger23` | 主动 | PIP 屈伸 | 0 … 80.6 |
| `finger24` | 从动 | DIP 屈伸，1:1 跟随 `finger23` | 0 … 67.0 |
| `finger25` | 锁定 | 量程 0，占位 | 0 |

中指、无名指、小拇指的命名规则相同，仅关节量程略有差异，见下一节。

### 固定 link

- `base_link` 为掌部基座，其余 26 个 link 均挂在各手指关节之下。
- `finger16` / `finger25` / `finger35` / `finger45` / `finger55` 虽为 revolute，但量程为 `[0, 0]`，
  实际相当于固定关节，用于保留指尖坐标系。

## 主从关系

模型里只有 5 个 `<mimic>`，全部是**线性 1:1**：

| 从动关节 | 主动关节 | multiplier | offset |
|---|---|---|---:|
| `finger15` | `finger14` | 1.0 | 0 |
| `finger24` | `finger23` | 1.0 | 0 |
| `finger34` | `finger33` | 1.0 | 0 |
| `finger44` | `finger43` | 1.0 | 0 |
| `finger54` | `finger53` | 1.0 | 0 |

即：远端指节与相邻指节等角度联动（`q_follower = q_driver`）。

> DH116 系列用的是二次曲线联动（`y = c2x² + c1x + c0`），DH2116 是纯 1:1，两者不可混用同一套控制参数。

## 各关节行程

`finger11` … `finger55`，左右手基本一致（仅 `finger14` / `finger15` 有 0.01° 级差异）：

| 关节 | 范围（度） | 关节 | 范围（度） | 关节 | 范围（度） |
|---|---|---|---|---|---|
| `finger11` | 0 … 110.0 | `finger21` | −20.0 … 20.0 | `finger31` | −20.0 … 20.0 |
| `finger12` | 0 … 71.6 | `finger22` | 0 … 89.2 | `finger32` | 0 … 89.2 |
| `finger13` | −20.0 … 20.0 | `finger23` | 0 … 80.6 | `finger33` | 0 … 79.7 |
| `finger14` | 0 … 76.5 | `finger24` | 0 … 67.0 | `finger34` | 0 … 67.6 |
| `finger15` | 0 … 66.6 | `finger25` | 0 | `finger35` | 0 |
| `finger16` | 0 | | | | |

| 关节 | 范围（度） | 关节 | 范围（度） |
|---|---|---|---|
| `finger41` | −20.0 … 20.0 | `finger51` | −20.0 … 20.0 |
| `finger42` | 0 … 89.2 | `finger52` | 0 … 89.2 |
| `finger43` | 0 … 80.6 | `finger53` | 0 … 82.9 |
| `finger44` | 0 … 67.0 | `finger54` | 0 … 67.9 |
| `finger45` | 0 | `finger55` | 0 |

## 左右手差异

| 项目 | 左手 `DH2116_L_Description` | 右手 `DH2116_R_Description` |
|---|---|---|
| link / joint 命名 | 完全相同 | 完全相同 |
| 关节量程 | `finger14` 0…1.3355、`finger15` 0…1.1631 | `finger14` 0…1.3350、`finger15` 0…1.1630 |
| 关节轴方向 | `finger11/12/14/15` 与四指全部为 `+Z`；`finger13`、`*16` 为 `−Z` | 除各指 `X1` 为 `+Z` 外，其余均为 `−Z` |
| mimic | 相同 | 相同 |

两侧的轴方向按镜像约定取 ±Z，因此**同一组关节角在左右手上运动方向一致**。

## 文件结构

```
DH2116/
├── README.md                     ← 本文件
├── DH2116_URDF_Files/
│   ├── DH2116_L_Description/
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── config/joint_names_DH2116_L_Description.yaml
│   │   ├── launch/{display,gazebo}.launch
│   │   ├── meshes/               ← 27 个 STL
│   │   └── urdf/DH2116_L_Description.urdf
│   └── DH2116_R_Description/     ← 结构同左手
└── release/                      ← 打包产物（不进版本库）
```

## 在 RViz 中查看

```bash
cd DH2116/DH2116_URDF_Files
catkin_make            # 或直接 source 到已有工作空间后编译该包
roslaunch DH2116_L_Description display.launch model:=DH2116_L_Description
```

`display.launch` 会启动 `joint_state_publisher_gui`、`robot_state_publisher` 和 `rviz`，
在 GUI 里拖动滑块即可驱动 21 个可动关节。

> 注意：包内**没有** `mjcf/` 和仿真脚本（DH116 系列才有），也没有 `docs/` 测量数据；
> 目前只提供 URDF 层级的模型。

## 已知问题

1. `launch/display.launch` 引用 `$(find ...)/urdf.rviz`，但包内没有该文件，RViz 会以默认配置启动。
2. `CMakeLists.txt` 只安装 `config` / `launch` / `meshes` / `urdf`，未包含 `docs` 之类的附加目录（目前也没有）。
3. 5 个 `*16` / `*25` / `*35` / `*45` / `*55` 关节量程为 0，部分求解器会提示"零量程关节"，属预期行为。
