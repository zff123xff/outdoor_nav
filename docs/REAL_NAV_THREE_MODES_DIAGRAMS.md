# 真机三种工作模式：启动组件与数据流（历史图）

当前模式与数据流见 [真机三种工作模式与 SLAM 能力](REAL_NAV_MODES_CURRENT.md)。本文图示保留早期按室内外拆分激光模式的历史方案。

日期：2026-11-17。本文用于架构审阅，配套方案见 [真机三模式与新增基元实施方案](REAL_NAV_THREE_MODES_PLAN.md)。

本轮暂不考虑 P0 部署整改。以下为拟实现架构。任务协调器、定位就绪检查和导航速度门控已在 `src/external_pkg/nav_coordination/` 实现为独立包；定点模式的 controller_server 已接入门控；完整室内/路网模式的定位、基元和控制器接线尚未完成。其他标记“新增 / 移植”的组件按图中说明推进。三种模式启动后都先等待任务，模式切换通过取消任务、确认停止、退出并重启完成。

图中实线表示启动关系、主要数据流或执行请求；虚线表示状态、结果、约束或后续扩展，具体含义以边标签为准。数据流图为便于阅读省略了话题的机器人命名空间，部署时统一使用如 `/robot_1/...`；TF frame 使用如 `robot_1/odom`。底层 Unitree 固定话题另行保留。

## 1. 启动组件总览

`launch_real.sh` 根据 `nav_mode` 选择一组定位、规划和任务组件。底层控制链共用，每次只启动一个控制器、一份雷达驱动。

```mermaid
flowchart TB
    A["launch_real.sh"] --> B["real.launch.py<br/>解析 nav_mode"]
    B --> C["公共组件<br/>Go2-W 驱动 · MID360 驱动<br/>controller_server + local_costmap<br/>twist_mux · remote_override<br/>生命周期 · 可视化"]
    B --> D{"选择工作模式"}

    D -->|"point_goal"| P["定点导航组件<br/>MAVROS + odom relay<br/>input_bridge + GPS 原点设置<br/>straight_planner<br/>现有任务执行器"]

    D -->|"indoor_explore"| I["室内自主探索组件<br/>移植：LIO 建图定位<br/>新增：点云转换<br/>新增：自主探索执行器<br/>改造：co-search + 地图扩展"]

    D -->|"road_network"| R["室外路网导航组件<br/>移植：LIO 地图定位<br/>新增：点云转换<br/>移植：net_planner + net_navigator<br/>新增：路网基元执行器"]

    C --> G["新增公共协调<br/>任务互斥 · 就绪检查 · 导航速度门控"]
    P --> G
    I --> G
    R --> G
```

拟实现的启动选择：

```bash
bash launch_real.sh nav_mode:=point_goal robot_namespace:=robot_1
bash launch_real.sh nav_mode:=indoor_explore robot_namespace:=robot_1
bash launch_real.sh nav_mode:=road_network robot_namespace:=robot_1 map_directory:=/home/nhy/maps/site_a
```

以上是模式选择示意，新参数尚未实现；地图输出目录、探索配置等完整参数契约见详细方案。启动后等待任务，不自动开始探索或前往目标。当前 Go2-W 驱动启动时会发送 BalanceStand，因此“等待导航任务”不等于驱动没有硬件动作。

## 2. 定点导航：MAVROS 定位与现有任务链

主流程为“目标点 → 导航路径 → 跟踪执行”。本图展示点目标，现有巡逻、多点、矩形区域搜索等基元继续保留。

```mermaid
flowchart TB
    subgraph LOC["定位数据"]
        PX["PX4：定位与姿态估计"] --> MV["MAVROS"]
        MV -->|"mavros/odom"| REL["odom relay"]
        MV -->|"mavros/odom"| IB["input_bridge"]
        REL --> OD["odom<br/>位置与速度"]
        IB --> TF["TF：odom → base_link"]
        OR["配置参考原点<br/>auto_set_gp_origin 与 PX4 校验"] -.->|"经 MAVROS 设置与回读"| PX
    end

    subgraph TASK["任务与规划"]
        IN["ROS / MQTT 定点任务"] --> DIS["任务准入与 dispatcher"]
        DIS --> PE["点目标执行器<br/>GPS → 地图坐标"]
        OR -.->|"一致的参考原点"| PE
        PE -->|"NavigateToPose"| SP["straight_planner"]
        SP -->|"FollowPath"| CT["controller_server"]
    end

    L["MID360 驱动"] -->|"PointCloud2"| CM["local_costmap<br/>实时障碍"]
    OD --> CT
    TF --> SP
    TF --> CM
    TF --> CT
    CM --> CT
    CT --> OUT["公共速度控制链"]
    CT -.->|"FollowPath 结果"| SP
    SP -.->|"NavigateToPose 结果"| PE
```

GPS 目标转换与 PX4 定位必须使用一致的原点；话题有数据不代表坐标正确。`map → odom` 的静态关系和 `base_link → livox_frame` 安装外参由公共 TF 配置提供，图中省略。

## 3. 室内自主探索：从当前位置探索未知空间

使用 MID360 点云和雷达自身 IMU 建立局部定位。新增探索基元直接使用局部地图坐标，不要求建筑中心、尺寸或 GPS。

```mermaid
flowchart TB
    subgraph SENSOR["感知与定位"]
        L["单份 MID360 驱动"] -->|"CustomMsg 点云"| LIO["移植：LIO 建图定位"]
        L -->|"雷达 IMU"| LIO
        L -->|"CustomMsg 点云"| CON["新增：点云转换与过滤"]
        CON -->|"PointCloud2"| PC["导航点云"]
        LIO --> POSE["局部 odom + TF<br/>启动位置建立局部原点"]
    end

    subgraph EXPLORE["新增室内探索基元"]
        CMD["开始探索任务<br/>无需中心、长宽、GPS"] --> EX["ExploreIndoor 执行器<br/>任务状态与资源限制"]
        EX --> ENG["改造：co-search<br/>寻找可达前沿 → 规划路径"]
        ENG -->|"接近地图边界"| GROW["新增：暂停与地图扩容<br/>保留已知地图，重建索引"]
        GROW -->|"完成后继续探索"| ENG
        ENG -->|"探索路径"| EX
        EX -->|"FollowPath"| CT["controller_server"]
        ENG -->|"持续无可达前沿"| END["结束判定<br/>停止并保存地图"]
        EX -->|"取消或达到资源上限"| END
    end

    PC --> ENG
    PC --> CM["local_costmap"]
    POSE --> ENG
    POSE --> CM
    POSE --> CT
    CM --> CT
    CT --> OUT["公共速度控制链"]
    CT -.->|"路径执行结果"| EX
    LIO --> SAVE["地图保存"]
    END --> SAVE
```

两份地图的职责不同：

- LIO 地图负责定位和保存环境。
- co-search 地图负责占用状态、前沿与探索决策。

两者必须保持一致的坐标关系。地图扩展是新增改造，当前 co-search 按固定尺寸分配地图，不能直接无限扩展。扩容需要停止当前路径执行、迁移地图数据、重建索引与前沿，再恢复规划。

结束分为“确认无剩余可达前沿”“达到资源上限”“故障”“用户取消”；只有第一种表示本次可达空间探索完成。地图保存失败也需要明确反馈，不能伪报成功。首版结束后原地停止，不自动返回起点。

## 4. 室外路网导航：已知地图上的拓扑路线跟踪

首版使用 LIO 在已知地图上定位。路网规划器决定走哪些道路，现有控制器负责路径跟踪与局部绕障。

```mermaid
flowchart TB
    subgraph LOC["已知地图定位"]
        MAP["地图包<br/>定位地图 + net.yaml + 元数据"]
        L["单份 MID360 驱动"] -->|"点云 + 雷达 IMU"| LIO["移植：LIO 地图定位"]
        MAP -->|"定位地图"| LIO
        LIO --> POSE["地图内位置<br/>odom + TF"]
        L --> CON["新增：点云转换与过滤"]
        CON -->|"PointCloud2"| CM["local_costmap"]
    end

    subgraph NAV["新增路网导航基元"]
        CMD["任务目标<br/>地图坐标 / 路网节点 ID"] --> EX["NavigateRoadNetwork 执行器<br/>地图版本、目标校验"]
        EX -->|"NavigateToPose"| NN["移植：net_navigator<br/>规划调度与滚动路径切片"]
        NN -->|"ComputePathToPose"| NP["移植并修复：net_planner<br/>路网吸附 + 拓扑 A*"]
        NP -->|"完整路网路径"| NN
        NN -->|"FollowPath 路径切片"| CT["现有 controller_server<br/>路径跟踪 + 局部绕障"]
    end

    MAP -->|"net.yaml"| NP
    POSE --> NP
    POSE --> NN
    POSE --> CM
    POSE --> CT
    CM --> CT
    CT --> OUT["公共速度控制链"]
    CT -.->|"跟踪结果"| NN
    NN -.->|"到达 / 失败 / 取消"| EX

    GPS["后续：GPS 目标"] -.-> GEO["地理配准转换<br/>经纬度 → 地图坐标"]
    GEO -.-> EX
```

路网模式中 net_navigator 替代 straight_planner，两者不能同时提供 `navigate_to_pose`。GPS 是可选目标表达方式，本地地图坐标导航不要求实时 GPS。

源项目的 Scout 驱动不迁移；不直接覆盖当前控制器和 costmap。源路网的同边吸附、A* 队列更新、空路径访问及取消结果处理需要先修复。到达必须根据实际位置和最终执行结果判断，不能把吸附点或路径切片完成静默当成原始目标到达。

室内探索地图不会自动生成室外路网；拓扑节点、边、地图配准和版本仍需单独准备。

## 5. 公共运动控制、故障约束与反馈

所有任务入口共用协调器，避免 MQTT、直接 Action 和编辑器目标同时争用控制器。

```mermaid
flowchart TB
    CMD["ROS Action / 任务话题 / MQTT"] --> OWNER["任务协调器<br/>模式检查 · 单任务所有权"]
    OWNER --> EX["当前模式的基元执行器"]
    EX --> NAV["当前模式规划链"]
    NAV --> CT["唯一 controller_server"]

    CT -->|"cmd_vel_nav_raw"| GATE["新增：导航速度门控"]
    HEALTH["定位 / TF / 点云健康状态"] -.->|"允许或阻断导航"| GATE
    HEALTH -.->|"故障时取消任务"| OWNER
    GATE -->|"cmd_vel_nav"| MUX["twist_mux"]

    REM["remote_override<br/>遥控输入"] -->|"cmd_vel_remote，较高优先级"| MUX
    MUX -->|"cmd_vel"| DOG["go2w_driver<br/>限速与命令超时停止"]
    DOG -->|"/api/sport/request"| ROBOT["Go2-W"]

    CT -.->|"执行状态逐层返回"| NAV
    NAV -.->|"规划与执行结果"| EX
    EX -.->|"反馈 / 最终结果"| OWNER
    OWNER -.->|"状态回传"| CMD
```

导航速度门控只约束导航输出，遥控保持更高优先级。遥控接管时协调器暂停或取消导航，释放遥控后默认不自动恢复旧任务。任务取消进入 STOPPING，确认下层停止后再释放控制权。

## 6. 定位与 TF 所有权对照

| 项目 | 定点导航 | 室内自主探索 | 室外路网导航 |
|---|---|---|---|
| 主要定位来源 | MAVROS / PX4 | LIO 新建图 | LIO 已知地图定位 |
| 需要真实 GPS | 取决于 PX4 定位来源和任务坐标 | 不需要 | 本地地图目标不需要 |
| `odom` 发布者 | MAVROS relay | LIO 适配层 | LIO 适配层 |
| `odom → base_link` | input_bridge | LIO | LIO |
| `map → odom` 首版 | 静态关系，原点一致 | 单位静态变换 | 单位静态变换，定位世界与地图一致 |
| `base_link → livox_frame` | 公共安装外参 | 公共安装外参 | 公共安装外参 |
| `navigate_to_pose` 服务端 | straight_planner | 首版不开放 | net_navigator |
| `follow_path` 服务端 | controller_server | controller_server | controller_server |

每条 TF 边只有一个发布者。LIO 模式不同时启用 MAVROS odom relay 和 input_bridge 的 odom TF 发布职责。

首版 LIO 结构不承诺重定位或回环跳变时 odom 连续；位姿重置必须停止任务并使旧路径/探索地图失效。若要在回环时连续导航，需要另行实现连续 odom 与独立 map→odom 修正。

## 7. 本轮待审阅的核心选择

1. 室内使用 LIO 从零建图，室外使用 LIO 加载地图定位。
2. 三种模式复用当前 controller_server、局部避障和 Go2-W 速度链。
3. 室内新增纯局部坐标探索基元，解除 GPS 原点和矩形范围依赖。
4. 室外新增路网基元，用 net_navigator 替换直线规划器；先做地图坐标与节点目标，再接 GPS。
5. 启动选择模式，下发任务才开始导航；模式切换首版采用重启。
6. P0 暂不纳入当前实现讨论，运行代码尚未修改。
