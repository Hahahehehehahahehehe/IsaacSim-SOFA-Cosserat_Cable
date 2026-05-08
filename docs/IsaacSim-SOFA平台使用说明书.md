# Isaac Sim × SOFA 软体仿真平台使用说明书

本文面向需要**复现本仓库工作**并在此基础上开展**软体夹取、软夹爪（如 fin-ray）**等仿真的同事。**公开仓库**：[IsaacSim-SOFA](https://github.com/Hahahehehehahahehehe/IsaacSim-SOFA)。**最短复现步骤**见 [`docs/QUICKSTART_复现指南.md`](QUICKSTART_复现指南.md)；更长的能力年表与命令细节见根目录 `README.md`；扩展与环境变量全集见 `extensions/omni.sofa.bridge/docs/README.md`。

---

## 我们已完成的工作（概要）

根目录 `README.md` 中「已完成工作」按条目编号写有 **69** 条已验证能力（含具体数值与测试结论）。此处按主题**压缩总结**，便于同事先建立全景；**逐条出处、断言数据与历史命令仍以 README 为准**。

1. **环境与基座**  
   确定 **Isaac Sim 5.1 + Python 3.11** 组合，配套 **`.venv-isaacsim`**、Windows 长路径与 **PyTorch（CUDA）** 冒烟；完成 **SOFA minimal** 的本机构建与 batch 场景验证；提供 **minimal_sofa_host** 作为不依赖 Kit 的 SOFA 加载与读点验证。

2. **桥接架构**  
   因 Kit 进程内加载 SOFA DLL 在 Windows 上会遇到 `WinError 1114` 等问题，采用 **进程外** 方案：**`sofa_bridge_backend.dll`（C ABI）**、`tools/sofa_bridge_server.py`（JSON 行协议，可选 **mmap** 批量位姿）、以及 **`omni.sofa.bridge`** 扩展在 **PhysX 步进** 下驱动 SOFA 并与 USD 同步。

3. **网格、拓扑与性能**  
   从 SOFA 读取 **Vec3 机械点**与 **外表面三角形**（含多四面体场景下去除内部共面）；扩展创建 **`/SOFA/BridgeMesh`** 并随仿真更新 **points / faces**；实现 **批量 positions API**、**mmap 传输**、numpy → **`Vt.Vec3fArray`** 的 USD 写入优化；支持 **gravity / dt / SUBSTEPS** 与 PhysX 时间对齐；配有 **grid 与 imported 资产** 的 server/extension **benchmark** 及 **100 帧级**稳定性用例。

4. **软体控制与机器人协同**  
   实现 **kinematic pin**（单点、多点、**driver prim** 平移/完整 **localToWorld** 局部偏移）、**球形区域自动选点**并转为 driver link **局部 offset**；**`PIN_ACTIVE_START/END_STEP`** 实现附着时间窗（抓取 / 释放）；打通 **真实 UR10e USD**、**`wrist_3_link`**、**关节驱动**下的区域 **多点 attachment**；完成 **soft block / imported VTK soft block** 与机械臂的闭环验证。

5. **软夹爪（fin-ray）向验证**  
   提供 **`verify_sofa_flexible_finger.scn`**（基座面固定 + 指尖区域选点），已接 **UR10e** 验证 **指尖驱动**、**非 attachment 点的 FEM 形变传播**，以及 **`SOFA_BRIDGE_EXPECTED_POINT_DISTANCE_FROM`** 等**不依赖写死终点坐标**的形变断言。

6. **外部资产与场景线**  
   覆盖 **VTK / Gmsh** 四面体导入、与内联 **tetra grid** 的对比 benchmark；**`generate_tetra_grid_scene.py`** 支持非等距尺寸、质量、材料参数及 **`--fixed-face`**。

7. **可观测性、导出与交付**  
   **`SOFA_BRIDGE_WRITE_METRICS`** 在 mesh 上写入 **`sofa:*` 自定义属性**（点数、bbox、**位移**、**pin 状态**、**接触**相关字段等），支持 **`METRICS_PROFILE` / `METRICS_INTERVAL`** 与 perf 拆分；**USDA 导出**、**points / 机器人 xform 的动画时间采样**、**/World/DemoCamera** 与灯光；**`run_final_demo_preset.py`**、**`check_delivery_artifacts.py`** 作为交付与自检入口。

8. **惩罚接触原型（实验性）**  
   **`verify_sofa_imported_soft_block_vtk_contact.scn`** 与 **`SOFA_BRIDGE_CONTACT_*`**：proxy 位姿写入 SOFA **真实 collision pipeline**；**接触度量**写回 USD；**多球链**近似臂体包络（与 **UR10e urdf** 链长/腕段取向对齐）；**`run_contact_demo_preset.py`** 导出含 **`/SOFA/ContactDebug`** 的回放场景。该路径与完整摩擦—约束抓取仍有差距，适合作为力/形变反馈与纯 FEM 推动的预研。

---

## 1. 平台是什么

本仓库搭建的是 **NVIDIA Isaac Sim（PhysX 时间步、机器人 USD、可视化）** 与 **SOFA（四面体 FEM 软体）** 之间的桥接层，不是把 SOFA 嵌进 Kit 进程，而是采用**进程外桥**以避免 Windows 上 SOFA 与 Kit 同进程加载的 DLL 冲突。

```mermaid
flowchart LR
  subgraph isaac [Isaac Sim / Kit]
    Ext[omni.sofa.bridge 扩展]
    USD["/SOFA/BridgeMesh 等 USD"]
    Robo[UR10e 等机器人 articulation]
  end
  subgraph bridge [进程外桥]
    Srv[sofa_bridge_server.py]
    BE[sofa_bridge_backend.dll]
  end
  subgraph sofa [SOFA minimal]
    Scn[".scn 场景 FEM"]
  end
  Ext <-- JSON / mmap --> Srv
  Srv --> BE
  BE --> Scn
  Ext --> USD
  Robo -.->|关节 / link 位姿| Ext
```

**你能依赖的能力概览**

| 能力 | 说明 |
|------|------|
| 软体网格进 Isaac | SOFA `MechanicalObject` 点、外表面三角形 → USD `UsdGeom.Mesh`（`/SOFA/BridgeMesh`） |
| 机器人驱动软体 | 通过 **kinematic pin / 区域 attachment** 把选定软体点约束到 Isaac 中某 **link** 的世界位姿（含关节驱动的 `wrist_3_link`） |
| 抓取时间窗 | `SOFA_BRIDGE_PIN_ACTIVE_START_STEP` / `END_STEP` 模拟“贴近—夹紧—释放” |
| 惩罚接触原型 | `verify_sofa_imported_soft_block_vtk_contact.scn` + `SOFA_BRIDGE_CONTACT_*`：多球 proxy 进入 SOFA collision pipeline（与完整摩擦/约束抓取仍有差距） |
| 观测与导出 | `sofa:*` 自定义属性（点数、bbox、位移、pin 状态、接触指标等）；可导出带时间采样的 `.usda` 供回放 |

---

## 2. 环境与仓库约定

- **操作系统**：Windows（本机已用 VS + MSVC、长路径已开）。
- **Isaac Sim**：5.1 系列；**Python 必须为 3.11**，与 Isaac 安装一致。
- **虚拟环境**：项目使用仓库内 **`.venv-isaacsim`**（勿用系统 Python 3.12 直接跑验证脚本）。
- **根路径**：克隆后所在目录即为仓库根；推荐设置 **`PROJECT_ISSAC_ROOT`** 为该绝对路径。未设置时，`tools/` 下脚本默认以「含 `tools/sofa_bridge_server.py` 的目录」为根；扩展会从磁盘布局推断工程根。

```powershell
cd <你的克隆目录>   # 例如 ...\IsaacSim-SOFA
$env:PROJECT_ISSAC_ROOT = (Get-Location).Path
& "$env:PROJECT_ISSAC_ROOT\.venv-isaacsim\Scripts\python.exe" `
  "$env:PROJECT_ISSAC_ROOT\tools\check_delivery_artifacts.py"
```

成功时应出现 `delivery_check_status=ok`（仍要求本机已按 README 构建好 SOFA minimal、backend、扩展等产物）。

---

## 3. 建议复现顺序（由浅入深）

按此顺序可在半天到一天内确认链路可用；详细命令与故障排查见根目录 `README.md` 章节「最终交付检查路径」与「推荐运行方式」。

1. **Isaac 冒烟**：`OMNI_KIT_ACCEPT_EULA=YES` 下运行 `verify_isaacsim_headless.py`。
2. **SOFA minimal**：`build_sofa_minimal_vs2026.bat`（或本机等价流程），batch 模式跑通 `verify_sofa_minimal.scn`。
3. **C++ host / C ABI**：`minimal_sofa_host`、`sofa_bridge_backend.dll`，运行 `tools/verify_sofa_bridge_backend.py`。
4. **进程外 server**：`tools/verify_sofa_bridge_server.py`。
5. **扩展闭环**：用 venv 的 `python.exe` 运行 `tools/verify_omni_sofa_bridge_extension.py`（默认场景可用 tetra grid 或 imported VTK，以你本地 `SOFA_BRIDGE_*` 为准）。
6. **交付 demo（attachment）**：`tools/run_final_demo_preset.py --frames 20` → 生成 `generated_scenes/final_demo_ur10e_attachment.usda`。
7. **接触 demo（可选）**：`tools/run_contact_demo_preset.py --frames 20` → `generated_scenes/contact_demo_ur10e_proxy.usda`。

运行 headless 验证时，请**始终使用**：

`& "$env:PROJECT_ISSAC_ROOT\.venv-isaacsim\Scripts\python.exe" <脚本路径>`

---

## 4. 核心概念：两条与“抓取”相关的技术路径

### 4.1 kinematic attachment（当前最成熟）

- **语义**：选定软体上若干节点的世界坐标，每帧写成 SOFA 中的目标位置（类似理想夹爪“粘”在软体局部）。
- **用途**：软体夹取的高层原型、轨迹验证、fin-ray 指尖/肋条驱动边界。
- **入口场景**：`verify_sofa_imported_soft_block_vtk.scn`、`verify_sofa_flexible_finger.scn` 等。
- **关键环境变量（节选）**：`SOFA_BRIDGE_PIN_DRIVER_PATH`、`SOFA_BRIDGE_PIN_DRIVER_REGION_*`、`SOFA_BRIDGE_ROBOT_*`、关节 `SOFA_BRIDGE_ROBOT_JOINT_POSITIONS*`。完整列表见扩展文档。

### 4.2 proxy penalty contact（实验性）

- **语义**：SOFA 内单独一条 `ContactProxy` 刚体轨迹链（可由多球 + 多 link 驱动），与软体上的碰撞球发生惩罚接触；**不是** Isaac PhysX 与 SOFA 的联合多物理耦合。
- **用途**：探索“推、压、挤”而无 attachment，或将来与力反馈指标结合。
- **入口**：`verify_sofa_imported_soft_block_vtk_contact.scn` + `tools/run_contact_demo_preset.py` 中的 `SOFA_BRIDGE_CONTACT_*` 配置。

**给应用开发者的建议**：若以**稳定展示软体形变与机器人协同**为主，优先在 **attachment** 路径上迭代；若以**真实接触力学**为主，需接受当前 proxy 近似仍粗，并计划长期投入 SOFA 接触模型与标定。

---

## 5. 如何开展「软体夹取」仿真开发

推荐工作流：

1. **准备 SOFA 场景**  
   - 新物体：用 `tools/generate_tetra_grid_scene.py` 或自备 **四面体** VTK / Gmsh，参考 `verify_sofa_imported_soft_block_vtk.scn` 接线（`MeshVTKLoader`、`TetrahedronFEMForceField`、`UniformMass` 等）。  
   - 在 SOFA 里标定质量、Young 模量、阻尼；需要固定支撑面时用 `FixedProjectiveConstraint` 或脚本 `--fixed-face`。

2. **在 Isaac 中摆位机器人与软体**  
   - 保证 World 中软体大致位置与 SOFA rest 一致（或接受首次加载后由 pin 拉回）。  
   - 加载 `SOFA_BRIDGE_ROBOT_USD` 等到 `SOFA_BRIDGE_ROBOT_PRIM_PATH`。

3. **定义抓取区域**  
   - 使用世界系球形区域 `SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER` / `RADIUS` / `MAX_POINTS`，在扩展加载场景时自动选点并转为 **driver link 局部偏移**。  
   - 用 `SOFA_BRIDGE_PIN_ACTIVE_*` 控制何时启用 pin。

4. **关节或末端轨迹**  
   - `SOFA_BRIDGE_ROBOT_JOINT_POSITIONS`、`SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME`、`..._AFTER` 已在验证脚本中示范。

5. **观测与成功判据**  
   - 打开 `SOFA_BRIDGE_WRITE_METRICS=1`，视需要选择 `SOFA_BRIDGE_METRICS_PROFILE`（`basic` / `state` / `full`）。  
   - 断言可用固定坐标，或 `SOFA_BRIDGE_EXPECTED_POINT_DISTANCE_FROM` 做通用形变下界。  
   - 导出 `SOFA_BRIDGE_EXPORT_STAGE` + `SOFA_BRIDGE_EXPORT_ANIMATION=1` 做离线回放与汇报。

6. **性能**  
   - 大规模网格先跑 `tools/benchmark_sofa_bridge_server.py` 与 `tools/benchmark_omni_sofa_bridge_extension.py`；按需 `SOFA_BRIDGE_METRICS_INTERVAL`、`mmap` 传输已默认优化。

---

## 6. 如何开展「软夹爪 / fin-ray」类开发

仓库已提供 **细长柔性手指** 验证场景（`verify_sofa_flexible_finger.scn`，由 `generate_tetra_grid_scene.py --fixed-face` 生成），并完成：

- **基座面固定 + 指尖区域多点 attachment 到 UR10e**；  
- **非 attachment 内部点的形变传播断言**（`SOFA_BRIDGE_EXPECTED_POINT_DISTANCE_FROM`）。

**建议后续步骤**

| 阶段 | 内容 |
|------|------|
| 几何 | 将 fin-ray 指体变为外部四面体网格（CAD → 剖分 → VTK/Gmsh），替换生成网格 |
| 材料 | 标定各向同性或简化横观各向同性参数；必要时在 SOFA 中换本构 |
| 边界 | 明确肋骨/底座与 SOFA 固定或驱动点的对应关系；多指并联时复制多条 pin 区域或用 `SOFA_BRIDGE_PIN_POINTS` |
| 物体交互 | 与被抓软体的关系：继续用 attachment 原型，或投资 SOFA 接触 + 与 Isaac 时间对齐 |
| 控制 | 当前为开环关节目标；闭环需扩展从 SOFA 读回力/接触指标（部分 contact metrics 已上到 USD） |

---

## 7. 常用脚本与产物速查

| 脚本 | 作用 |
|------|------|
| `tools/check_delivery_artifacts.py` | 轻量检查构建产物与 demo USDA 内容 |
| `tools/verify_omni_sofa_bridge_extension.py` | Headless 扩展验证（由 preset 或手工环境变量驱动） |
| `tools/run_final_demo_preset.py` | UR10e + imported VTK soft block **attachment** 一键 demo |
| `tools/run_contact_demo_preset.py` | **接触 proxy** 一键 demo（多球链等配置见脚本内常量） |
| `tools/benchmark_omni_sofa_bridge_extension.py` | 多场景、长帧性能与稳定性 |
| `tools/generate_tetra_grid_scene.py` | 生成/调整规则或非等距 soft block、finger 等 `.scn` |
| `tools/sofa_bridge_server.py` | 一般由扩展自动拉起；也可单独调试 |

**典型导出文件**

- `generated_scenes/final_demo_ur10e_attachment.usda`：附件抓取演示 + 镜头 + 动画采样。  
- `generated_scenes/contact_demo_ur10e_proxy.usda`：接触 proxy 演示 + `ContactDebug` 可视化。

用 **Isaac Sim** 打开上述 USDA，拖动时间轴即可回放（需与本机 Isaac 版本兼容）。

---

## 8. 常见问题（精简）

- **`ModuleNotFoundError: isaacsim`**：未使用 `.venv-isaacsim\Scripts\python.exe`。  
- **Kit 内加载 SOFA DLL 失败**：属已知限制；请保持进程外 `sofa_bridge_server.py` 架构。  
- **软体与机械臂“各动各的”**：检查 `SOFA_BRIDGE_SCENE` 是否与 USD 布局一致；检查 pin 区域是否选中了点；`PIN_ACTIVE` 窗口是否覆盖你的仿真帧。  
- **构建 SOFA 失败**：需本机 MSVC + Windows SDK；见 `build_sofa_minimal_vs2026.bat` 与 README 中 VS 版本说明。

---

## 9. 文档与代码索引

| 资源 | 路径 |
|------|------|
| 同事最短复现 | `docs/QUICKSTART_复现指南.md` |
| 长篇能力清单与历史命令 | `README.md` |
| 扩展与环境变量 | `extensions/omni.sofa.bridge/docs/README.md` |
| 维护者首次推送 Git | `docs/MAINTAINER_首次推送.md` |
| 扩展实现 | `extensions/omni.sofa.bridge/omni/sofa/bridge/extension.py` |
| C ABI / 后端 | `sofa_bridge_backend/` |
| **本说明书** | `docs/IsaacSim-SOFA平台使用说明书.md` |

---

**摘要**：先跑 `check_delivery_artifacts.py` 与 `run_final_demo_preset.py` 建立信心；软体夹取以 **attachment + 区域选点 + 关节轨迹 + USD metrics** 为主路径；fin-ray 在 **flexible finger 场景**上替换几何与材料并扩展接触语义。更多命令与参数仍以根 `README.md` 为准。
