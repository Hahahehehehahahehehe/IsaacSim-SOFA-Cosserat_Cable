# Project Issac：Isaac Sim × SOFA 集成

**远程仓库**：[github.com/Hahahehehehahahehehe/IsaacSim-SOFA](https://github.com/Hahahehehehahahehehe/IsaacSim-SOFA)

**同事入门（请先读）**：[《快速复现指南》](docs/QUICKSTART_复现指南.md) · [《平台使用说明书》](docs/IsaacSim-SOFA平台使用说明书.md)

本仓库用于在 **NVIDIA Isaac Sim** 中集成 **SOFA（Simulation Open-Framework Architecture）** 软体 / FEM 物理能力，与机器人仿真协同工作。

**许可证**：原创桥接脚本与文档见根目录 `LICENSE`（MIT）；`sofa-master/` 沿用 SOFA 原项目许可证；Isaac Sim 遵循 NVIDIA 条款。

**首次向 GitHub 推送**（维护者）：若你尚未 `git push`，见 [`docs/MAINTAINER_首次推送.md`](docs/MAINTAINER_首次推送.md)。

---

- **仿真能力**：在 Isaac Sim 中处理 **可形变体**（衣物、软组织、橡胶等）的抓取与操作；SOFA 擅长基于 **有限元法（FEM）** 的软体与医疗/生物力学类仿真，可补充 Isaac Sim 内置 **PhysX** 在刚体与部分可变形场景之外的建模需求。
- **集成方向（规划）**：以 **C++ Omniverse Kit 扩展** 为主路径，在 Kit 进程内通过 **SofaPhysicsAPI** 推进 SOFA 场景（`load` → `step` → `getOutputMeshes`），将网格结果写回 **USD**（如 `UsdGeom.Mesh`），并与 **PhysX** 刚体 / 机器人状态在时间上对齐；必要时再考虑 **SofaPython3** 原型或 **进程外协同**（ROS 2 / IPC）作为备选。
- **工程原则**：先验证 **Isaac Sim 环境与 GPU** 可用，再 **从源码构建 SOFA**，最后在 **脱离 Kit 的最小 C++ 宿主** 中跑通 `SofaPhysicsAPI`，最后才接入 Omniverse 扩展与 USD 同步。

> **选型提示**：若需求仅为「机器人抓软物」且无需切割/撕裂/复杂本构，可优先评估 Isaac Sim 内置 **PhysX Deformable**；仅在 PhysX 能力不足时再投入 SOFA 全链路集成。

---

## 通用性与 fin-ray 夹爪适用性

本项目的目标不是只服务某一个固定 demo，而是形成一条 **Isaac Sim 机器人 / USD 场景 / 时间步** 与 **SOFA soft-body / FEM** 之间的通用桥接链路。当前已经打通的能力包括：加载任意 SOFA `.scn` 场景、推进仿真、导出 deformable mesh 到 USD、从 Isaac robot link / articulation joints 驱动 SOFA attachment 区域、按时间窗口启用 / 释放 attachment，以及用通用形变距离断言验证非 attachment 点确实随 FEM 结构发生形变。

因此，在接入成功后，只要新的软体抓取任务能表达为 SOFA 场景，并且能定义与机器人交互的点、区域或边界条件，这套链路可以复用于其他有形变软体物体的抓取、拉拽、按压和释放验证。需要针对具体任务补充的是 soft body 几何/网格、材料参数、接触或 attachment 语义、控制策略和评估指标。

对 **柔性 fin-ray 夹爪** 来说，这条路线是可行的基础：fin-ray 指体可以作为 SOFA 中的柔性 FEM 结构，基座或骨架驱动可以来自 Isaac Sim 里的 robot joints / links，形变后的指体 mesh 再同步回 USD。当前项目阶段只负责搭建和验证这套通用平台，不直接进行 fin-ray 夹爪的具体几何、肋条、外框或结构设计。后续如果进入具体 fin-ray 应用，还需要进一步完成专用几何/网格导入、材料标定、基座固定面与驱动边界条件、与被抓物体的接触/摩擦或局部 attachment，以及力/形变反馈。当前新增的 flexible finger 场景属于平台能力验证样例。

---

## 项目整体流程规划

当前项目已完成从 Isaac Sim headless、SOFA minimal 构建、进程外 bridge、USD mesh 同步，到 UR10e 真实 robot link / 关节驱动多点 attachment 的主链路验证，并已有一个可复现的 imported soft block + UR10e headless demo preset。后续工作按下面顺序推进，目标是逐步从“可控验证场景”走向更真实的机器人操作软体 demo。

1. **基础运行链路（已完成）**：固定 Isaac Sim 5.1 + Python 3.11 环境，完成 SOFA minimal 构建、最小 C++ host、C ABI backend、JSON/mmap 进程外 bridge，并验证 Isaac 扩展能按 PhysX step 推进 SOFA。
2. **USD 可视化与性能链路（已完成）**：从 SOFA `MechanicalObject` 和 `BaseMeshTopology` 导出 points / surface triangles，创建 `/SOFA/BridgeMesh`，用 mmap + numpy + `Vt.Vec3fArray.FromNumpy()` 降低每帧同步成本，并建立 2-7 阶 grid benchmark。
3. **外部控制输入（已完成）**：打通 gravity、dt/substeps、单点/多点 kinematic pin、driver prim pose pin、区域自动 pin，使 Isaac/脚本侧可以稳定影响 SOFA 仿真状态。
4. **机器人联动（已完成初版）**：加载真实 UR10e USD，验证 `wrist_3_link` 可作为 SOFA driver；再从直接写 link pose 升级为写 UR10e joints，并完成多点 attachment 验证。
5. **软体资产升级（下一阶段）**：从规则 cube/tetra grid 过渡到更像真实物体的 soft block / pad / imported mesh。短期先扩展场景生成器支持非等距尺寸、材质参数和不同固定区域；随后验证 `.msh` / `.vtk` / `.obj` 等外部资产导入路径。
6. **抓取/接触语义（下一阶段）**：把当前“固定 attachment 点”抽象成可配置 grasp region，包括进入/释放 attachment、跟随 robot link 的局部区域、软体局部约束强度，以及与 Isaac 侧末端执行器状态的同步。
7. **双向数据与接触反馈（后续）**：目前主要是 Isaac/robot 驱动 SOFA。后续需要评估 SOFA 反力、接触点、形变指标是否回传 Isaac，用于控制策略、抓取成功判定或可视化调试。
8. **性能与稳定性收敛（贯穿）**：继续扫描 mesh 规模、SOFA step/substeps、IPC/mmap、USD 写入开销；对 server 进程生命周期、异常恢复、资源释放和日志做长期运行验证。
9. **最终 demo 初版（已完成）**：`tools/run_final_demo_preset.py` 已把 UR10e、imported VTK soft block、world-frame attachment region、关节轨迹、USD metrics 和 USDA 导出串成 headless demo preset。下一步可在此基础上补可视化镜头、真实资产和更完整的抓取/释放流程。

---

## 仓库内容

| 路径 | 说明 |
|------|------|
| `docs/QUICKSTART_复现指南.md` | **同事最短复现**：clone、venv、SOFA/backend 构建、验证命令（与机器无关的路径约定）。 |
| `docs/IsaacSim-SOFA平台使用说明书.md` | **平台说明**：架构、能力概要、`README` 年表压缩版、软体夹取与 fin-ray 工作流。 |
| `sofa-master/` | SOFA 框架源码（LGPL 等以该树内声明为准）；本机 **`sofa-master/.pixi/`** 由 Pixi 生成，**不入库**。 |
| `.venv-isaacsim/` | **本地自建**：Python 3.11 + Isaac Sim 5.1（pip）；**不入库**。 |
| `LICENSE` | 本仓库原创部分的 MIT 许可；`sofa-master/` 以树内 SOFA 声明为准。 |
| `docs/MAINTAINER_首次推送.md` | 维护者首次 `git init` / `push` 到 GitHub 的命令模板。 |
| `verify_isaacsim_headless.py` | 无头启动 Kit / `SimulationApp` 的冒烟测试脚本。 |
| `verify_sofa_minimal.scn` | 不依赖 OpenGL 的最小 SOFA FEM 验证场景（单 tetra）。 |
| `verify_sofa_two_tetra.scn` | 两个 tetra 共享内部面的 FEM 验证场景，用于验证外表面 topology 导出。 |
| `verify_sofa_tetra_grid.scn` | 由脚本生成的 2x2x2 tetra grid 验证场景（27 点、48 tetra、48 外表面三角形）。 |
| `verify_sofa_soft_block.scn` | 由脚本生成的非等距矩形 soft block 验证场景（45 点、96 tetra、80 外表面三角形），用于从规则 cube 过渡到软体块/软垫资产。 |
| `verify_sofa_flexible_finger.scn` | 由脚本生成的细长柔性手指预研场景（42 点、72 tetra、80 外表面三角形），固定 `x0` 基座面，用于 fin-ray / flexible finger 建模前验证。 |
| `verify_sofa_imported_tetra_vtk.scn` | 通过 `MeshVTKLoader` 加载外部 VTK tetra mesh 的验证场景（5 点、2 tetra、6 外表面三角形），用于验证 imported soft-body mesh topology 导出。 |
| `verify_sofa_imported_soft_block_vtk.scn` | 通过 `MeshVTKLoader` 加载外部 VTK soft block mesh 的验证场景（45 点、96 tetra、80 外表面三角形），用于验证更接近真实规模的 imported asset。 |
| `verify_sofa_imported_soft_block_vtk_contact.scn` | imported VTK soft block 的 contact feedback 验证场景，加入 SOFA collision pipeline 和 proxy sphere 节点，并配合 bridge 的 proxy contact feedback API 使用。 |
| `verify_sofa_imported_soft_block_gmsh.scn` | 通过 `MeshGmshLoader` 加载外部 Gmsh `.msh` soft block mesh 的验证场景（45 点、96 tetra、80 外表面三角形）。 |
| `assets/soft_meshes/imported_tetra.vtk` | 最小 legacy VTK tetra mesh 资产，作为外部 mesh 导入路径的基准样例。 |
| `assets/soft_meshes/imported_soft_block.vtk` | 由 `tools/generate_tetra_vtk_asset.py` 生成的外部 soft block VTK 资产。 |
| `assets/soft_meshes/imported_soft_block.msh` | 由 `tools/generate_tetra_gmsh_asset.py` 生成的 Gmsh 2.2 ASCII soft block 资产。 |
| `build_sofa_minimal_vs2026.bat` | 在 VS 2026 + Pixi minimal 环境下构建并安装 SOFA 的复现脚本。 |
| `minimal_sofa_host/` | 最小 C++ SOFA 宿主程序：加载 `.scn`、推进仿真、读取机械状态。 |
| `build_minimal_sofa_host_vs2026.bat` | 构建 `minimal_sofa_host` 的复现脚本。 |
| `extensions/omni.sofa.bridge/` | Isaac Sim / Kit 扩展：订阅时间线和 PhysX step，通过进程外 SOFA bridge 推进 FEM 场景，并把点坐标写回 USD mesh。 |
| `tools/verify_omni_sofa_bridge_extension.py` | Headless 验证脚本：启用 `omni.sofa.bridge`，播放 timeline，并断言 `/SOFA/BridgeMesh` mesh、points、faces、指定点位和形变距离。 |
| `sofa_bridge_backend/` | SOFA C ABI backend DLL，包装 `load_scene` / `step` / `get_mechanical_position` 等最小接口。 |
| `tools/sofa_bridge_server.py` | 进程外 SOFA bridge server，通过 JSON line 协议包装 backend DLL，避免在 Kit 进程内直接加载 SOFA DLL。 |
| `tools/verify_sofa_bridge_server.py` | 独立验证进程外 SOFA bridge server 的脚本。 |
| `tools/generate_tetra_grid_scene.py` | 生成规则或非等距 tetra grid SOFA `.scn` 的脚本，支持 `spacing-x/y/z`、质量、FEM 材料参数和 `--fixed-face x0/x1/y0/y1/z0/z1`，用于扩展 topology / USD mesh 验证规模。 |
| `tools/generate_tetra_vtk_asset.py` | 生成 legacy VTK `UNSTRUCTURED_GRID` tetra mesh 资产的脚本，用于 imported mesh 验证路径。 |
| `tools/generate_tetra_gmsh_asset.py` | 生成 Gmsh 2.2 ASCII tetra mesh 资产的脚本，用于 `.msh` imported mesh 验证路径。 |
| `tools/benchmark_sofa_bridge_server.py` | 生成多种 grid / imported VTK / imported Gmsh 场景并测量 server 侧 load / positions / topology / step 耗时。 |
| `tools/benchmark_omni_sofa_bridge_extension.py` | 多轮启动 Isaac headless verifier，解析扩展 perf 输出，统计 SOFA step / IPC / USD write 等端到端指标。 |
| `tools/run_final_demo_preset.py` | 最终 headless demo preset：运行 imported VTK soft block + UR10e attachment + full/state USD metrics，并导出可离线检查的 USDA stage。 |
| `tools/run_contact_demo_preset.py` | contact collision demo preset：运行 imported VTK soft block + 跟随 UR10e wrist 的 5-sphere SOFA proxy collision body，无 attachment pin，通过 SOFA collision pipeline 推动/压软体，并导出可回放 USDA。 |
| `tools/check_delivery_artifacts.py` | 轻量交付自检脚本：不运行重型仿真，只检查关键构建产物、场景、脚本、扩展文件和最终 demo USDA 内容是否齐备。 |
| `isaacsim_install.log` | Isaac Sim 相关 pip 安装日志（若存在）。 |
| `torch_cuda_install.log` | PyTorch CUDA 版安装日志（若存在）。 |

---

## 构建 SOFA 的前置要求（Windows，易混概念）

- **Visual Studio Code**（例如安装在 `D:\Work apps\Microsoft VS Code`）是**代码编辑器**，**不包含** MSVC C/C++ 编译器，**不能**单独用来编译 SOFA。
- 需要安装 **Visual Studio 2022**（Community 等）或 **Visual Studio Build Tools 2022**，并勾选工作负载 **「使用 C++ 的桌面开发」**（或至少安装 **MSVC v143** 与 **Windows 10/11 SDK**）。安装完成后，系统里才有 `cl.exe` 以及 `vcvars64.bat` 所用工具链；Pixi/Conda 里的 `vs2022_compiler_vars` 依赖本机已安装的 VS 才能正确把编译器加入 PATH。
- 当前机器实际安装的是 **Visual Studio Community 2026**（路径 `D:\Work apps\Microsoft Visual Studio`，MSVC 19.50）。SOFA 的 `pixi.toml` / conda 激活脚本仍按 VS 2022 命名，自动激活不完全兼容 VS 2026，因此本仓库提供 `build_sofa_minimal_vs2026.bat`，手动调用 `vcvars64.bat` 后再运行 CMake/Ninja。

---

## 已完成工作

1. **环境决策**：选定 **Isaac Sim 5.1.0**（Python **3.11**），与当时系统上仅有 Python 3.12 的情况区分，避免使用不支持的解释器组合。
2. **系统准备**：在 Windows 上启用 **长路径**（`LongPathsEnabled`），满足 Isaac Sim 与深层依赖路径要求。
3. **Python 3.11**：通过 winget 等方式安装与 Isaac Sim 匹配的 Python 版本（具体以本机为准）。
4. **虚拟环境**：在仓库根目录创建专用 venv（如 `.venv-isaacsim`），将 Isaac Sim / PyTorch 等与系统 Python 隔离。
5. **Isaac Sim**：在 venv 中完成 **Isaac Sim 5.1** 的 pip 安装（详见 `isaacsim_install.log`）。
6. **PyTorch（CUDA）**：安装并与 GPU 对齐的 **CUDA 版 PyTorch**（详见 `torch_cuda_install.log`）；在 RTX 4060 Laptop 上 `torch.cuda.is_available()` 为真。
7. **冒烟验证**：`verify_isaacsim_headless.py` 可在设置 `OMNI_KIT_ACCEPT_EULA=YES` 时完成 **无头 `SimulationApp` 启动与正常关闭**，确认不仅是 `import`，Kit 能实际跑通。
8. **SOFA minimal 构建**：已使用 `build_sofa_minimal_vs2026.bat` 完成 `minimal` 预设的 CMake 配置、编译和安装；安装位置为 `sofa-master\.pixi\envs\minimal`。
9. **SOFA 运行验证**：`runSofa.exe --help` 可正常执行；`verify_sofa_minimal.scn` 可在 batch 模式下加载并运行，确认基础 FEM / ODE / 约束组件链路可用。
10. **最小 C++ 宿主**：已创建并编译 `minimal_sofa_host`，它通过 `Sofa.Simulation.Graph` 加载 `verify_sofa_minimal.scn`，配置 SOFA install 路径后由场景 `RequiredPlugin` 加载插件，推进 10 步后可读取 `MechanicalObject` 坐标；验证中自由点从 `(1, 0, 0)` 变化到约 `(1.0069, -0.0407, -0.00019)`。
11. **Isaac Sim 扩展骨架**：已创建 `extensions/omni.sofa.bridge`，包含 `extension.toml` 和 Python `omni.ext.IExt` 实现；扩展可在 Isaac Sim headless 中被发现、启用和关闭，日志出现 `omni.sofa.bridge-0.1.0 startup/shutdown`。
12. **SOFA C ABI backend**：已创建并编译 `sofa_bridge_backend.dll`，可由普通 Python `ctypes` 调用完成 `load_scene -> step -> read position`。
13. **进程外 bridge**：由于 Isaac / Kit 进程内直接加载 SOFA DLL 会触发 `WinError 1114`，当前改为 **subprocess JSON line bridge**。`omni.sofa.bridge` 通过 `tools/sofa_bridge_server.py` 在独立进程中推进 SOFA；Isaac headless 验证通过，日志显示 `loaded SOFA scene`、`subscribed to PhysX step events`，并在 physics step 中输出 `sofa_time` 和 sample 坐标变化。
14. **第一版可视化闭环**：`sofa_bridge_backend` 的 `mechanical_size` 已按 `Vec3` 点数返回，server 支持批量 `positions` 命令；扩展会在 stage 中创建 `/SOFA/MinimalTetra`，并把 SOFA 机械点写回 `UsdGeom.Mesh.points`。Headless 验证中 `mesh_valid=True`，且 `mesh_points` 随 SOFA step 改变。
15. **SOFA topology 驱动的 USD faces**：backend 已从 `BaseMeshTopology` 暴露 surface triangles；若场景已有 triangles 则直接导出，否则会把 tetrahedra 拆成外表面三角形。`omni.sofa.bridge` 现在用 SOFA 返回的 triangles 生成 `faceVertexCounts` / `faceVertexIndices`，不再在扩展里硬编码 tetra faces。
16. **多 tetra topology 验证**：新增 `verify_sofa_two_tetra.scn`，包含两个共享内部面的 tetra。backend 已调整为：存在 tetrahedra 时优先按 tetra face 计数导出外表面，避免把 `MeshTopology.getTriangles()` 中的内部共享面写入 USD。验证结果为 5 个点、6 个外表面三角形。
17. **规则 tetra grid 验证**：新增 `tools/generate_tetra_grid_scene.py`，并生成 `verify_sofa_tetra_grid.scn`。当前 2x2x2 grid 包含 27 个点、48 个 tetra、48 个外表面三角形；server 与 Isaac headless 均已验证通过，USD mesh points / faces 随 SOFA step 正常更新。
18. **性能观测**：进程外 server 会在每个 JSON 响应中附带 `server_elapsed_ms`；`omni.sofa.bridge` 会按 `SOFA_BRIDGE_PERF_LOG_INTERVAL` 输出平均耗时，覆盖 SOFA step、IPC、positions 读取和 USD points 写入。
19. **规模 benchmark**：新增 `tools/benchmark_sofa_bridge_server.py`，已跑通 2-7 阶规则 tetra grid。7 阶 grid 为 512 点、2058 tetra、588 外表面三角形；server 侧 `surface_triangles` 约 2.1ms、单 step 约 1.5ms。
20. **批量 positions C API**：`sofa_bridge_backend` 新增 `sofa_bridge_get_mechanical_positions()`，一次性写出 `[x0,y0,z0,...]`，server 的 `positions` 命令不再逐点调用 C API。4 阶 grid 中 JSON positions 取数约 0.18ms，主要剩余开销来自 JSON / pipe 传输与 USD 写入。
21. **positions mmap 传输**：server 新增 `positions_mmap` 命令，把 double 数组写入 Windows 命名内存映射，只在 JSON 响应中返回 `mmap_name` / `point_count` / `byte_size`；扩展默认使用 `SOFA_BRIDGE_POSITIONS_TRANSPORT=mmap` 路径，可设为 `json` 回退。4 阶 grid 中 Isaac headless 的 `positions_ipc_ms_avg` 从约 0.8-1.0ms 降到约 0.13-0.16ms。
22. **USD points 写入优化**：扩展的 mmap 读取路径现在转为 numpy array，并用 `Vt.Vec3fArray.FromNumpy()` 写入 `UsdGeom.Mesh.points`。7 阶 grid 中 `points_prepare_ms_avg` 约 0.02ms，`usd_write_ms_avg` 从约 1.1-1.5ms 降到约 0.4ms。
23. **外部仿真参数输入**：C ABI / server / 扩展已支持 `gravity` / `set_gravity`，扩展可通过 `SOFA_BRIDGE_GRAVITY="x y z"` 覆盖 SOFA root gravity。验证中默认重力下 grid 点位会下落；设置 `0 0 0` 后同样 step 数下 sample 点保持初始位置，证明 Isaac/外部配置已能影响 SOFA 仿真状态。
24. **PhysX / SOFA 时间同步**：C ABI / server / 扩展已支持 `dt` / `set_dt`，扩展可用 `SOFA_BRIDGE_SYNC_DT=1` 将每个 SOFA 子步 dt 设为 `physx_dt / SOFA_BRIDGE_SUBSTEPS`。验证中 `SOFA_BRIDGE_SUBSTEPS=2` 时日志显示 `sofa_dt=0.008333`，每个 PhysX callback 后 `sofa_time` 增加约 `0.016667`。
25. **局部点位 kinematic pin**：C ABI / server / 扩展已支持 `set_position` 和批量 `set_positions`，内部调用 SOFA `MechanicalObject<Vec3Types>::forcePointPosition()` 设置 mechanical point 并清零速度。扩展可通过 `SOFA_BRIDGE_PIN_INDEX` / `SOFA_BRIDGE_PIN_POSITION` 固定单点，或通过 `SOFA_BRIDGE_PIN_POINTS` 固定多点；验证中点 1 / 2 被保持在 `(0.5, 0.25, 0.0)` / `(1.0, 0.25, 0.0)`，USD mesh sample 同步显示这些位置。
26. **USD prim 驱动 SOFA pin**：扩展已支持 `SOFA_BRIDGE_PIN_DRIVER_PATH`、`SOFA_BRIDGE_PIN_DRIVER_OFFSETS` 和 `SOFA_BRIDGE_PIN_DRIVER_LOCAL_OFFSETS`。前者按 `world translation + offset` 生成目标点；后者把 local offset 通过 driver prim 的完整 `localToWorld` transform 映射到 SOFA pin 目标，因此能跟随机器人 link / 末端执行器的旋转。headless 验证脚本可用 `SOFA_BRIDGE_PIN_DRIVER_TRANSLATION` / `SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG` 创建测试 driver prim，并可用 `SOFA_BRIDGE_PIN_DRIVER_UPDATE_FRAME` + `*_AFTER` 在 timeline 运行中更新 pose；已验证运行中切换到平移 `(0.5, 0, 0)` + 90 度 Z 旋转后，点 1 / 2 能跟随到 `(0.5, 0.25, 0)` / `(0.25, 0, 0)`。
27. **driver prim 区域 pin**：扩展已支持 `SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER` / `SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS` / `SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME` / `SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS`，在加载 SOFA scene 后把 driver prim 局部或世界球形区域内的 mechanical points 自动转换为 driver-local offsets，无需手工列出 point index。验证中使用 2x2x2 grid 自动选中靠近 `(1, 0, 0)` 的点，并在 timeline 运行中把 driver pose 切到平移 `(0.5, 0, 0)` + 90 度 Z 旋转，目标点跟随到 `(0.5, 1.0, 0)`。
28. **Isaac robot link prim 驱动验证**：headless 验证脚本已支持 `SOFA_BRIDGE_CREATE_TEST_ROBOT=1`，创建 `/World/TestRobot`、`base_link`、`ee_link`，并把 kinematic `ee_link` 作为 `SOFA_BRIDGE_PIN_DRIVER_PATH`。验证中 SOFA 区域 pin 自动选点后跟随 `/World/TestRobot/ee_link` 的运行中 pose 更新；初次验证也确认如果 link 是动态刚体会受重力下落，因此测试 link 明确设为 kinematic，符合机器人控制 link pose 的用法。
29. **真实 Isaac robot USD/link 加载验证**：headless 验证脚本已支持 `SOFA_BRIDGE_ROBOT_USD` / `SOFA_BRIDGE_ROBOT_PRIM_PATH` / `SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH`，会把 robot USD reference 到 stage、等待资产加载完成、校验 driver link prim 存在，并把该 link 设为 SOFA driver。已用 Isaac assets 中 `/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd` 加载到 `/World/UR10e`，并以 `/World/UR10e/wrist_3_link` 作为 driver prim 跑通 SOFA bridge headless 验证。
30. **UR10e link 世界区域 pin 验证**：扩展可用 `SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME=world` 在 SOFA 世界坐标里选附着区域，再把选中的点转换成 UR10e link-local offsets；验证脚本可用 `SOFA_BRIDGE_ROBOT_DRIVER_KINEMATIC=1` 和 `SOFA_BRIDGE_WRITE_DRIVER_POSE=1` 显式驱动真实 robot link pose。已验证 `/World/UR10e/wrist_3_link` 在运行中切换 pose 后，SOFA grid 点 2 从初始 `(1, 0, 0)` 跟随到约 `(1.2440969, 0.47475404, -0.23051345)`，说明真实 Isaac robot link prim 已能直接驱动 SOFA 区域 pin。
31. **UR10e 关节驱动 SOFA pin 验证**：headless 验证脚本已支持 `SOFA_BRIDGE_ROBOT_JOINT_POSITIONS`、`SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME` 和 `SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER`，可直接写 UR10e revolute joint 的 `JointStateAPI` 与 `drive:angular:physics:targetPosition`。已验证不再直接写 `wrist_3_link` pose，而是运行中更新 `shoulder_pan_joint` / `shoulder_lift_joint` / `elbow_joint` / `wrist_*_joint` 后，SOFA grid 点 2 跟随真实 articulation link transform 到约 `(0.7689844, 0.4721219, 0.068821646)`。
32. **UR10e 多点 attachment 验证**：扩大 `SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS` 并设置 `SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS=4` 后，SOFA 可把末端附近一小片区域转换为多个 `wrist_3_link` local offsets。已验证 UR10e 关节运动后，grid 点 1 / 2 / 5 / 11 同时跟随到约 `(0.7691746, 0.9721219, 0.06879201)` / `(0.7689844, 0.4721219, 0.068821646)` / `(0.7689844, 0.47215155, 0.56882167)` / `(0.26898444, 0.4723121, 0.06882164)`，这是从单点 pin 迈向末端抓取软体区域的重要验证。
33. **非等距 soft block 资产入口**：`tools/generate_tetra_grid_scene.py` 已支持 `--spacing-x/y/z`、`--total-mass`、`--young-modulus`、`--poisson-ratio`，并生成 `verify_sofa_soft_block.scn`。该场景是 4x2x2 的矩形 soft block（45 点、96 tetra、80 外表面三角形），已通过 SOFA bridge server 和 Isaac headless 扩展验证，为后续 soft pad / imported mesh 资产验证打基础。
34. **soft block + UR10e attachment 闭环**：已把 `verify_sofa_soft_block.scn` 接到真实 UR10e `wrist_3_link`，使用世界区域 `(1, 0.2, 0.2)`、半径 `0.26`、`MAX_POINTS=4` 选择 soft block 末端附近点 24 / 9 / 19 / 29。运行中更新 UR10e joints 后，这些 attachment 点跟随到约 `(0.5689844, 0.47220984, 0.26882166)` / `(0.7689844, 0.47213376, 0.26882166)` / `(0.5689844, 0.47219798, 0.068821646)` / `(0.5689844, 0.4722217, 0.46882164)`，这是从 grid 验证迈向软体块抓取 demo 的第一条 robot + soft asset 闭环。
35. **attachment 激活 / 释放窗口**：扩展已支持 `SOFA_BRIDGE_PIN_ACTIVE_START_STEP` 和 `SOFA_BRIDGE_PIN_ACTIVE_END_STEP`，可让 pin / attachment 只在指定 physics step 区间内生效。已用 soft block + UR10e 路径验证 `SOFA_BRIDGE_PIN_ACTIVE_START_STEP=6`：前几步不施加 attachment，随后启用 pin 后仍能由 UR10e 关节运动带动 soft block 末端多点到达预期位置；进一步设置 `SOFA_BRIDGE_PIN_ACTIVE_END_STEP=10` 后，点 24 / 9 / 19 / 29 在释放后由 SOFA 动力学继续演化到约 `(0.9429677, 0.29544908, 0.33003736)` / `(0.9472783, 0.11009211, 0.29617143)` / `(1.0130365, 0.18821485, 0.24150914)` / `(0.99877995, 0.42535847, 0.24411602)`。这是从“加载即固定”迈向“到达后抓取 / 主动释放”的第一步。
36. **柔性手指 / fin-ray 预研入口**：`tools/generate_tetra_grid_scene.py` 已支持 `--fixed-face`，可配置 soft body 的基座固定面。已生成 `verify_sofa_flexible_finger.scn`，一个细长柔性手指预研场景（42 点、72 tetra、80 外表面三角形，`x0` 基座面固定），并通过 SOFA bridge server 与 Isaac headless extension 验证。这为后续 fin-ray 指体的几何导入、基座约束和驱动边界建模打基础。
37. **flexible finger 指尖驱动验证**：已把 `verify_sofa_flexible_finger.scn` 的指尖区域接到真实 UR10e `wrist_3_link`，使用世界区域中心 `(0.72, 0.04, 0.18)`、半径 `0.19`、`MAX_POINTS=4` 选择指尖点 20 / 27 / 6 / 13。基座 `x0` 固定，UR10e 关节运动后指尖点跟随到约 `(0.44843343, 0.37317622, 0.22550574)` / `(0.42738616, 0.4502117, 0.23025355)` / `(0.44425783, 0.3816164, 0.37965146)` / `(0.48276198, 0.46377203, 0.35371986)`。这是 fin-ray / flexible finger “基座固定 + 指尖/驱动端施加边界运动”的第一条验证链路。
38. **flexible finger 内部形变传播验证**：在指尖驱动验证中额外断言非 attachment 中段点 17 / 24，确认边界运动会通过 SOFA FEM 传递到柔性体内部，而不是只移动被 pin 的指尖点。验证中点 17 / 24 到达约 `(0.3082274, 0.073973574, 0.20714249)` / `(0.2432346, 0.104360856, 0.20051602)`，这对后续 fin-ray 指体弯曲形变评估很关键。
39. **通用形变距离断言**：`tools/verify_omni_sofa_bridge_extension.py` 已支持 `SOFA_BRIDGE_EXPECTED_POINT_DISTANCE_FROM="index:x y z:min_distance;..."`，可验证任意 SOFA mesh 点相对参考位置至少移动指定距离。已用 flexible finger + UR10e 指尖驱动场景验证点 17 / 24 相对初始中段位置移动超过 `0.05`，这使平台测试不再必须写死最终坐标，更适合未来 imported mesh / soft object 的通用形变检查。
40. **外部 VTK tetra mesh 导入验证**：新增 `assets/soft_meshes/imported_tetra.vtk` 和 `verify_sofa_imported_tetra_vtk.scn`，场景通过 `MeshVTKLoader` 加载外部 tetra mesh，再由 `TetrahedronSetTopologyContainer` / `MechanicalObject` 接入 SOFA FEM。已通过 bridge server 验证 5 个 mechanical points、6 个导出的外表面 triangles，并通过 Isaac headless extension 验证 `/SOFA/BridgeMesh` topology 写回 USD。这标志着平台不再只依赖内联或脚本生成网格，开始覆盖 imported soft-body asset 路径。
41. **可生成 imported VTK soft block 验证**：新增 `tools/generate_tetra_vtk_asset.py`，可复现生成 legacy VTK tetra mesh。已生成 `assets/soft_meshes/imported_soft_block.vtk`，并用 `verify_sofa_imported_soft_block_vtk.scn` 通过 `MeshVTKLoader` 加载，验证 45 个 mechanical points、96 个 tetra、80 个外表面 triangles 能从外部 VTK 资产进入 SOFA，再经 bridge 写回 Isaac USD。这一步把 imported mesh 覆盖从最小 tetra 样例推进到更接近 soft block 规模的资产。
42. **Gmsh `.msh` soft block 导入验证**：新增 `tools/generate_tetra_gmsh_asset.py`，可复现生成 Gmsh 2.2 ASCII tetra mesh。已生成 `assets/soft_meshes/imported_soft_block.msh`，并用 `verify_sofa_imported_soft_block_gmsh.scn` 通过 `MeshGmshLoader` 加载；server 与 Isaac headless extension 均验证 45 个 mechanical points、80 个 USD surface triangles。这覆盖了另一条常见外部 tetra mesh 资产格式。
43. **imported soft block + UR10e attachment 闭环**：已把 `verify_sofa_imported_soft_block_vtk.scn` 接到真实 UR10e `wrist_3_link`，使用世界区域 `(1, 0.2, 0.2)`、半径 `0.26`、`MAX_POINTS=4` 选择外部 VTK soft block 末端附近点 24 / 9 / 19 / 29。运行中更新 UR10e joints 后，这些 imported mesh attachment 点跟随到约 `(0.6663976, 0.64014196, 0.23007783)` / `(0.64453167, 0.64641416, 0.031375684)` / `(0.7190158, 0.4475532, 0.2182083)` / `(0.61377937, 0.83273077, 0.24194737)`，证明外部资产不仅能导入和显示，也能进入机器人驱动 attachment 链路。
44. **统一 asset benchmark**：`tools/benchmark_sofa_bridge_server.py` 已支持 `--include-imported`，可在同一 CSV 输出中比较内联生成 grid、imported VTK soft block 和 imported Gmsh soft block 的 load / positions JSON / positions mmap / topology / step 耗时。当前轻量对比中，45 点 imported VTK/Gmsh soft block 的 load 约 20-22ms、step 约 0.13-0.20ms，与同级别内联 grid 同量级，说明外部 loader 路径没有明显异常开销。
45. **多轮 benchmark 统计**：`tools/benchmark_sofa_bridge_server.py` 已支持 `--repeat N`，当 `N > 1` 时输出每个指标的 mean / std，避免单次运行波动影响判断。当前 `--repeat 3 --include-imported` 结果显示，imported VTK/Gmsh soft block 的 step 均值约 `0.174ms` / `0.151ms`，std 约 `0.014ms` / `0.006ms`；load 时间波动更明显，符合 loader 与进程初始化阶段更容易受系统状态影响的预期。
46. **Isaac extension 端到端 benchmark**：扩展新增 `SOFA_BRIDGE_PRINT_PERF=1`，可把 perf summary 同步打印到 stdout 供脚本解析；新增 `tools/benchmark_omni_sofa_bridge_extension.py`，可多轮运行 Isaac headless verifier 并汇总 `step_ms_avg`、`positions_ipc_ms_avg`、`usd_write_ms_avg`、`app_elapsed_ms` 等指标。当前轻量结果中，generated grid 4 / imported VTK / imported Gmsh 的 extension 层 step 约 `0.615ms` / `0.562ms` / `0.489ms`，USD write 约 `0.435ms` / `0.544ms` / `0.441ms`。
47. **长帧稳定性入口**：`tools/verify_omni_sofa_bridge_extension.py` 已支持 `SOFA_BRIDGE_VERIFY_FRAMES` 和 `SOFA_BRIDGE_POST_STOP_UPDATES`，`tools/benchmark_omni_sofa_bridge_extension.py` 已支持 `--frames`。已用 imported VTK/Gmsh soft block 跑通 100-frame Isaac headless 稳定性验证，各输出 5 个 perf summary，未出现 server 生命周期、mmap positions 或 USD write 异常；100-frame 下 VTK/Gmsh extension 层 step 约 `0.561ms` / `0.582ms`，USD write 约 `0.579ms` / `0.499ms`。
48. **UR10e attachment 长帧稳定性**：`tools/benchmark_omni_sofa_bridge_extension.py` 已新增 `imported_vtk_ur10e` case，把 imported VTK soft block、UR10e `wrist_3_link`、world-frame attachment region、关节更新和 4 点 attachment 断言封装成可复现 benchmark。已跑通 100-frame 验证，attachment 点位断言通过；extension 层 step 约 `1.018ms`，pin 写入约 `0.193ms`，USD write 约 `0.468ms`，说明 robot-driven attachment 路径在 100 帧内稳定。
49. **UR10e release 长帧稳定性**：`tools/benchmark_omni_sofa_bridge_extension.py` 已新增 `imported_vtk_ur10e_release` case，在 imported VTK soft block + UR10e attachment 基础上设置 `SOFA_BRIDGE_PIN_ACTIVE_END_STEP=30`，前 30 step 由 robot link 驱动 attachment，随后释放给 SOFA 动力学继续演化。已跑通 100-frame 验证，并用通用距离断言确认释放后点 24 / 9 / 19 / 29 相对初始位置仍有明显位移；extension 层 step 约 `0.745ms`，pin 平均约 `0.061ms`，符合释放后不再持续写 pin 的预期。
50. **USD mesh metrics 输出**：扩展已支持 `SOFA_BRIDGE_WRITE_METRICS=1`，在 `/SOFA/BridgeMesh` 上写入 `sofa:pointCount`、`sofa:bboxMin`、`sofa:bboxMax` 和标准 `extent`，用于 USD 侧状态观测和后续控制/评估。`tools/verify_omni_sofa_bridge_extension.py` 已支持 `SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT`、`SOFA_BRIDGE_EXPECTED_BBOX_MIN`、`SOFA_BRIDGE_EXPECTED_BBOX_MAX` 断言。已用 imported VTK soft block + 零重力验证 45 点、bbox min `(0,0,0)`、bbox max `(1,0.4,0.4)` 可写入和读取。
51. **USD attachment 状态输出**：`SOFA_BRIDGE_WRITE_METRICS=1` 现在还会在 `/SOFA/BridgeMesh` 写入 `sofa:step`、`sofa:pinActive`、`sofa:pinCount` 和 `sofa:pinIndices`，让 USD / Isaac 侧能直接观察当前是否处于 grasp / attachment 生效窗口以及哪些 SOFA points 被约束。verifier 新增 `SOFA_BRIDGE_EXPECTED_METRIC_STEP`、`SOFA_BRIDGE_EXPECTED_PIN_ACTIVE`、`SOFA_BRIDGE_EXPECTED_PIN_COUNT`、`SOFA_BRIDGE_EXPECTED_PIN_INDICES` 断言。
52. **USD 形变强度指标**：扩展会在加载 SOFA scene 后保存初始 mechanical positions，并在 `SOFA_BRIDGE_WRITE_METRICS=1` 时持续写入 `sofa:maxDisplacement` 和 `sofa:meanDisplacement`，分别表示当前 mesh points 相对初始状态的最大位移和平均位移。verifier 新增 `SOFA_BRIDGE_EXPECTED_MAX_DISPLACEMENT`、`SOFA_BRIDGE_EXPECTED_MEAN_DISPLACEMENT` 以及下界断言 `SOFA_BRIDGE_EXPECTED_MIN_MAX_DISPLACEMENT`、`SOFA_BRIDGE_EXPECTED_MIN_MEAN_DISPLACEMENT`，用于评估软体是否保持静止或发生了足够形变。
53. **USD metrics benchmark case**：`tools/benchmark_omni_sofa_bridge_extension.py` 已新增 `imported_vtk_metrics` 和 `imported_vtk_pin_metrics` case，分别测量 imported VTK soft block 在开启 USD metrics、以及开启 metrics + 单点 pin / displacement 断言时的端到端开销。这样后续可以直接比较 baseline `imported_vtk` 与可观测性增强路径的 `usd_write_ms_avg`、`step_ms_avg` 等指标。
54. **USD metrics 写入优化**：扩展现在会在创建 `/SOFA/BridgeMesh` 时缓存 `points`、`sofa:*` metrics attributes 和标准 `extent` attribute，避免每帧重复 `CreateAttribute()` / `CreateExtentAttr()`。轻量 benchmark 中 metrics case 的 `usd_write_ms_avg` 从约 `0.924ms` 降到约 `0.720ms`，pin metrics case 从约 `1.437ms` 降到约 `1.337ms`；说明 attribute handle 缓存有收益，但多属性写入仍然是 metrics 开启后的主要额外成本。
55. **USD metrics 采样写入**：扩展已支持 `SOFA_BRIDGE_METRICS_INTERVAL=N`，默认 `1` 保持每个 physics step 都写 metrics；设置为 `5` 等值时仅每 N 个 step 更新 `sofa:*` metrics / `extent`，但 mesh points 仍逐帧同步。新增 benchmark case `imported_vtk_metrics_interval`，当前 20-frame 轻量对比中 baseline `usd_write_ms_avg` 约 `0.083ms`，每帧 metrics 约 `0.942ms`，`METRICS_INTERVAL=5` 后约 `0.247ms`，适合长帧 demo 或性能 benchmark 中低频观测软体状态。
56. **metrics 写入耗时拆分**：扩展 perf summary 现在额外输出 `metrics_write_ms_avg`，只统计 `sofa:*` metrics / `extent` 的写入耗时；`usd_write_ms_avg` 仍保留 points + metrics 的总 USD 写入时间。`tools/benchmark_omni_sofa_bridge_extension.py` 已把该列纳入 CSV。当前 20-frame 对比中 baseline `metrics_write_ms_avg=0`，每帧 metrics 约 `0.756ms`，`METRICS_INTERVAL=5` 后约 `0.207ms`，可以更直接评估可观测性开销。
57. **USD points 写入耗时拆分**：扩展 perf summary 进一步新增 `points_write_ms_avg`，只统计 `UsdGeom.Mesh.points` 的 `Set()` 耗时；`usd_write_ms_avg` 仍表示 points + metrics 总写入时间。`tools/benchmark_omni_sofa_bridge_extension.py` 已纳入该列。当前 20-frame 对比中 points 写入约 `0.083-0.099ms`，每帧 metrics 写入约 `0.790ms`，`METRICS_INTERVAL=5` 后 metrics 平均约 `0.172ms`，说明开启 metrics 后的主要增量来自多属性 metrics 写入，而不是 mesh points 写入。
58. **USD metrics 按需 profile**：扩展已支持 `SOFA_BRIDGE_METRICS_PROFILE=basic|state|full`，默认 `full` 保持原有完整指标；`basic` 只写 `sofa:pointCount`、`sofa:bboxMin`、`sofa:bboxMax` 和标准 `extent`；`state` 在 basic 基础上增加 `sofa:step` / pin 状态；`full` 再增加形变强度指标。新增 benchmark case `imported_vtk_metrics_basic`。当前 20-frame 对比中 baseline `metrics_write_ms_avg=0`，basic profile 约 `0.139ms`，full profile 约 `0.711ms`，适合按 demo / benchmark 需求选择观测粒度。
59. **metrics profile 分层 benchmark**：`tools/benchmark_omni_sofa_bridge_extension.py` 已新增 `imported_vtk_metrics_state` case，用于补齐 `basic` / `state` / `full` 三档 profile 对比。当前 20-frame 结果中 baseline `metrics_write_ms_avg=0`，basic 约 `0.154ms`，state 约 `0.773ms`，full 约 `0.806ms`。这说明 `step` / pin 状态等多个 USD attributes 写入已经接近 full profile 的主要成本，额外的 deformation 两个 float 指标不是主要开销；如果只需要低成本观测，应优先使用 `basic` 或配合 `SOFA_BRIDGE_METRICS_INTERVAL`。
60. **verifier 导出最终 USD stage**：`tools/verify_omni_sofa_bridge_extension.py` 已支持 `SOFA_BRIDGE_EXPORT_STAGE=path.usda`，在 mesh / metrics 断言通过后导出当前 stage，便于离线打开检查 `/SOFA/BridgeMesh`、最终 `points`、`extent` 和 `sofa:*` metrics。已用 imported VTK soft block + `SOFA_BRIDGE_METRICS_PROFILE=basic` 验证导出的 USDA 包含 `Mesh "BridgeMesh"`、`sofa:pointCount=45`、`sofa:bboxMin` 和标准 `extent`。
61. **最终 headless demo preset**：新增 `tools/run_final_demo_preset.py`，一键运行 imported VTK soft block + UR10e `wrist_3_link` world-frame region attachment + 关节更新 + `SOFA_BRIDGE_METRICS_PROFILE=full|state` + stage export，并在导出后离线检查 USDA 中的 `/SOFA/BridgeMesh`、points/faces、`sofa:pointCount`、pin 状态和 full profile 形变指标。已用 20 frames 验证通过，输出 `generated_scenes/final_demo_ur10e_attachment.usda`，导出中 `sofa:maxDisplacement` 约 `0.924`、`sofa:meanDisplacement` 约 `0.263`，pin indices 为 `[24, 9, 19, 29]`。
62. **最终交付复现清单**：README 已新增“最终交付检查路径”，把环境冒烟、SOFA minimal、backend/server、Isaac extension、metrics benchmark、100-frame 稳定性和最终 demo preset 串成建议执行顺序。后续交付、演示或迁移机器时，可以优先按该小节复现，而不是从完整历史命令中逐段筛选。
63. **轻量交付产物自检**：新增 `tools/check_delivery_artifacts.py`，用于快速确认 `.venv-isaacsim`、SOFA minimal `runSofa.exe`、`minimal_sofa_host.exe`、`sofa_bridge_backend.dll`、bridge/verifier/benchmark/demo 脚本、关键 SOFA scenes/assets、扩展文件和 `generated_scenes/final_demo_ur10e_attachment.usda` 都存在，并检查最终 USDA 内含 `/SOFA/BridgeMesh`、points/faces、`sofa:pointCount=45`、pin indices 与形变 metrics。当前运行结果为 `delivery_check_status=ok`。
64. **可视化 demo 镜头**：`tools/verify_omni_sofa_bridge_extension.py` 已支持 `SOFA_BRIDGE_CREATE_DEMO_VIEW=1`，会在导出的 stage 中写入 `/World/DemoCamera` 和 `/World/DemoKeyLight`。`tools/run_final_demo_preset.py` 默认开启该开关，并且 `tools/check_delivery_artifacts.py` 会检查最终 USDA 中包含 `DemoCamera` / `DemoKeyLight`。最终验收已重新跑通：`final_demo_status=ok`、`delivery_check_status=ok`，导出的 `generated_scenes/final_demo_ur10e_attachment.usda` 已包含可视化镜头、灯光和 soft-body metrics。
65. **USD 动画回放导出**：`tools/verify_omni_sofa_bridge_extension.py` 已支持 `SOFA_BRIDGE_EXPORT_ANIMATION=1`，会把每帧 `/SOFA/BridgeMesh.points` 写成 USD time samples，并设置 `startTimeCode=0`、`endTimeCode=frames-1`、`timeCodesPerSecond=24`。`tools/run_final_demo_preset.py` 默认开启该能力，并额外开启 `SOFA_BRIDGE_EXPORT_ANIMATION_XFORMS=1` 记录 UR10e 层级已有 xform ops 的 time samples。当前 20-frame final demo 已重新导出并验证：`generated_scenes/final_demo_ur10e_attachment.usda` 包含 `point3f[] points.timeSamples` 以及 UR10e `xformOp:* .timeSamples`，可在 Isaac Sim 中拖时间轴或播放查看软体形变过程。
66. **SOFA proxy 接触 / 力反馈初版**：新增 contact feedback 链路，用 SOFA 侧 sphere proxy 与 soft-body mechanical points 计算 `contactActive`、`contactCount`、`contactForceNorm`、`maxPenetration` 和 `contactClamped`，并写入 USD metrics。C ABI、JSON server、extension client、Isaac extension、backend/server/verifier 和交付自检均已接入；`tools/run_contact_demo_preset.py --frames 20` 已验证通过，导出 `generated_scenes/contact_demo_ur10e_proxy.usda`。这一步最初只提供了隐藏 metrics 和较弱的缩放 clamp，画面仍接近点对点 attachment。
67. **可见接触反馈 demo**：`tools/run_contact_demo_preset.py` 已改为让 contact proxy 跟随 `/World/UR10e/wrist_3_link`，开启 `SOFA_BRIDGE_CONTACT_VISUALIZE=1`，在 USDA 中导出 `/SOFA/ContactDebug/ProxySphere`、`ContactPoint` 和 `ForceVector` time samples。contact debug time samples 已与 verifier 的 robot xform samples 对齐，避免可见 proxy 相对机械臂晚一帧；`SOFA_BRIDGE_CONTACT_PROXY_VISUAL_RADIUS=0.12` 让画面中的黄色球更像调试探针，而不是完整接触体积。
68. **SOFA proxy collision 响应**：`sofa_bridge_backend` 的 `set_contact_proxy` / `set_contact_proxies` 会同步 SOFA 场景中的 `ContactProxy/proxyState`，并更新 `proxySphere` 半径，使 proxy 不再只是 C++ 侧距离估计，而是真正作为 SOFA collision model 进入 `CollisionPipeline` / `PenalityContactForceField`。`tools/run_contact_demo_preset.py --frames 20` 禁用 attachment pin（`sofa:pinCount=0`），用 proxy collision 推动 imported soft block；`verify_sofa_imported_soft_block_vtk_contact.scn` 不再对软体施加 `FixedProjectiveConstraint`，避免软体被钉在背景上导致与 Isaac 侧操作穿模；preset 使用 `SOFA_BRIDGE_GRAVITY=0 0 0` 在短时演示内稳定自由软体。
69. **多球链近似臂体碰撞体**：contact demo 的 `SOFA_BRIDGE_CONTACT_PROXY_CHAIN` 由 `tools/run_contact_demo_preset.py` 内 **`UR10E_CONTACT_PROXY_LOCALS`** 生成：几何依据为 Isaac 自带的 `ur10e.urdf`（Universal Robots ur_description）——上臂/前臂段沿 link **-X** 按 `0.6127 m / 0.57155 m` 量级分段布球，腕部 `wrist_*` 沿碰撞网格常用的 **-Z** 栈叠（`0.135 / 0.12 / 0.1168 m`）。代理球半径约 **0.058 m**（接近 Ø≈12 cm 量级的包络圆柱），惩罚刚度 **3500**，SOFA 侧加大 `MinProximityIntersection` 邻近距离并加 **Rayleigh** 阻尼，减轻过大球径带来的高频抖动。若未设置 chain，仍可用单 link 的 `DRIVER_PATH` + `LOCAL_OFFSETS`。

---

## 推荐运行方式（Windows）

在部分终端里，`Activate.ps1` 可能干扰 PowerShell 解析；可直接调用 venv 内的解释器：

```powershell
$env:OMNI_KIT_ACCEPT_EULA = "YES"
$ROOT = $env:PROJECT_ISSAC_ROOT
if (-not $ROOT) { $ROOT = (Get-Location).Path }
& "$ROOT\.venv-isaacsim\Scripts\python.exe" "$ROOT\verify_isaacsim_headless.py"
```

检查 PyTorch 与 CUDA：

```powershell
$ROOT = $env:PROJECT_ISSAC_ROOT; if (-not $ROOT) { $ROOT = (Get-Location).Path }
& "$ROOT\.venv-isaacsim\Scripts\python.exe" -c "import torch; print(torch.__version__, torch.cuda.is_available())"
```

---

## 最终交付检查路径

下面是当前仓库推荐的交付/复现顺序。日常开发不必每次全跑；迁移机器、准备演示或做阶段验收时，优先按这个顺序检查。

1. **轻量产物自检**：运行 `tools/check_delivery_artifacts.py`。这一步不启动 Isaac/SOFA 重任务，只快速确认当前机器上的关键构建产物、场景、脚本、扩展文件和最终 demo USDA 是否齐备；成功时输出 `delivery_check_status=ok`。
2. **Isaac / CUDA 冒烟**：运行 `verify_isaacsim_headless.py`，再检查 `torch.cuda.is_available()`。这一步确认 Python 3.11 venv、Isaac Sim 5.1 和 GPU 基础环境可用。
3. **SOFA minimal**：运行 `build_sofa_minimal_vs2026.bat`，再用 `runSofa.exe -g batch --noscenecheck verify_sofa_minimal.scn` 验证 SOFA minimal install 和基础 FEM 组件。
4. **SOFA host / backend**：运行 `build_minimal_sofa_host_vs2026.bat` 和 `build_sofa_bridge_backend_vs2026.bat`，再运行 `tools/verify_sofa_bridge_backend.py`。这一步确认 SOFA C++/C ABI 层能独立加载场景、推进 step 并读取机械状态。
5. **进程外 bridge**：运行 `tools/verify_sofa_bridge_server.py`，再按需切换 `SOFA_BRIDGE_SCENE=verify_sofa_two_tetra.scn` 或 `verify_sofa_tetra_grid.scn`。这一步确认 JSON/mmap IPC 与 topology/positions 查询可用。
6. **Isaac extension 基础闭环**：运行 `tools/verify_omni_sofa_bridge_extension.py`。这一步确认 `omni.sofa.bridge` 能在 headless Isaac 中启用、启动 SOFA server、创建 `/SOFA/BridgeMesh` 并写回 USD points/faces。
7. **指标与性能对比**：运行 `tools/benchmark_omni_sofa_bridge_extension.py --cases imported_vtk imported_vtk_metrics_basic imported_vtk_metrics_state imported_vtk_metrics --repeat 1 --frames 20 --perf-log-interval 5`。这一步确认 metrics profile、USD write 拆分和可观测性开销仍处于可解释范围。
8. **长帧稳定性**：运行 `tools/benchmark_omni_sofa_bridge_extension.py --cases imported_vtk imported_gmsh imported_vtk_ur10e imported_vtk_ur10e_release --repeat 1 --frames 100 --perf-log-interval 20 --timeout 300`。这一步覆盖 imported assets、UR10e attachment、release window、server 生命周期和重复 USD 写入。
9. **最终 demo preset**：运行 `tools/run_final_demo_preset.py --frames 20`。成功后应生成 `generated_scenes/final_demo_ur10e_attachment.usda`，并打印 `final_demo_status=ok`；该 USDA 包含 `/World/DemoCamera`、`/World/DemoKeyLight`、UR10e、`/SOFA/BridgeMesh`、soft-body metrics 和 USD time samples，是当前最直接的可回放离线交付物。
10. **contact collision demo preset**：运行 `tools/run_contact_demo_preset.py --frames 20`。成功后应生成 `generated_scenes/contact_demo_ur10e_proxy.usda`，并打印 `contact_demo_status=ok`；该 USDA 包含 contact metrics、可见 `ProxySphere` / `ContactPoint` / `ForceVector`、`sofa:pinCount=0` 和明显 `sofa:maxDisplacement`，用于检查 proxy 是否真正通过 SOFA collision pipeline 推动/压软体。

---

## SOFA minimal 构建与验证

构建（会调用 VS 2026 的 `vcvars64.bat`，并使用 Pixi minimal 环境中的 CMake/Ninja）：

```bat
D:\Labworks\Project_Issac\build_sofa_minimal_vs2026.bat
```

验证 `runSofa`：

```powershell
$env:PATH = "D:\Labworks\Project_Issac\sofa-master\.pixi\envs\minimal\bin;D:\Labworks\Project_Issac\sofa-master\.pixi\envs\minimal\Library\bin;$env:PATH"
& "D:\Labworks\Project_Issac\sofa-master\.pixi\envs\minimal\bin\runSofa.exe" --help
```

验证最小 FEM 场景：

```powershell
$env:PATH = "D:\Labworks\Project_Issac\sofa-master\.pixi\envs\minimal\bin;D:\Labworks\Project_Issac\sofa-master\.pixi\envs\minimal\Library\bin;$env:PATH"
& "D:\Labworks\Project_Issac\sofa-master\.pixi\envs\minimal\bin\runSofa.exe" -g batch --noscenecheck "D:\Labworks\Project_Issac\verify_sofa_minimal.scn"
```

说明：`caduceus.scn` 等示例场景包含 `Sofa.GL` / `OglModel` 可视化节点，而 `minimal` 预设禁用了 OpenGL，所以这些示例会出现 GL 组件缺失日志；这不影响无 OpenGL 的物理链路验证。

---

## 最小 C++ SOFA 宿主

构建：

```bat
D:\Labworks\Project_Issac\build_minimal_sofa_host_vs2026.bat
```

运行：

```powershell
$env:PATH = "D:\Labworks\Project_Issac\sofa-master\.pixi\envs\minimal\bin;D:\Labworks\Project_Issac\sofa-master\.pixi\envs\minimal\Library\bin;$env:PATH"
& "D:\Labworks\Project_Issac\minimal_sofa_host\build\minimal_sofa_host.exe" `
  "D:\Labworks\Project_Issac\verify_sofa_minimal.scn" `
  10 `
  "D:\Labworks\Project_Issac\sofa-master\.pixi\envs\minimal"
```

当前 host 的验证重点：

- `sofa::simulation::node::load()` 加载 `.scn`；
- `sofa::simulation::node::initRoot()` 初始化场景；
- `sofa::simulation::node::animate()` 推进时间步；
- `BaseMechanicalState` 读取机械状态坐标。

host 会设置 `SOFA_ROOT`、SOFA install 前缀、`PluginRepository` 和 `DataRepository`，因此 `verify_sofa_minimal.scn` 内的 `RequiredPlugin pluginName="..."` 可直接找到 minimal 环境里的组件 DLL。

---

## SOFA C ABI Backend 与进程外 Bridge

构建 backend DLL：

```bat
D:\Labworks\Project_Issac\build_sofa_bridge_backend_vs2026.bat
```

独立验证 DLL：

```powershell
$env:PROJECT_ISSAC_ROOT = "D:\Labworks\Project_Issac"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_sofa_bridge_backend.py"
```

独立验证进程外 server：

```powershell
$env:PROJECT_ISSAC_ROOT = "D:\Labworks\Project_Issac"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_sofa_bridge_server.py"
```

验证两单元 tetra 场景：

```powershell
$env:PROJECT_ISSAC_ROOT = "D:\Labworks\Project_Issac"
$env:SOFA_BRIDGE_SCENE = "verify_sofa_two_tetra.scn"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_sofa_bridge_server.py"
```

生成并验证 2x2x2 tetra grid 场景：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\generate_tetra_grid_scene.py" `
  --nx 2 --ny 2 --nz 2 --spacing 0.5 `
  --output "D:\Labworks\Project_Issac\verify_sofa_tetra_grid.scn"

$env:PROJECT_ISSAC_ROOT = "D:\Labworks\Project_Issac"
$env:SOFA_BRIDGE_SCENE = "verify_sofa_tetra_grid.scn"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_sofa_bridge_server.py"
```

运行 server 侧规模 benchmark：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\benchmark_sofa_bridge_server.py" `
  --sizes 2 3 4 5 6 7 `
  --steps 5
```

运行包含 imported VTK / Gmsh 资产的统一 benchmark：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\benchmark_sofa_bridge_server.py" `
  --sizes 2 4 `
  --steps 5 `
  --include-imported
```

运行多轮统计 benchmark：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\benchmark_sofa_bridge_server.py" `
  --sizes 2 4 `
  --steps 5 `
  --include-imported `
  --repeat 3
```

当前结果示例：

```text
size,points,tetrahedra,surface_triangles,load_ms,positions_json_server_ms,positions_json_total_ms,positions_mmap_server_ms,positions_mmap_total_ms,triangles_ms,step_ms_avg,total_step_ipc_ms_avg
2,27,48,48,21.674,0.177,0.303,0.103,0.229,0.113,0.164,0.231
3,64,162,108,17.482,0.162,0.328,0.089,0.198,0.193,0.233,0.302
4,125,384,192,17.562,0.187,0.364,0.104,0.237,0.602,0.427,0.500
5,216,750,300,18.274,0.209,0.503,0.091,0.230,0.848,0.558,0.634
6,343,1296,432,20.916,0.243,0.588,0.137,0.303,1.190,1.055,1.157
7,512,2058,588,21.262,0.269,0.740,0.132,0.313,2.101,1.513,1.612
```

统一 asset benchmark 结果示例：

```text
asset,source,size,points,tetrahedra,surface_triangles,load_ms,positions_json_server_ms,positions_json_total_ms,positions_mmap_server_ms,positions_mmap_total_ms,triangles_ms,step_ms_avg,total_step_ipc_ms_avg
generated_grid_2,inline_scn,2x2x2,27,48,48,24.444,0.106,0.246,0.122,0.240,0.154,0.216,0.273
generated_grid_4,inline_scn,4x4x4,125,384,192,17.455,0.114,0.317,0.109,0.237,0.384,0.336,0.406
imported_soft_block_vtk,vtk_loader,4x2x2,45,96,80,21.609,0.068,0.184,0.084,0.189,0.126,0.129,0.175
imported_soft_block_gmsh,gmsh_loader,4x2x2,45,96,80,20.380,0.078,0.220,0.100,0.284,0.197,0.197,0.257
```

多轮统计结果示例：

```text
asset,source,size,repeat,points,tetrahedra,surface_triangles,load_ms_mean,load_ms_std,...,step_ms_avg_mean,step_ms_avg_std,total_step_ipc_ms_avg_mean,total_step_ipc_ms_avg_std
generated_grid_2,inline_scn,2x2x2,3,27,48,48,14.542,0.464,...,0.130,0.004,0.180,0.008
generated_grid_4,inline_scn,4x4x4,3,125,384,192,19.496,3.428,...,0.421,0.135,0.504,0.160
imported_soft_block_vtk,vtk_loader,4x2x2,3,45,96,80,25.400,2.235,...,0.174,0.014,0.246,0.017
imported_soft_block_gmsh,gmsh_loader,4x2x2,3,45,96,80,21.451,1.272,...,0.151,0.006,0.201,0.007
```

运行 Isaac extension 端到端 benchmark：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\benchmark_omni_sofa_bridge_extension.py" `
  --repeat 1 `
  --perf-log-interval 5
```

对比开启 USD metrics 前后的端到端开销：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\benchmark_omni_sofa_bridge_extension.py" `
  --cases imported_vtk imported_vtk_metrics_basic imported_vtk_metrics_state imported_vtk_metrics imported_vtk_metrics_interval imported_vtk_pin_metrics `
  --repeat 1 `
  --frames 20 `
  --perf-log-interval 5
```

运行 100-frame imported asset 稳定性 benchmark：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\benchmark_omni_sofa_bridge_extension.py" `
  --cases imported_vtk imported_gmsh `
  --repeat 1 `
  --frames 100 `
  --perf-log-interval 20
```

端到端结果示例：

```text
asset,source,repeat,points,triangles,perf_samples,...,step_ms_avg_mean,...,positions_ipc_ms_avg_mean,...,usd_write_ms_avg_mean,...,app_elapsed_ms_mean
generated_grid_4,inline_scn,1,125,192,4,...,0.615,...,0.134,...,0.435,...,25313.882
imported_soft_block_vtk,vtk_loader,1,45,80,4,...,0.562,...,0.156,...,0.544,...,18422.163
imported_soft_block_gmsh,gmsh_loader,1,45,80,4,...,0.489,...,0.120,...,0.441,...,19500.483
```

USD metrics 开销对比示例（20 frames，repeat 1）：

```text
asset,source,repeat,frames,points,triangles,perf_samples,...,positions_ipc_ms_avg_mean,...,points_write_ms_avg_mean,...,usd_write_ms_avg_mean,...,metrics_write_ms_avg_mean,...,app_elapsed_ms_mean
imported_soft_block_vtk,vtk_loader,1,20,45,80,4,...,0.133,...,0.077,...,0.079,...,0.000,...,18957.565
imported_soft_block_vtk_metrics_basic,vtk_loader_metrics_basic,1,20,45,80,4,...,0.158,...,0.082,...,0.240,...,0.154,...,20101.165
imported_soft_block_vtk_metrics_state,vtk_loader_metrics_state,1,20,45,80,4,...,0.138,...,0.076,...,0.853,...,0.773,...,19549.174
imported_soft_block_vtk_metrics,vtk_loader_metrics,1,20,45,80,4,...,0.146,...,0.075,...,0.887,...,0.806,...,20677.778
```

100-frame 稳定性结果示例：

```text
asset,source,repeat,frames,points,triangles,perf_samples,...,step_ms_avg_mean,...,positions_ipc_ms_avg_mean,...,usd_write_ms_avg_mean,...,app_elapsed_ms_mean
imported_soft_block_vtk,vtk_loader,1,100,45,80,5,...,0.561,...,0.173,...,0.579,...,22343.763
imported_soft_block_gmsh,gmsh_loader,1,100,45,80,5,...,0.582,...,0.156,...,0.499,...,23528.846
```

运行 100-frame imported VTK soft block + UR10e attachment 稳定性 benchmark：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\benchmark_omni_sofa_bridge_extension.py" `
  --cases imported_vtk_ur10e `
  --repeat 1 `
  --frames 100 `
  --perf-log-interval 20 `
  --timeout 300
```

UR10e attachment 长帧结果示例：

```text
asset,source,repeat,frames,points,triangles,perf_samples,...,step_ms_avg_mean,...,pin_ms_avg_mean,...,positions_ipc_ms_avg_mean,...,usd_write_ms_avg_mean,...,app_elapsed_ms_mean
imported_soft_block_vtk_ur10e,vtk_loader_ur10e_attachment,1,100,45,80,5,...,1.018,...,0.193,...,0.105,...,0.468,...,25790.572
```

运行 100-frame imported VTK soft block + UR10e release 稳定性 benchmark：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\benchmark_omni_sofa_bridge_extension.py" `
  --cases imported_vtk_ur10e_release `
  --repeat 1 `
  --frames 100 `
  --perf-log-interval 20 `
  --timeout 300
```

UR10e release 长帧结果示例：

```text
asset,source,repeat,frames,points,triangles,perf_samples,...,step_ms_avg_mean,...,pin_ms_avg_mean,...,positions_ipc_ms_avg_mean,...,usd_write_ms_avg_mean,...,app_elapsed_ms_mean
imported_soft_block_vtk_ur10e_release,vtk_loader_ur10e_attachment_release,1,100,45,80,5,...,0.745,...,0.061,...,0.139,...,0.523,...,24991.443
```

server 协议为 JSON line，当前支持：

- `{"cmd": "load_scene", "scene": "..."}`
- `{"cmd": "step", "steps": 10}`
- `{"cmd": "time"}`
- `{"cmd": "dt"}`
- `{"cmd": "set_dt", "dt": 0.01}`
- `{"cmd": "gravity"}`
- `{"cmd": "set_gravity", "gravity": [0, -9.81, 0]}`
- `{"cmd": "size"}`
- `{"cmd": "position", "index": 1}`
- `{"cmd": "set_position", "index": 1, "position": [0.5, 0.25, 0]}`
- `{"cmd": "set_positions", "pins": [{"index": 1, "position": [0.5, 0.25, 0]}]}`
- `{"cmd": "positions"}`
- `{"cmd": "positions_mmap"}`
- `{"cmd": "surface_triangles"}`
- `{"cmd": "shutdown"}`

每个响应都会附带 `server_elapsed_ms`，表示该命令在 SOFA server 进程内的处理耗时（毫秒）。

说明：`sofa_bridge_backend.dll` 在普通 Python 进程中加载正常，但在 Isaac / Kit 进程中直接加载失败（`WinError 1114`）。因此当前采用进程外 bridge，牺牲少量 IPC 开销，换取更稳定的进程隔离。

---

## Isaac Sim 扩展骨架

扩展路径：

```text
D:\Labworks\Project_Issac\extensions\omni.sofa.bridge
```

当前扩展做四件事：

- 启动时检查 `minimal_sofa_host.exe`、`sofa_bridge_backend.dll`、SOFA minimal install 和验证场景是否存在；
- 订阅 Isaac Sim timeline 事件；
- timeline play 时启动进程外 SOFA bridge server、加载 SOFA scene，并订阅 PhysX physics-step 事件；
- 加载场景后读取 SOFA surface triangles 并创建 `/SOFA/BridgeMesh`，physics step 中发送 `step` 命令推进 SOFA，并把批量 mechanical positions 写回 `UsdGeom.Mesh.points`。

Headless 验证：

```powershell
$env:OMNI_KIT_ACCEPT_EULA = "YES"
$env:PROJECT_ISSAC_ROOT = "D:\Labworks\Project_Issac"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_omni_sofa_bridge_extension.py"
```

切换到两单元 tetra 场景并断言 5 点 / 6 三角面：

```powershell
$env:OMNI_KIT_ACCEPT_EULA = "YES"
$env:PROJECT_ISSAC_ROOT = "D:\Labworks\Project_Issac"
$env:SOFA_BRIDGE_SCENE = "verify_sofa_two_tetra.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "5"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "6"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_omni_sofa_bridge_extension.py"
```

切换到 2x2x2 tetra grid 场景并断言 27 点 / 48 三角面：

```powershell
$env:OMNI_KIT_ACCEPT_EULA = "YES"
$env:PROJECT_ISSAC_ROOT = "D:\Labworks\Project_Issac"
$env:SOFA_BRIDGE_SCENE = "verify_sofa_tetra_grid.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "27"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "48"
$env:SOFA_BRIDGE_PERF_LOG_INTERVAL = "5"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_omni_sofa_bridge_extension.py"
```

切换到 4x4x4 benchmark grid 场景并断言 125 点 / 192 三角面：

```powershell
$env:OMNI_KIT_ACCEPT_EULA = "YES"
$env:PROJECT_ISSAC_ROOT = "D:\Labworks\Project_Issac"
$env:SOFA_BRIDGE_SCENE = "generated_scenes\benchmark_tetra_grid_4.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "125"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "192"
$env:SOFA_BRIDGE_PERF_LOG_INTERVAL = "5"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_omni_sofa_bridge_extension.py"
```

覆盖 SOFA gravity（例如零重力验证外部输入链路）：

```powershell
$env:SOFA_BRIDGE_GRAVITY = "0 0 0"
```

写入并断言 USD mesh metrics：

```powershell
$env:SOFA_BRIDGE_SCENE = "verify_sofa_imported_soft_block_vtk.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "45"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "80"
$env:SOFA_BRIDGE_GRAVITY = "0 0 0"
$env:SOFA_BRIDGE_VERIFY_FRAMES = "3"
$env:SOFA_BRIDGE_WRITE_METRICS = "1"
$env:SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT = "45"
$env:SOFA_BRIDGE_EXPECTED_BBOX_MIN = "0 0 0"
$env:SOFA_BRIDGE_EXPECTED_BBOX_MAX = "1 0.4 0.4"
$env:SOFA_BRIDGE_EXPECTED_MAX_DISPLACEMENT = "0"
$env:SOFA_BRIDGE_EXPECTED_MEAN_DISPLACEMENT = "0"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_omni_sofa_bridge_extension.py"
```

导出 verifier 结束时的 USD stage，便于离线检查 mesh points 和 `sofa:*` metrics：

```powershell
$env:SOFA_BRIDGE_EXPORT_STAGE = "generated_scenes\verify_export_stage.usda"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_omni_sofa_bridge_extension.py"
```

运行最终 headless demo preset（imported VTK soft block + UR10e attachment + full metrics + USDA 导出，默认包含 demo camera / light 和 USD time-sample 动画）：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\run_final_demo_preset.py" `
  --frames 20
```

默认导出到：

```text
D:\Labworks\Project_Issac\generated_scenes\final_demo_ur10e_attachment.usda
```

打开该 USDA 后，可在 Isaac Sim 时间轴中拖动 `0-19` 帧或按 Play 查看回放。当前演示任务是：UR10e 的 `/World/UR10e/wrist_3_link` 通过世界坐标中的球形 attachment region 选中 imported soft block 末端 4 个 SOFA 点 `[24, 9, 19, 29]`，在第 8 帧更新 UR10e joints 后，这 4 个点作为 kinematic attachment 跟随 wrist link，带动软体块发生 FEM 形变。它用于验证 robot-driven soft-body attachment / deformation pipeline，不是完整接触、摩擦和力闭环抓取。

运行 contact collision demo preset（wrist 跟随的 SOFA proxy collision + 可见 force debug + USDA 动画导出）：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\run_contact_demo_preset.py" `
  --frames 20
```

默认导出到：

```text
D:\Labworks\Project_Issac\generated_scenes\contact_demo_ur10e_proxy.usda
```

该演示通过 `SOFA_BRIDGE_CONTACT_PROXY_CHAIN` 在多条 UR10e link 上驱动 SOFA `ContactProxy/proxyState` 中的 10 个 `proxySphere` 点，与 soft block 上的 sphere collision models 发生 penalty contact。preset 禁用 attachment pin（`sofa:pinCount=0`）；软体块在 SOFA 场景中不再使用 `FixedProjectiveConstraint`，整体可随接触与内力移动，避免与 Isaac 侧“拖动机械臂”不同步时出现整块钉死、视觉穿模的矛盾。短时演示中 preset 设置 `SOFA_BRIDGE_GRAVITY=0 0 0`，若需真实重力可在环境中改回 `SOFA_BRIDGE_GRAVITY`（或仅用接触场景 `.scn` 根节点 `gravity`）并视情况加地面/台面碰撞。内部接触半径使用 `SOFA_BRIDGE_CONTACT_PROXY_RADIUS=0.22`，可见调试球使用 `SOFA_BRIDGE_CONTACT_PROXY_VISUAL_RADIUS=0.08`；`/SOFA/ContactDebug` 下会导出橙色 `ProxySphere`、红色 `ContactPoint` 和红色 `ForceVector`。它仍不是完整夹爪几何、摩擦和真实 UR10e mesh 碰撞，但已经不是点对点 attachment 演示。

写入并断言 USD attachment / pin 状态：

```powershell
Remove-Item Env:SOFA_BRIDGE_EXPECTED_BBOX_MIN -ErrorAction SilentlyContinue
Remove-Item Env:SOFA_BRIDGE_EXPECTED_BBOX_MAX -ErrorAction SilentlyContinue
$env:SOFA_BRIDGE_SCENE = "verify_sofa_imported_soft_block_vtk.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "45"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "80"
$env:SOFA_BRIDGE_GRAVITY = "0 0 0"
$env:SOFA_BRIDGE_VERIFY_FRAMES = "3"
$env:SOFA_BRIDGE_WRITE_METRICS = "1"
$env:SOFA_BRIDGE_PIN_POINTS = "1:0.25 0.1 0"
$env:SOFA_BRIDGE_EXPECTED_METRIC_POINT_COUNT = "45"
$env:SOFA_BRIDGE_EXPECTED_METRIC_STEP = "3"
$env:SOFA_BRIDGE_EXPECTED_PIN_ACTIVE = "1"
$env:SOFA_BRIDGE_EXPECTED_PIN_COUNT = "1"
$env:SOFA_BRIDGE_EXPECTED_PIN_INDICES = "1"
$env:SOFA_BRIDGE_EXPECTED_MIN_MAX_DISPLACEMENT = "0.09"
$env:SOFA_BRIDGE_EXPECTED_MIN_MEAN_DISPLACEMENT = "0.001"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_omni_sofa_bridge_extension.py"
```

按 PhysX dt 同步 SOFA 子步：

```powershell
$env:SOFA_BRIDGE_SYNC_DT = "1"
$env:SOFA_BRIDGE_SUBSTEPS = "2"
```

固定一个 SOFA mechanical point（最小局部 kinematic 输入）：

```powershell
$env:SOFA_BRIDGE_PIN_INDEX = "1"
$env:SOFA_BRIDGE_PIN_POSITION = "0.5 0.25 0"
```

固定多个 SOFA mechanical points：

```powershell
$env:SOFA_BRIDGE_PIN_POINTS = "1:0.5 0.25 0;2:1.0 0.25 0"
```

用 USD prim 世界位移驱动多个 SOFA mechanical points（下一步可替换为机器人末端执行器 / link prim）：

```powershell
$env:SOFA_BRIDGE_PIN_DRIVER_PATH = "/SOFA/PinDriver"
$env:SOFA_BRIDGE_PIN_DRIVER_OFFSETS = "1:0 0.25 0;2:0.5 0.25 0"
$env:SOFA_BRIDGE_PIN_DRIVER_TRANSLATION = "0.5 0 0"  # verify script 创建测试 Xform 时使用
$env:SOFA_BRIDGE_EXPECTED_PIN_POINTS = "1:0.5 0.25 0;2:1.0 0.25 0"  # verify script 断言用
```

用 USD prim 完整 pose 驱动 local offsets（会跟随旋转）：

```powershell
$env:SOFA_BRIDGE_PIN_DRIVER_PATH = "/SOFA/PinDriver"
$env:SOFA_BRIDGE_PIN_DRIVER_LOCAL_OFFSETS = "1:0.25 0 0;2:0 0.25 0"
$env:SOFA_BRIDGE_PIN_DRIVER_TRANSLATION = "0 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG = "0 0 90"  # verify script 创建测试 Xform 时使用
$env:SOFA_BRIDGE_EXPECTED_PIN_POINTS = "1:0 0.25 0;2:-0.25 0 0"
```

验证 timeline 运行中更新 driver pose 后 SOFA 是否跟随：

```powershell
$env:SOFA_BRIDGE_PIN_DRIVER_PATH = "/SOFA/PinDriver"
$env:SOFA_BRIDGE_PIN_DRIVER_LOCAL_OFFSETS = "1:0.25 0 0;2:0 0.25 0"
$env:SOFA_BRIDGE_PIN_DRIVER_TRANSLATION = "0 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG = "0 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_UPDATE_FRAME = "8"
$env:SOFA_BRIDGE_PIN_DRIVER_TRANSLATION_AFTER = "0.5 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG_AFTER = "0 0 90"
$env:SOFA_BRIDGE_EXPECTED_PIN_POINTS = "1:0.5 0.25 0;2:0.25 0 0"
```

按 driver prim 局部球形区域自动选择 SOFA points，再随运行中 pose 更新：

```powershell
$env:SOFA_BRIDGE_SCENE = "verify_sofa_tetra_grid.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "27"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "48"
$env:SOFA_BRIDGE_PIN_DRIVER_PATH = "/SOFA/PinDriver"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER = "1 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME = "local"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS = "0.01"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS = "1"
$env:SOFA_BRIDGE_PIN_DRIVER_TRANSLATION = "0 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG = "0 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_UPDATE_FRAME = "8"
$env:SOFA_BRIDGE_PIN_DRIVER_TRANSLATION_AFTER = "0.5 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG_AFTER = "0 0 90"
$env:SOFA_BRIDGE_EXPECTED_PIN_POINTS = "2:0.5 1.0 0"
```

生成并验证非等距 soft block 场景：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" "D:\Labworks\Project_Issac\tools\generate_tetra_grid_scene.py" `
  --nx 4 --ny 2 --nz 2 `
  --spacing-x 0.25 --spacing-y 0.2 --spacing-z 0.2 `
  --total-mass 0.8 --young-modulus 700 --poisson-ratio 0.35 `
  --output "D:\Labworks\Project_Issac\verify_sofa_soft_block.scn"

$env:SOFA_BRIDGE_SCENE = "verify_sofa_soft_block.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "45"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "80"
```

验证外部 VTK tetra mesh 导入路径：

```powershell
$env:SOFA_BRIDGE_SCENE = "verify_sofa_imported_tetra_vtk.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "5"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "6"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_omni_sofa_bridge_extension.py"
```

该场景通过 `MeshVTKLoader` 读取 `assets/soft_meshes/imported_tetra.vtk`，用于验证外部 tetra mesh 的 points / tetrahedra 能被 SOFA 加载，并继续由 bridge 导出外表面 topology 到 Isaac USD。

生成并验证更大的外部 VTK soft block 资产：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" "D:\Labworks\Project_Issac\tools\generate_tetra_vtk_asset.py" `
  --nx 4 --ny 2 --nz 2 `
  --spacing-x 0.25 --spacing-y 0.2 --spacing-z 0.2 `
  --output "D:\Labworks\Project_Issac\assets\soft_meshes\imported_soft_block.vtk"

$env:SOFA_BRIDGE_SCENE = "verify_sofa_imported_soft_block_vtk.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "45"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "80"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_omni_sofa_bridge_extension.py"
```

生成并验证 Gmsh `.msh` soft block 资产：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" "D:\Labworks\Project_Issac\tools\generate_tetra_gmsh_asset.py" `
  --nx 4 --ny 2 --nz 2 `
  --spacing-x 0.25 --spacing-y 0.2 --spacing-z 0.2 `
  --output "D:\Labworks\Project_Issac\assets\soft_meshes\imported_soft_block.msh"

$env:SOFA_BRIDGE_SCENE = "verify_sofa_imported_soft_block_gmsh.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "45"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "80"
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" `
  "D:\Labworks\Project_Issac\tools\verify_omni_sofa_bridge_extension.py"
```

将 imported VTK soft block 接到真实 UR10e `wrist_3_link`：

```powershell
$env:SOFA_BRIDGE_SCENE = "verify_sofa_imported_soft_block_vtk.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "45"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "80"
$env:SOFA_BRIDGE_ROBOT_USD = "/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd"
$env:SOFA_BRIDGE_ROBOT_PRIM_PATH = "/World/UR10e"
$env:SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH = "/World/UR10e/wrist_3_link"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME = "world"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER = "1 0.2 0.2"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS = "0.26"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS = "4"
$env:SOFA_BRIDGE_ROBOT_JOINT_POSITIONS = "shoulder_pan_joint:0;shoulder_lift_joint:-60;elbow_joint:90;wrist_1_joint:-30;wrist_2_joint:0;wrist_3_joint:0"
$env:SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME = "8"
$env:SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER = "shoulder_pan_joint:35;shoulder_lift_joint:-70;elbow_joint:100;wrist_1_joint:-40;wrist_2_joint:20;wrist_3_joint:15"
$env:SOFA_BRIDGE_EXPECTED_PIN_POINTS = "24:0.6663976 0.64014196 0.23007783;9:0.64453167 0.64641416 0.031375684;19:0.7190158 0.4475532 0.2182083;29:0.61377937 0.83273077 0.24194737"
```

生成一个细长柔性手指 / fin-ray 预研场景，并固定基座面：

```powershell
& "D:\Labworks\Project_Issac\.venv-isaacsim\Scripts\python.exe" "D:\Labworks\Project_Issac\tools\generate_tetra_grid_scene.py" `
  --nx 6 --ny 1 --nz 2 `
  --spacing-x 0.12 --spacing-y 0.08 --spacing-z 0.18 `
  --total-mass 0.25 --young-modulus 500 --poisson-ratio 0.38 `
  --fixed-face x0 `
  --output "D:\Labworks\Project_Issac\verify_sofa_flexible_finger.scn"

$env:SOFA_BRIDGE_SCENE = "verify_sofa_flexible_finger.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "42"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "80"
```

将 flexible finger 的指尖区域接到真实 UR10e `wrist_3_link`，并通过关节运动驱动：

```powershell
$env:SOFA_BRIDGE_SCENE = "verify_sofa_flexible_finger.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "42"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "80"
$env:SOFA_BRIDGE_ROBOT_USD = "/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd"
$env:SOFA_BRIDGE_ROBOT_PRIM_PATH = "/World/UR10e"
$env:SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH = "/World/UR10e/wrist_3_link"
$env:SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES = "1000"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME = "world"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER = "0.72 0.04 0.18"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS = "0.19"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS = "4"
$env:SOFA_BRIDGE_ROBOT_JOINT_POSITIONS = "shoulder_pan_joint:0;shoulder_lift_joint:-60;elbow_joint:90;wrist_1_joint:-30;wrist_2_joint:0;wrist_3_joint:0"
$env:SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME = "8"
$env:SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER = "shoulder_pan_joint:35;shoulder_lift_joint:-70;elbow_joint:100;wrist_1_joint:-40;wrist_2_joint:20;wrist_3_joint:15"
$env:SOFA_BRIDGE_EXPECTED_PIN_POINTS = "20:0.44843343 0.37317622 0.22550574;27:0.42738616 0.4502117 0.23025355;6:0.44425783 0.3816164 0.37965146;13:0.48276198 0.46377203 0.35371986;17:0.3082274 0.073973574 0.20714249;24:0.2432346 0.104360856 0.20051602"
$env:SOFA_BRIDGE_EXPECTED_POINT_DISTANCE_FROM = "17:0.36 0 0.18:0.05;24:0.36 0.08 0.18:0.05"
```

`SOFA_BRIDGE_EXPECTED_POINT_DISTANCE_FROM` 的格式为 `index:x y z:min_distance`，用于平台级形变检查：它不要求最终位置完全等于某个硬编码坐标，只要求指定 SOFA 点相对参考位置移动超过阈值。这样更适合验证 imported mesh 或不同材料参数下的通用软体形变传播。

创建测试 Isaac robot/link prim，并用 `ee_link` 驱动 SOFA 区域 pin：

```powershell
$env:SOFA_BRIDGE_SCENE = "verify_sofa_tetra_grid.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "27"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "48"
$env:SOFA_BRIDGE_CREATE_TEST_ROBOT = "1"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER = "1 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME = "local"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS = "0.01"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS = "1"
$env:SOFA_BRIDGE_PIN_DRIVER_TRANSLATION = "0 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG = "0 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_UPDATE_FRAME = "8"
$env:SOFA_BRIDGE_PIN_DRIVER_TRANSLATION_AFTER = "0.5 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG_AFTER = "0 0 90"
$env:SOFA_BRIDGE_EXPECTED_PIN_POINTS = "2:0.5 1.0 0"
```

加载真实 Isaac robot USD，并校验某个 link prim 可作为 SOFA driver：

```powershell
$env:SOFA_BRIDGE_SCENE = "verify_sofa_tetra_grid.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "27"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "48"
$env:SOFA_BRIDGE_ROBOT_USD = "/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd"
$env:SOFA_BRIDGE_ROBOT_PRIM_PATH = "/World/UR10e"
$env:SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH = "/World/UR10e/wrist_3_link"
$env:SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES = "1000"
```

加载真实 UR10e USD，并用 `wrist_3_link` 的实际 pose 驱动 SOFA 世界区域 pin：

```powershell
$env:SOFA_BRIDGE_SCENE = "verify_sofa_tetra_grid.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "27"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "48"
$env:SOFA_BRIDGE_ROBOT_USD = "/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd"
$env:SOFA_BRIDGE_ROBOT_PRIM_PATH = "/World/UR10e"
$env:SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH = "/World/UR10e/wrist_3_link"
$env:SOFA_BRIDGE_ROBOT_DRIVER_KINEMATIC = "1"
$env:SOFA_BRIDGE_WRITE_DRIVER_POSE = "1"
$env:SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES = "1000"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME = "world"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER = "1 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS = "0.01"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS = "1"
$env:SOFA_BRIDGE_PIN_DRIVER_TRANSLATION = "0 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG = "0 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_UPDATE_FRAME = "8"
$env:SOFA_BRIDGE_PIN_DRIVER_TRANSLATION_AFTER = "0.5 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_ROTATION_DEG_AFTER = "0 0 90"
$env:SOFA_BRIDGE_EXPECTED_PIN_POINTS = "2:1.2440969 0.47475404 -0.23051345"
```

加载真实 UR10e USD，并通过关节状态/drive target 驱动 `wrist_3_link` 间接带动 SOFA 世界区域 pin：

```powershell
$env:SOFA_BRIDGE_SCENE = "verify_sofa_tetra_grid.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "27"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "48"
$env:SOFA_BRIDGE_ROBOT_USD = "/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd"
$env:SOFA_BRIDGE_ROBOT_PRIM_PATH = "/World/UR10e"
$env:SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH = "/World/UR10e/wrist_3_link"
$env:SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES = "1000"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME = "world"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER = "1 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS = "0.01"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS = "1"
$env:SOFA_BRIDGE_ROBOT_JOINT_POSITIONS = "shoulder_pan_joint:0;shoulder_lift_joint:-60;elbow_joint:90;wrist_1_joint:-30;wrist_2_joint:0;wrist_3_joint:0"
$env:SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME = "8"
$env:SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER = "shoulder_pan_joint:35;shoulder_lift_joint:-70;elbow_joint:100;wrist_1_joint:-40;wrist_2_joint:20;wrist_3_joint:15"
$env:SOFA_BRIDGE_EXPECTED_PIN_POINTS = "2:0.7689844 0.4721219 0.068821646"
```

将同一 UR10e 关节驱动验证扩展为末端多点 attachment：

```powershell
$env:SOFA_BRIDGE_SCENE = "verify_sofa_tetra_grid.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "27"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "48"
$env:SOFA_BRIDGE_ROBOT_USD = "/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd"
$env:SOFA_BRIDGE_ROBOT_PRIM_PATH = "/World/UR10e"
$env:SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH = "/World/UR10e/wrist_3_link"
$env:SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES = "1000"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME = "world"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER = "1 0 0"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS = "0.51"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS = "4"
$env:SOFA_BRIDGE_ROBOT_JOINT_POSITIONS = "shoulder_pan_joint:0;shoulder_lift_joint:-60;elbow_joint:90;wrist_1_joint:-30;wrist_2_joint:0;wrist_3_joint:0"
$env:SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME = "8"
$env:SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER = "shoulder_pan_joint:35;shoulder_lift_joint:-70;elbow_joint:100;wrist_1_joint:-40;wrist_2_joint:20;wrist_3_joint:15"
$env:SOFA_BRIDGE_EXPECTED_PIN_POINTS = "1:0.7691746 0.9721219 0.06879201;2:0.7689844 0.4721219 0.068821646;5:0.7689844 0.47215155 0.56882167;11:0.26898444 0.4723121 0.06882164"
```

将 soft block 的末端区域接到真实 UR10e `wrist_3_link`，并通过关节运动带动：

```powershell
$env:SOFA_BRIDGE_SCENE = "verify_sofa_soft_block.scn"
$env:SOFA_BRIDGE_EXPECTED_POINTS = "45"
$env:SOFA_BRIDGE_EXPECTED_TRIANGLES = "80"
$env:SOFA_BRIDGE_ROBOT_USD = "/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd"
$env:SOFA_BRIDGE_ROBOT_PRIM_PATH = "/World/UR10e"
$env:SOFA_BRIDGE_ROBOT_DRIVER_LINK_PATH = "/World/UR10e/wrist_3_link"
$env:SOFA_BRIDGE_STAGE_LOAD_MAX_UPDATES = "1000"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_FRAME = "world"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_CENTER = "1 0.2 0.2"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_RADIUS = "0.26"
$env:SOFA_BRIDGE_PIN_DRIVER_REGION_MAX_POINTS = "4"
$env:SOFA_BRIDGE_PIN_ACTIVE_START_STEP = "6"  # 可选：模拟末端到达后才抓取
$env:SOFA_BRIDGE_PIN_ACTIVE_END_STEP = "10"   # 可选：模拟抓取后释放
$env:SOFA_BRIDGE_ROBOT_JOINT_POSITIONS = "shoulder_pan_joint:0;shoulder_lift_joint:-60;elbow_joint:90;wrist_1_joint:-30;wrist_2_joint:0;wrist_3_joint:0"
$env:SOFA_BRIDGE_ROBOT_JOINT_UPDATE_FRAME = "8"
$env:SOFA_BRIDGE_ROBOT_JOINT_POSITIONS_AFTER = "shoulder_pan_joint:35;shoulder_lift_joint:-70;elbow_joint:100;wrist_1_joint:-40;wrist_2_joint:20;wrist_3_joint:15"
$env:SOFA_BRIDGE_EXPECTED_PIN_POINTS = "24:0.9429677 0.29544908 0.33003736;9:0.9472783 0.11009211 0.29617143;19:1.0130365 0.18821485 0.24150914;29:0.99877995 0.42535847 0.24411602"
```

验证结果：退出码 0，Kit 日志中出现 `omni.sofa.bridge-0.1.0 startup/shutdown`，并记录：

```text
[omni.sofa.bridge] created USD mesh at /SOFA/BridgeMesh, triangles=48
[omni.sofa.bridge] loaded SOFA scene, mechanical_size=27
[omni.sofa.bridge] subscribed to PhysX step events
[omni.sofa.bridge] physics step 1, physx_dt=..., sofa_dt=..., sofa_time=..., sample1=(...)
[omni.sofa.bridge] perf samples=5, points=27, substeps=..., step_ms_avg=..., step_server_ms_avg=..., step_ipc_ms_avg=..., pin_ms_avg=..., pin_server_ms_avg=..., positions_ipc_ms_avg=..., positions_server_ms_avg=..., points_prepare_ms_avg=..., usd_write_ms_avg=...
mesh_valid=True
mesh_points_count=27
mesh_points_sample=[(0, 0, 0), (...)]
mesh_face_counts_count=48
mesh_face_indices_count=144
```

7x7x7 benchmark grid 的 Isaac perf 示例：

```text
[omni.sofa.bridge] created USD mesh at /SOFA/BridgeMesh, triangles=588
[omni.sofa.bridge] loaded SOFA scene, mechanical_size=512
[omni.sofa.bridge] perf samples=5, points=512, step_ms_avg=1.409, step_server_ms_avg=1.242, step_ipc_ms_avg=1.400, positions_ipc_ms_avg=0.115, positions_server_ms_avg=0.049, points_prepare_ms_avg=0.023, usd_write_ms_avg=0.407
```

零重力输入验证示例：

```text
[omni.sofa.bridge] applied SOFA gravity=(0.0, 0.0, 0.0)
[omni.sofa.bridge] physics step 1, physx_dt=..., sofa_time=0.010000, sample1=(0.5, 0.0, 0.0)
```

PhysX/SOFA 时间同步验证示例：

```text
[omni.sofa.bridge] startup: ..., substeps=2, sync_dt=True
[omni.sofa.bridge] physics step 1, physx_dt=0.0166666675, sofa_dt=0.008333, sofa_time=0.016667, sample1=(...)
[omni.sofa.bridge] physics step 2, physx_dt=0.0166666675, sofa_dt=0.008333, sofa_time=0.033333, sample1=(...)
```

局部 pin 输入验证示例：

```text
[omni.sofa.bridge] startup: ..., pin_points=[(1, (0.5, 0.25, 0.0)), (2, (1.0, 0.25, 0.0))]
[omni.sofa.bridge] physics step 1, physx_dt=..., sofa_dt=0.008333, sofa_time=0.016667, sample1=(0.5, 0.25, 0.0)
mesh_points_sample=[Gf.Vec3f(0.0, 0.0, 0.0), Gf.Vec3f(0.5, 0.25, 0.0), Gf.Vec3f(1.0, 0.25, 0.0)]
```

USD driver prim pin 验证示例：

```text
pin_driver_prim=/SOFA/PinDriver, translation=(0.5, 0.0, 0.0), rotation_deg=(0.0, 0.0, 0.0)
[omni.sofa.bridge] startup: ..., pin_driver_path=/SOFA/PinDriver, pin_driver_offsets=[(1, (0.0, 0.25, 0.0)), (2, (0.5, 0.25, 0.0))]
mesh_points_sample=[Gf.Vec3f(0.0, 0.0, 0.0), Gf.Vec3f(0.5, 0.25, 0.0), Gf.Vec3f(1.0, 0.25, 0.0)]
```

USD driver prim 完整 pose 验证示例：

```text
pin_driver_prim=/SOFA/PinDriver, translation=(0.0, 0.0, 0.0), rotation_deg=(0.0, 0.0, 90.0)
[omni.sofa.bridge] startup: ..., pin_driver_local_offsets=[(1, (0.25, 0.0, 0.0)), (2, (0.0, 0.25, 0.0))]
expected_pin_point_1=(0, 0.25, 0)
expected_pin_point_2=(-0.25, 0, 0)
```

USD driver prim 运行中更新 pose 验证示例：

```text
pin_driver_prim=/SOFA/PinDriver, translation=(0.0, 0.0, 0.0), rotation_deg=(0.0, 0.0, 0.0)
pin_driver_prim_updated=/SOFA/PinDriver, translation=(0.5, 0.0, 0.0), rotation_deg=(0.0, 0.0, 90.0)
expected_pin_point_1=(0.5, 0.25, 0)
expected_pin_point_2=(0.25, 0, 0)
```

driver prim 区域 pin 验证示例：

```text
[omni.sofa.bridge] selected driver pin region points=1, indices=[2]
pin_driver_prim_updated=/SOFA/PinDriver, translation=(0.5, 0.0, 0.0), rotation_deg=(0.0, 0.0, 90.0)
expected_pin_point_2=(0.5, 1, 0)
```

Isaac robot link prim 驱动验证示例：

```text
test_robot_prim=/World/TestRobot, base_link=/World/TestRobot/base_link, ee_link=/World/TestRobot/ee_link
pin_driver_prim=/World/TestRobot/ee_link, translation=(0.0, 0.0, 0.0), rotation_deg=(0.0, 0.0, 0.0)
pin_driver_prim_updated=/World/TestRobot/ee_link, translation=(0.5, 0.0, 0.0), rotation_deg=(0.0, 0.0, 90.0)
expected_pin_point_2=(0.5, 1, 0)
```

真实 Isaac robot USD/link 加载验证示例：

```text
robot_usd_reference=<assets_root>/Isaac/Robots/UniversalRobots/ur10e/ur10e.usd, robot_prim=/World/UR10e, driver_link=/World/UR10e/wrist_3_link
[omni.sofa.bridge] startup: ..., pin_driver_path=/World/UR10e/wrist_3_link, ...
mesh_valid=True
```

---

## 后续工作（路线图摘要）

更完整的分阶段规划见文档前部“项目整体流程规划”。当前短期重点已从规则 grid 转向 soft block / imported mesh 资产、抓取语义和最终 demo：

1. 从已验证的 `verify_sofa_soft_block.scn` 继续推进到 soft pad / imported mesh 场景，例如 `.msh` / `.vtk` / `.obj` 转 SOFA topology 的资产导入路径。
2. 把当前 kinematic attachment 扩展为可进入/释放的 grasp region，并把 attachment 状态与 robot gripper / end-effector 控制状态对齐。
3. 继续实现更具体的 **PhysX ↔ SOFA** 数据对齐，包括真实机器人 link/末端执行器接触区域、SOFA 反力/接触/形变指标回传等。
4. 继续扫描 SOFA step、substeps、mesh 规模、IPC/mmap、USD 写入开销，并补充长时间运行的稳定性验证。
5. 构建机器人 + 软体抓取 demo；依赖隔离更稳定后，再评估是否从进程外 bridge 迁移到 Kit native plugin。

---

## 参考与许可

- **Isaac Sim**：使用需遵守 NVIDIA **EULA**；环境变量 `OMNI_KIT_ACCEPT_EULA=YES` 用于非交互接受条款（自动化脚本场景）。
- **SOFA**：见 `sofa-master/README.md` 与其中许可证说明（核心库多为 **LGPL**，部分子目录为 **GPL** 等，以源码树内声明为准）。

---

## 会话与决策记录

集成方案讨论、目录说明与 Isaac / SOFA 版本选择依据，见本地 Cursor agent transcript：`c:\Users\32786\.cursor\projects\d-Labworks-Project-Issac\agent-transcripts\6d3e2234-4df8-4f2a-a2da-c3c7b47f51cd.txt`。
