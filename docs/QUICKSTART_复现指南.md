# 快速复现指南（Windows）

面向第一次 clone **[IsaacSim-SOFA](https://github.com/Hahahehehehahahehehe/IsaacSim-SOFA)** 的同事。更完整的背景与能力列表见根目录 **`README.md`**，平台说明见 **`IsaacSim-SOFA平台使用说明书.md`**。

---

## 0. 你需要什么

| 项目 | 说明 |
|------|------|
| 系统 | **Windows 10/11**，建议开启**长路径**（README 中有说明） |
| 构建 | **Visual Studio**（「使用 C++ 的桌面开发」或等效 MSVC + Windows SDK） |
| Python | **3.11**（与 Isaac Sim 5.1 一致；勿用 3.12 代替） |
| GPU | **NVIDIA** 驱动 / CUDA，满足 Isaac Sim 官方要求 |
| 磁盘 | 仅源码约数 GB；本地构建 **SOFA Pixi 环境**、**Isaac venv** 后体积明显增大 |

---

## 1. 克隆仓库

```powershell
git clone https://github.com/Hahahehehehahahehehe/IsaacSim-SOFA.git
cd IsaacSim-SOFA
```

后续所有命令都在 **`IsaacSim-SOFA` 根目录**执行。

**根目录变量（推荐）**：在 PowerShell 会话中设置：

```powershell
$env:PROJECT_ISSAC_ROOT = (Get-Location).Path
```

多数 `tools/*.py` 会在**未设置**时自动把根目录定为「含有 `tools/sofa_bridge_server.py` 的目录」；设置后路径更明确，也方便扩展子进程找到 SOFA。

---

## 2. Isaac Sim（Python 3.11 venv）

仓库**不包含** `.venv-isaacsim`（体积过大）。请自行：

1. 安装 Python **3.11**。
2. 在仓库根目录创建虚拟环境，例如：

   ```powershell
   py -3.11 -m venv .venv-isaacsim
   ```

3. 按 **NVIDIA Isaac Sim 5.1** 官方文档，在**该 venv** 中 `pip install` Isaac Sim（及可选 PyTorch CUDA）。

4. 冒烟：

   ```powershell
   $env:OMNI_KIT_ACCEPT_EULA = "YES"
   & .\.venv-isaacsim\Scripts\python.exe .\verify_isaacsim_headless.py
   ```

之后凡运行验证脚本，请使用 **`.venv-isaacsim\Scripts\python.exe`**，不要用系统自带的其他 Python。

---

## 3. 构建 SOFA minimal（本机）

使用仓库中的批处理（路径以你机器上的 **VS / vcvars** 为准，详见 **`README.md`** ·「构建 SOFA 的前置要求」）：

1. 运行 **`build_sofa_minimal_vs2026.bat`**（或你们约定的等价流程）。
2. 确认生成 **`sofa-master\.pixi\envs\minimal`**（该目录**不入库**，仅本机存在）。
3. 用 `runSofa.exe` batch 跑一次 **`verify_sofa_minimal.scn`**（命令见 **`README.md`**）。

---

## 4. 构建桥接原生层

按 **`README.md`** 顺序执行：

1. **`build_minimal_sofa_host_vs2026.bat`**（可选，用于独立调试 SOFA 宿主）
2. **`build_sofa_bridge_backend_vs2026.bat`** → 得到 **`sofa_bridge_backend\build\sofa_bridge_backend.dll`**

然后在本机跑通：

```powershell
$env:PROJECT_ISSAC_ROOT = (Get-Location).Path
& .\.venv-isaacsim\Scripts\python.exe .\tools\verify_sofa_bridge_backend.py
& .\.venv-isaacsim\Scripts\python.exe .\tools\verify_sofa_bridge_server.py
```

---

## 5. 一键检查产物（不启动 Isaac）

在已构建 DLL 等前提下：

```powershell
$env:PROJECT_ISSAC_ROOT = (Get-Location).Path
& .\.venv-isaacsim\Scripts\python.exe .\tools\check_delivery_artifacts.py
```

期望看到 **`delivery_check_status=ok`**（若你尚未生成最终 demo USDA，可按脚本参数跳过该项，见 `python tools/check_delivery_artifacts.py -h`）。

---

## 6. Isaac × 扩展端到端验证

```powershell
$env:PROJECT_ISSAC_ROOT = (Get-Location).Path
$env:OMNI_KIT_ACCEPT_EULA = "YES"
& .\.venv-isaacsim\Scripts\python.exe .\tools\verify_omni_sofa_bridge_extension.py
```

（具体断言依赖 `README` 里默认环境变量；自定义场景时用 **`SOFA_BRIDGE_SCENE`** 等。）

---

## 7. 演示 Preset（可选）

- **Attachment 演示**：`python tools/run_final_demo_preset.py --frames 20`  
- **接触 proxy 演示**：`python tools/run_contact_demo_preset.py --frames 20`  

均应用 venv 中的 `python.exe`；成功后可在 **`generated_scenes/`** 下找到导出的 **`.usda`**（大文件默认不入库，需本地生成）。

---

## 8. 常见问题

| 现象 | 处理 |
|------|------|
| 找不到 `isaacsim` | 未使用 `.venv-isaacsim\Scripts\python.exe` |
| 找不到 SOFA DLL | 未先构建 `sofa-master\.pixi\envs\minimal` 或 PATH/`add_dll_directory` 不对 |
| 扩展找不到工程根 | 设置 **`PROJECT_ISSAC_ROOT`** 为仓库根；并确认根目录存在 **`tools/sofa_bridge_server.py`** |
| `git clone` 很慢 | 含 **`sofa-master/`** 源码体积较大；首次拉取耐心等待或使用浅克隆 `git clone --depth 1`（后续可 `git fetch --unshallow`） |

---

**许可证提示**：本仓库中的 **`sofa-master/`** 沿用 **SOFA** 原有开源许可证；桥接扩展与工具脚本以根目录 **`LICENSE`** 为准；**Isaac Sim** 使用遵守 NVIDIA 许可。三方组件请以各自声明为准。
