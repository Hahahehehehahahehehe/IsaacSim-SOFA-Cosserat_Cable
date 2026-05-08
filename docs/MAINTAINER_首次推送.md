# 维护者：首次推送到 GitHub

本机需已安装 **Git for Windows**（或任何已将 `git` 加入 PATH 的发行版）。仓库已配置 **`.gitignore`**（忽略 `.venv-isaacsim`、`sofa-master/.pixi`、构建产物等）。

在**仓库根目录**执行（远程已约定为 [IsaacSim-SOFA](https://github.com/Hahahehehehahahehehe/IsaacSim-SOFA)）：

```powershell
cd <你的 IsaacSim-SOFA 根目录>

git init
git branch -M main
git remote add origin https://github.com/Hahahehehehahahehehe/IsaacSim-SOFA.git
# 若已添加过 remote，可改用：git remote set-url origin https://github.com/Hahahehehehahahehehe/IsaacSim-SOFA.git

git add -A
git status   # 确认无 .venv / .pixi / build 下 dll 等大目录被误加入

git commit -m "Initial snapshot: Isaac-SOFA bridge, portable root, quickstart docs"
git push -u origin main
```

若 `git push` 要求登录：在 GitHub 使用 **Personal Access Token**（classic，勾选 `repo`）代替密码，或配置 **SSH** remote。

**体积说明**：首次推送含 `sofa-master/` 源码约 **200MB 级**（不含 `.pixi`），可能需数分钟；若 GitHub 报错单文件超限，检查是否误添加了编译中间产物。

首次推送完成后，同事即可：

```powershell
git clone https://github.com/Hahahehehehahahehehe/IsaacSim-SOFA.git
```

并按 **`docs/QUICKSTART_复现指南.md`** 搭建本机环境。
