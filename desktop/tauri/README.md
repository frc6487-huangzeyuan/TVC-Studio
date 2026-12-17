# TVC Studio 桌面壳（Tauri 2）

本目录是 TVC Studio 0.1.2 的 Tauri 2 + Windows WebView2 桌面壳源码。后端与前端位于仓库根目录，桌面壳默认复用 `http://127.0.0.1:18768/`；端口未监听时，它会使用根目录的 `runtime\python\python.exe` 启动 FastAPI，并在退出时调用 `/api/shutdown`。

## 本地路径

`src-tauri/src/lib.rs` 优先使用环境变量 TVC_STUDIO_ROOT，其次查找 EXE 同目录的 app/server.py，开发构建回退到源码仓库根目录。需要指定其他工作区时可设置：

```powershell
$env:TVC_STUDIO_ROOT = "D:\path\to\TVC-Studio-legacy"
```

桌面壳需要该目录中已构建的 `frontend\dist` 和 `runtime\python`。前端源码位于仓库根目录的 `frontend/`，后端位于 `app/`。

## 运行与构建

```powershell
$env:Path = "$env:USERPROFILE\.cargo\bin;$env:Path"
npm.cmd install
npm.cmd run tauri dev
```

```powershell
npm.cmd run tauri build
```

`node_modules`、`dist`、`src-tauri\target` 和 `src-tauri\gen\schemas` 均为本机构建产物，不纳入仓库。Windows 原生窗口、WebView2、WebGL 与 Web Serial 接口可在该桌面壳中使用；真实串口收发仍需连接硬件单独验证。
