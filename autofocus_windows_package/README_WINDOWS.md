# Windows 运行说明

## 第一次运行

在项目目录打开 PowerShell：

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
.\Setup-And-Run.ps1
```

这个脚本会自动创建 `.venv`、激活虚拟环境、安装 `requirements.txt`，然后启动 GUI。

## 日常运行

之后每次打开新的 PowerShell，只需要：

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
.\Run-Autofocus.ps1
```

如果依赖有变化，运行：

```powershell
.\Run-Autofocus.ps1 -Install
```

跳过启动弹窗，直接指定串口和相机：

```powershell
.\Run-Autofocus.ps1 -Port COM3 -CameraIndex 0
```

无硬件测试 GUI：

```powershell
.\Run-Autofocus.ps1 -SimulateStage -SimulateCamera
```

## 手动虚拟环境命令

```powershell
py -3 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
python .\autofocus_probe_station_gui.py
```

## VSCode 建议

1. 打开项目文件夹。
2. 按 `Ctrl+Shift+P`，选择 `Python: Select Interpreter`。
3. 选择 `.venv\Scripts\python.exe`。
4. 以后 VSCode 终端通常会自动激活 `.venv`。

如果 VSCode 没有自动激活，检查 Settings 里的 `Python > Terminal: Activate Environment` 是否开启。

## 硬件首次测试建议

先用很小的参数确认方向和安全边界：

- 速度：`1` 到 `5`
- 手动步长：`5` 到 `10`
- 自动对焦扫描半宽：`20` 到 `50`
- 自动对焦步距：`5` 到 `10`
- 停稳时间：`0.35 s`
- 采样时间：`1.2 s`

软件急停不能替代物理急停。第一次实机测试时，物理急停必须在手边。
