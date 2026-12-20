# 厂仓 V2 多车协同控制器

[下载完整 Windows x64 运行包](https://github.com/Yugongshit/factory-v2-guard/releases/download/v1.0.0/FactoryV2-Windows-x64.zip) · [元动力厂仓 V2](https://www.i-mylab.com/icv/scenedetail.html?id=FACTORY-WAREHOUSE-V2) · [官方 SDK](https://pypi.org/project/metacar-multiagent/0.1.4/)

## Windows 10 / 11 使用

1. 通过上方链接下载便携包，右键选择“全部解压”。GitHub 的 Source code 压缩包没有内置环境。
2. 在同一台装有元动力客户端的电脑上登录网页，启动厂仓物流协同运输 V2，关闭其他算法窗口。
3. 打开解压出的 FactoryV2 文件夹，双击 **一键接入比赛.cmd**。出现“已连接”和四个车号后保持窗口开启。按 Ctrl+C 可退出并尝试停车。每局重新运行一次。

默认连接本机 127.0.0.1 的 9100 端口，等待上限 180 秒。若新版客户端明确要求算法先监听，请关闭旧局和主入口，双击 tools 下的 **备用_先监听再开局.cmd**，看到“正在监听”后从网页开新局。两种入口只开一个。算法不代登录、报名或启动客户端。现场日志与轨迹在 logs 中，仅保存在本机。

## 范围与限制

独立编写的仿真候选版。未在目标 Windows 比赛电脑和实局验证。自检只覆盖本地模拟接口和部分算法行为。车身尺寸、转向响应、延迟、道路连接、任务对象命名及实际交通都可能影响结果，无法保证无碰撞、无扣分或完赛。仅用于仿真。

从 SDK 读取四车状态、固定布景、局部停放车辆和运动物体，以有向车道图规划，用车身矩形和相对运动预测碰撞。能留出边界余量时尝试横向绕开，空间不够时减速停车。调查区域按 V2 训练布局估算，验证码来自本局观测。目标包括顺序确认信号、扫描、互斥过环、必经点和双车交付。遇到长期封路、复杂倒车或平台字段变化可能停住。路口对象优先取场景声明，缺省尝试 Intersection，未获授权不会主动进环。

## 源码与依赖

Python 3.13 环境用 python -m pip install -r requirements.txt 安装，python main.py 启动。便携版集成 Python 3.13.12 官方 Windows x64 嵌入发行版和 windows.sha256 所列 wheel，许可保存在 runtime 和各软件包目录。构建时将嵌入发行包命名为 python.zip，与所列 Windows wheel 放到同一目录，用 python build_windows.py 缓存目录 FactoryV2-Windows-x64.zip 打包。平台客户端和场景由官方另行提供。
