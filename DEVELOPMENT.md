# 开发日志

[English](DEVELOPMENT.en.md) · **简体中文** · [项目首页](README.zh-CN.md) · [路线图](TASKS.md)

## 2026-12-14 · Phase 0 审查

会话目录最初只有空的 work 和 outputs。桌面 Autonomous-Parking-Planner 与任务同名，包含匹配的算法和地图，故选作基线。根目录无 Git、依赖清单、项目许可证、CI 或独立测试。仅 references/PythonRobotics 有独立 Git。新仓库 main 的 ab4c47d 保存了原有五个顶层脚本、两份地图生成器、地图与预览，并附上游许可。原目录未改动。未导入缓存、旧 astar_results 或整个上游仓库。未设置远端，未发布。

### 环境及运行

- Windows，Git 2.55.0。python 指向不可用的 WindowsApps 别名，py -0p 无注册解释器。uv 管理的 Python 3.12.14 缺 NumPy 等包，Anaconda 3.9.13 未找到 cv2。
- 选用 C:/micromamba/python.exe，Python 3.15.2，NumPy 2.5.5，Matplotlib 3.11.2，Pillow 13.0.0，OpenCV 5.0.0。使用 Agg 后端，未改全局依赖。此环境用 unittest，CI 的 Python 3.12 尚待验证。
- 原版 Astar.py --no-show 实跑 6 张迷宫、8 张搜索图。两算法各 12 条可达、2 条不可达，28 项与 manifest 一致。详见 [原始输出](results/grid.txt)。--reference-map 八邻域各 48 步，步数不能代替加权距离。未运行随机大图或会重写地图的生成器。
- vehicle_model_demo.py 输出 False 和 True，Agg 提示无法交互显示。visualize_map.py --save 成功，但导入 demo 时多打印 True。PNP.py 实跑重投影误差 0.3225348 px，输入为合成角点，不能作为实车精度。
- 已有实现包括二维 A*、Dijkstra、积分图膨胀、栅格加载、合成地图、车辆四角、凸车位包含判断、静态绘图。PnP 独立于泊车流程。
- 待完善项包括搜索循环重复、过期堆条目、车辆欧拉步进和导入副作用。旧 simulate2 忽略 total_distance 并重置航向，仅保留为历史示例，不参与验证。原地图无参考可行轨迹。
- 缺失项包括项目自己的 Hybrid A*、RS、速度规划、双向跟踪、闭环、批量泊车实验、GIF、发布版本。参考仓库的实现不计入本项目。

### 第三方与贡献

桌面 references/PythonRobotics 为干净的 [ef64608](https://github.com/AtsushiSakai/PythonRobotics/tree/ef64608ceb0012f2a0b3d532fddc80243e807cfa)，[MIT 原文](third_party/PythonRobotics-LICENSE)。原 Astar.make_reference_map 标明复现上游示例。可对照 PathPlanning/HybridAStar、PathPlanning/ReedsSheppPath 和 PathTracking/pure_pursuit。当前未移植这三个模块。后续如引入源码，逐文件记录版本、作者、许可与改动。现有脚本的完整来源及项目授权需发布前确认。

## 2026-12-14 · 车辆与几何

本次新增工作包括从原演示提取模型和车身几何，替换恒转角积分，统一绘图与检测的后轴目标，增加 SAT、越界检测、自动化测试与 CI 配置。原始脚本见基线提交。默认地图重构前后 PNG 的 SHA-256 一致。车辆演示复跑仍为 False、True。

[端点记录](results/endpoints.txt) 显示六个起点均无碰撞，六个目标均在位，只有 occupied_goal 撞 occupied_slot。其余五个目标仅通过静态检查。下一步验证整段运动，尤其是端点均空闲但中途擦碰的情况。

后续每阶段追加日期、提交或配置、命令、原始结果、失败原因及下一步。任务状态见 [十四天计划](TASKS.md)。
本地 python -m unittest discover -s tests -v 通过 10 项，用时 14.748 秒，含所有栅格路径合法性检查。

## 2026-12-14 · 九张分级地图

新增三类各三级，详见 README.zh-CN.md。首轮发现斜列困难起点撞对侧墙、平行中等回放碰前车。将斜列改为顺应倒入方向的 120° 轴线，按绝对投影计算深度，较窄平行场景采用先倒后进。python -m parking.suite 以不超过 0.025 m 的后轴步长回放，检查车身、边界、障碍互斥和最终入位。[采样数](results/graded.txt)。python -m unittest discover -s tests -v 复跑 11 项全部通过，16.647 秒。新增测试逐一读取九张落盘地图并复验。尚未验证规划器难度排序。

## 2026-12-14 · 栅格规划算法对照

新增 benchmark.py、plot_benchmark.py 和测试。Astar.py 保留默认 Octile，增加可选启发函数及扩展统计。实跑 python benchmark.py --repeats 4 --out results/grid_comparison.csv 及 python plot_benchmark.py results/grid_comparison.csv。四种配置共 224 条记录通过，详见 [实验与限制](README.zh-CN.md#experiments)。回归测试 14 项全部通过。复跑参考地图 PNG 保存和困难平行场景绘图。后续区分唯一状态数与重复扩展，单独评估旧堆条目跳过策略。泊车消融仍待 D12。

## 2026-12-14 · 多尺度规划扩展

完成 B1–B6、城市有向路网、高密度停车场和局部泊车对照。新增 3 张 512² 栅格、9 张双排车辆 JSON 和一个不规则街区生成器。原有简单场景保留。命令、配置、失效分析及原始 CSV 见 [扩展报告](docs/extensions.md)。

第一轮局部搜索漏检擦碰，保留粗采样记录，并缩小检测间距、加入搜索余量。第一轮大图点搜索穿过车辆细缝，现统一膨胀 4 格，封闭外围维护带。高密度 B3/B4 通过 9/9，B5/B6 通过 8/9。parallel_medium_filled 两组自适应搜索均超预算。建筑用于可视化，路网由独立的有向边定义。当前没有动态路况或闭环控制。

完整 unittest 实跑 20 项，41.466 秒，全部通过。后续研究短步长回退、RS 连接、起点扰动和连续扫掠。

## 2026-12-14 · 公开仓库与双语文档

合并远端 Apache 2.0 许可证，保留上游 MIT 声明。首次 CI 失败。地图浮点值比较改用 1e-10 绝对容差并更新工作流诊断后，[bae8012 云端测试](https://github.com/junwumimg/Autonomous-Parking-Planner/actions/runs/49256843096) 在 Python 3.12 通过。首页、扩展实验、车辆原理、地图、开发日志与路线图均提供英文和简体中文版本。
