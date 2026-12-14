# 自动泊车规划与控制仿真

[English](README.md) · **简体中文**

[栅格实验](#experiments) · [泊车与路网实验](docs/extensions.md) · [车辆模型](docs/model.md) · [地图说明](maps/README.zh-CN.md) · [开发日志](DEVELOPMENT.md) · [路线图](TASKS.md)

**一条最短路，汽车能开过去吗？** 这个项目把问题拆成三步。先用栅格搜索找到绕过障碍的路线，再考虑车辆能否按有限转角驶入车位，最后检查控制器能否跟住路线并停稳。

目前可运行城市有向路网、停车场栅格与四叉树 A*、局部 Hybrid A*。三个尺度独立验收，闭环控制仍在开发。

## 先看一条需要连续绕行的路线

![高密度停车场，绿色为栅格路径，橙色为四叉树路径](results/lots.png)

右图 128 m 见方，570 辆独立停放的车、79 根细柱。错开的通道迫使车辆多次绕行。四叉树 A* 只扩展 9,294 个叶节点，普通栅格 A* 扩展 76,085 格，代价是前者多走 3 m。这里只验证通道连通性。

![三类高密度场景的 Hybrid A* 实际路径](results/filled.png)

局部泊车要考虑车身和航向。固定步长在九张高密度图中通过 9 张，自适应通过 8 张。查看 [完整实验、失败复盘与复现命令](docs/extensions.md) 或直接在安装后运行以下命令。它们会更新同名生成文件。

~~~sh
python -m extensions.dense
python -m extensions.dense_preview
python -m extensions.district
~~~

![跨河街区的最短、最快与封桥绕行](results/district.png)

<details>
<summary>查看原始九图和用于检查几何的预设动作</summary>

以下虚线来自预先构造的运动学回放，用于验证车位可达性。

![九张地图，从上到下依次为垂直、斜列、平行，从左到右空间逐渐收紧](maps/graded/overview.png)

蓝色为起始车身，绿色为目标，虚线为后轴轨迹，橙点为换挡位置。先看右下角的平行泊车。车尾倒进空隙后，还要向前调整。二维栅格路径本身没有表达这次换挡。

</details>

## 第一部分 · 从安装到读懂结果

### 1. 配置环境

进入仓库根目录，确认能看到 Astar.py 和 maps。以下命令在 Windows PowerShell 中运行。独立的 PNP.py 示例另需 OpenCV。需要安装带 pip 的 Python，建议使用 3.12 或更新版本。

~~~powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
~~~

macOS 或 Linux 用 `python3 -m venv .venv` 和 `source .venv/bin/activate` 完成前两步。Windows 若限制脚本激活，可以直接用 `.\.venv\Scripts\python.exe` 替换后续命令中的 python。测试末尾应显示 OK。只有独立的 PNP.py 示例需要另装 OpenCV。

### 2. 跑一张图，再跑全部基线

~~~sh
python Astar.py --reference-map --no-show --save demo
python Astar.py --no-show
~~~

第一条命令生成 `demo/reference_map.png` 和 `demo/reference_map_dijkstra.png`。示例允许走对角线，两条路径各走 48 步。斜走一步的代价是 √2，不能直接把 48 当成总距离。

第二条命令改用四邻域。找到 `search/warehouse`，应看到 382 步。再找 `search/sealed_rooms`，应看到 No path。后者的房间被隔开，正确报告无解也算通过。

### 3. 检查一个车位

~~~sh
python visualize_map.py maps/graded/parallel_hard.json --save scene.png
python -m parking.scene
~~~

打开 scene.png 查看起点、终点和邻车。第二条命令单独检查原有的六个场景。关注 `occupied_goal` 的两个字段，`inside=True` 表明车身在车位里，`goal=['occupied_slot']` 表明同一位置已有一辆车。只判断车辆四角入位，会把这次碰撞判成成功。

想换地图，可以把 parallel_hard 替换为 angled_medium 或 perpendicular_easy。下面的尺寸以米为单位。

|几何条件|简单|中等|困难|
|---|---:|---:|---:|
|车位宽|3.10|2.75|2.45|
|垂直及斜列车位长|5.8|5.5|5.2|
|垂直及斜列通道宽|8.5|7.4|6.5|
|平行车位长|8.2|7.3|6.6|
|平行通道宽|5.6|4.8|4.1|
|车位边缘与邻车的间距|1.0|0.5|0.2|

九张地图按几何空间分级。回放时后轴每步最多前进或后退 2.5 cm，逐点检查旋转矩形车身、障碍和边界。[查看采样记录](results/graded.txt)。离散检查仍有漏检采样点之间碰撞的可能。

<details>
<summary>如何修改地图并保留原始样例？</summary>

复制 [困难平行车位](maps/graded/parallel_hard.json) 到仓库根目录并命名为 my_case.json。修改 start_rear_axle_pose 时，x、y 指后轴中心，yaw 单位为度。target_slot.center 指车位几何中心，parking_heading 指最终车头朝向。运行 `python visualize_map.py my_case.json --save mine.png` 查看布局，再运行以下命令检查两端。

~~~sh
python -c "from pathlib import Path; from parking.scene import audit; print(audit(Path('my_case.json')))"
~~~

两端都无碰撞仍需验证中间动作。修改副本不会自动生成新轨迹。`python -m parking.suite` 会覆盖 maps/graded 的九个标准 JSON，`python -m parking.preview` 会重建总览。

</details>

## 第二部分 · 为什么这样选算法

### 怎样决定下一个要探索的位置？

假设车库出口在东边 6 格、北边 4 格。四邻域每次只能横移或纵移一格。空地上至少走 10 步，有墙时只会更长。A* 用这个下界估计剩余代价，优先尝试看起来更有希望的路线。

|策略|如何取出下一点|适合的任务|代价与限制|
|---|---|---|---|
|BFS|先进先出，逐层扩展|每步等价时找最少步数，生成参考答案|无法直接表达不同边代价|
|Dijkstra|优先取累计代价 g 最小的点|代价非负，或需要从目标向外计算整张距离图|搜索单个目标时可能向无关方向扩展|
|A*|优先取 g + h 最小的点|目标明确且有有效的剩余代价下界|要计算 h，复杂障碍会削弱估计效果|

令水平、垂直距离分别为 dx、dy，均取绝对值。令 h 为零，A* 就按 Dijkstra 的规则排序。本项目还比较两种非零估计。

- **曼哈顿距离**取 dx + dy。上例得到 10，恰好是四邻域空地图代价。
- **Octile 距离**取 max(dx,dy) + (√2 − 1) × min(dx,dy)。上例约为 7.66，相当于走 4 次斜线和 2 次直线。原 A* 默认用它，以兼容八邻域。

四邻域中两者都不会高估，曼哈顿距离更贴近允许的动作。若允许代价为 √2 的对角移动，曼哈顿距离可能高估，不能直接沿用它来保证最优性。另一个容易忽略的细节是，多个节点可能有相同的 g + h。本项目按入队顺序打破平局，估计更紧也可能扩展许多并列节点。

### 为什么还要做 Hybrid A*？

栅格上的直角转弯只要两格都空就可以通过。这里的车轴距为 2.8 m，最大前轮转角为 30°，后轴最小转弯半径约为 2.8 / tan(30°) = 4.85 m。车头还有前悬，后轴绕过柱子时，车头仍可能扫到它。

|待验证的设计选择|解决的问题|需要付出的代价|
|---|---|---|
|Hybrid A* 对比二维 A*|保留连续位置和航向，按转角和前后挡生成圆弧或直线，再用离散索引合并相近状态|增加航向维度，分辨率过粗可能丢掉可行路径|
|Reeds–Shepp 对比 Dubins|两者都限制曲率，前者还允许倒车，适合需要换挡的末端连接|候选路径仍须逐段验碰，最短距离也未必对应最少换挡|
|矩形车身对比单圆包络|能表达车头、车尾与窄车位边线的相对位置，减少外接圆造成的误拒|每个姿态要测试更多投影轴|
|Pure Pursuit + PID 对比 MPC|分开观察横向跟踪和纵向速度误差，便于先建立可解释的闭环基线|前视距离和换挡逻辑需要调试，联合处理约束的能力有限|

扩展实验已实现加权 Hybrid A* 和矩形检测。[车辆几何与积分推导](docs/model.md) 给出公式和代码对应关系。其余规划及控制方案仍需实验验证。

<a id="experiments"></a>

## 第三部分 · 对比实验与复现

**在这 14 张四邻域地图上，BFS 用时最短，曼哈顿 A* 的扩展总次数最少。** 四种配置都正确处理了 12 张可达图和 2 张无解图。选算法时要同时看每次扩展的成本和扩展次数。

|配置|正确地图数|扩展次数合计|各图耗时中位数之和|
|---|---:|---:|---:|
|BFS|14/14|542,870|1.597 s|
|Dijkstra|14/14|542,870|21.943 s|
|A* · Octile|14/14|530,766|24.053 s|
|A* · 曼哈顿|14/14|511,773|21.518 s|

![按地图比较四种配置的扩展次数，左右两组横轴刻度不同](results/grid_comparison.png)

### 如何解读结果

1. **同样的扩展次数，运行时间为什么差这么多？** BFS 与 Dijkstra 在等代价图上按相同层次展开。这里 BFS 使用双端队列和整数坐标，Dijkstra 使用堆、NumPy 坐标转换和逐边距离计算。计时同时反映实现开销，不能把两者的时间比当成普遍加速倍数。
2. **启发函数何时有用？** 对比同一 A* 实现，只将 Octile 换成曼哈顿距离，总扩展次数减少 18,993 次，约 3.58%。与 Dijkstra 相比，曼哈顿 A* 在 rooms 上从 38,755 降到 31,648 次，而在 deep_backtrack 上仅从 21,597 降到 21,592 次。几何距离无法提前告诉算法哪条长走廊是死路。
3. **A* 会扩展更多吗？** 在无解的 split_maze 上，曼哈顿 A* 扩展 17,894 次，Dijkstra 为 17,853 次。当前代码会重复处理部分旧堆条目，统计量包含重复扩展。后续可以单独测试跳过过期条目的影响。

### 在自己的机器上复现

~~~sh
python benchmark.py --repeats 4 --out my_run.csv
python plot_benchmark.py my_run.csv
~~~

第一条命令打印分组摘要并生成逐次记录，第二条命令在同一目录生成 my_run.png。若只想确认流程可将次数改为 1。比较时先核对 valid、steps 和 expanded，再看本机耗时。

- **输入**为 [6 张迷宫](maps/mazes/manifest.json) 和 [8 张搜索图](maps/search/manifest.json)。四种配置共享起终点、邻居顺序、单位边代价和零膨胀半径。仅模拟点机器人。
- **计时**使用 perf_counter_ns，包含搜索和回溯，排除读图、校验和绘图。每图轮换运行顺序 4 次，共 224 条记录。先对每个地图和配置取 4 次中位数，再跨地图求和。扩展指取出节点后实际枚举邻居一次，不含终点。
- **验证**逐条检查起终点、越界、障碍、相邻步长和清单中的最短步数。无解时 steps 与 expected 均为空。任一记录不通过，脚本保存 CSV 后以失败状态退出。
- **环境**为 Windows、Intel Core Ultra 5 336H、Python 3.15.2、NumPy 2.5.5。运行期间另有本地测试，未隔离 CPU 负载，接近的耗时不宜据此排名。

[逐次原始数据](results/grid_comparison.csv) · [实验入口](benchmark.py) · [搜索实现](Astar.py) · [回归测试](tests/test_benchmark.py)

### 下一组实验如何判断泊车能力？

在九张分级地图上独立搜索，构造轨迹只用于地图验收。固定车型、碰撞规则、起点扰动、终点容差和时间预算，对比基础 Hybrid A*、加入 Reeds–Shepp 末端连接、再加入障碍启发的版本。记录成功率、耗时中位数和 P95、路径长度及换挡次数。超时和碰撞保留在失败分母中，另用 occupied_goal 检查错误接受。闭环阶段还需报告终点位置、航向和速度误差。该组实验尚无实测结果。

## 源码与许可

从 [车辆积分](parking/vehicle.py) 到 [场景检测](parking/scene.py)，再到 [地图构造与动作回放](parking/suite.py)，可沿这条顺序阅读。原参考地图复现 PythonRobotics 的示例，见 [上游 MIT 许可](third_party/PythonRobotics-LICENSE) 和 [贡献记录](DEVELOPMENT.md)。项目采用 [Apache 2.0 许可证](LICENSE)。
