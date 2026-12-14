# 规划地图

[English](README.md) · **简体中文** · [项目首页](../README.zh-CN.md)

这些地图均为可复现的合成场景。请在仓库根目录运行命令。生成器会覆盖对应的地图、预览或结果，修改前请另存副本。

## 栅格搜索

search 下的 txt 文件用 # 表示障碍，用 . 表示空闲。从 [清单](search/manifest.json) 读取起终点。[x, y] 中 x 是列，y 是行，数组用 grid[y, x] 访问。预览把首行画在底部。

bfs_4_steps 是四邻域等价移动的最短步数，null 表示不可达。八邻域比较需要使用相同的斜向代价和禁止穿角规则重新计算参考值。

## 原始泊车图

parking 下的 JSON 使用局部笛卡尔坐标，单位为米和度。墙、柱、岛和车辆均为旋转矩形。aisle 用于标记通道，碰撞以实际障碍和边界为准。occupied_goal 是目标被占用的反例。这批原始场景没有经过验证的 Hybrid A* 参考轨迹。

~~~sh
python visualize_map.py maps/parking/angled_garage.json
python maps/build_map_suite.py
~~~

## 高难度迷宫

mazes 沿用相同栅格格式。[清单](mazes/manifest.json) 包含种子、端点和四邻域 BFS 距离。可解场景选择距起点最远的可达格，split_maze 由贯通墙隔开。运行 `python maps/build_mazes.py` 可重建迷宫。

## 分级与高密度场景

- graded 的九张 JSON 覆盖垂直、斜列和平行三种类型，每类三级。overview.png 展示构造的回放动作。
- dense 的九张 JSON 是双排车辆与细柱的局部泊车图。另有三张 512 × 512 的 NumPy 栅格，每格 0.25 m，0 为空闲，1 为占用。加载后仍需按实验规则膨胀障碍。
- 查看 [实验报告](../docs/extensions.md) 以区分几何回放、通道搜索和 Hybrid A* 轨迹。

~~~sh
python -m parking.suite
python -m parking.preview
python -m extensions.dense
python -m extensions.dense_preview
~~~
