# 自动泊车规划与控制仿真

[English](README.md) · [开发日志](DEVELOPMENT.md) · [任务清单](TASKS.md) · [原理](docs/model.md)

当前可运行二维搜索、车辆运动学和矩形碰撞验证。下图为构造的可行性样例，Hybrid A* 和闭环跟踪待实现。

![九张分级地图](maps/graded/overview.png)

在项目根目录运行，独立的 PNP.py 另需 OpenCV。本机可用 C:/micromamba/python.exe 替代 python。

~~~powershell
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python Astar.py --no-show
python -m parking.scene
python visualize_map.py maps/graded/parallel_hard.json --save scene.png
~~~

原有六张泊车地图保持不变。运行 python -m parking.suite 会重建 maps/graded 内的九张 JSON，python -m parking.preview 重建总览。蓝色为起始车身，绿色为目标，虚线为后轴轨迹，橙点为换挡位置。

|参数（米）|简单|中等|困难|
|---|---:|---:|---:|
|车位宽|3.10|2.75|2.45|
|垂直及斜列车位长|5.8|5.5|5.2|
|垂直及斜列通道宽|8.5|7.4|6.5|
|平行车位长|8.2|7.3|6.6|
|平行通道宽|5.6|4.8|4.1|
|目标位边缘至相邻车的间距（沿排列法向或平行车长轴）|1.0|0.5|0.2|

场景采用静态矩形障碍、平地和理想转向。难度按几何空间预分级，后续需用独立起点、搜索扩展数、换挡次数和成功率检验。禁止把构造动作输入待评价的规划器。
