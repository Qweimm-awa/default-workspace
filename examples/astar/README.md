# A* 网格演示

下载 [astar-grid.html](astar-grid.html) 后用浏览器打开。用「下一步」查看当前展开的格子、待搜索格子和最终路径。用「上一步」回看。页面可以离线使用。

搜索代价为已经走过的距离 g，加上到终点的直线距离估计 h。演示允许相邻格之间斜向移动。

仿真中的 [Python 网格 A*](../../air-ground-sim/src/air_ground_sim/air_ground_sim/navigation.py) 用于小场景，[C++ Hybrid A*](../../air-ground-sim/src/air_ground_autoware) 用于两个仓库场景。
