# 势场法何时会困住移动机器人

Yoram Koren、Johann Borenstein（1991），[Potential Field Methods and Their Inherent Limitations for Mobile Robot Navigation](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/borenstein_potential_field_limitations.pdf)。

**问题与方法**　作者结合几何分析与实验，区分局部极小陷阱、近距离障碍间无法通过、障碍附近振荡和狭窄通道中的振荡。

**优点与局限**　分类提供了可观察的诊断线索。同一种超时结果可能对应不同运动过程，几何形状本身不能确定具体控制器的故障机制。

**项目对应**　对 narrow_test_004 应先定位停车点与入口的相对位置，再检查末段速度。末十秒净位移很小也可能来自折返，需要结合完整轨迹和控制器日志判断。
