# 人工势场如何把障碍信息转成控制动作

Oussama Khatib（1986），[Real-Time Obstacle Avoidance for Manipulators and Mobile Robots](https://cs.stanford.edu/groups/manips/publications/pdfs/Khatib_1986_IJRR.pdf)。

**问题与方法**　机器人在运动中需要及时响应障碍。Khatib 在操作空间中构造目标吸引势和障碍排斥势，以势函数的负梯度驱动运动。障碍移动时，势场也可以随时间变化。

**优点与局限**　可以根据当前位置直接计算控制量，无需每一步重建整条路线。合力只包含局部信息，障碍附近的平衡点可能让机器人提前停下。

**项目对应**　本项目把合力方向转为差速车的目标航向，按车体表面净空计算斥力。检查 [U 形案例](../analysis/README.md) 时需要同时看合力大小和停车阈值，靠近障碍本身不足以解释停车。
