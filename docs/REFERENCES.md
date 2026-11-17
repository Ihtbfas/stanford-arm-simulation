# 参考项目与使用边界

下列项目仅用于借鉴目录组织、测试习惯或机器人学主题。**不得直接复制其代码、课程作业文本、生成图片或动画**。

1. [GeraDrobierro/3dof-robot-manipulator-simulation](https://github.com/GeraDrobierro/3dof-robot-manipulator-simulation)  
   参考：将运动学计算、可视化和例程分开；不采用其具体 3DOF 实现。

2. [nilsuarasil/RobotKinematicsLab](https://github.com/nilsuarasil/RobotKinematicsLab)  
   参考：源代码、测试和文档相互配套；不采用其 UR5 模型参数与求解器代码。

3. [stenwire/jointspace](https://github.com/stenwire/jointspace)  
   参考：运动学、工作空间、雅可比与轨迹分开处理的思想；不引入其 Web 架构或具体实现。

4. [umerahmedbaig7/Robot-Motion-Planning-and-Control](https://github.com/umerahmedbaig7/Robot-Motion-Planning-and-Control)  
   参考：Stanford Arm 教学作业会涉及 FK、工作空间与轨迹；不能使用其完整 Notebook、报告和成品图表。

5. [petercorke/robotics-toolbox-python](https://github.com/petercorke/robotics-toolbox-python)  
   参考：经典 Stanford 机器人 RRPRRR 结构及运动学背景；核心程序不把工具箱 Stanford 模型当作运行依赖。

## P0 实际采纳的运动学资料

- Stanford Engineering Everywhere，CS223A，[Kinematics-2 讲义](https://see.stanford.edu/materials/aiircs223a/handout3_Kinematics-2.pdf)，访问日期 2026-11-17。PDF 第 4 页定义改进 DH `Rx(alpha_(i-1)) Tx(a_(i-1)) Rz(theta_i) Tz(d_i)`，第 6～7 页列出 Stanford Scheinman Arm 参数表。本项目只据此选坐标系和 DH 拓扑。
- 基座高 0.35 m、肩偏置 0.15 m、工具长 0.12 m，以及全部限位和参考伸长为**本项目自行选定的教学参数**；不声称来自讲义或历史实机标定。
- 本次 P0 没有使用上述 GitHub 工程源码、现成模型、报告或图像。运动学和测试在本仓库内实现，独立验证见 [MODEL.md](MODEL.md)。

引用开源项目不意味着其采用相同参数，也不意味着它是本项目实际算法来源。

## P3 原理参考

- Lynch 与 Park，Modern Robotics，[3.2.2 Angular Velocities](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-2-angular-velocities/)，用于核对 `Rdot R^T` 的世界角速度表达。
- 同教材 [5.3 Singularities](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-3-singularities/)，用于秩亏与瞬时运动方向损失的概念。访问日期 2026-11-17。
- P3 实现使用本项目的几何速度顺序 `[v_tcp;omega_world]`，不直接套用其他螺旋 twist 排序；雅可比列由 P0 zi/oi 自行构造，未调用教材代码或外部机器人工具箱。
