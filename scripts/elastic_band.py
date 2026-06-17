"""
弹性带（Elastic Band）模块

本模块实现了一个虚拟的弹性带/弹簧系统，用于在 MuJoCo 仿真环境中
为机器人提供悬挂支撑力。主要用于防止机器人在仿真中摔倒或
提供重力补偿。

主要功能：
- 模拟弹簧或弹性绳的力学特性
- 在机器人躯干上方施加虚拟拉力
- 支持键盘交互调整弹性带参数

典型应用：
- 人形机器人站立平衡训练
- 步行算法开发时的防摔倒保护
- 机器人学习阶段的辅助支撑
"""

import mujoco
import numpy as np
from typing import Literal


class ElasticBand:
    """
    弹性带类 - 模拟虚拟悬挂系统
    
    该类实现了一个可以连接到机器人躯干的虚拟弹性带，
    提供类似弹簧或橡皮筋的拉力，用于支撑机器人或防止其摔倒。
    
    Attributes:
        stiffness (float): 弹性刚度系数，默认 300 N/m
        damping (float): 阻尼系数，默认 100 Ns/m
        point (np.ndarray): 弹性带固定端点的世界坐标，默认 [0, 0, 3]
        length (float): 弹性带自然长度，默认 0（原长）
        enable (bool): 是否启用弹性带
        property (str): 弹性带类型，'spring' 或 'elastic'
    """

    def __init__(self, property: Literal['spring', 'elastic'] = 'elastic', enable=True):
        """
        初始化弹性带
        
        Args:
            property: 弹性带类型
                - 'spring': 弹簧模式，始终产生力（拉伸和压缩）
                - 'elastic': 橡皮筋模式，仅在拉伸时产生力
            enable: 是否启用弹性带，默认 True
        """
        self.stiffness = 300  # 刚度系数 (N/m)
        self.damping = 100    # 阻尼系数 (Ns/m)
        self.point = np.array([0, 0, 3])  # 固定点坐标 (m)，位于机器人上方
        self.length = 0       # 自然长度 (m)，0 表示原长
        self.enable = enable  # 是否启用
        self.property = property  # 弹性带类型

    def Advance(self, x, dx):
        """
        计算弹性带施加在机器人上的力
        
        根据胡克定律计算弹性力，并考虑阻尼力。弹性力的方向
        始终指向固定点，大小与拉伸长度成正比。
        
        力学公式：
            F = k * (L - L0) - c * v
        其中：
            k: 刚度系数
            L: 当前距离
            L0: 自然长度
            c: 阻尼系数
            v: 沿弹性带方向的速度分量
        
        Args:
            x (np.ndarray): 机器人当前位置 [x, y, z]，通常是躯干质心
            dx (np.ndarray): 机器人当前速度 [vx, vy, vz]
        
        Returns:
            np.ndarray: 计算得到的力向量 [fx, fy, fz] (N)
        
        Note:
            - 弹簧模式：始终产生力（可拉伸可压缩）
            - 橡皮筋模式：仅在距离大于自然长度时产生拉力
        """
        # 计算从机器人位置到固定点的位移向量
        δx = self.point - x
        
        # 计算到固定点的距离
        distance = np.linalg.norm(δx)
        
        # 计算力的方向（单位向量，指向固定点）
        direction = δx / distance
        
        # 计算机器人沿弹性带方向的速度分量
        # 正值表示远离固定点，负值表示靠近固定点
        v = np.dot(dx, direction)
        
        if self.property == "spring":
            # 弹簧模式：始终产生力
            # F = k * (距离 - 自然长度) - c * 速度
            f = (self.stiffness *
                (distance - self.length) - self.damping * v) * direction
        else:
            # 橡皮筋模式：仅在拉伸时产生力
            if distance > self.length:
                # 距离大于自然长度，产生拉力
                f = (self.stiffness * (distance - self.length) - self.damping * v) * direction
            else:
                # 距离小于等于自然长度，不产生力（橡皮筋松弛）
                f = np.zeros_like(direction)
        
        return f

    def MujuocoKeyCallback(self, key):
        """
        MuJoCo 查看器键盘回调函数
        
        处理键盘输入以交互式调整弹性带参数。
        该函数会被注册到 MuJoCo 查看器的键盘回调中。
        
        键盘映射：
            ↑ (上箭头): 减小弹性带自然长度 0.1m（增加拉力）
            ↓ (下箭头): 增加弹性带自然长度 0.1m（减小拉力）
            ESC: 切换弹性带启用/禁用状态
        
        Args:
            key (int): GLFW 键盘按键代码
        
        Note:
            - 减小长度会使弹性带拉得更紧，提供更大的向上拉力
            - 增大长度会使弹性带变松，减小拉力
            - 可用于在仿真运行时动态调整支撑力度
        """
        glfw = mujoco.glfw.glfw
        if key == glfw.KEY_UP:
            # 上箭头：减小长度，增加拉力
            self.length -= 0.1
        if key == glfw.KEY_DOWN:
            # 下箭头：增加长度，减小拉力
            self.length += 0.1
        if key == glfw.KEY_ESCAPE:
            # ESC：切换启用状态
            self.enable = not self.enable
