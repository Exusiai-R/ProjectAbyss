import numpy as np

class ExtendedKalmanFilter:
    """
    基于 SMaRC 架构的 EKF 核心
    状态向量 x (12维): [x, y, z, roll, pitch, yaw, u, v, w, p, q, r]
    """
    def __init__(self, dim_x=12):
        self.dim_x = dim_x
        self.x = np.zeros((dim_x, 1))      # 状态估计值
        self.P = np.eye(dim_x) * 1.0       # 状态协方差矩阵 (不确定性)
        self.I = np.eye(dim_x)

    def predict(self, f_func, F_jacobian, Q, dt):
        """
        预测步 (基于先验物理模型推演未来)
        f_func: 运动学状态转移函数
        F_jacobian: 状态转移雅可比矩阵
        Q: 过程噪声协方差 (模型有多不准)
        """
        # 1. 预测下一时刻状态
        self.x = f_func(self.x, dt)
        # 2. 预测下一时刻协方差
        F = F_jacobian(self.x, dt)
        self.P = F @ self.P @ F.T + Q

    def update(self, z, h_func, H_jacobian, R):
        """
        更新步 (利用传感器纠错)
        z: 传感器实际测量值
        h_func: 观测函数 (从状态空间映射到观测空间)
        H_jacobian: 观测雅可比矩阵
        R: 测量噪声协方差 (传感器有多烂)
        """
        # 1. 计算预测的观测值
        z_pred = h_func(self.x)
        
        # 2. 计算残差 (创新)
        y = z - z_pred
        
        # 处理角度环绕问题 (例如 yaw 从 3.14 变成 -3.14)
        # 实际工业代码需要在这里对角度残差执行 wrap_to_pi

        # 3. 计算卡尔曼增益 K
        H = H_jacobian(self.x)
        S = H @ self.P @ H.T + R  # 创新协方差
        K = self.P @ H.T @ np.linalg.inv(S)

        # 4. 更新状态和协方差
        self.x = self.x + K @ y
        self.P = (self.I - K @ H) @ self.P