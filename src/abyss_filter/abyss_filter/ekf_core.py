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
        self.min_covariance = 1e-9
        self.max_covariance = 1e6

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
        self.P = self._stabilize_covariance(F @ self.P @ F.T + Q)

    def update(self, z, h_func, H_jacobian, R, angle_indices=None):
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
        if angle_indices:
            for idx in angle_indices:
                y[idx, 0] = np.arctan2(np.sin(y[idx, 0]), np.cos(y[idx, 0]))

        # 3. 计算卡尔曼增益 K
        H = H_jacobian(self.x)
        S = H @ self.P @ H.T + R  # 创新协方差
        if not np.all(np.isfinite(S)):
            return False

        try:
            K = np.linalg.solve(S, H @ self.P).T
        except np.linalg.LinAlgError:
            K = self.P @ H.T @ np.linalg.pinv(S)

        # 4. 更新状态和协方差
        self.x = self.x + K @ y
        I_KH = self.I - K @ H
        self.P = self._stabilize_covariance(I_KH @ self.P @ I_KH.T + K @ R @ K.T)
        return np.all(np.isfinite(self.x))

    def _stabilize_covariance(self, P):
        if not np.all(np.isfinite(P)):
            return np.eye(self.dim_x) * self.max_covariance

        P = 0.5 * (P + P.T)
        try:
            eigvals, eigvecs = np.linalg.eigh(P)
            eigvals = np.clip(eigvals, self.min_covariance, self.max_covariance)
            P = (eigvecs * eigvals) @ eigvecs.T
        except np.linalg.LinAlgError:
            P = np.diag(np.clip(np.diag(P), self.min_covariance, self.max_covariance))

        return 0.5 * (P + P.T)
