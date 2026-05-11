import numpy as np

# --- 深度计观测 ---
def h_depth(x):
    # 深度计只测量 z 轴位置
    return np.array([[x[2, 0]]])

def H_jac_depth(x):
    # z 相对于 12维状态 的雅可比
    H = np.zeros((1, 12))
    H[0, 2] = 1.0
    return H

# --- IMU 姿态与角速度观测 ---
def h_imu(x):
    # IMU 提供 roll, pitch, yaw 和 p, q, r
    return np.array([[x[3,0]], [x[4,0]], [x[5,0]], [x[9,0]], [x[10,0]], [x[11,0]]])

def H_jac_imu(x):
    H = np.zeros((6, 12))
    H[0,3] = 1.0; H[1,4] = 1.0; H[2,5] = 1.0
    H[3,9] = 1.0; H[4,10] = 1.0; H[5,11] = 1.0
    return H