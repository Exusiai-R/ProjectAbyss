import numpy as np
from math import copysign, sin, cos

def motion_function(x, dt):
    """
    非线性状态转移函数 f(x)
    输入: 当前状态 x = [x,y,z, phi,theta,psi, u,v,w, p,q,r]^T
    输出: 预测状态 x_next
    """
    phi, theta, psi = x[3,0], x[4,0], x[5,0]
    u, v, w = x[6,0], x[7,0], x[8,0]
    p, q, r = x[9,0], x[10,0], x[11,0]

    # 机体坐标系(Body) 到 大地坐标系(World) 的旋转矩阵 (ZYX 欧拉角)
    R_b2w = np.array([
        [cos(psi)*cos(theta), -sin(psi)*cos(phi)+cos(psi)*sin(theta)*sin(phi), sin(psi)*sin(phi)+cos(psi)*cos(phi)*sin(theta)],
        [sin(psi)*cos(theta), cos(psi)*cos(phi)+sin(phi)*sin(theta)*sin(psi), -cos(psi)*sin(phi)+sin(theta)*sin(psi)*cos(phi)],
        [-sin(theta),         cos(theta)*sin(phi),                            cos(theta)*cos(phi)]
    ])

    body_vel = np.array([[u], [v], [w]])
    world_vel = R_b2w @ body_vel

    # 欧拉角速率角速度转换矩阵 (简化近似)。pitch 接近 +-90deg 时 tan/cos
    # 会奇异，坏 IMU 姿态会把状态瞬间打飞，因此这里做最小分母保护。
    cos_theta = cos(theta)
    if abs(cos_theta) < 1e-3:
        cos_theta = copysign(1e-3, cos_theta if cos_theta != 0.0 else 1.0)
    tan_theta = sin(theta) / cos_theta
    T_rpy = np.array([
        [1, sin(phi)*tan_theta,     cos(phi)*tan_theta],
        [0, cos(phi),               -sin(phi)],
        [0, sin(phi)/cos_theta,     cos(phi)/cos_theta]
    ])
    
    body_rates = np.array([[p], [q], [r]])
    euler_rates = T_rpy @ body_rates

    # 预测下一时刻
    x_next = np.copy(x)
    x_next[0:3] += world_vel * dt  # 位置更新
    x_next[3:6] += euler_rates * dt # 姿态更新
    # 假设恒定速度/角速度模型 (加速度为0，靠观测更新拉回)
    # x_next[6:12] 保持不变
    return x_next

def motion_jacobian(x, dt):
    """
    雅可比矩阵 F = df/dx
    (为了性能，这里使用简化的单位矩阵+时间项，实际SMaRC会做严格的偏导数)
    """
    F = np.eye(12)
    F[0, 6] = dt; F[1, 7] = dt; F[2, 8] = dt
    F[3, 9] = dt; F[4, 10] = dt; F[5, 11] = dt
    return F
