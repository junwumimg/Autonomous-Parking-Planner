
import cv2
import numpy as np

# 1. 标签实际边长，单位：米
tag_size = 0.10

# 2. 标签坐标系下的四个角点
# 顺序：左上、右上、右下、左下
object_points = np.array([
    [-tag_size / 2,  tag_size / 2, 0],
    [ tag_size / 2,  tag_size / 2, 0],
    [ tag_size / 2, -tag_size / 2, 0],
    [-tag_size / 2, -tag_size / 2, 0]
], dtype=np.float32)

# 3. 假设已经从 AprilTag 检测器获得四个角点
# 实际使用时需要确认检测器返回的角点顺序
image_points = np.array([
    [1200, 600],
    [1320, 610],
    [1310, 730],
    [1190, 720]
], dtype=np.float32)

# 4. 相机内参（仅为演示数据）
K = np.array([
    [2000, 0, 1920],
    [0, 2000, 1080],
    [0, 0, 1]
], dtype=np.float64)

# 5. 相机畸变参数（演示用零畸变）
D = np.zeros((5, 1), dtype=np.float64)

# 6. PnP 求解
success, rvec, tvec = cv2.solvePnP(
    object_points,
    image_points,
    K,
    D,
    flags=cv2.SOLVEPNP_IPPE_SQUARE
)

if success:
    # 7. 旋转向量转换为旋转矩阵
    R, _ = cv2.Rodrigues(rvec)

    print("Rotation Matrix:")
    print(R)

    print("Translation:")
    print(tvec)

    # 8. 计算重投影误差
    projected, _ = cv2.projectPoints(
        object_points, rvec, tvec, K, D
    )

    error = np.sqrt(np.mean(
        np.sum(
            (projected.reshape(4, 2) - image_points) ** 2,
            axis=1
        )
    ))

    print("Reprojection Error:", error, "pixels")
