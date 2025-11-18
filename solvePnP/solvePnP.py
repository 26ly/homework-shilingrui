import cv2
import numpy as np
# 赛场坐标系3D点
object_points = np.array([
    [17.45877, -4.22194, 0.4],  
    [17.85, -9.45271, 0.4],     
    [24.33395, -3.95052, 0.73188],
    [18.91038, -10.8, 0.8],       
    [9.535, -6.06409, 0.0],      
    [9.535, -8.93591, 0.0],    
    [14.17481, -10.0, 0.47836]    
], dtype=np.float32)

# 相机内参矩阵
camera_matrix = np.array([
    [4479.131275040303, 0, 1973.930688628363],
    [0, 4462.034355490826, 1641.077482676097],
    [0, 0, 1]
], dtype=np.float32)

dist_coeffs = None


image_points = []
image_path = "D:/文件/RM/photo.png" 
# 鼠标回调函数
def on_mouse_click(event, x, y, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN:
        cv2.circle(img_copy, (x, y), 5, (0, 0, 255), -1)
        cv2.putText(img_copy, f"({x},{y})", (x+10, y), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        cv2.imshow("Click 7 points (order as 3D)", img_copy)
        image_points.append([x, y])

img = cv2.imread(image_path)
if img is None:
    raise ValueError(f"图片读取失败！请检查路径：{image_path}")
img_copy = img.copy()

cv2.imshow("Click 7 points (order as 3D)", img_copy)
cv2.setMouseCallback("Click 7 points (order as 3D)", on_mouse_click)
print("请按以下顺序点击7个点，完成后按ESC键：")
print("1. Enemy_Center_high_left  2. Enemy_Center_high_right  3. Enemy_left_high")
print("4. Enemy_Hero_high         5. mineral_left             6. mineral_right")
print("7. Enemy_slope")

# 等待ESC退出
while True:
    key = cv2.waitKey(1) & 0xFF
    if key == 27:
        break
    if len(image_points) == 7:
        print("ESC键")
cv2.destroyAllWindows()

image_points = np.array(image_points, dtype=np.float32)

# 调用solvePnP
retval, rvec, tvec = cv2.solvePnP(
    objectPoints=object_points,
    imagePoints=image_points,
    cameraMatrix=camera_matrix,
    distCoeffs=dist_coeffs,
    flags=cv2.SOLVEPNP_ITERATIVE
)


# 旋转向量转旋转矩阵
r_matrix, _ = cv2.Rodrigues(rvec)

print(f"旋转向量 :\n{rvec}")
print(f"平移向量 ：\n{tvec}")
print(f"旋转矩阵 ：\n{r_matrix}")

# 构建4×4变换矩阵
rt_matrix = np.hstack((r_matrix, tvec)) 
matrix_44 = np.vstack((rt_matrix, [0, 0, 0, 1]))  
for row in matrix_44:
    print(f"[{row[0]:<12.6f} {row[1]:<12.6f} {row[2]:<12.6f} {row[3]:<12.6f}]")

