from dora import Node
import pyarrow as pa
from Robotic_Arm.rm_robot_interface import *
import numpy as np
import cv2
import time
from scipy.spatial.transform import Rotation as R

# 相机在机械臂工作坐标系下的齐次矩阵
T_cam_work = np.array([[ 0.99626541, -0.00189474, -0.08632295, -0.18137702], 
                        [ 0.00235725, 0.99998341, 0.00525635, -0.97354842], 
                        [ 0.08631156, -0.0054402, 0.99625334, -1.51946556], 
                        [0, 0,0,1]])

# 相机坐标系到机械臂末端坐标系的旋转矩阵和平移向量（手眼标定得到）
rotation_matrix = np.array([[0.99626541, -0.00189474, -0.08632295], 
                            [0.00235725, 0.99998341, 0.00525635], 
                            [0.08631156, -0.0054402, 0.99625334]])
translation_vector = np.array([-0.18137702, -0.97354842, -1.51946556])

# 每个瓶子的抓取位置偏移（相对于tag中心）
bottle_offsets = {
    0: np.array([0.0, 0.0, -0.06]),
    1: np.array([0.0, 0.0, -0.01]),
    2: np.array([0.0, 0.0, 0.05]),
}

init_joint_pos = [-3.947999954223633, 87.58799743652344, -64.58799743652344, 3.7939999103546143, -108.41999816894531, 88.96099853515625]

final_pos = {
    0: np.array([0.023676, -0.122435, 0.500416, 2.749, -1.541, 0.288]), 
    1: np.array([0.023676, -0.182435, 0.500416, 2.749, -1.541, 0.288]),
    2: np.array([0.023676, -0.242435, 0.500416, 2.749, -1.541, 0.288]), 
}

arm = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
handle = arm.rm_create_robot_arm("192.168.1.19", 8080)
right_write_params = rm_peripheral_read_write_params_t(1, 40000, 1)

# 根据旋转矩阵和平移向量构造齐次矩阵
def hat_from_rt(R, t):
    hat = np.zeros((4, 4))
    hat[:3, :3] = R
    hat[:3, 3] = t.reshape(3)
    return hat

# 从齐次矩阵中分解出旋转矩阵和平移向量
def decompose_T(T):
    return T[:3, :3], T[:3, 3]

# 齐次矩阵求逆
def invert_T(T):
    R, t = decompose_T(T)
    R_inv = R.T
    t_inv = -R_inv @ t
    return hat_from_rt(R_inv, t_inv)

# 计算tag在机械臂末端坐标系下的旋转矩阵和平移向量
def compute_bottle_in_ee(R_EC, t_EC, pose_R, pose_t):
    T_E_C = hat_from_rt(R_EC, t_EC)

    T_C_bottle = hat_from_rt(pose_R, pose_t)
    T_E_bottle = T_E_C @ T_C_bottle
    R_E_bottle, t_E_bottle = decompose_T(T_E_bottle)
    return R_E_bottle, t_E_bottle

def grasp(bottle_id, XYZ):
    # 获取当前机械臂状态
    error_code, curr_state = arm.rm_get_current_arm_state()
    curr_joint = curr_state['joint']

    T_cam_bottle = hat_from_rt(np.eye(3), np.array(XYZ).reshape(3,1))
    # 计算bottle在机械臂工作坐标系下的齐次矩阵
    T_work_bottle = np.linalg.inv(T_cam_work) @ T_cam_bottle
    # 计算bottle在机械臂末端坐标系下的位置和姿态
    _, obj_pose_workframe = compute_bottle_in_ee(rotation_matrix, translation_vector, np.eye(3), np.array(XYZ).reshape(3,1))
    # 当前关节位姿+tag在机械臂末端坐标系下的位置和姿态，计算目标位姿在机械臂基座坐标系下的位置和姿态
    algo_handle = Algo(rm_robot_arm_model_e.RM_MODEL_RM_65_E, rm_force_type_e.RM_MODEL_RM_B_E)
    target_pose_baseframe = algo_handle.rm_algo_cartesian_tool(curr_joint, obj_pose_workframe[0], obj_pose_workframe[1], obj_pose_workframe[2])
    
    # 一些位置微调
    target_pose_baseframe[0] -= 0.05
    target_pose_baseframe[1] += 0.02
    target_pose_baseframe[2] += 0.05
    # target_pose_baseframe[:3] += bottle_offsets[bottle_id % 3]
    # 保持夹爪竖直向下抓取
    target_pose_baseframe[3:] = [-1.547, -0.006, -1.593]
    # 计算抓取点上方位置
    above_obj_pose_baseframe = target_pose_baseframe.copy()
    above_obj_pose_baseframe[0] -= 0.1

    print("move to above bottle: ", arm.rm_movej_p(above_obj_pose_baseframe, 20, 0, 0, 1))
    print("move to bottle: ", arm.rm_movel(target_pose_baseframe, 20, 0, 0, 1))
    print("close gripper: ", arm.rm_write_single_register(right_write_params, 0))
    print("move to above bottle: ", arm.rm_movel(above_obj_pose_baseframe, 20, 0, 0, 1))
    final_pos_bottle = final_pos[bottle_id % 3]
    above_final_pos = final_pos_bottle.copy()
    above_final_pos[0] -= 0.1
    print("move to final position: ", arm.rm_movej_p(above_final_pos, 20, 0, 0, 1))
    print("move to final position: ", arm.rm_movej_p(final_pos_bottle, 20, 0, 0, 1))
    print("open gripper: ", arm.rm_write_single_register(right_write_params, 100))
    print("move to init position: ", arm.rm_movej(init_joint_pos, 20, 0, 0, 1))
    return True


def main():
    node = Node()
    pa.array([])
    print("Move to init position")
    print(arm.rm_movej(init_joint_pos, 20, 0, 0, 1))
    print(arm.rm_write_single_register(right_write_params, 100))

    for event in node:
        if event["type"] == "INPUT" and event["id"] == "bottle_pos":
            value = event["value"].to_numpy(zero_copy_only=False)[0]
            bottle_id = value["bottle_id"]
            XYZ = np.array(value["XYZ"])

            print("grasping bottle:", bottle_id)
            result = grasp(bottle_id, XYZ)
            if result:
                print("Grasp succeeded.")
            else:
                print("Grasp failed.")
            node.send_output("finish", pa.array([]))

            
if __name__ == "__main__":
    try:
        main()
    finally:
        arm.rm_delete_robot_arm()
