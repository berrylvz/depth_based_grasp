from Robotic_Arm.rm_robot_interface import *
import time

# 实例化RoboticArm类
arm = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
# 创建机械臂连接，打印连接id
handle = arm.rm_create_robot_arm("192.168.1.19", 8080)
# print(handle.id)

init_joint_pos = [1.6610000133514404, 84.41400146484375, -77.4280014038086, -2.815999984741211, -70.68000030517578, 89.62699890136719]
init_joint_pos = [-3.947999954223633, 87.58799743652344, -64.58799743652344, 3.7939999103546143, -108.41999816894531, 88.96099853515625]
right_write_params = rm_peripheral_read_write_params_t(1, 40000, 1)

print("move to init pos and open gripper")
print(arm.rm_movej(init_joint_pos, 20, 0, 0, 1))
print(arm.rm_write_single_register(right_write_params, 100))
time.sleep(1)

arm.rm_delete_robot_arm()
