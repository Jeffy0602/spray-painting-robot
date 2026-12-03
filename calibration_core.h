#ifndef CALIBRATION_CORE_H
#define CALIBRATION_CORE_H

#include "calibration_types.h"

// 在已知旋转矩阵的情况下，求解平移向量 t = P_B - R * P_U (最小二乘解)
Point3D calculate_translation(RotationMatrix R, Point3D* P_B, Point3D* P_U, int n);

// 使用标定好的矩阵进行实时位姿转换
// Pose transform_pose(Point3D pos_U, RotationMatrix rot_U, Transform T_BU);

// 核心标定函数：分开求解旋转和平移，返回从 U 到 B 的4x4齐次变换矩阵
TransformMatrix4x4 calibrate_B2U_separate(int num_points, Pose* robot_poses_B, Pose* spray_poses_U,Pose* calibrate_shijiao ,Pose* calibrate_imu ,TransformMatrix4x4* calibrate_shijiao_1,TransformMatrix4x4* calibrate_imu_1);

// 使用4x4齐次变换矩阵进行实时位姿转换
Pose transform_pose_with_matrix_4x4(Point3D pos_U, RotationMatrix rot_U, TransformMatrix4x4 T_BU ,RotationMatrix calibrate_shijiao , RotationMatrix calibrate_imu , double yaw_off,double t_L[3],double t_NS[3]);

#endif // CALIBRATION_CORE_H