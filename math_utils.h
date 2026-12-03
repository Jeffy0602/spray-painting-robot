#ifndef MATH_UTILS_H
#define MATH_UTILS_H

#include "calibration_types.h"

// 常量
#define M_PI 3.14159265358979323846
extern int error_T;

// 弧度转角度
double rad2deg(double rad);

// 角度转弧度
double deg2rad(double deg);

// 欧拉角(滚转, 俯仰, 偏航)转旋转矩阵 (Z-Y-X 顺序)
RotationMatrix euler_to_rot(double roll_deg, double pitch_deg, double yaw_deg);

// 旋转矩阵转置（对于正交矩阵，转置等于逆）
RotationMatrix transpose_rot(RotationMatrix rm);

// 旋转矩阵乘法
RotationMatrix multiply_rot(RotationMatrix a, RotationMatrix b);

// 旋转矩阵平均（简化版）
RotationMatrix average_rotations(RotationMatrix* rms, int n);

// 旋转矩阵乘以三维点
Point3D multiply_rot_point(RotationMatrix rm, Point3D p);

// 三维点减法
Point3D subtract_point(Point3D a, Point3D b);

// 三维点加法
Point3D add_point(Point3D a, Point3D b);

// 三维点除以标量
Point3D divide_point(Point3D p, double scalar);

// 将3x3旋转矩阵和3D平移向量组装成4x4齐次变换矩阵
TransformMatrix4x4 create_transform_matrix_4x4(RotationMatrix rot, Point3D trans);

RotationMatrix average_rotations_quaternion(RotationMatrix* rotations, int n);

// 旋转矩阵到欧拉角 (Z-Y-X顺序，即yaw-pitch-roll)
void rot_to_euler_zyx(RotationMatrix R, double* yaw_deg, double* pitch_deg, double* roll_deg);

// 打印欧拉角
void print_euler_angles(const char* name, RotationMatrix R);

//位置偏移误差计算函数
MountOffset calibrate_mount_offset(Point3D p_flange_base, Point3D p_gun_raw);

int calculate_transform_z_only(Point3D U_points[], Point3D B_points[], int num_points, Transform3D *transform);

void calculate_z_rotation_transform(Point3D U_points[], Point3D B_points[], int num_points, 
                                    double *best_angle, Point3D *best_translation, double *best_error);

double rotation_to_angle_z(RotationMatrix R);

RotationMatrix create_rotation_z(double angle_deg);

Transform calibrate_svd(Point3D* U_points, Point3D* B_points, int n);
#endif // MATH_UTILS_H