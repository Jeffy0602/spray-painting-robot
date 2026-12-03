

#include "calibration_core.h"
#include "math_utils.h"
#include <stdlib.h>
#include <stdio.h>
#include "log.h"
 
// typedef struct {
//     Transform T;
//     PointError* errors;
//     double avg_error;
//     double max_error;
//     int max_error_point;
//     double rmse;
// } CalibrationResult;

Point3D calculate_translation(RotationMatrix R, Point3D* P_B, Point3D* P_U, int n) {
    Point3D t_avg = {0};
    for (int i = 0; i < n; i++) {
        Point3D rotated_P_U = multiply_rot_point(R, P_U[i]);
        Point3D t_i = subtract_point(P_B[i], rotated_P_U);
        t_avg = add_point(t_avg, t_i);
    }
    t_avg = divide_point(t_avg, n);
    return t_avg;
}

// void display_calibration_result(CalibrationResult result, Point3D* U_points, Point3D* B_points, int n) {
//     printf("\n=== 标定结果 ===\n");
    
//     // 计算欧拉角
//     double roll, pitch, yaw;
//     rotation_to_euler(result.T.R, &roll, &pitch, &yaw);
    
//     printf("旋转矩阵 R:\n");
//     printf("[%10.6f, %10.6f, %10.6f]\n", 
//            result.T.R.m[0][0], result.T.R.m[0][1], result.T.R.m[0][2]);
//     printf("[%10.6f, %10.6f, %10.6f]\n", 
//            result.T.R.m[1][0], result.T.R.m[1][1], result.T.R.m[1][2]);
//     printf("[%10.6f, %10.6f, %10.6f]\n", 
//            result.T.R.m[2][0], result.T.R.m[2][1], result.T.R.m[2][2]);
    
//     printf("\n欧拉角（ZYX顺序）:\n");
//     printf("  绕X轴旋转 (Roll):  %7.2f°\n", roll);
//     printf("  绕Y轴旋转 (Pitch): %7.2f°\n", pitch);
//     printf("  绕Z轴旋转 (Yaw):   %7.2f°\n", yaw);
    
//     printf("\n平移向量 t:\n");
//     printf("  X = %10.3f mm\n", result.T.t.x);
//     printf("  Y = %10.3f mm\n", result.T.t.y);
//     printf("  Z = %10.3f mm\n", result.T.t.z);
    
//     printf("\n变换公式:\n");
//     printf("  Bx = %.6f * Ux + %.6f * Uy + %.6f * Uz + %.3f\n",
//            result.T.R.m[0][0], result.T.R.m[0][1], result.T.R.m[0][2], result.T.t.x);
//     printf("  By = %.6f * Ux + %.6f * Uy + %.6f * Uz + %.3f\n",
//            result.T.R.m[1][0], result.T.R.m[1][1], result.T.R.m[1][2], result.T.t.y);
//     printf("  Bz = %.6f * Ux + %.6f * Uy + %.6f * Uz + %.3f\n",
//            result.T.R.m[2][0], result.T.R.m[2][1], result.T.R.m[2][2], result.T.t.z);
    
//     printf("\n精度统计:\n");
//     printf("  平均误差: %8.3f mm\n", result.avg_error);
//     printf("  RMSE:     %8.3f mm\n", result.rmse);
//     printf("  最大误差: %8.3f mm (点 %d)\n", result.max_error, result.max_error_point);
    
//     printf("\n各点误差详情:\n");
//     printf("点ID | U点                | B点(实际)        | B点(预测)         | 误差(mm) | 相对误差(%%)\n");
//     printf("-----|--------------------|------------------|------------------|----------|------------\n");
    
//     for (int i = 0; i < n; i++) {
//         Point3D predicted;
//         predicted.x = result.T.R.m[0][0] * U_points[i].x + result.T.R.m[0][1] * U_points[i].y + result.T.R.m[0][2] * U_points[i].z + result.T.t.x;
//         predicted.y = result.T.R.m[1][0] * U_points[i].x + result.T.R.m[1][1] * U_points[i].y + result.T.R.m[1][2] * U_points[i].z + result.T.t.y;
//         predicted.z = result.T.R.m[2][0] * U_points[i].x + result.T.R.m[2][1] * U_points[i].y + result.T.R.m[2][2] * U_points[i].z + result.T.t.z;
        
//         printf("%4d | (%6.1f,%6.1f,%6.1f) | (%6.1f,%6.1f,%6.1f) | (%6.1f,%6.1f,%6.1f) | %7.2f | %6.2f\n",
//                i,
//                U_points[i].x, U_points[i].y, U_points[i].z,
//                B_points[i].x, B_points[i].y, B_points[i].z,
//                predicted.x, predicted.y, predicted.z,
//                result.errors[i].magnitude,
//                result.errors[i].relative_error);
//     }
// }


static Transform calibrate_B2U_separate_internal(int num_points, Pose* robot_poses_B, Pose* spray_poses_U ,Pose* calibrate_shijiao ,Pose* calibrate_imu) {
    Transform T = {0};
    error_T = 0;
    double best_angle;
    Point3D best_translation;
    double best_error;

    double best_angle_1;
    Point3D best_translation_1;
    double best_error_1;
    double yaw_shijiao,pitch_shijiao,roll_shijiao =0.0;
    // Transform fix ={0};
    
    printf("=== 开始标定计算 ===\n");
    
    if (num_points <= 0 || !robot_poses_B || !spray_poses_U) {
        T.rot = euler_to_rot(0, 0, 0);
        T.trans = (Point3D){0};
        error_T = error_T + 1;
        return T;
    }

    // --- 步骤 1: 求解平移向量 t_BU（仅用后6个点）---
    printf("阶段1: 计算平移向量 t_BU (使用点6-11)\n");
    int trans_count = 6; 
    Point3D* P_B = (Point3D*)malloc(trans_count * sizeof(Point3D));
    Point3D* P_U = (Point3D*)malloc(trans_count * sizeof(Point3D));
    
    if (!P_B || !P_U) {
        error_T = error_T + 3;
        if (P_B) free(P_B);
        if (P_U) free(P_U);
        return T;
    }
    
    for (int i = 0; i < trans_count; i++) {
        // 取点6-11（索引6到11）
        int idx = i + 6;
        P_B[i] = robot_poses_B[idx].pos; 
        P_U[i] = spray_poses_U[idx].pos;
        
        printf("点%d: P_B=(%.1f,%.1f,%.1f), P_U=(%.1f,%.1f,%.1f)\n", 
               idx, P_B[i].x, P_B[i].y, P_B[i].z, 
               P_U[i].x, P_U[i].y, P_U[i].z);
    }
    Transform fix = calibrate_svd(P_U, P_B, 6);
    rot_to_euler_zyx(fix.rot,&yaw_shijiao,&pitch_shijiao,&roll_shijiao);
    calibrate_shijiao->rot = fix.rot;
    calibrate_shijiao->pos = fix.trans;
    // best_angle = yaw_shijiao - 161;
    best_angle = -90;
     printf("最小二乘法优化的旋转角度: %.2f度\n", best_angle);
    calibrate_imu->rot = create_rotation_z(best_angle);
    T.trans = fix.trans;
    printf("平移向量计算完成: t_BU=(%.1f,%.1f,%.1f)\n", 
           T.trans.x, T.trans.y, T.trans.z);


    // --- 步骤 2: 求解旋转矩阵 R_BU（仅用前6个点）---
    printf("阶段2: 计算旋转矩阵 R_BU (使用点0-5)\n");
    int rot_count = 6; // 阶段1的标定点数量
    RotationMatrix* R_diffs_0 = (RotationMatrix*)malloc(rot_count * sizeof(RotationMatrix));
    RotationMatrix* R_diffs = (RotationMatrix*)malloc(rot_count * sizeof(RotationMatrix));
    if (!R_diffs) {
        error_T = error_T + 2;
        return T;
    }
	
    for (int i = 0; i < rot_count; i++) {
        RotationMatrix R_U_TO_B_inv = transpose_rot(calibrate_imu->rot);
        R_diffs_0[i] = multiply_rot(R_U_TO_B_inv,robot_poses_B[i].rot);
        RotationMatrix R_U_inv = transpose_rot(spray_poses_U[i].rot);
        R_diffs[i] = multiply_rot(R_U_inv,R_diffs_0[i]);
        printf("点%d: R_B × R_U^T 计算完成\n", i);
    }
    T.rot = average_rotations_quaternion(R_diffs, rot_count);
    printf("旋转矩阵平均完成\n");
    free(R_diffs);


    free(R_diffs_0);
    free(P_B);
    free(P_U);
    
    printf("=== 标定计算完成 ===\n");
    return T;
}

// 新的公开函数，返回4x4矩阵
TransformMatrix4x4 calibrate_B2U_separate(int num_points, Pose* robot_poses_B, Pose* spray_poses_U,Pose* calibrate_shijiao ,Pose* calibrate_imu ,TransformMatrix4x4* calibrate_shijiao_1,TransformMatrix4x4* calibrate_imu_1) {
    Transform T_separate = calibrate_B2U_separate_internal(num_points, robot_poses_B, spray_poses_U,calibrate_shijiao,calibrate_imu);
    *calibrate_shijiao_1 = create_transform_matrix_4x4(calibrate_shijiao->rot,calibrate_shijiao->pos);
    *calibrate_imu_1 = create_transform_matrix_4x4(calibrate_imu->rot,calibrate_imu->pos);
    return create_transform_matrix_4x4(T_separate.rot, T_separate.trans);
}

Pose transform_pose_with_matrix_4x4_1(Point3D pos_U, RotationMatrix rot_U, TransformMatrix4x4 T_BU ,RotationMatrix calibrate_shijiao , RotationMatrix calibrate_imu,double yaw_off) { 
    Pose pose_B;
    double yaw,pitch,roll = 0;
    // 1. 姿态转换 (R_B = R_BU * R_U)
    rot_to_euler_zyx(rot_U,&yaw,&pitch,&roll);
    yaw=yaw-yaw_off;
    if (yaw<-180)
    {
        yaw=yaw+360;
    }
    else if (yaw>180)
    {
        yaw = yaw-360;
    }
    rot_U = euler_to_rot(roll,pitch,yaw);
      pose_B.rot = multiply_rot(calibrate_imu, rot_U);
      // 从4x4矩阵中提取旋转部分
    RotationMatrix R_BU;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            R_BU.data[i][j] = T_BU.data[i][j];
        }
    }
    pose_B.rot = multiply_rot(pose_B.rot, R_BU);
 
    // 可以用矩阵乘法实现: [P_B.x; P_B.y; P_B.z; 1] = T_BU * [P_U.x; P_U.y; P_U.z; 1]
    pose_B.pos.x = calibrate_shijiao.data[0][0] * pos_U.x + calibrate_shijiao.data[0][1] * pos_U.y + calibrate_shijiao.data[0][2] * pos_U.z + T_BU.data[0][3];
    pose_B.pos.y = calibrate_shijiao.data[1][0] * pos_U.x + calibrate_shijiao.data[1][1] * pos_U.y + calibrate_shijiao.data[1][2] * pos_U.z + T_BU.data[1][3];
    pose_B.pos.z = calibrate_shijiao.data[2][0] * pos_U.x + calibrate_shijiao.data[2][1] * pos_U.y + calibrate_shijiao.data[2][2] * pos_U.z + T_BU.data[2][3];
    // pose_B.pos.x = calibrate_shijiao.data[0][0] * pos_U.x + fix_1.data[0][1] * pos_U.y + fix_1.data[0][2] * pos_U.z + T_BU.data[0][3];
    // pose_B.pos.y = fix_1.data[1][0] * pos_U.x + fix_1.data[1][1] * pos_U.y + fix_1.data[1][2] * pos_U.z + T_BU.data[1][3];
    // pose_B.pos.z = fix_1.data[2][0] * pos_U.x + fix_1.data[2][1] * pos_U.y + fix_1.data[2][2] * pos_U.z + T_BU.data[2][3];
    return pose_B;
}

Pose transform_pose_with_matrix_4x4_2(Point3D pos_U, RotationMatrix rot_U, TransformMatrix4x4 T_BU ,RotationMatrix calibrate_shijiao , RotationMatrix calibrate_imu,double yaw_off) { 
    Pose pose_B;
    double yaw,pitch,roll = 0;
    //固定偏移系数
//	double t_NS[3]={0,107.226,123.03};
	double t_NS[3]={0,107.226,155.03};
	// 1. 姿态转换 (R_B = R_BU * R_U)
    rot_to_euler_zyx(rot_U, &yaw, &pitch, &roll);
//  printf("%.3f ,%.3f , %.3f\n",roll,pitch,yaw);
    yaw=yaw-yaw_off;
    if (yaw<-180)
    {
        yaw=yaw+360;
    }
    else if (yaw>180)
    {
        yaw = yaw-360;
    }
	
    rot_U = euler_to_rot(roll,pitch,yaw);
    pose_B.rot = multiply_rot(calibrate_imu, rot_U);
    //旋转偏移补偿
    double t_NS_B[3];
    t_NS_B[0] = pose_B.rot.data[0][0]*t_NS[0] + pose_B.rot.data[0][1]*t_NS[1] + pose_B.rot.data[0][2]*t_NS[2];
    t_NS_B[1] = pose_B.rot.data[1][0]*t_NS[0] + pose_B.rot.data[1][1]*t_NS[1] + pose_B.rot.data[1][2]*t_NS[2];
    t_NS_B[2] = pose_B.rot.data[2][0]*t_NS[0] + pose_B.rot.data[2][1]*t_NS[1] + pose_B.rot.data[2][2]*t_NS[2];
//    printf("%.3f ,%.3f , %.3f\n",t_NS_B[0],t_NS_B[1],t_NS_B[2]);
      // 从4x4矩阵中提取旋转部分
    RotationMatrix R_BU;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            R_BU.data[i][j] = T_BU.data[i][j];
        }
    }
    pose_B.rot = multiply_rot(pose_B.rot, R_BU);
 
    // 可以用矩阵乘法实现: [P_B.x; P_B.y; P_B.z; 1] = T_BU * [P_U.x; P_U.y; P_U.z; 1]
    pose_B.pos.x = calibrate_shijiao.data[0][0] * pos_U.x + calibrate_shijiao.data[0][1] * pos_U.y + calibrate_shijiao.data[0][2] * pos_U.z + T_BU.data[0][3] + t_NS_B[0];
    pose_B.pos.y = calibrate_shijiao.data[1][0] * pos_U.x + calibrate_shijiao.data[1][1] * pos_U.y + calibrate_shijiao.data[1][2] * pos_U.z + T_BU.data[1][3] + t_NS_B[1];
    pose_B.pos.z = calibrate_shijiao.data[2][0] * pos_U.x + calibrate_shijiao.data[2][1] * pos_U.y + calibrate_shijiao.data[2][2] * pos_U.z + T_BU.data[2][3] + t_NS_B[2];
    // pose_B.pos.x = calibrate_shijiao.data[0][0] * pos_U.x + fix_1.data[0][1] * pos_U.y + fix_1.data[0][2] * pos_U.z + T_BU.data[0][3];
    // pose_B.pos.y = fix_1.data[1][0] * pos_U.x + fix_1.data[1][1] * pos_U.y + fix_1.data[1][2] * pos_U.z + T_BU.data[1][3];
    // pose_B.pos.z = fix_1.data[2][0] * pos_U.x + fix_1.data[2][1] * pos_U.y + fix_1.data[2][2] * pos_U.z + T_BU.data[2][3];
    return pose_B;
}

Pose transform_pose_with_matrix_4x4(Point3D pos_U, RotationMatrix rot_U, TransformMatrix4x4 T_BU ,RotationMatrix calibrate_shijiao , RotationMatrix calibrate_imu,double yaw_off,double t_L[3],double t_NS[3]) { 
    Pose pose_B;
    double yaw,pitch,roll = 0;
	DBG("t_L[%llf][%llf][%llf]\n", t_L[0],t_L[1],t_L[2]);
	DBG("t_NS[%llf][%llf][%llf]\n", t_NS[0],t_NS[1],t_NS[2]);
    // 1. 姿态转换 (R_B = R_BU * R_U)
    rot_to_euler_zyx(rot_U,&yaw,&pitch,&roll);
 //   printf("%.3f ,%.3f , %.3f\n",roll,pitch,yaw);
    yaw=yaw-yaw_off;
    if (yaw<-180)
    {
        yaw=yaw+360;
    }
    else if (yaw>180)
    {
        yaw = yaw-360;
    }
	
    rot_U = euler_to_rot(roll,pitch,yaw);
	
    pose_B.rot = multiply_rot(calibrate_imu, rot_U);
	
	//工具偏移补偿
	double t_L_B[3];
	t_L_B[0] = pose_B.rot.data[0][0]*t_L[0] + pose_B.rot.data[0][1]*t_L[1] + pose_B.rot.data[0][2]*t_L[2];
	t_L_B[1] = pose_B.rot.data[1][0]*t_L[0] + pose_B.rot.data[1][1]*t_L[1] + pose_B.rot.data[1][2]*t_L[2];
	t_L_B[2] = pose_B.rot.data[2][0]*t_L[0] + pose_B.rot.data[2][1]*t_L[1] + pose_B.rot.data[2][2]*t_L[2];
	//	 printf("%.3f ,%.3f , %.3f\n",t_L_B[0],t_L_B[1],t_L_B[2]);	  
	//旋转偏移补偿
	double t_NS_B[3];
	t_NS_B[0] = pose_B.rot.data[0][0]*t_NS[0] + pose_B.rot.data[0][1]*t_NS[1] + pose_B.rot.data[0][2]*t_NS[2];
	t_NS_B[1] = pose_B.rot.data[1][0]*t_NS[0] + pose_B.rot.data[1][1]*t_NS[1] + pose_B.rot.data[1][2]*t_NS[2];
	t_NS_B[2] = pose_B.rot.data[2][0]*t_NS[0] + pose_B.rot.data[2][1]*t_NS[1] + pose_B.rot.data[2][2]*t_NS[2];
	//	 printf("%.3f ,%.3f , %.3f\n",t_NS_B[0],t_NS_B[1],t_NS_B[2]);	
    // 从4x4矩阵中提取旋转部分
    RotationMatrix R_BU;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            R_BU.data[i][j] = T_BU.data[i][j];
        }
    }	
    pose_B.rot = multiply_rot(pose_B.rot, R_BU);
	
    // 可以用矩阵乘法实现: [P_B.x; P_B.y; P_B.z; 1] = T_BU * [P_U.x; P_U.y; P_U.z; 1]
    pose_B.pos.x = calibrate_shijiao.data[0][0] * pos_U.x + calibrate_shijiao.data[0][1] * pos_U.y + calibrate_shijiao.data[0][2] * pos_U.z + T_BU.data[0][3] + t_NS_B[0] - t_L_B[0];
    pose_B.pos.y = calibrate_shijiao.data[1][0] * pos_U.x + calibrate_shijiao.data[1][1] * pos_U.y + calibrate_shijiao.data[1][2] * pos_U.z + T_BU.data[1][3] + t_NS_B[1] - t_L_B[1];
    pose_B.pos.z = calibrate_shijiao.data[2][0] * pos_U.x + calibrate_shijiao.data[2][1] * pos_U.y + calibrate_shijiao.data[2][2] * pos_U.z + T_BU.data[2][3] + t_NS_B[2] - t_L_B[2];
    // pose_B.pos.x = calibrate_shijiao.data[0][0] * pos_U.x + calibrate_shijiao.data[0][1] * pos_U.y + calibrate_shijiao.data[0][2] * pos_U.z + T_BU.data[0][3] -  t_L_B[0];
    // pose_B.pos.y = calibrate_shijiao.data[1][0] * pos_U.x + calibrate_shijiao.data[1][1] * pos_U.y + calibrate_shijiao.data[1][2] * pos_U.z + T_BU.data[1][3] - t_L_B[1];
    // pose_B.pos.z = calibrate_shijiao.data[2][0] * pos_U.x + calibrate_shijiao.data[2][1] * pos_U.y + calibrate_shijiao.data[2][2] * pos_U.z + T_BU.data[2][3] -t_L_B[2];
    return pose_B;
}
