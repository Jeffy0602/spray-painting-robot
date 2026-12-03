#include "math_utils.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>

int error_T = 0;

double rad2deg(double rad) {
    return rad * 180.0 / M_PI;
}

double deg2rad(double deg) {
    return deg * M_PI / 180.0;
}

// 四元数结构
typedef struct {
    double w, x, y, z;
} Quaternion;


RotationMatrix orthogonalize_rotation_matrix(RotationMatrix R) {
    RotationMatrix R_ortho = {0};
    Point3D col1 = {R.data[0][0], R.data[1][0], R.data[2][0]};
    Point3D col2 = {R.data[0][1], R.data[1][1], R.data[2][1]};
    Point3D col3 = {R.data[0][2], R.data[1][2], R.data[2][2]};

    // 正交化第一列
    double norm1 = sqrt(col1.x*col1.x + col1.y*col1.y + col1.z*col1.z);
    if (norm1 < 1e-12) norm1 = 1e-12;
    col1.x /= norm1; col1.y /= norm1; col1.z /= norm1;

    // 正交化第二列：减去与第一列平行的分量
    double dot12 = col1.x*col2.x + col1.y*col2.y + col1.z*col2.z;
    col2.x -= dot12 * col1.x;
    col2.y -= dot12 * col1.y;
    col2.z -= dot12 * col1.z;
    double norm2 = sqrt(col2.x*col2.x + col2.y*col2.y + col2.z*col2.z);
    if (norm2 < 1e-12) norm2 = 1e-12;
    col2.x /= norm2; col2.y /= norm2; col2.z /= norm2;

    // 第三列 = 第一列 × 第二列 (叉积)
    col3.x = col1.y * col2.z - col1.z * col2.y;
    col3.y = col1.z * col2.x - col1.x * col2.z;
    col3.z = col1.x * col2.y - col1.y * col2.x;
    double norm3 = sqrt(col3.x*col3.x + col3.y*col3.y + col3.z*col3.z);
    if (norm3 < 1e-12) norm3 = 1e-12;
    col3.x /= norm3; col3.y /= norm3; col3.z /= norm3;

    // 检查行列式：如果为负，则调整第三列
    double det = col1.x*(col2.y*col3.z - col2.z*col3.y) 
               - col1.y*(col2.x*col3.z - col2.z*col3.x) 
               + col1.z*(col2.x*col3.y - col2.y*col3.x);
    if (det < 0) {
        col3.x = -col3.x;
        col3.y = -col3.y;
        col3.z = -col3.z;
    }

    // 将正交化后的列赋值给旋转矩阵
    R_ortho.data[0][0] = col1.x; R_ortho.data[0][1] = col2.x; R_ortho.data[0][2] = col3.x;
    R_ortho.data[1][0] = col1.y; R_ortho.data[1][1] = col2.y; R_ortho.data[1][2] = col3.y;
    R_ortho.data[2][0] = col1.z; R_ortho.data[2][1] = col2.z; R_ortho.data[2][2] = col3.z;

    return R_ortho;
}


RotationMatrix euler_to_rot(double roll_deg, double pitch_deg, double yaw_deg) {
    RotationMatrix rm = {0};
    double r = deg2rad(roll_deg);
    double p = deg2rad(pitch_deg);
    double y = deg2rad(yaw_deg);

    double cr = cos(r), sr = sin(r);
    double cp = cos(p), sp = sin(p);
    double cy = cos(y), sy = sin(y);

    rm.data[0][0] = cy * cp;
    rm.data[0][1] = cy * sp * sr - sy * cr;
    rm.data[0][2] = cy * sp * cr + sy * sr;

    rm.data[1][0] = sy * cp;
    rm.data[1][1] = sy * sp * sr + cy * cr;
    rm.data[1][2] = sy * sp * cr - cy * sr;

    rm.data[2][0] = -sp;
    rm.data[2][1] = cp * sr;
    rm.data[2][2] = cp * cr;

    return rm;
}

RotationMatrix transpose_rot(RotationMatrix rm) {
    RotationMatrix res = {0};
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            res.data[i][j] = rm.data[j][i];
        }
    }
    return res;
}

RotationMatrix multiply_rot(RotationMatrix a, RotationMatrix b) {
    RotationMatrix res = {0};
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            res.data[i][j] = 0.0;
            for (int k = 0; k < 3; k++) {
                res.data[i][j] += a.data[i][k] * b.data[k][j];
            }
        }
    }
    return res;
}

// 辅助函数：计算向量的 L2 范数
static double vector_norm(double x, double y, double z) {
    return sqrt(x*x + y*y + z*z);
}

// 辅助函数：旋转矩阵到旋转向量 (罗德里格斯公式逆运算)
// 输入: 旋转矩阵 R
// 输出: 旋转向量 (x, y, z)，向量的长度为旋转角(弧度)
static void rot_to_rodrigues(const RotationMatrix* R, double* rx, double* ry, double* rz) {
    double theta = acos( (R->data[0][0] + R->data[1][1] + R->data[2][2] - 1.0) / 2.0 );

    if (theta < 1e-6) { // 旋转角接近0，旋转向量为0
        *rx = 0.0;
        *ry = 0.0;
        *rz = 0.0;
        return;
    }

    double sin_theta = sin(theta);
    *rx = (R->data[2][1] - R->data[1][2]) / (2.0 * sin_theta);
    *ry = (R->data[0][2] - R->data[2][0]) / (2.0 * sin_theta);
    *rz = (R->data[1][0] - R->data[0][1]) / (2.0 * sin_theta);
    
    // 向量长度即为旋转角
    double norm = vector_norm(*rx, *ry, *rz);
    if (norm > 1e-6) {
        *rx *= theta / norm;
        *ry *= theta / norm;
        *rz *= theta / norm;
    }
}

// 辅助函数：旋转向量到旋转矩阵 (罗德里格斯公式)
// 输入: 旋转向量 (x, y, z)，向量的长度为旋转角(弧度)
// 输出: 旋转矩阵 R
static void rodrigues_to_rot(double rx, double ry, double rz, RotationMatrix* R) {
    double theta = vector_norm(rx, ry, rz);

    if (theta < 1e-6) { // 旋转角接近0，返回单位矩阵
        *R = (RotationMatrix){{{1,0,0}, {0,1,0}, {0,0,1}}};
        return;
    }

    double c = cos(theta);
    double s = sin(theta);
    double t = 1.0 - c;

    double x = rx / theta;
    double y = ry / theta;
    double z = rz / theta;

    R->data[0][0] = c + x*x*t;
    R->data[0][1] = x*y*t - z*s;
    R->data[0][2] = x*z*t + y*s;

    R->data[1][0] = y*x*t + z*s;
    R->data[1][1] = c + y*y*t;
    R->data[1][2] = y*z*t - x*s;

    R->data[2][0] = z*x*t - y*s;
    R->data[2][1] = z*y*t + x*s;
    R->data[2][2] = c + z*z*t;
}

// 旋转矩阵转四元数
Quaternion rot_to_quaternion(RotationMatrix R) {
    Quaternion q;
    double trace = R.data[0][0] + R.data[1][1] + R.data[2][2];
    
    if (trace > 0) {
        double s = 0.5 / sqrt(trace + 1.0);
        q.w = 0.25 / s;
        q.x = (R.data[2][1] - R.data[1][2]) * s;
        q.y = (R.data[0][2] - R.data[2][0]) * s;
        q.z = (R.data[1][0] - R.data[0][1]) * s;
    } else {
        if (R.data[0][0] > R.data[1][1] && R.data[0][0] > R.data[2][2]) {
            double s = 2.0 * sqrt(1.0 + R.data[0][0] - R.data[1][1] - R.data[2][2]);
            q.w = (R.data[2][1] - R.data[1][2]) / s;
            q.x = 0.25 * s;
            q.y = (R.data[0][1] + R.data[1][0]) / s;
            q.z = (R.data[0][2] + R.data[2][0]) / s;
        } else if (R.data[1][1] > R.data[2][2]) {
            double s = 2.0 * sqrt(1.0 + R.data[1][1] - R.data[0][0] - R.data[2][2]);
            q.w = (R.data[0][2] - R.data[2][0]) / s;
            q.x = (R.data[0][1] + R.data[1][0]) / s;
            q.y = 0.25 * s;
            q.z = (R.data[1][2] + R.data[2][1]) / s;
        } else {
            double s = 2.0 * sqrt(1.0 + R.data[2][2] - R.data[0][0] - R.data[1][1]);
            q.w = (R.data[1][0] - R.data[0][1]) / s;
            q.x = (R.data[0][2] + R.data[2][0]) / s;
            q.y = (R.data[1][2] + R.data[2][1]) / s;
            q.z = 0.25 * s;
        }
    }
    
    // 归一化
    double norm = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    q.w /= norm;
    q.x /= norm;
    q.y /= norm;
    q.z /= norm;
    
    return q;
}

// 四元数转旋转矩阵
RotationMatrix quaternion_to_rot(Quaternion q) {
    RotationMatrix R;
    double w = q.w, x = q.x, y = q.y, z = q.z;

    R.data[0][0] = 1 - 2*y*y - 2*z*z;
    R.data[0][1] = 2*x*y - 2*z*w;
    R.data[0][2] = 2*x*z + 2*y*w;
    
    R.data[1][0] = 2*x*y + 2*z*w;
    R.data[1][1] = 1 - 2*x*x - 2*z*z;
    R.data[1][2] = 2*y*z - 2*x*w;

    R.data[2][0] = 2*x*z - 2*y*w;
    R.data[2][1] = 2*y*z + 2*x*w;
    R.data[2][2] = 1 - 2*x*x - 2*y*y;
    
    return R;
}



// 使用四元数平均旋转矩阵（更稳定的方法）
RotationMatrix average_rotations_quaternion(RotationMatrix* rotations, int n) {
    if (n <= 0) {
        return (RotationMatrix){{{1,0,0}, {0,1,0}, {0,0,1}}};
    }
    
    // 转换为四元数
    Quaternion* quats = (Quaternion*)malloc(n * sizeof(Quaternion));
    for (int i = 0; i < n; i++) {
        quats[i] = rot_to_quaternion(rotations[i]);
    }
    
    // 构建矩阵进行四元数平均
    double M[4][4] = {0};
    for (int i = 0; i < n; i++) {
        double q[4] = {quats[i].w, quats[i].x, quats[i].y, quats[i].z};
        for (int j = 0; j < 4; j++) {
            for (int k = 0; k < 4; k++) {
                M[j][k] += q[j] * q[k];
            }
        }
    }
    
    // 归一化
    for (int j = 0; j < 4; j++) {
        for (int k = 0; k < 4; k++) {
            M[j][k] /= n;
        }
    }
    
    // 幂迭代法求最大特征向量（平均四元数）
    double v[4] = {1, 0, 0, 0}; // 初始向量
    
    for (int iter = 0; iter < 50; iter++) {
        double v_new[4] = {0};
        
        // M * v
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                v_new[i] += M[i][j] * v[j];
            }
        }
        
        // 归一化
        double norm = sqrt(v_new[0]*v_new[0] + v_new[1]*v_new[1] + 
                          v_new[2]*v_new[2] + v_new[3]*v_new[3]);
        for (int i = 0; i < 4; i++) {
            v[i] = v_new[i] / norm;
        }
    }
    
    Quaternion avg_quat = {v[0], v[1], v[2], v[3]};
    RotationMatrix result = quaternion_to_rot(avg_quat);
    free(quats);
    return result;
}



// 正确的旋转矩阵几何平均函数
RotationMatrix average_rotations(RotationMatrix* rms, int n) {
    RotationMatrix avg_rot;
    if (n <= 0) {
        avg_rot = (RotationMatrix){{{1,0,0}, {0,1,0}, {0,0,1}}};
        return avg_rot;
    }

    double avg_rx = 0.0, avg_ry = 0.0, avg_rz = 0.0;
    double rx, ry, rz;

    // 1. 将每个旋转矩阵转换为旋转向量，并累加
    for (int i = 0; i < n; i++) {
        rot_to_rodrigues(&rms[i], &rx, &ry, &rz);
        avg_rx += rx;
        avg_ry += ry;
        avg_rz += rz;
    }

    // 2. 计算平均旋转向量
    avg_rx /= n;
    avg_ry /= n;
    avg_rz /= n;

    // // 3. 将平均旋转向量转换回旋转矩阵
    // rodrigues_to_rot(avg_rx, avg_ry, avg_rz, &avg_rot);

    // return avg_rot;
    // 3. 将平均旋转向量转换回旋转矩阵
    rodrigues_to_rot(avg_rx, avg_ry, avg_rz, &avg_rot);

    // 新增：旋转矩阵正交化（修正数值误差）
    double* r0 = avg_rot.data[0];
    double* r1 = avg_rot.data[1];
    double* r2 = avg_rot.data[2];

    // 重新计算第三列（前两列叉乘）
    r2[0] = r0[1]*r1[2] - r0[2]*r1[1];
    r2[1] = r0[2]*r1[0] - r0[0]*r1[2];
    r2[2] = r0[0]*r1[1] - r0[1]*r1[0];

    // 归一化列向量
    double n0 = sqrt(r0[0]*r0[0] + r0[1]*r0[1] + r0[2]*r0[2]);
    double n1 = sqrt(r1[0]*r1[0] + r1[1]*r1[1] + r1[2]*r1[2]);
    double n2 = sqrt(r2[0]*r2[0] + r2[1]*r2[1] + r2[2]*r2[2]);
    for(int i=0; i<3; i++){
        r0[i] /= n0;
        r1[i] /= n1;
        r2[i] /= n2;
    }
    avg_rot = orthogonalize_rotation_matrix(avg_rot);
    return avg_rot;
}

Point3D multiply_rot_point(RotationMatrix rm, Point3D p) {
    Point3D res;
    res.x = rm.data[0][0] * p.x + rm.data[0][1] * p.y + rm.data[0][2] * p.z;
    res.y = rm.data[1][0] * p.x + rm.data[1][1] * p.y + rm.data[1][2] * p.z;
    res.z = rm.data[2][0] * p.x + rm.data[2][1] * p.y + rm.data[2][2] * p.z;
    return res;
}

Point3D subtract_point(Point3D a, Point3D b) {
    Point3D res = {a.x - b.x, a.y - b.y, a.z - b.z};
    return res;
}

Point3D add_point(Point3D a, Point3D b) {
    Point3D res = {a.x + b.x, a.y + b.y, a.z + b.z};
    return res;
}

Point3D divide_point(Point3D p, double scalar) {
    Point3D res = {p.x / scalar, p.y / scalar, p.z / scalar};
    return res;
}

TransformMatrix4x4 create_transform_matrix_4x4(RotationMatrix rot, Point3D trans) {
    TransformMatrix4x4 t_mat = {0}; // 初始化所有元素为0

    // 填充旋转部分 (左上角 3x3)
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            t_mat.data[i][j] = rot.data[i][j];
        }
    }

    // 填充平移部分 (右上角 3x1)
    t_mat.data[0][3] = trans.x;
    t_mat.data[1][3] = trans.y;
    t_mat.data[2][3] = trans.z;

    // 填充最后一行
    t_mat.data[3][3] = 1.0;

    return t_mat;
}

// 旋转矩阵到欧拉角 (Z-Y-X顺序，即yaw-pitch-roll)
void rot_to_euler_zyx(RotationMatrix R, double* yaw_deg, double* pitch_deg, double* roll_deg) {
    // 确保旋转矩阵是正交的
    RotationMatrix R_ortho = orthogonalize_rotation_matrix(R);
    
    double r00 = R_ortho.data[0][0];
    double r10 = R_ortho.data[1][0];
    double r20 = R_ortho.data[2][0];
    double r21 = R_ortho.data[2][1];
    double r22 = R_ortho.data[2][2];
    
    // 计算pitch (绕Y轴)
    double sp = -r20;
    
    // 检查是否接近±90度（万向锁）
    if (fabs(sp) > 0.9999) {
        // 万向锁情况
        *pitch_deg = rad2deg((sp > 0) ? M_PI/2 : -M_PI/2);
        *roll_deg = 0.0;
        *yaw_deg = rad2deg(atan2(-R_ortho.data[0][1], R_ortho.data[1][1]));
    } else {
        // 正常情况
        double pitch = asin(sp);
        double yaw = atan2(r10, r00);
        double roll = atan2(r21, r22);
        
        *yaw_deg = rad2deg(yaw);
        *pitch_deg = rad2deg(pitch);
        *roll_deg = rad2deg(roll);
    }
}


// 打印欧拉角
void print_euler_angles(const char* name, RotationMatrix R) {
    double yaw, pitch, roll;
    rot_to_euler_zyx(R, &yaw, &pitch, &roll);
    
    // 标准化角度到[-180, 180]范围
    while (yaw > 180.0) yaw -= 360.0;
    while (yaw < -180.0) yaw += 360.0;
    
    while (pitch > 180.0) pitch -= 360.0;
    while (pitch < -180.0) pitch += 360.0;
    
    while (roll > 180.0) roll -= 360.0;
    while (roll < -180.0) roll += 360.0;
    
    printf("%s 欧拉角 (Z-Y-X顺序):\n", name);
    printf("  Yaw (绕Z轴): %.2f°\n", yaw);
    printf("  Pitch (绕Y轴): %.2f°\n", pitch);
    printf("  Roll (绕X轴): %.2f°\n", roll);
}

//位置偏移误差计算函数
MountOffset calibrate_mount_offset(Point3D p_flange_base, Point3D p_gun_raw) {
    MountOffset offset;

    // 第二步：计算位置偏移（法兰盘标定点 - 修正后喷枪点）
    offset.t_mount.x = p_flange_base.x - p_gun_raw.x;
    offset.t_mount.y = p_flange_base.y - p_gun_raw.y;
    offset.t_mount.z = p_flange_base.z - p_gun_raw.z;

    return offset;
}

// 使用最小二乘法计算绕Z轴旋转的最佳角度和平移
void calculate_z_rotation_transform(Point3D U_points[], Point3D B_points[], int num_points, 
                                    double *best_angle, Point3D *best_translation, double *best_error) {
    double min_error = 1e10;
    double best_angle_result = 0;
    Point3D best_t;
    
    // 尝试不同的旋转角度（0-360度）
    for (double angle = 0; angle < 360; angle += 1.0) {
        // 创建旋转矩阵
        RotationMatrix R = create_rotation_z(angle);
        
        // 计算平移：t = avg(B) - R * avg(U)
        Point3D avg_U = {0, 0, 0};
        Point3D avg_B = {0, 0, 0};
        
        for (int i = 0; i < num_points; i++) {
            avg_U.x += U_points[i].x;
            avg_U.y += U_points[i].y;
            avg_U.z += U_points[i].z;
            
            avg_B.x += B_points[i].x;
            avg_B.y += B_points[i].y;
            avg_B.z += B_points[i].z;
        }
        
        avg_U.x /= num_points;
        avg_U.y /= num_points;
        avg_U.z /= num_points;
        
        avg_B.x /= num_points;
        avg_B.y /= num_points;
        avg_B.z /= num_points;
        
        // 应用旋转到平均U点
        Point3D R_avg_U;
        R_avg_U.x = R.data[0][0] * avg_U.x + R.data[0][1] * avg_U.y + R.data[0][2] * avg_U.z;
        R_avg_U.y = R.data[1][0] * avg_U.x + R.data[1][1] * avg_U.y + R.data[1][2] * avg_U.z;
        R_avg_U.z = R.data[2][0] * avg_U.x + R.data[2][1] * avg_U.y + R.data[2][2] * avg_U.z;
        
        // 计算平移
        Point3D t;
        t.x = avg_B.x - R_avg_U.x;
        t.y = avg_B.y - R_avg_U.y;
        t.z = avg_B.z - R_avg_U.z;
        
        // 计算总误差
        double total_error = 0;
        for (int i = 0; i < num_points; i++) {
            // 变换U点到B系
            Point3D transformed;
            transformed.x = R.data[0][0] * U_points[i].x + R.data[0][1] * U_points[i].y + R.data[0][2] * U_points[i].z + t.x;
            transformed.y = R.data[1][0] * U_points[i].x + R.data[1][1] * U_points[i].y + R.data[1][2] * U_points[i].z + t.y;
            transformed.z = R.data[2][0] * U_points[i].x + R.data[2][1] * U_points[i].y + R.data[2][2] * U_points[i].z + t.z;
            
            // 计算误差
            double error_x = transformed.x - B_points[i].x;
            double error_y = transformed.y - B_points[i].y;
            double error_z = transformed.z - B_points[i].z;
            double distance_error = sqrt(error_x*error_x + error_y*error_y + error_z*error_z);
            total_error += distance_error;
        }
        
        double avg_error = total_error / num_points;
        
        if (avg_error < min_error) {
            min_error = avg_error;
            best_angle_result = angle;
            best_t = t;
        }
    }
    
    *best_angle = best_angle_result;
    *best_translation = best_t;
    *best_error = min_error;
}

// 创建绕Z轴旋转的旋转矩阵（角度，单位：度）
RotationMatrix create_rotation_z(double angle_deg) {
    RotationMatrix R;
    double angle_rad = angle_deg * M_PI / 180.0;
    double cos_a = cos(angle_rad);
    double sin_a = sin(angle_rad);
    
    R.data[0][0] = cos_a;
    R.data[0][1] = -sin_a;
    R.data[0][2] = 0;
    
    R.data[1][0] = sin_a;
    R.data[1][1] = cos_a;
    R.data[1][2] = 0;
    
    R.data[2][0] = 0;
    R.data[2][1] = 0;
    R.data[2][2] = 1;
    
    return R;
}

Transform calibrate_svd(Point3D* U_points, Point3D* B_points, int n) {
    Transform T = {{0}, {0, 0, 0}};
    
    // 1. 计算质心
    Point3D centroid_U = {0, 0, 0};
    Point3D centroid_B = {0, 0, 0};
    
    for (int i = 0; i < n; i++) {
        centroid_U.x += U_points[i].x;
        centroid_U.y += U_points[i].y;
        centroid_U.z += U_points[i].z;
        
        centroid_B.x += B_points[i].x;
        centroid_B.y += B_points[i].y;
        centroid_B.z += B_points[i].z;
    }
    
    centroid_U.x /= n;
    centroid_U.y /= n;
    centroid_U.z /= n;
    
    centroid_B.x /= n;
    centroid_B.y /= n;
    centroid_B.z /= n;
    
    // 2. 计算协方差矩阵 H
    double H[3][3] = {{0}};
    
    for (int i = 0; i < n; i++) {
        double ux = U_points[i].x - centroid_U.x;
        double uy = U_points[i].y - centroid_U.y;
        double uz = U_points[i].z - centroid_U.z;
        
        double bx = B_points[i].x - centroid_B.x;
        double by = B_points[i].y - centroid_B.y;
        double bz = B_points[i].z - centroid_B.z;
        
        // H = Σ(B' * U'^T)
        H[0][0] += bx * ux;
        H[0][1] += bx * uy;
        H[0][2] += bx * uz;
        
        H[1][0] += by * ux;
        H[1][1] += by * uy;
        H[1][2] += by * uz;
        
        H[2][0] += bz * ux;
        H[2][1] += bz * uy;
        H[2][2] += bz * uz;
    }
    
    // 3. 计算 H^T * H 的特征值和特征向量
    double HtH[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            HtH[i][j] = 0;
            for (int k = 0; k < 3; k++) {
                HtH[i][j] += H[k][i] * H[k][j];
            }
        }
    }
    
    // Jacobi特征值分解
    double V[3][3] = {{1,0,0}, {0,1,0}, {0,0,1}};
    
    for (int iter = 0; iter < 100; iter++) {
        int p = 0, q = 1;
        double max_off = fabs(HtH[0][1]);
        
        for (int i = 0; i < 3; i++) {
            for (int j = i+1; j < 3; j++) {
                if (fabs(HtH[i][j]) > max_off) {
                    max_off = fabs(HtH[i][j]);
                    p = i;
                    q = j;
                }
            }
        }
        
        if (max_off < 1e-12) break;
        
        double theta = 0.5 * atan2(2*HtH[p][q], HtH[q][q] - HtH[p][p]);
        double c = cos(theta);
        double s = sin(theta);
        
        double Hpp = HtH[p][p];
        double Hqq = HtH[q][q];
        double Hpq = HtH[p][q];
        
        HtH[p][p] = c*c*Hpp - 2*c*s*Hpq + s*s*Hqq;
        HtH[q][q] = s*s*Hpp + 2*c*s*Hpq + c*c*Hqq;
        HtH[p][q] = HtH[q][p] = 0;
        
        for (int i = 0; i < 3; i++) {
            if (i != p && i != q) {
                double Hip = HtH[i][p];
                double Hiq = HtH[i][q];
                HtH[i][p] = HtH[p][i] = c*Hip - s*Hiq;
                HtH[i][q] = HtH[q][i] = s*Hip + c*Hiq;
            }
        }
        
        for (int i = 0; i < 3; i++) {
            double Vip = V[i][p];
            double Viq = V[i][q];
            V[i][p] = c*Vip - s*Viq;
            V[i][q] = s*Vip + c*Viq;
        }
    }
    
    // 4. 计算 U = H * V
    double U[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            U[i][j] = 0;
            for (int k = 0; k < 3; k++) {
                U[i][j] += H[i][k] * V[k][j];
            }
        }
    }
    
    // 归一化U的列向量
    for (int j = 0; j < 3; j++) {
        double norm = sqrt(U[0][j]*U[0][j] + U[1][j]*U[1][j] + U[2][j]*U[2][j]);
        if (norm > 1e-12) {
            U[0][j] /= norm;
            U[1][j] /= norm;
            U[2][j] /= norm;
        }
    }
    
    // 5. 计算旋转矩阵 R = U * V^T
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            T.rot.data[i][j] = 0;
            for (int k = 0; k < 3; k++) {
                T.rot.data[i][j] += U[i][k] * V[j][k];
            }
        }
    }
    
    // 6. 确保行列式为+1
    double det = T.rot.data[0][0] * (T.rot.data[1][1]*T.rot.data[2][2] - T.rot.data[1][2]*T.rot.data[2][1])
               - T.rot.data[0][1] * (T.rot.data[1][0]*T.rot.data[2][2] - T.rot.data[1][2]*T.rot.data[2][0])
               + T.rot.data[0][2] * (T.rot.data[1][0]*T.rot.data[2][1] - T.rot.data[1][1]*T.rot.data[2][0]);
    
    if (det < 0) {
        for (int i = 0; i < 3; i++) {
            T.rot.data[i][2] = -T.rot.data[i][2];
        }
    }
    
    // 7. 计算平移向量 t = centroid_B - R * centroid_U
    Point3D R_centroid_U;
    R_centroid_U.x = T.rot.data[0][0] * centroid_U.x + T.rot.data[0][1] * centroid_U.y + T.rot.data[0][2] * centroid_U.z;
    R_centroid_U.y = T.rot.data[1][0] * centroid_U.x + T.rot.data[1][1] * centroid_U.y + T.rot.data[1][2] * centroid_U.z;
    R_centroid_U.z = T.rot.data[2][0] * centroid_U.x + T.rot.data[2][1] * centroid_U.y + T.rot.data[2][2] * centroid_U.z;
    
    T.trans.x = centroid_B.x - R_centroid_U.x;
    T.trans.y = centroid_B.y - R_centroid_U.y;
    T.trans.z = centroid_B.z - R_centroid_U.z;
    
    return T;
}



// Transform calibrate_svd(Point3D* U_points, Point3D* B_points, int n) {
//     Transform T = {{0}, {0, 0, 0}};
    
//     // 1. 计算质心
//     Point3D centroid_U = {0, 0, 0};
//     Point3D centroid_B = {0, 0, 0};
    
//     for (int i = 0; i < n; i++) {
//         centroid_U.x += U_points[i].x;
//         centroid_U.y += U_points[i].y;
//         centroid_U.z += U_points[i].z;
        
//         centroid_B.x += B_points[i].x;
//         centroid_B.y += B_points[i].y;
//         centroid_B.z += B_points[i].z;
//     }
    
//     centroid_U.x /= n;
//     centroid_U.y /= n;
//     centroid_U.z /= n;
    
//     centroid_B.x /= n;
//     centroid_B.y /= n;
//     centroid_B.z /= n;
    
//     // 2. 计算协方差矩阵 H
//     double H[3][3] = {{0}};
    
//     for (int i = 0; i < n; i++) {
//         double ux = U_points[i].x - centroid_U.x;
//         double uy = U_points[i].y - centroid_U.y;
//         double uz = U_points[i].z - centroid_U.z;
        
//         double bx = B_points[i].x - centroid_B.x;
//         double by = B_points[i].y - centroid_B.y;
//         double bz = B_points[i].z - centroid_B.z;
        
//         // H = Σ(B' * U'^T)
//         H[0][0] += bx * ux;
//         H[0][1] += bx * uy;
//         H[0][2] += bx * uz;
        
//         H[1][0] += by * ux;
//         H[1][1] += by * uy;
//         H[1][2] += by * uz;
        
//         H[2][0] += bz * ux;
//         H[2][1] += bz * uy;
//         H[2][2] += bz * uz;
//     }
    
//     // 3. 计算 H^T * H 的特征值和特征向量
//     double HtH[3][3];
//     for (int i = 0; i < 3; i++) {
//         for (int j = 0; j < 3; j++) {
//             HtH[i][j] = 0;
//             for (int k = 0; k < 3; k++) {
//                 HtH[i][j] += H[k][i] * H[k][j];
//             }
//         }
//     }
    
//     // Jacobi特征值分解
//     double V[3][3] = {{1,0,0}, {0,1,0}, {0,0,1}};
    
//     for (int iter = 0; iter < 100; iter++) {
//         int p = 0, q = 1;
//         double max_off = fabs(HtH[0][1]);
        
//         for (int i = 0; i < 3; i++) {
//             for (int j = i+1; j < 3; j++) {
//                 if (fabs(HtH[i][j]) > max_off) {
//                     max_off = fabs(HtH[i][j]);
//                     p = i;
//                     q = j;
//                 }
//             }
//         }
        
//         if (max_off < 1e-12) break;
        
//         double theta = 0.5 * atan2(2*HtH[p][q], HtH[q][q] - HtH[p][p]);
//         double c = cos(theta);
//         double s = sin(theta);
        
//         double Hpp = HtH[p][p];
//         double Hqq = HtH[q][q];
//         double Hpq = HtH[p][q];
        
//         HtH[p][p] = c*c*Hpp - 2*c*s*Hpq + s*s*Hqq;
//         HtH[q][q] = s*s*Hpp + 2*c*s*Hpq + c*c*Hqq;
//         HtH[p][q] = HtH[q][p] = 0;
        
//         for (int i = 0; i < 3; i++) {
//             if (i != p && i != q) {
//                 double Hip = HtH[i][p];
//                 double Hiq = HtH[i][q];
//                 HtH[i][p] = HtH[p][i] = c*Hip - s*Hiq;
//                 HtH[i][q] = HtH[q][i] = s*Hip + c*Hiq;
//             }
//         }
        
//         for (int i = 0; i < 3; i++) {
//             double Vip = V[i][p];
//             double Viq = V[i][q];
//             V[i][p] = c*Vip - s*Viq;
//             V[i][q] = s*Vip + c*Viq;
//         }
//     }
    
//     // 4. 计算 U = H * V
//     double U[3][3];
//     for (int i = 0; i < 3; i++) {
//         for (int j = 0; j < 3; j++) {
//             U[i][j] = 0;
//             for (int k = 0; k < 3; k++) {
//                 U[i][j] += H[i][k] * V[k][j];
//             }
//         }
//     }
    
//     // 归一化U的列向量
//     for (int j = 0; j < 3; j++) {
//         double norm = sqrt(U[0][j]*U[0][j] + U[1][j]*U[1][j] + U[2][j]*U[2][j]);
//         if (norm > 1e-12) {
//             U[0][j] /= norm;
//             U[1][j] /= norm;
//             U[2][j] /= norm;
//         }
//     }
    
//     // 5. 计算旋转矩阵 R = U * V^T
//     for (int i = 0; i < 3; i++) {
//         for (int j = 0; j < 3; j++) {
//             T.R.m[i][j] = 0;
//             for (int k = 0; k < 3; k++) {
//                 T.R.m[i][j] += U[i][k] * V[j][k];
//             }
//         }
//     }
    
//     // 6. 确保行列式为+1
//     double det = T.R.m[0][0] * (T.R.m[1][1]*T.R.m[2][2] - T.R.m[1][2]*T.R.m[2][1])
//                - T.R.m[0][1] * (T.R.m[1][0]*T.R.m[2][2] - T.R.m[1][2]*T.R.m[2][0])
//                + T.R.m[0][2] * (T.R.m[1][0]*T.R.m[2][1] - T.R.m[1][1]*T.R.m[2][0]);
    
//     if (det < 0) {
//         for (int i = 0; i < 3; i++) {
//             T.R.m[i][2] = -T.R.m[i][2];
//         }
//     }
    
//     // 7. 计算平移向量 t = centroid_B - R * centroid_U
//     Point3D R_centroid_U;
//     R_centroid_U.x = T.R.m[0][0] * centroid_U.x + T.R.m[0][1] * centroid_U.y + T.R.m[0][2] * centroid_U.z;
//     R_centroid_U.y = T.R.m[1][0] * centroid_U.x + T.R.m[1][1] * centroid_U.y + T.R.m[1][2] * centroid_U.z;
//     R_centroid_U.z = T.R.m[2][0] * centroid_U.x + T.R.m[2][1] * centroid_U.y + T.R.m[2][2] * centroid_U.z;
    
//     T.t.x = centroid_B.x - R_centroid_U.x;
//     T.t.y = centroid_B.y - R_centroid_U.y;
//     T.t.z = centroid_B.z - R_centroid_U.z;
    
//     return T;
// }