        // 1. 获取机器人当前零点位姿（假设通过函数获取）
        QList<float> list;
        list << coord.tool.x << coord.tool.y << coord.tool.z << coord.tool.a << coord.tool.b << coord.tool.g;
        Pose home_pose = getSprayData(list);  // 需要您实现这个函数

        // 2. 生成21个标定点位
        Pose robot_poses[21];
        auto_calibration(_angle, _len, home_pose, robot_poses);
}

Pose autoGetPointThread::getSprayData(QList<float> list)
{
    Pose pos;
    pos.pos.x = list.value(0);
    pos.pos.y = list.value(1);
    pos.pos.z = list.value(2);
    pos.rot = euler_to_rot(list.value(3), list.value(4), list.value(5));
    return pos;
}


double autoGetPointThread::angleToradian(const double &x)
{
    return  (x*PI/180)*qPow(10, 8);
}

QString getToolString()
{
    QString temp;
    temp = QString("%1,%2,%3,%4,%5,%6,%7,%8,%9,%10")
            .arg(QString::number(coord.tool.x,'f',6))
            .arg(QString::number(coord.tool.y,'f',6))
            .arg(QString::number(coord.tool.z,'f',6))
            .arg(QString::number(coord.tool.a,'f',6))
            .arg(QString::number(coord.tool.b,'f',6))
            .arg(QString::number(coord.tool.g,'f',6))
            .arg(QString::number(coord.joint.E1,'f',6))
            .arg(QString::number(coord.joint.E2,'f',6))
            .arg(QString::number(coord.joint.E3,'f',6))
            .arg(QString::number(coord.joint.E4,'f',6));
    return temp;
}

// 欧拉角转旋转矩阵 (ZYX顺序)
RotationMatrix euler_to_rot(double roll, double pitch, double yaw) {
    // 转换为弧度
    double r = roll * M_PI / 180.0;
    double p = pitch * M_PI / 180.0;
    double y = yaw * M_PI / 180.0;

    // 计算三角函数
    double cr = cos(r); double sr = sin(r);
    double cp = cos(p); double sp = sin(p);
    double cy = cos(y); double sy = sin(y);

    RotationMatrix R;
    R.data[0][0] = cy * cp;
    R.data[0][1] = cy * sp * sr - sy * cr;
    R.data[0][2] = cy * sp * cr + sy * sr;
    
    R.data[1][0] = sy * cp;
    R.data[1][1] = sy * sp * sr + cy * cr;
    R.data[1][2] = sy * sp * cr - cy * sr;
    
    R.data[2][0] = -sp;
    R.data[2][1] = cp * sr;
    R.data[2][2] = cp * cr;
    
	
    return R; 
}

void auto_calibration(double rotation_angle, double cube_side_length,
                      Pose home_pose, Pose robot_poses[21]) {

    // 第1部分：姿态标定（6个点）
    // 位置固定为home_pose的位置，姿态分别绕基座标X,Y,Z轴正负方向旋转

    // 点0-5：姿态标定点
    double fixed_pos[3] = {home_pose.pos.x, home_pose.pos.y, home_pose.pos.z};
	
    // 点0: 绕X轴正方向旋转
    robot_poses[0].pos.x = fixed_pos[0];
    robot_poses[0].pos.y = fixed_pos[1];
    robot_poses[0].pos.z = fixed_pos[2];
    robot_poses[0].rot = multiply_rot(
        euler_to_rot(15, 0, 0),
        home_pose.rot
    );
    // 点1: 绕X轴负方向旋转
    robot_poses[1].pos.x = fixed_pos[0];
    robot_poses[1].pos.y = fixed_pos[1];
    robot_poses[1].pos.z = fixed_pos[2];
    robot_poses[1].rot = multiply_rot(
        euler_to_rot(-15, 0, 0),
        home_pose.rot
    );

    // 点2: 绕Y轴正方向旋转
    robot_poses[2].pos.x = fixed_pos[0];
    robot_poses[2].pos.y = fixed_pos[1];
    robot_poses[2].pos.z = fixed_pos[2];
    robot_poses[2].rot = multiply_rot(
        euler_to_rot(0, 15, 0),
        home_pose.rot
    );
 
    // 点3: 绕Y轴负方向旋转
    robot_poses[3].pos.x = fixed_pos[0];
    robot_poses[3].pos.y = fixed_pos[1];
    robot_poses[3].pos.z = fixed_pos[2];
    robot_poses[3].rot = multiply_rot(
        euler_to_rot(0, -15, 0),
        home_pose.rot
    );

    // 点4: 绕Z轴正方向旋转
    robot_poses[4].pos.x = fixed_pos[0];
    robot_poses[4].pos.y = fixed_pos[1];
    robot_poses[4].pos.z = fixed_pos[2];
    robot_poses[4].rot = multiply_rot(
        euler_to_rot(0, 0, rotation_angle),
        home_pose.rot
    );

    // 点5: 绕Z轴负方向旋转
    robot_poses[5].pos.x = fixed_pos[0];
    robot_poses[5].pos.y = fixed_pos[1];
    robot_poses[5].pos.z = fixed_pos[2];
    robot_poses[5].rot = multiply_rot(
        euler_to_rot(0, 0, -rotation_angle),
        home_pose.rot
    );

    // 第2部分：位置标定（15个点）
    // 姿态固定，取正方体的15个点

    // 生成15个正方体点位置
    Point3D cube_positions[15];
    generate_cube_points(home_pose.pos, cube_side_length, cube_positions);

    // 点6-20：位置标定点（姿态固定）
    for (int i = 0; i < 15; i++) {
        robot_poses[6 + i].pos = cube_positions[i];
        robot_poses[6 + i].rot = home_pose.rot;  // 姿态固定为home_pose的姿态
    }
}

RotationMatrix multiply_rot(RotationMatrix a, RotationMatrix b) {
    RotationMatrix result;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            result.data[i][j] = 0;
            for (int k = 0; k < 3; k++) {
                result.data[i][j] += a.data[i][k] * b.data[k][j];
            }
        }
    }
    return result;
}

// 正方体生成函数
void generate_cube_points(Point3D center, double side_length,
                          Point3D positions[15]) {
    // 计算半边长
    double half = side_length / 2.0;

    // 零点
    positions[0] = center;

    // 8个顶点
    int vertex_idx = 1;
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            for (int k = 0; k < 2; k++) {
                positions[vertex_idx].x = center.x + (i ? half : -half);
                positions[vertex_idx].y = center.y + (j ? half : -half);
                positions[vertex_idx].z = center.z + (k ? half : -half);
                vertex_idx++;
            }
        }
    }

    // 6个面中心
    // X平面
    positions[9] = (Point3D){center.x + half, center.y, center.z};
    positions[10] = (Point3D){center.x - half, center.y, center.z};
    // Y平面
    positions[11] = (Point3D){center.x, center.y + half, center.z};
    positions[12] = (Point3D){center.x, center.y - half, center.z};
    // Z平面
    positions[13] = (Point3D){center.x, center.y, center.z + half};
    positions[14] = (Point3D){center.x, center.y, center.z - half};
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

double rad2deg(double rad) {
    return rad * 180.0 / M_PI;
}
