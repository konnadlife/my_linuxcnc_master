/********************************************************************
* Description: DoubleRobotkins.c
*   Custom kinematics module for FXH machine
*   Implements mapping from 32 programming axes to 64 joint axes
*   joints = K * pos + d
*
*   Derived from trivkins.c
*
* License: GPL Version 2
*
* Copyright (c) 2024 All rights reserved.
*
********************************************************************/

#include "motion.h"
#include "hal.h"
#include "rtapi.h"
#include "rtapi_app.h"
#include "rtapi_math.h"
#include "rtapi_string.h"
#include "kinematics.h"
#include <stdio.h>
#include "pumakins.h"
#include "posemath.h"
/* Configuration constants */
#define MAX_JOINTS 72
#define MAX_AXIS 48
static double PUMA_A1 = 0.350;  // <--- NEW: Default from your table
static double PUMA_D1 = 0.7655; // <--- NEW: Default from your table
    
static double PUMA_A2 = 1.2;  // Updated value
static double PUMA_A3 = -0.2; // Updated value (Note: code handles squares properly, but signs matter for atan2)
static double PUMA_D3 = 0.0;    // Updated: Your table has d3=0
static double PUMA_D4 = 1.17;  // Updated value
static double PUMA_D6 = 0.2749;
/* 定义一个简单的 4x4 矩阵乘法函数 */
void matMul4x4(double A[4][4], double B[4][4], double C[4][4]) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            C[i][j] = 0;
            for (int k = 0; k < 4; k++) {
                C[i][j] += A[i][k] * B[k][j];
            }
        }
    }
}

/* 对应 MATLAB 的 dh_A 函数 */
void get_dh_matrix(double q, double d, double a, double alpha, double T[4][4]) {
    double ct = cos(q), st = sin(q);
    double ca = cos(alpha), sa = sin(alpha);

    T[0][0] = ct;  T[0][1] = -st * ca; T[0][2] =  st * sa; T[0][3] = a * ct;
    T[1][0] = st;  T[1][1] =  ct * ca; T[1][2] = -ct * sa; T[1][3] = a * st;
    T[2][0] = 0;   T[2][1] =  sa;      T[2][2] =  ca;      T[2][3] = d;
    T[3][0] = 0;   T[3][1] =  0;       T[3][2] =  0;       T[3][3] = 1;
}

static int solveSinglePumaForward(const double *joint_in,
                                   PmCartesian *tran_out,
                                   double *AA, double *BB, double *CC, double *DD,
                                   KINEMATICS_INVERSE_FLAGS *iflags)
{
    /* DH参数表: [a, alpha, d, theta_offset] */
    double dh_a[6]     = {PUMA_A1, PUMA_A2, PUMA_A3, 0.0, 0.0, 0.0};
    double dh_alpha[6] = {-PM_PI/2, 0.0, PM_PI/2, -PM_PI/2, PM_PI/2, 0.0};
    double dh_d[6]     = {PUMA_D1, 0.0, PUMA_D3, PUMA_D4, 0.0, PUMA_D6};
    double dh_offset[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    
    /* 齐次变换矩阵 T (累乘结果) 和单关节变换 A */
    double T[4][4], A[4][4], temp[4][4];
    int i, j, k, m;
    
    /* 初始化 T 为单位矩阵 */
    for (i = 0; i < 4; i++) {
        for (j = 0; j < 4; j++) {
            T[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    
    /* 逐关节累乘变换矩阵 */
    for (i = 0; i < 6; i++) {
        double a = dh_a[i];
        double alpha = dh_alpha[i];
        double d = dh_d[i];
        double theta = joint_in[i] * PM_PI / 180.0 + dh_offset[i];
        
        /* 计算 sin 和 cos */
        double ca = cos(alpha);
        double sa = sin(alpha);
        double ct = cos(theta);
        double st = sin(theta);
        
        /* 构建标准DH变换矩阵 A */
        A[0][0] = ct;
        A[0][1] = -st * ca;
        A[0][2] = st * sa;
        A[0][3] = a * ct;
        
        A[1][0] = st;
        A[1][1] = ct * ca;
        A[1][2] = -ct * sa;
        A[1][3] = a * st;
        
        A[2][0] = 0.0;
        A[2][1] = sa;
        A[2][2] = ca;
        A[2][3] = d;
        
        A[3][0] = 0.0;
        A[3][1] = 0.0;
        A[3][2] = 0.0;
        A[3][3] = 1.0;
        
        /* 矩阵乘法: temp = T * A */
        for (j = 0; j < 4; j++) {
            for (k = 0; k < 4; k++) {
                temp[j][k] = 0.0;
                for (m = 0; m < 4; m++) {
                    temp[j][k] += T[j][m] * A[m][k];
                }
            }
        }
        
        /* 将结果复制回 T */
        for (j = 0; j < 4; j++) {
            for (k = 0; k < 4; k++) {
                T[j][k] = temp[j][k];
            }
        }
    }
    
    /* 从最终变换矩阵 T 提取位置和姿态 */
    PmHomogeneous hom;
    
    /* 提取旋转矩阵 */
    hom.rot.x.x = T[0][0];
    hom.rot.x.y = T[1][0];
    hom.rot.x.z = T[2][0];
    
    hom.rot.y.x = T[0][1];
    hom.rot.y.y = T[1][1];
    hom.rot.y.z = T[2][1];
    
    hom.rot.z.x = T[0][2];
    hom.rot.z.y = T[1][2];
    hom.rot.z.z = T[2][2];
    
    /* 提取位置向量 */
    hom.tran.x = T[0][3];
    hom.tran.y = T[1][3];
    hom.tran.z = T[2][3];
    
    /* 计算配置标志（保持与原始代码一致的逻辑） */
    double s1, c1, s2, c2, s3, c3, s23, c23;
    double sumSq, k_flag;
    double t1, t2;
    
    s1 = sin(joint_in[0] * PM_PI / 180);
    c1 = cos(joint_in[0] * PM_PI / 180);
    s2 = sin(joint_in[1] * PM_PI / 180);
    c2 = cos(joint_in[1] * PM_PI / 180);
    s3 = sin(joint_in[2] * PM_PI / 180);
    c3 = cos(joint_in[2] * PM_PI / 180);
    
    s23 = c2 * s3 + s2 * c3;
    c23 = c2 * c3 - s2 * s3;
    
    /* 计算不含D6的位置（用于标志判断） */
    double px_temp = T[0][3] - hom.rot.z.x * PUMA_D6;
    double py_temp = T[1][3] - hom.rot.z.y * PUMA_D6;
    double pz_temp = T[2][3] - hom.rot.z.z * PUMA_D6;
    
    /* 进一步移除A1和D1的影响 */
    px_temp -= PUMA_A1 * c1;
    py_temp -= PUMA_A1 * s1;
    pz_temp -= PUMA_D1;
    
    sumSq = px_temp * px_temp + py_temp * py_temp - PUMA_D3 * PUMA_D3;
    k_flag = (sumSq + pz_temp * pz_temp - PUMA_A2 * PUMA_A2 -
              PUMA_A3 * PUMA_A3 - PUMA_D4 * PUMA_D4) / (2.0 * PUMA_A2);
    
    /* 重置标志 */
    *iflags = 0;
    // *iflags |= PUMA_SHOULDER_RIGHT;
    *iflags |= PUMA_ELBOW_DOWN;
    // *iflags |= PUMA_WRIST_FLIP;
    // /* 设置肩部右侧标志 */
    // if (fabs(joint_in[0] * PM_PI / 180 - atan2(py_temp, px_temp) +
    //          atan2(PUMA_D3, -sqrt(fmax(sumSq, 0.0)))) < FLAG_FUZZ)
    // {
    //     *iflags |= PUMA_SHOULDER_RIGHT;
    // }
    
    /* 设置肘部向下标志 */
    double discriminant = PUMA_A3 * PUMA_A3 + PUMA_D4 * PUMA_D4 - k_flag * k_flag;
    // if (fabs(joint_in[2] * PM_PI / 180 - atan2(PUMA_A3, PUMA_D4) +
    //          atan2(k_flag, -sqrt(fmax(discriminant, 0.0)))) < FLAG_FUZZ)
    // {
    //     *iflags |= PUMA_ELBOW_DOWN;
    // }
    
    /* 设置奇异标志 */
    t1 = -hom.rot.z.x * s1 + hom.rot.z.y * c1;
    t2 = -hom.rot.z.x * c1 * c23 - hom.rot.z.y * s1 * c23 + hom.rot.z.z * s23;
    
    if (fabs(t1) < SINGULAR_FUZZ && fabs(t2) < SINGULAR_FUZZ)
    {
        *iflags |= PUMA_SINGULAR;
    }
    /* 如果非奇异，设置腕部翻转标志 */
    else
    {
        // if (!(fabs(joint_in[3] * PM_PI / 180 - atan2(t1, t2)) < FLAG_FUZZ))
        // {
        //     *iflags |= PUMA_WRIST_FLIP;
        // }
    }
    
    /* 转换为世界坐标系位姿 */
    PmPose worldPose;
    
    pmHomPoseConvert(&hom, &worldPose);
    
    /* 输出位置 */
    *tran_out = worldPose.tran;
    
    /* 输出四元数 */
    *AA = worldPose.rot.s;
    *BB = worldPose.rot.x;
    *CC = worldPose.rot.y;
    *DD = worldPose.rot.z;
    
    return 0;
}
int kinematicsForward(const double *joint,
                                    EmcPose *world,
                                    const KINEMATICS_FORWARD_FLAGS *fflags,
                                    KINEMATICS_INVERSE_FLAGS *iflags)
{
    (void)fflags;
    
    KINEMATICS_INVERSE_FLAGS if1, if2;
    /* 转轴和小车*/
    world->oo = joint[12];
    world->ay = joint[36];
    world->by = joint[37];
    /* 第一机械臂：输入 joint[0..5]，输出 world->tran + (AA,BB,CC,DD) */
     solveSinglePumaForward(&joint[0],
                          &world->tran,
                          &world->ax, &world->u, &world->v, &world->w,
                          &if1);
    
    /* 第二机械臂：输入 joint[6..11]，输出 world->tran2 + (EE,FF,GG,HH) */
    solveSinglePumaForward(&joint[6],
                          &world->tran2,
                          &world->bx, &world->uu, &world->vv, &world->ww,
                          &if2);
    
    /* 组合 inverse flags（可按需 OR 或者只用第一个臂的） */
    *iflags = if1 | if2;
    
    return 0;
}
static int solveSinglePumaInverse(const PmCartesian *tran,
                           double AA, double BB, double CC, double DD,
                           double *joint_out,
                           const KINEMATICS_INVERSE_FLAGS *iflags,
                           KINEMATICS_FORWARD_FLAGS *fflags)
{
    PmHomogeneous hom;
    PmPose worldPose;

    double t1, t2, t3;
    double k;
    double sumSq;

    double th1, th2, th3, th23, th4, th5, th6;

    double s1, c1;
    double s3, c3;
    double s23, c23;
    double px, py, pz;

    const double EPS = 1e-6;

    /* reset flags */
    *fflags = 0;

    /* convert pose */
    worldPose.tran = *tran;
    worldPose.rot.s = AA;
    worldPose.rot.x = BB;
    worldPose.rot.y = CC;
    worldPose.rot.z = DD;

    pmPoseHomConvert(&worldPose, &hom);

    /* remove effect of d6 parameter */
    px = hom.tran.x - PUMA_D6 * hom.rot.z.x;
    py = hom.tran.y - PUMA_D6 * hom.rot.z.y;
    pz = hom.tran.z - PUMA_D6 * hom.rot.z.z;

    /* origin offset d1 */
    pz = pz - PUMA_D1;

    /* ---- Joint 1 (Shoulder) ---- */
    sumSq = px*px + py*py - PUMA_D3*PUMA_D3;
    
    if (sumSq < 0) sumSq = 0;  // 防止负数开方

    // if (*iflags & PUMA_SHOULDER_RIGHT)
    //     th1 = atan2(py, px) - atan2(PUMA_D3, -sqrt(sumSq));
    // else
        th1 = atan2(py, px) - atan2(PUMA_D3,  sqrt(sumSq));

    s1 = sin(th1);
    c1 = cos(th1);

    /* ---- Joint 3 (Elbow) ---- */
    double k_forJ3 = sqrt(sumSq) - PUMA_A1;

    k = (k_forJ3*k_forJ3 + pz*pz - PUMA_A2*PUMA_A2 -
         PUMA_A3*PUMA_A3 - PUMA_D4*PUMA_D4) / (2.0 * PUMA_A2);

    double AbsA3 = fabs(PUMA_A3);
    double sqrtArg = PUMA_A3*PUMA_A3 + PUMA_D4*PUMA_D4 - k*k;
    if (sqrtArg < 0) sqrtArg = 0;  // 防止负数开方

    // if (*iflags & PUMA_ELBOW_DOWN)
        th3 = atan2(AbsA3, PUMA_D4) + atan2(k, -sqrt(sqrtArg));
    // else
    //     th3 = atan2(AbsA3, PUMA_D4) + atan2(k,  sqrt(sqrtArg));

    s3 = sin(th3);
    c3 = cos(th3);

    /* ---- Joint 2 ---- */
    double XX = c1*px + s1*py - PUMA_A1;

    t1 = (-PUMA_A3 - PUMA_A2*c3) * pz + XX * (PUMA_A2*s3 + PUMA_D4);
    t2 = (PUMA_A2*s3 + PUMA_D4) * pz + (PUMA_A3 + PUMA_A2*c3) * XX;
    t3 = pz*pz + XX*XX;

    th23 = atan2(t1, t2);
    th2 = th23 - th3;

    s23 = t1 / t3;
    c23 = t2 / t3;

    /* ========== 提取目标旋转矩阵 R_target ========== */
    double Rtar[3][3] = {
        {hom.rot.x.x, hom.rot.y.x, hom.rot.z.x},
        {hom.rot.x.y, hom.rot.y.y, hom.rot.z.y},
        {hom.rot.x.z, hom.rot.y.z, hom.rot.z.z}
    };

    /* ========== 计算 R03（基座到第3关节） ========== */
    /* 使用标准DH参数：alpha1=-π/2, alpha2=0, alpha3=π/2 */
    /* ========== 计算 R03 (级联法) ========== */
    double T01[4][4], T12[4][4], T23[4][4];
    double T02[4][4], T03[4][4];

    // 这里的参数顺序：q, d, a, alpha
    get_dh_matrix(th1, PUMA_D1, PUMA_A1, -M_PI_2, T01);
    get_dh_matrix(th2, 0.0,     PUMA_A2, 0.0,     T12);
    get_dh_matrix(th3, 0.0,     PUMA_A3, M_PI_2,  T23);

    // T02 = T01 * T12
    matMul4x4(T01, T12, T02);
    // T03 = T02 * T23
    matMul4x4(T02, T23, T03);

    /* 提取 R03 (T03 的前三行三列) */
    double R03[3][3];
    for(int i=0; i<3; i++) {
        for(int j=0; j<3; j++) {
            R03[i][j] = T03[i][j];
        }
    }

    /* ========== 计算 R36 = R03^T * R_target ========== */
    double R36[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            R36[i][j] = R03[0][i]*Rtar[0][j] +
                        R03[1][i]*Rtar[1][j] +
                        R03[2][i]*Rtar[2][j];
        }
    }

    /* 提取关键元素 */
    double r13 = R36[0][2], r23 = R36[1][2], r33 = R36[2][2];
    double r31 = R36[2][0], r32 = R36[2][1];
    double r11 = R36[0][0], r12 = R36[0][1];
    double r21 = R36[1][0], r22 = R36[1][1];

    /* ========== 求解腕部关节 (Z-Y-Z欧拉角) ========== */
    /* th5 由 cos(th5) = r33 确定 */
    double th5_candidate = atan2(sqrt(r13*r13 + r23*r23), r33);  // [0, pi]

    /* 判断是否接近奇异 (sin(th5) ≈ 0) */
    if (fabs(sin(th5_candidate)) > EPS) {
        /* 常规情况：sin(th5) != 0 */
        th4 = atan2(r23, r13);
        th5 = th5_candidate;
        th6 = atan2(r32, -r31);
    } else {
        /* 奇异情况：th5 ≈ 0 或 π */
        if (fabs(r33 - 1.0) < 1e-6) {
            /* th5 ≈ 0 (cos(th5) ≈ +1) */
            th5 = 0;
            th4 = 0;
            th6 = atan2(r21, r11);
        } else {
            /* th5 ≈ π (cos(th5) ≈ -1) */
            th5 = PM_PI;
            th4 = 0;
            th6 = atan2(r21, r11);
        }
    }

    /* ========== wrist_flip 翻转 ========== */
    // if (*iflags & PUMA_WRIST_FLIP) {
    //     th4 += PM_PI;
    //     th5 = -th5;
    //     th6 += PM_PI;
    // }

    /* 角度归一化到 (-π, π) */
    th4 = atan2(sin(th4), cos(th4));
    th5 = atan2(sin(th5), cos(th5));
    th6 = atan2(sin(th6), cos(th6));

    /* 输出关节角度（转换为度） */
    joint_out[0] = th1 * 180.0 / PM_PI;
    joint_out[1] = th2 * 180.0 / PM_PI;
    joint_out[2] = th3 * 180.0 / PM_PI;
    joint_out[3] = th4 * 180.0 / PM_PI;
    joint_out[4] = th5 * 180.0 / PM_PI;
    joint_out[5] = th6 * 180.0 / PM_PI;

    return 0;
}  
int kinematicsInverse(const EmcPose *world,
                                   double *joint,
                                   const KINEMATICS_INVERSE_FLAGS *iflags,
                                   KINEMATICS_FORWARD_FLAGS *fflags)
{
    KINEMATICS_FORWARD_FLAGS ff1, ff2;
    /* 转轴和小车 */
    joint[12] = world->oo;
    joint[36] = world->ay;
    joint[37] = world->by;
    /* 第一机械臂：输入 world->tran + (AA,BB,CC,DD) 输出 joint[0..5] */
    solveSinglePumaInverse(&world->tran,
                    world->ax, world->u, world->v, world->w,
                    &joint[0],
                    iflags, &ff1);

    /* 第二机械臂：输入 world->tran2 + (EE,FF,GG,HH) 输出 joint[6..11] */
    solveSinglePumaInverse(&world->tran2,
                    world->bx, world->uu, world->vv, world->ww,
                    &joint[6],
                    iflags, &ff2);

    /* 组合 forward flags（可按需 OR） */
    *fflags = ff1 | ff2;
    printf("joint[0~5]= %f %f %f %f %f %f\n", joint[0], joint[1], joint[2], joint[3], joint[4], joint[5]);
    printf("worldxyz= %f %f %f\n", world->tran.x, world->tran.y, world->tran.z);
    fflush(stdout);
    return 0;
}
                             

/* Kinematics type */
static KINEMATICS_TYPE ktype = -1;

KINEMATICS_TYPE kinematicsType()
{
    return ktype;
}

/* Initialize kinematics parameters with default values */


/* Helper function to extract axis values from EmcPose to array */


/* Module parameters */
#define DOUBLEROBOTKINS_DEFAULT_COORDINATES "XYZABCUVW"
static char *coordinates = DOUBLEROBOTKINS_DEFAULT_COORDINATES;
RTAPI_MP_STRING(coordinates, "Axis Configuration");

static char *kinstype = "b"; // default to KINEMATICS_BOTH
RTAPI_MP_STRING(kinstype, "Kinematics Type (Identity,Both,Forward,Inverse)");

/* Module exports */
KINS_NOT_SWITCHABLE
EXPORT_SYMBOL(kinematicsType);
EXPORT_SYMBOL(kinematicsForward);
EXPORT_SYMBOL(kinematicsInverse);
MODULE_LICENSE("GPL");

static int comp_id;

/* Module initialization */
int rtapi_app_main(void) {
    kparms ksetup;
    
    // Parse kinematics type
    switch (*kinstype) {
      case 'b': case 'B': ktype = KINEMATICS_BOTH;         break;
      case 'f': case 'F': ktype = KINEMATICS_FORWARD_ONLY; break;
      case 'i': case 'I': ktype = KINEMATICS_INVERSE_ONLY; break;
      case '1': default:  ktype = KINEMATICS_IDENTITY;     break;
    }
    
    // Initialize HAL component
    comp_id = hal_init("DoubleRobotkins");
    if(comp_id < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, 
                       "DOUBLEROBOTKINS: ERROR: hal_init() failed\n");
        return comp_id;
    }
    
    // Setup kinematics parameters
    ksetup.max_joints       = MAX_JOINTS;
    ksetup.allow_duplicates = 1;
    
    
    rtapi_print_msg(RTAPI_MSG_INFO, 
                   "DOUBLEROBOTKINS: installed with %d joints, %d axes\n",
                   MAX_JOINTS, MAX_AXIS);
    rtapi_print_msg(RTAPI_MSG_INFO, 
                   "DOUBLEROBOTKINS: coordinates=%s, type=%c\n",
                   coordinates, *kinstype);
    
    hal_ready(comp_id);
    return 0;
}

/* Module cleanup */
void rtapi_app_exit(void) {
    hal_exit(comp_id);
    rtapi_print_msg(RTAPI_MSG_INFO, "DOUBLEROBOTKINS: unloaded\n");
}