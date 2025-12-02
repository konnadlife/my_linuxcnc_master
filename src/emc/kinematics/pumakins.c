/*****************************************************************
* Description: pumakins.c
*   Kinematics for puma typed robots
*   Set the params using HAL to fit your robot
*
*   Derived from a work by Fred Proctor
*
*   modified by rdp to add effect of D6 parameter (see pumagui)
*
* Author:
* License: GPL Version 2
* System: Linux
*
* Copyright (c) 2004 All rights reserved.
*
* Last change:
*******************************************************************
*/
#include "pumakins.h"
#include "posemath.h"
#include "rtapi.h"
#include "rtapi_math.h"
#include "rtapi_string.h"
#include "hal.h"
#include "kinematics.h"
#include "switchkins.h"

struct haldata {
    hal_float_t *a2, *a3, *d3, *d4, *d6, *a1, *d1;
} *haldata = 0;

#define PUMA_A2 (*(haldata->a2))
#define PUMA_A3 (*(haldata->a3))
#define PUMA_D3 (*(haldata->d3))
#define PUMA_D4 (*(haldata->d4))
#define PUMA_D6 (*(haldata->d6))
#define PUMA_A1 (*(haldata->a1))
#define PUMA_D1 (*(haldata->d1))

static int pumaKinematicsForward(const double * joint,
                                 EmcPose * world,
                                 const KINEMATICS_FORWARD_FLAGS * fflags,
                                 KINEMATICS_INVERSE_FLAGS * iflags)
{
   (void)fflags;
   double s1, s2, s3, s4, s5, s6;
   double c1, c2, c3, c4, c5, c6;
   double s23;
   double c23;
   double t1, t2, t3, t4, t5;
   double sumSq, k;
   PmHomogeneous hom;
   PmPose worldPose;
   PmRpy rpy;

   /* Calculate sin of joints for future use */
   s1 = sin(joint[0]*PM_PI/180);
   s2 = sin(joint[1]*PM_PI/180);
   s3 = sin(joint[2]*PM_PI/180);
   s4 = sin(joint[3]*PM_PI/180);
   s5 = sin(joint[4]*PM_PI/180);
   s6 = sin(joint[5]*PM_PI/180);

   /* Calculate cos of joints for future use */
   c1 = cos(joint[0]*PM_PI/180);
   c2 = cos(joint[1]*PM_PI/180);
   c3 = cos(joint[2]*PM_PI/180);
   c4 = cos(joint[3]*PM_PI/180);
   c5 = cos(joint[4]*PM_PI/180);
   c6 = cos(joint[5]*PM_PI/180);

   s23 = c2 * s3 + s2 * c3;
   c23 = c2 * c3 - s2 * s3;

   /* Calculate terms to be used in definition of... */
   /* first column of rotation matrix.               */
   t1 = c4 * c5 * c6 - s4 * s6;
   t2 = s23 * s5 * c6;
   t3 = s4 * c5 * c6 + c4 * s6;
   t4 = c23 * t1 - t2;
   t5 = c23 * s5 * c6;

   /* Define first column of rotation matrix */
   hom.rot.x.x = c1 * t4 + s1 * t3;
   hom.rot.x.y = s1 * t4 - c1 * t3;
   hom.rot.x.z = -s23 * t1 - t5;

   /* Calculate terms to be used in definition of...  */
   /* second column of rotation matrix.               */
   t1 = -c4 * c5 * s6 - s4 * c6;
   t2 = s23 * s5 * s6;
   t3 = c4 * c6 - s4 * c5 * s6;
   t4 = c23 * t1 + t2;
   t5 = c23 * s5 * s6;

   /* Define second column of rotation matrix */
   hom.rot.y.x = c1 * t4 + s1 * t3;
   hom.rot.y.y = s1 * t4 - c1 * t3;
   hom.rot.y.z = -s23 * t1 + t5;

   /* Calculate term to be used in definition of... */
   /* third column of rotation matrix.              */
   t1 = c23 * c4 * s5 + s23 * c5;

   /* Define third column of rotation matrix */
   hom.rot.z.x = -c1 * t1 - s1 * s4 * s5;
   hom.rot.z.y = -s1 * t1 + c1 * s4 * s5;
   hom.rot.z.z = s23 * c4 * s5 - c23 * c5;

   /* Calculate term to be used in definition of...  */
   /* position vector.                               */
   t1 = PUMA_A2 * c2 + PUMA_A3 * c23 - PUMA_D4 * s23;

   /* Define position vector */
   hom.tran.x = c1 * t1 - PUMA_D3 * s1;
   hom.tran.y = s1 * t1 + PUMA_D3 * c1;
   hom.tran.z = -PUMA_A3 * s23 - PUMA_A2 * s2 - PUMA_D4 * c23;

   /* Calculate terms to be used to...   */
   /* determine flags.                   */
   sumSq = hom.tran.x * hom.tran.x + hom.tran.y * hom.tran.y -
           PUMA_D3 * PUMA_D3;
   k = (sumSq + hom.tran.z * hom.tran.z - PUMA_A2 * PUMA_A2 -
       PUMA_A3 * PUMA_A3 - PUMA_D4 * PUMA_D4) /
       (2.0 * PUMA_A2);

   /* reset flags */
   *iflags = 0;

   /* Set shoulder-up flag if necessary */
   if (fabs(joint[0]*PM_PI/180 - atan2(hom.tran.y, hom.tran.x) +
       atan2(PUMA_D3, -sqrt(sumSq))) < FLAG_FUZZ)
   {
     *iflags |= PUMA_SHOULDER_RIGHT;
   }

   /* Set elbow down flag if necessary */
   if (fabs(joint[2]*PM_PI/180 - atan2(PUMA_A3, PUMA_D4) +
       atan2(k, -sqrt(PUMA_A3 * PUMA_A3 +
       PUMA_D4 * PUMA_D4 - k * k))) < FLAG_FUZZ)
   {
      *iflags |= PUMA_ELBOW_DOWN;
   }

   /* set singular flag if necessary */
   t1 = -hom.rot.z.x * s1 + hom.rot.z.y * c1;
   t2 = -hom.rot.z.x * c1 * c23 - hom.rot.z.y * s1 * c23 +
         hom.rot.z.z * s23;
   if (fabs(t1) < SINGULAR_FUZZ && fabs(t2) < SINGULAR_FUZZ)
   {
      *iflags |= PUMA_SINGULAR;
   }

   /* if not singular set wrist flip flag if necessary */
   else{
     if (! (fabs(joint[3]*PM_PI/180 - atan2(t1, t2)) < FLAG_FUZZ))
     {
       *iflags |= PUMA_WRIST_FLIP;
     }
   }
  /*  add effect of d6 parameter */
    hom.tran.x = hom.tran.x + hom.rot.z.x*PUMA_D6;
    hom.tran.y = hom.tran.y + hom.rot.z.y*PUMA_D6;
    hom.tran.z = hom.tran.z + hom.rot.z.z*PUMA_D6;

   /* convert hom.rot to world->quat */
   pmHomPoseConvert(&hom, &worldPose);
   pmQuatRpyConvert(&worldPose.rot,&rpy);
   world->tran = worldPose.tran;
   world->a = rpy.r * 180.0/PM_PI;
   world->b = rpy.p * 180.0/PM_PI;
   world->c = rpy.y * 180.0/PM_PI;


   /* return 0 and exit */
   return 0;
}
// 原始
static int pumaKinematicsInverse(const EmcPose * world,
                                 double * joint,
                                 const KINEMATICS_INVERSE_FLAGS * iflags,
                                 KINEMATICS_FORWARD_FLAGS * fflags)
{
   PmHomogeneous hom;
   PmPose worldPose;
   PmRpy rpy;

   double t1, t2, t3;
   double k;
   double sumSq;

   double th1;
   double th3;
   double th23;
   double th2;
   double th4;
   double th5;
   double th6;

   double s1, c1;
   double s3, c3;
   double s23, c23;
   double s4, c4;
   double s5, c5;
   double s6, c6;
   double px, py, pz;

   /* reset flags */
   *fflags = 0;

   /* convert pose to hom */
   worldPose.tran = world->tran;
   rpy.r = world->a*PM_PI/180.0;
   rpy.p = world->b*PM_PI/180.0;
   rpy.y = world->c*PM_PI/180.0;
   pmRpyQuatConvert(&rpy,&worldPose.rot);
   pmPoseHomConvert(&worldPose, &hom);

  /* remove effect of d6 parameter */
   px = hom.tran.x - PUMA_D6*hom.rot.z.x;
   py = hom.tran.y - PUMA_D6*hom.rot.z.y;
   pz = hom.tran.z - PUMA_D6*hom.rot.z.z;

   /* Joint 1 (2 independent solutions) */

   /* save sum of squares for this and subsequent calcs */
   sumSq = px * px + py * py -
           PUMA_D3 * PUMA_D3;

   /* FIXME-- is use of + sqrt shoulder right or left? */
   if (*iflags & PUMA_SHOULDER_RIGHT){
     th1 = atan2(py, px) - atan2(PUMA_D3, -sqrt(sumSq));
   }
   else{
     th1 = atan2(py, px) - atan2(PUMA_D3, sqrt(sumSq));
   }

   /* save sin, cos for later calcs */
   s1 = sin(th1);
   c1 = cos(th1);

   /* Joint 3 (2 independent solutions) */

   k = (sumSq + pz * pz - PUMA_A2 * PUMA_A2 -
       PUMA_A3 * PUMA_A3 - PUMA_D4 * PUMA_D4) / (2.0 * PUMA_A2);

   /* FIXME-- is use of + sqrt elbow up or down? */
   if (*iflags & PUMA_ELBOW_DOWN){
     th3 = atan2(PUMA_A3, PUMA_D4) - atan2(k, -sqrt(PUMA_A3 * PUMA_A3 + PUMA_D4 * PUMA_D4 - k * k));
   }
   else{
     th3 = atan2(PUMA_A3, PUMA_D4) -
           atan2(k, sqrt(PUMA_A3 * PUMA_A3 + PUMA_D4 * PUMA_D4 - k * k));
   }

   /* compute sin, cos for later calcs */
   s3 = sin(th3);
   c3 = cos(th3);

   /* Joint 2 */

   t1 = (-PUMA_A3 - PUMA_A2 * c3) * pz +
        (c1 * px + s1 * py) * (PUMA_A2 * s3 - PUMA_D4);
   t2 = (PUMA_A2 * s3 - PUMA_D4) * pz +
        (PUMA_A3 + PUMA_A2 * c3) * (c1 * px + s1 * py);
   t3 = pz * pz + (c1 * px + s1 * py) *
        (c1 * px + s1 * py);

   th23 = atan2(t1, t2);
   th2 = th23 - th3;

   /* compute sin, cos for later calcs */
   s23 = t1 / t3;
   c23 = t2 / t3;

   /* Joint 4 */

   t1 = -hom.rot.z.x * s1 + hom.rot.z.y * c1;
   t2 = -hom.rot.z.x * c1 * c23 - hom.rot.z.y * s1 * c23 + hom.rot.z.z * s23;
   if (fabs(t1) < SINGULAR_FUZZ && fabs(t2) < SINGULAR_FUZZ){
     *fflags |= PUMA_REACH;
     th4 = joint[3]*PM_PI/180;            /* use current value */
   }
   else{
     th4 = atan2(t1, t2);
   }

   /* compute sin, cos for later calcs */
   s4 = sin(th4);
   c4 = cos(th4);

   /* Joint 5 */

   s5 = hom.rot.z.z * (s23 * c4) -
        hom.rot.z.x * (c1 * c23 * c4 + s1 * s4) -
        hom.rot.z.y * (s1 * c23 * c4 - c1 * s4);
   c5 =-hom.rot.z.x * (c1 * s23) - hom.rot.z.y *
        (s1 * s23) - hom.rot.z.z * c23;
   th5 = atan2(s5, c5);

   /* Joint 6 */

   s6 = hom.rot.x.z * (s23 * s4) - hom.rot.x.x *
        (c1 * c23 * s4 - s1 * c4) - hom.rot.x.y *
        (s1 * c23 * s4 + c1 * c4);
   c6 = hom.rot.x.x * ((c1 * c23 * c4 + s1 * s4) *
        c5 - c1 * s23 * s5) + hom.rot.x.y *
        ((s1 * c23 * c4 - c1 * s4) * c5 - s1 * s23 * s5) -
        hom.rot.x.z * (s23 * c4 * c5 + c23 * s5);
   th6 = atan2(s6, c6);

   /* FIXME-- is wrist flip the normal or offset results? */
   if (*iflags & PUMA_WRIST_FLIP){
     th4 = th4 + PM_PI;
     th5 = -th5;
     th6 = th6 + PM_PI;
   }

   /* copy out */
   joint[0] = th1*180/PM_PI;
   joint[1] = th2*180/PM_PI;
   joint[2] = th3*180/PM_PI;
   joint[3] = th4*180/PM_PI;
   joint[4] = th5*180/PM_PI;
   joint[5] = th6*180/PM_PI;

   return 0;
}

int pumaKinematicsSetup(const  int   comp_id,
                        const  char* coordinates,
                        kparms*      kp)
{
    (void)coordinates;
    int res=0;

    haldata = hal_malloc(sizeof(*haldata));
    if (!haldata) goto error;


    res += hal_pin_float_newf(HAL_IN, &(haldata->a2), comp_id,"%s.A2",kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &(haldata->a3), comp_id,"%s.A3",kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &(haldata->d3), comp_id,"%s.D3",kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &(haldata->d4), comp_id,"%s.D4",kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &(haldata->d6), comp_id,"%s.D6",kp->halprefix);
    if (res) { goto error; }

    PUMA_A2 = DEFAULT_PUMA560_A2;
    PUMA_A3 = DEFAULT_PUMA560_A3;
    PUMA_D3 = DEFAULT_PUMA560_D3;
    PUMA_D4 = DEFAULT_PUMA560_D4;
    PUMA_D6 = DEFAULT_PUMA560_D6;
  
    return 0;

error:
    return -1;
} // pumaKinematicsSetup()

// 修改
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
    
    /* 设置肩部右侧标志 */
    if (fabs(joint_in[0] * PM_PI / 180 - atan2(py_temp, px_temp) +
             atan2(PUMA_D3, -sqrt(fmax(sumSq, 0.0)))) < FLAG_FUZZ)
    {
        *iflags |= PUMA_SHOULDER_RIGHT;
    }
    
    /* 设置肘部向下标志 */
    double discriminant = PUMA_A3 * PUMA_A3 + PUMA_D4 * PUMA_D4 - k_flag * k_flag;
    if (fabs(joint_in[2] * PM_PI / 180 - atan2(PUMA_A3, PUMA_D4) +
             atan2(k_flag, -sqrt(fmax(discriminant, 0.0)))) < FLAG_FUZZ)
    {
        *iflags |= PUMA_ELBOW_DOWN;
    }
    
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
        if (!(fabs(joint_in[3] * PM_PI / 180 - atan2(t1, t2)) < FLAG_FUZZ))
        {
            *iflags |= PUMA_WRIST_FLIP;
        }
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
static int MypumaKinematicsForward(const double *joint,
                                    EmcPose *world,
                                    const KINEMATICS_FORWARD_FLAGS *fflags,
                                    KINEMATICS_INVERSE_FLAGS *iflags)
{
    (void)fflags;
    
    KINEMATICS_INVERSE_FLAGS if1, if2;
    /* 转轴和小车*/
    world->oo = joint[12];
    world->mm = joint[16];
    world->nn = joint[17];
    /* 第一机械臂：输入 joint[0..5]，输出 world->tran + (AA,BB,CC,DD) */
     solveSinglePumaForward(&joint[0],
                          &world->tran,
                          &world->aa, &world->bb, &world->cc, &world->dd,
                          &if1);
    
    /* 第二机械臂：输入 joint[6..11]，输出 world->tran2 + (EE,FF,GG,HH) */
    solveSinglePumaForward(&joint[6],
                          &world->tran2,
                          &world->ee, &world->ff, &world->gg, &world->hh,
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

    const double EPS = 1e-9;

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

    if (*iflags & PUMA_SHOULDER_RIGHT)
        th1 = atan2(py, px) - atan2(PUMA_D3, -sqrt(sumSq));
    else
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

    if (*iflags & PUMA_ELBOW_DOWN)
        th3 = atan2(AbsA3, PUMA_D4) + atan2(k, -sqrt(sqrtArg));
    else
        th3 = atan2(AbsA3, PUMA_D4) + atan2(k,  sqrt(sqrtArg));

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
    double R03[3][3];
    R03[0][0] =  c1*c23;   R03[0][1] = -c1*s23;   R03[0][2] =  s1;
    R03[1][0] =  s1*c23;   R03[1][1] = -s1*s23;   R03[1][2] = -c1;
    R03[2][0] =  s23;      R03[2][1] =  c23;      R03[2][2] =  0;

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
    if (*iflags & PUMA_WRIST_FLIP) {
        th4 += PM_PI;
        th5 = -th5;
        th6 += PM_PI;
    }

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
static int MypumaKinematicsInverse(const EmcPose *world,
                                   double *joint,
                                   const KINEMATICS_INVERSE_FLAGS *iflags,
                                   KINEMATICS_FORWARD_FLAGS *fflags)
{
    KINEMATICS_FORWARD_FLAGS ff1, ff2;
    /* 转轴和小车 */
    joint[12] = world->oo;
    joint[16] = world->mm;
    joint[17] = world->nn;
    /* 第一机械臂：输入 world->tran + (AA,BB,CC,DD) 输出 joint[0..5] */
    solveSinglePumaInverse(&world->tran,
                    world->aa, world->bb, world->cc, world->dd,
                    &joint[0],
                    iflags, &ff1);

    /* 第二机械臂：输入 world->tran2 + (EE,FF,GG,HH) 输出 joint[6..11] */
    solveSinglePumaInverse(&world->tran2,
                    world->ee, world->ff, world->gg, world->hh,
                    &joint[6],
                    iflags, &ff2);

    /* 组合 forward flags（可按需 OR） */
    *fflags = ff1 | ff2;

    return 0;
}
                             
int MypumaKinematicsSetup(const  int   comp_id,
                        const  char* coordinates,
                        kparms*      kp)
{
    (void)coordinates;
    int res=0;

    haldata = hal_malloc(sizeof(*haldata));
    if (!haldata) goto error;


    res += hal_pin_float_newf(HAL_IN, &(haldata->a2), comp_id,"%s.A2",kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &(haldata->a3), comp_id,"%s.A3",kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &(haldata->d3), comp_id,"%s.D3",kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &(haldata->d4), comp_id,"%s.D4",kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &(haldata->d6), comp_id,"%s.D6",kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &(haldata->a1), comp_id,"%s.A1",kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &(haldata->d1), comp_id,"%s.D1",kp->halprefix);
    if (res) { goto error; }

    // PUMA_A2 = DEFAULT_PUMA560_A2;
    // PUMA_A3 = DEFAULT_PUMA560_A3;
    // PUMA_D3 = DEFAULT_PUMA560_D3;
    // PUMA_D4 = DEFAULT_PUMA560_D4;
    // PUMA_D6 = DEFAULT_PUMA560_D6;
    PUMA_A1 = 350.0;  // <--- NEW: Default from your table
    PUMA_D1 = 765.5; // <--- NEW: Default from your table
    
    PUMA_A2 = 1200.0;  // Updated value
    PUMA_A3 = -200.0; // Updated value (Note: code handles squares properly, but signs matter for atan2)
    PUMA_D3 = 0.0;    // Updated: Your table has d3=0
    PUMA_D4 = 1170.0;  // Updated value
    PUMA_D6 = 274.9; // Updated value
  
    return 0;

error:
    return -1;
} // pumaKinematicsSetup()
int switchkinsSetup(kparms* kp,
                    KS* kset0, KS* kset1, KS* kset2,
                    KF* kfwd0, KF* kfwd1, KF* kfwd2,
                    KI* kinv0, KI* kinv1, KI* kinv2
                   )
{
    kp->kinsname    = "pumakins"; // !!! must agree with filename
    kp->halprefix   = "pumakins"; // hal pin names
    kp->required_coordinates = "xyzabc";
    kp->allow_duplicates     = 0;
    // kp->max_joints = strlen(kp->required_coordinates);
    kp->max_joints = 64;

    rtapi_print("\n!!! switchkins-type 0 is %s\n",kp->kinsname);
    // *kset0 = pumaKinematicsSetup;
    // *kfwd0 = pumaKinematicsForward;
    // *kinv0 = pumaKinematicsInverse;

    *kset1 = identityKinematicsSetup;
    *kfwd1 = identityKinematicsForward;
    *kinv1 = identityKinematicsInverse;

    *kset2 = userkKinematicsSetup;
    *kfwd2 = userkKinematicsForward;
    *kinv2 = userkKinematicsInverse;

    *kset0 = MypumaKinematicsSetup;
    *kfwd0 = MypumaKinematicsForward;
    *kinv0 = MypumaKinematicsInverse;

    return 0;
} // switchkinsSetup()
