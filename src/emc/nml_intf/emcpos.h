/********************************************************************
* Description: emcpos.h
*
*   Derived from a work by Fred Proctor & Will Shackleford
*
* Author:
* License: GPL Version 2
* System: Linux
*    
* Copyright (c) 2004 All rights reserved.
*
* Last change:
********************************************************************/
#ifndef EMCPOS_H
#define EMCPOS_H

#include "posemath.h"		/* PmCartesian */
#define MAX_AXIS 36 //新增的最大编程坐标轴数
// typedef struct EmcPose {
//     PmCartesian tran;
//     double a, b, c;
//     double u, v, w;
//     double extra_axis[MAX_AXIS];
// } EmcPose;
// 修改
typedef struct EmcPose {
    PmCartesian tran;
    double a, b, c;
    double u, v, w;
    
    union {
        double extra_axis[MAX_AXIS];
        struct {
            double _reserved[9];  // extra_axis[0-8] 保留,把xyzabcuvw映射过来
            // &a = extra_axis[3];
            double aa;  // extra_axis[9]  - AXIS_MASK_AA
            double bb;  // extra_axis[10] - AXIS_MASK_BB
            double cc;  // extra_axis[11] - AXIS_MASK_CC
            double dd;  // extra_axis[12] - AXIS_MASK_DD
            double ee;  // extra_axis[13] - AXIS_MASK_EE
            double ff;  // extra_axis[14] - AXIS_MASK_FF
            double gg;  // extra_axis[15] - AXIS_MASK_GG
            double hh;  // extra_axis[16] - AXIS_MASK_HH
            double ll;  // extra_axis[17] - AXIS_MASK_LL
            double mm;  // extra_axis[18] - AXIS_MASK_MM
            double nn;  // extra_axis[19] - AXIS_MASK_NN
            double oo;  // extra_axis[20] - AXIS_MASK_OO
            double pp;  // extra_axis[21] - AXIS_MASK_PP
            double qq;  // extra_axis[22] - AXIS_MASK_QQ
            double rr;  // extra_axis[23] - AXIS_MASK_RR
            double ss;  // extra_axis[24] - AXIS_MASK_SS
            double tt;  // extra_axis[25] - AXIS_MASK_TT
            double uu;  // extra_axis[26] - AXIS_MASK_UU
            double vv;  // extra_axis[27] - AXIS_MASK_VV
            double ww;  // extra_axis[28] - AXIS_MASK_WW
            
            union {
                struct {
                    double xx;  // extra_axis[29] - AXIS_MASK_XX
                    double yy;  // extra_axis[30] - AXIS_MASK_YY
                    double zz;  // extra_axis[31] - AXIS_MASK_ZZ
                };
                PmCartesian tran2;  // tran2.x = xx, tran2.y = yy, tran2.z = zz
            };
            double ax; // extra_axis[32] - AXIS_MASK_AX
            double ay; // extra_axis[33] - AXIS_MASK_AY
            double az; // extra_axis[34] - AXIS_MASK_AZ
            double at; // extra_axis[35] - AXIS_MASK_AT
        };
    };
} EmcPose;
#define ZERO_EMC_POSE(pos) do { \
pos.tran.x = 0.0;               \
pos.tran.y = 0.0;               \
pos.tran.z = 0.0;               \
pos.a = 0.0;                    \
pos.b = 0.0;                    \
pos.c = 0.0;                    \
pos.u = 0.0;                    \
pos.v = 0.0;                    \
pos.w = 0.0;                    \
for (int i = 0; i < MAX_AXIS; ++i) pos.extra_axis[i] = 0.0; \
} while(0)

#endif
