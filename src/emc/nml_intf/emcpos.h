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
    PmCartesian tran;   // X Y Z
    double a, b, c;
    double u, v, w;

    union {
        double extra_axis[MAX_AXIS];

        struct {
            /* 0~8 : 预留（xyzabcuvw 映射用） */
            double _reserved[9];

            /* 9~17 : XX YY ZZ AA BB CC UU VV WW */
            union {
                struct {
                    double xx;  //  9
                    double yy;  // 10
                    double zz;  // 11
                };
                PmCartesian tran2;   // tran2.x=xx, y=yy, z=zz
            };

            double aa;  // 12
            double bb;  // 13
            double cc;  // 14
            double uu;  // 15
            double vv;  // 16
            double ww;  // 17

            /* 18~26 : LL MM NN OO PP QQ RR SS TT */
            double ll;  // 18
            double mm;  // 19
            double nn;  // 20
            double oo;  // 21
            double pp;  // 22
            double qq;  // 23
            double rr;  // 24
            double ss;  // 25
            double tt;  // 26

            /* 27~35 : AX AY AZ AT DD EE FF GG HH */
            double ax;  // 27
            double ay;  // 28
            double az;  // 29
            double at;  // 30
            double dd;  // 31
            double ee;  // 32
            double ff;  // 33
            double gg;  // 34
            double hh;  // 35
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
