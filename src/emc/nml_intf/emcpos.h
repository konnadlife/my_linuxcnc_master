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
#define MAX_AXIS 48 //新增的最大编程坐标轴数
// typedef struct EmcPose {
//     PmCartesian tran;
//     double a, b, c;
//     double u, v, w;
//     double extra_axis[MAX_AXIS];
// } EmcPose;
// 修改
typedef struct EmcPose {
    /* 主轴 */
    PmCartesian tran;   // X Y Z
    double a, b, c;
    double u, v, w;

    union {
        double extra_axis[MAX_AXIS];   // 48

        struct {
            /* 0~8 : 预留（xyzabcuvw 映射用） */
            double _reserved[9];

            /* 9~11 : AX AY AZ */
            double ax;   //  9
            double ay;   // 10
            double az;   // 11

            /* 12~14 : XX YY ZZ */
            union {
                struct {
                    double xx;  // 12
                    double yy;  // 13
                    double zz;  // 14
                };
                PmCartesian tran2;
            };

            /* 15~17 : AA BB CC */
            double aa;   // 15
            double bb;   // 16
            double cc;   // 17

            /* 18~20 : UU VV WW */
            double uu;   // 18
            double vv;   // 19
            double ww;   // 20

            /* 21~23 : BX BY BZ */
            double bx;   // 21
            double by;   // 22
            double bz;   // 23

            /* 24~26 : LL MM NN  → tran3 */
            union {
                struct {
                    double ll;  // 24
                    double mm;  // 25
                    double nn;  // 26
                };
                PmCartesian tran3;
            };

            /* 27~32 : OO PP QQ RR SS TT */
            double oo;   // 27
            double pp;   // 28
            double qq;   // 29
            double rr;   // 30
            double ss;   // 31
            double tt;   // 32

            /* 33~35 : CX CY CZ */
            double cx;   // 33
            double cy;   // 34
            double cz;   // 35

            /* 36~38 : DD EE FF → tran4 */
            union {
                struct {
                    double dd;  // 36
                    double ee;  // 37
                    double ff;  // 38
                };
                PmCartesian tran4;
            };

            /* 39~41 : DA DB DC */
            double da;   // 39
            double db;   // 40
            double dc;   // 41

            /* 42~44 : GG HH DP */
            double gg;   // 42
            double hh;   // 43
            double dp;   // 44

            /* 45~47 : DX DY DZ */
            double dx;   // 45
            double dy;   // 46
            double dz;   // 47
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
