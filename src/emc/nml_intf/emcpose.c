/********************************************************************
* Description: emcpose.c
*
*   Miscellaneous functions to handle EmcPose operations
*   Derived from a work by Fred Proctor & Will Shackleford
*
* Author: Robert W. Ellenberg
* License: GPL Version 2
* System: Linux
*    
* Copyright (c) 2014 All rights reserved.
*
********************************************************************/

#include "emcpose.h"
#include "posemath.h"
#include "rtapi_math.h"

//#define EMCPOSE_PEDANTIC

void emcPoseZero(EmcPose * const pos) {
#ifdef EMCPOSE_PEDANTIC
    if(!pos) {
        return EMCPOSE_ERR_INPUT_MISSING;
    }
#endif

    pos->tran.x = 0.0;               
    pos->tran.y = 0.0;               
    pos->tran.z = 0.0;               
    pos->a = 0.0;                    
    pos->b = 0.0;                    
    pos->c = 0.0;                    
    pos->u = 0.0;                    
    pos->v = 0.0;                    
    pos->w = 0.0;
}


int emcPoseAdd(EmcPose const * const p1, EmcPose const * const p2, EmcPose * const out)
{
#ifdef EMCPOSE_PEDANTIC
    if (!p1 || !p2) {
        return EMCPOSE_ERR_INPUT_MISSING;
    }
#endif

    pmCartCartAdd(&p1->tran, &p2->tran, &out->tran);
    out->a = p1->a + p2->a;
    out->b = p1->b + p2->b;
    out->c = p1->c + p2->c;
    out->u = p1->u + p2->u;
    out->v = p1->v + p2->v;
    out->w = p1->w + p2->w;
    return EMCPOSE_ERR_OK;
}

int emcPoseSub(EmcPose const * const p1, EmcPose const * const p2, EmcPose * const out)
{
#ifdef EMCPOSE_PEDANTIC
    if (!p1 || !p2) {
        return EMCPOSE_ERR_INPUT_MISSING;
    }
#endif

    pmCartCartSub(&p1->tran, &p2->tran, &out->tran);
    out->a = p1->a - p2->a;
    out->b = p1->b - p2->b;
    out->c = p1->c - p2->c;
    out->u = p1->u - p2->u;
    out->v = p1->v - p2->v;
    out->w = p1->w - p2->w;
    return EMCPOSE_ERR_OK;

}

int emcPoseSelfAdd(EmcPose * const self, EmcPose const * const p2)
{
    return emcPoseAdd(self, p2, self);
}

int emcPoseSelfSub(EmcPose * const self, EmcPose const * const p2)
{
    return emcPoseSub(self, p2, self);
}

int emcPoseToPmCartesian(EmcPose const * const pose,
        PmCartesian * const xyz, PmCartesian * const abc, PmCartesian * const uvw)
{

#ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_INPUT_MISSING;
    } 
    if (!xyz | !abc || !uvw) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
#endif

    //Direct copy of translation struct for xyz
    *xyz = pose->tran;

    //Convert ABCUVW axes into 2 pairs of 3D lines
    abc->x = pose->a;
    abc->y = pose->b;
    abc->z = pose->c;

    uvw->x = pose->u;
    uvw->y = pose->v;
    uvw->z = pose->w;
    return EMCPOSE_ERR_OK;
}
// 新增
int emcPoseToPmCartesian_extraaxis(
        EmcPose const * const pose,
        PmCartesian * const xyz,
        PmCartesian * const abc,
        PmCartesian * const uvw,
        PmCartesian * const XXYYZZ,
        PmQuaternion * const AABBCCDD,
        PmQuaternion * const EEFFGGHH,
        double * const OO,
        double * const MM,
        double * const NN)
{
#ifdef EMCPOSE_PEDANTIC
    if (!pose || !xyz || !abc || !uvw || !extra || !extraCount)
        return EMCPOSE_ERR_INPUT_MISSING;
#endif

    // 原有部分
    // *xyz = pose->tran;
    abc->x = pose->a; abc->y = pose->b; abc->z = pose->c;
    uvw->x = pose->u; uvw->y = pose->v; uvw->z = pose->w;
    // 新增部分 SS代表第一个悬丝的长度和角度；TT代表第二个悬丝的长度
    // *XXYYZZ = pose->tran2;
    AABBCCDD->s = pose->aa; AABBCCDD->x = pose->bb; AABBCCDD->y = pose->cc; AABBCCDD->z = pose->dd;
    EEFFGGHH->s = pose->ee; EEFFGGHH->x = pose->ff; EEFFGGHH->y = pose->gg; EEFFGGHH->z = pose->hh;
    *OO = pose->oo;
    // *MM = pose->mm;
    // *NN = pose->nn;
    // root pos
    if (pose->ss == 0 && pose->tt == 0) {
        *xyz = pose->tran;
        *XXYYZZ = pose->tran2;
    } else {
    PmCartesian root1 = pose->tran;
    PmCartesian root2 = pose->tran2;

    // direction quat
    PmQuaternion q1;
    PmQuaternion q2;
    q1.s = pose->aa;
    q1.x = pose->bb;
    q1.y = pose->cc;
    q1.z = pose->dd;
    q2.s = pose->ee;
    q2.x = pose->ff;
    q2.y = pose->gg;
    q2.z = pose->hh;
    // length (PP)
    double L1 = pose->ss;
    double L2 = pose->tt;
    // twist angle (QQ)
    // double th1 = pose->qq;
    // double th2 = pose->tt;

    // 默认方向 Z 轴
    PmCartesian zaxis = {0,0,1};

    // D = q1 * z * q1_conj
    PmCartesian D1;
    pmQuatCartMult(&q1, &zaxis, &D1); // 你已有这个函数
    // 归一化
    pmCartUnitEq(&D1);
    PmCartesian D2;
    pmQuatCartMult(&q2, &zaxis, &D2); // 你已有这个函数
    // 归一化
    pmCartUnitEq(&D2);

    // 末端位置
    xyz->x = root1.x - D1.x * L1;
    xyz->y = root1.y - D1.y * L1;
    xyz->z = root1.z - D1.z * L1;
    XXYYZZ->x = root2.x - D2.x * L2;
    XXYYZZ->y = root2.y - D2.y * L2;
    XXYYZZ->z = root2.z - D2.z * L2;
    // PmQuaternion twist1;
    // PmRotationVector rv1;
    // PmQuaternion twist2;
    // PmRotationVector rv2;
    // rv1.s = th1;
    // rv1.x = D1.x;
    // rv1.y = D1.y;
    // rv1.z = D1.z;
    // // pmRotQuatConvert 会自动归一化轴方向（debug 模式下会检查）
    // pmRotQuatConvert(&rv1, &twist1);
    // pmQuatQuatMult(&q1, &twist1, AABBCCDD);
    // rv2.s = th2;
    // rv2.x = D2.x;
    // rv2.y = D2.y;
    // rv2.z = D2.z;
    // // pmRotQuatConvert 会自动归一化轴方向（debug 模式下会检查）
    // pmRotQuatConvert(&rv2, &twist2);
    // pmQuatQuatMult(&q2, &twist2, EEFFGGHH);
    }
    return EMCPOSE_ERR_OK;
}

/**
 * Collect PmCartesian elements into 9D EmcPose structure.
 */
int pmCartesianToEmcPose(PmCartesian const * const xyz,
        PmCartesian const * const abc, PmCartesian const * const uvw, EmcPose * const pose)
{
#ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
    if (!xyz || !abc || !uvw) {
        return EMCPOSE_ERR_INPUT_MISSING;
   }
#endif
    //Direct copy of translation struct for xyz
    pose->tran = *xyz;

    pose->a = abc->x;
    pose->b = abc->y;
    pose->c = abc->z;

    pose->u = uvw->x;
    pose->v = uvw->y;
    pose->w = uvw->z;
    return EMCPOSE_ERR_OK;
}
// 新增
int pmCartesianToEmcPose_extra(PmCartesian const * const xyz,
        PmCartesian const * const abc, PmCartesian const * const uvw,
        PmCartesian const * const XXYYZZ,
        PmQuaternion const * const AABBCCDD, PmQuaternion const * const EEFFGGHH,
        double const OO, double const MM, double const NN,
        EmcPose * const pose)
{
#ifdef EMCPOSE_PEDANTIC
    if (!pose || !xyz || !abc || !uvw || !XXYYZZ || !AABBCCDD || !EEFFGGHH)
        return EMCPOSE_ERR_INPUT_MISSING;
#endif

    // 原有部分
    pose->tran = *xyz;
    pose->a = abc->x; pose->b = abc->y; pose->c = abc->z;
    pose->u = uvw->x; pose->v = uvw->y; pose->w = uvw->z;

    pose->tran2 = *XXYYZZ;
    pose->aa = AABBCCDD->s; pose->bb = AABBCCDD->x; pose->cc = AABBCCDD->y; pose->dd = AABBCCDD->z;
    pose->ee = EEFFGGHH->s; pose->ff = EEFFGGHH->x; pose->gg = EEFFGGHH->y; pose->hh = EEFFGGHH->z;
    pose->oo = OO;
    pose->mm = MM;
    pose->nn = NN;

    return EMCPOSE_ERR_OK;
}

int emcPoseSetXYZ(PmCartesian const * const xyz, EmcPose * const pose)
{
#ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
    if (!xyz) {
        return EMCPOSE_ERR_INPUT_MISSING;
   }
#endif

    pose->tran.x = xyz->x;
    pose->tran.y = xyz->y;
    pose->tran.z = xyz->z;
    return EMCPOSE_ERR_OK;
}


int emcPoseSetABC(PmCartesian const * const abc, EmcPose * const pose)
{
#ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
    if (!abc) {
        return EMCPOSE_ERR_INPUT_MISSING;
   }
#endif

    pose->a = abc->x;
    pose->b = abc->y;
    pose->c = abc->z;
    return EMCPOSE_ERR_OK;
}


int emcPoseSetUVW(PmCartesian const * const uvw, EmcPose * const pose)
{
#ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
    if (!uvw) {
        return EMCPOSE_ERR_INPUT_MISSING;
   }
#endif

    pose->u = uvw->x;
    pose->v = uvw->y;
    pose->w = uvw->z;

    return EMCPOSE_ERR_OK;
}


int emcPoseGetXYZ(EmcPose const * const pose, PmCartesian * const xyz)
{
#ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
    if (!xyz) {
        return EMCPOSE_ERR_INPUT_MISSING;
   }
#endif

    xyz->x = pose->tran.x;
    xyz->y = pose->tran.y;
    xyz->z = pose->tran.z;
    return EMCPOSE_ERR_OK;
}


int emcPoseGetABC(EmcPose const * const pose, PmCartesian * const abc)
{
#ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
    if (!abc) {
        return EMCPOSE_ERR_INPUT_MISSING;
   }
#endif

    abc->x = pose->a;
    abc->y = pose->b;
    abc->z = pose->c;
    return EMCPOSE_ERR_OK;
}


int emcPoseGetUVW(EmcPose const * const pose, PmCartesian * const uvw)
{
#ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
    if (!uvw) {
        return EMCPOSE_ERR_INPUT_MISSING;
   }
#endif

    uvw->x = pose->u;
    uvw->y = pose->v;
    uvw->z = pose->w;

    return EMCPOSE_ERR_OK;
}


/**
 * Find the magnitude of an EmcPose position, treating it like a single vector.
 */
int emcPoseMagnitude(EmcPose const * const pose, double * const out) {

#ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_INPUT_MISSING;
    }
    if (!out) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
#endif

    double mag = 0.0;
    mag += pmSq(pose->tran.x);
    mag += pmSq(pose->tran.y);
    mag += pmSq(pose->tran.z);
    mag += pmSq(pose->a);
    mag += pmSq(pose->b);
    mag += pmSq(pose->c);
    mag += pmSq(pose->u);
    mag += pmSq(pose->v);
    mag += pmSq(pose->w);
    mag = pmSqrt(mag);

    *out = mag;
    return EMCPOSE_ERR_OK;
}


/**
 * Return true for a numerically valid pose, or false for an invalid pose (or null pointer).
 */
int emcPoseValid(EmcPose const * const pose)
{

    if (!pose || 
            isnan(pose->tran.x) ||
            isnan(pose->tran.y) ||
            isnan(pose->tran.z) ||
            isnan(pose->a) ||
            isnan(pose->b) ||
            isnan(pose->c) ||
            isnan(pose->u) ||
            isnan(pose->v) ||
            isnan(pose->w)) {
        return 0;
    } else {
        return 1;
    }
}
