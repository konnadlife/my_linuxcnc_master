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
    
    for (int i = 0; i < MAX_AXIS; i++) {
        pos->extra_axis[i] = 0.0;
    }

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
    if (MAX_AXIS > 9) {
        for (int i = 9; i < MAX_AXIS; i++) {
            out->extra_axis[i] = p1->extra_axis[i] + p2->extra_axis[i];
        }
    }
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
    if (MAX_AXIS > 9) {
        for (int i = 9; i < MAX_AXIS; i++) {
            out->extra_axis[i] = p1->extra_axis[i] - p2->extra_axis[i];
        }
    }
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
int emcPoseToPmCartesianMultyChannel(EmcPose const * const pose,
        PmCartesian * const xyz, PmCartesian * const abc, PmCartesian * const uvw,int channel_id)
{
    #ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_INPUT_MISSING;
    } 
    if (!xyz | !abc || !uvw) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
#endif
    if (channel_id == 0) {
        //Direct copy of translation struct for xyz
        *xyz = pose->tran;

        //Convert ABCUVW axes into 2 pairs of 3D lines
        abc->x = pose->a;
        abc->y = pose->b;
        abc->z = pose->c;

        uvw->x = pose->u;
        uvw->y = pose->v;
        uvw->z = pose->w;
    } else if (channel_id == 1) {
        *xyz = pose->tran2;
        abc->x = pose->aa;
        abc->y = pose->bb;
        abc->z = pose->cc;

        uvw->x = pose->uu;
        uvw->y = pose->vv;
        uvw->z = pose->ww;
    } else if (channel_id == 2) {
        *xyz = pose->tran3;
        abc->x = pose->oo;
        abc->y = pose->pp;
        abc->z = pose->qq;

        uvw->x = pose->rr;
        uvw->y = pose->ss;
        uvw->z = pose->tt;
    } else if (channel_id == 3) {
        *xyz = pose->tran4;
        abc->x = pose->da;
        abc->y = pose->db;
        abc->z = pose->dc;

        uvw->x = pose->gg;
        uvw->y = pose->hh;
        uvw->z = pose->dp;
    } else{
        return EMCPOSE_ERR_INPUT_MISSING;
    }
    return EMCPOSE_ERR_OK;
}
int emcPoseToPmCartesianMultyChannel_48axis(EmcPose const * const pose,
        PmCartesian * const xyz, PmCartesian * const abc, PmCartesian * const uvw,PmCartesian * const def,int channel_id)
{
    #ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_INPUT_MISSING;
    } 
    if (!xyz | !abc || !uvw) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
#endif
    if (channel_id == 0) {
        //Direct copy of translation struct for xyz
        *xyz = pose->tran;

        //Convert ABCUVW axes into 2 pairs of 3D lines
        abc->x = pose->a;
        abc->y = pose->b;
        abc->z = pose->c;

        uvw->x = pose->u;
        uvw->y = pose->v;
        uvw->z = pose->w;

        def->x = pose->ax;
        def->y = pose->ay;
        def->z = pose->az;
    } else if (channel_id == 1) {
        *xyz = pose->tran2;
        abc->x = pose->aa;
        abc->y = pose->bb;
        abc->z = pose->cc;

        uvw->x = pose->uu;
        uvw->y = pose->vv;
        uvw->z = pose->ww;

        def->x = pose->bx;
        def->y = pose->by;
        def->z = pose->bz;
    } else if (channel_id == 2) {
        *xyz = pose->tran3;
        abc->x = pose->oo;
        abc->y = pose->pp;
        abc->z = pose->qq;

        uvw->x = pose->rr;
        uvw->y = pose->ss;
        uvw->z = pose->tt;

        def->x = pose->cx;
        def->y = pose->cy;
        def->z = pose->cz;
    } else if (channel_id == 3) {
        *xyz = pose->tran4;
        abc->x = pose->da;
        abc->y = pose->db;
        abc->z = pose->dc;

        uvw->x = pose->gg;
        uvw->y = pose->hh;
        uvw->z = pose->dp;

        def->x = pose->dx;
        def->y = pose->dy;
        def->z = pose->dz;
    } else{
        return EMCPOSE_ERR_INPUT_MISSING;
    }
    return EMCPOSE_ERR_OK;
}
int emcPoseToPmCartesianMultyChannel_48axisq(EmcPose const * const pose,
        PmCartesian * const xyz, PmCartesian * const abc, PmQuaternion * const duvw,double* const e,double* const f,int channel_id)
{
    #ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_INPUT_MISSING;
    } 
    if (!xyz | !abc || !uvw) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
#endif
    if (channel_id == 0) {
        //Direct copy of translation struct for xyz
        *xyz = pose->tran;

        //Convert ABCUVW axes into 2 pairs of 3D lines
        abc->x = pose->a;
        abc->y = pose->b;
        abc->z = pose->c;

        duvw->s = pose->ax;
        duvw->x = pose->u;
        duvw->y = pose->v;
        duvw->z = pose->w;

        *e = pose->ay;
        *f = pose->az;
        
    } else if (channel_id == 1) {
        *xyz = pose->tran2;
        abc->x = pose->aa;
        abc->y = pose->bb;
        abc->z = pose->cc;

        duvw->s = pose->bx;
        duvw->x = pose->uu;
        duvw->y = pose->vv;
        duvw->z = pose->ww;

        *e = pose->by;
        *f = pose->bz;
    } else if (channel_id == 2) {
        *xyz = pose->tran3;
        abc->x = pose->oo;
        abc->y = pose->pp;
        abc->z = pose->qq;

        duvw->s = pose->cx;
        duvw->x = pose->rr;
        duvw->y = pose->ss;
        duvw->z = pose->tt;

        *e = pose->cy;
        *f = pose->cz;
    } else if (channel_id == 3) {
        *xyz = pose->tran4;
        abc->x = pose->da;
        abc->y = pose->db;
        abc->z = pose->dc;

        duvw->s = pose->dx;
        duvw->x = pose->gg;
        duvw->y = pose->hh;
        duvw->z = pose->dp;

        *e = pose->dy;
        *f = pose->dz;
    } else{
        return EMCPOSE_ERR_INPUT_MISSING;
    }
    return EMCPOSE_ERR_OK;
}
int emcPoseToPmCartesian_extraaxis(
        EmcPose const * const pose,
        PmCartesian * const xyz,
        PmCartesian * const abc,
        PmCartesian * const uvw,
        PmCartesian * const xyz1,
        PmQuaternion * const AABBCCDD,
        PmQuaternion * const EEFFGGHH,
        double * const OO,
        double * const MM,
        double * const NN, PmCartesian * const abc1, PmCartesian * const uvw1,
        double * const LL, double * const PP, double * const QQ, 
        double * const RR, double * const SS, double * const TT)
{
#ifdef EMCPOSE_PEDANTIC
    if (!pose || !xyz || !abc || !uvw || !extra || !extraCount)
        return EMCPOSE_ERR_INPUT_MISSING;
#endif

    // 原有部分
    *xyz = pose->tran;
    abc->x = pose->a; abc->y = pose->b; abc->z = pose->c;
    uvw->x = pose->u; uvw->y = pose->v; uvw->z = pose->w;
    // 暂时无用部分
    abc1->x = pose->aa; abc1->y = pose->bb; abc1->z = pose->cc;
    uvw1->x = pose->ee; uvw1->y = pose->ff; uvw1->z = pose->gg;
    *LL = pose->ll;
    *PP = pose->pp;
    *QQ = pose->qq;
    *RR = pose->rr;
    *SS = pose->ss;
    *TT = pose->tt;
    // 新增部分 SS代表第一个悬丝的长度和角度；TT代表第二个悬丝的长度
    *xyz1 = pose->tran2;
    AABBCCDD->s = pose->aa; AABBCCDD->x = pose->bb; AABBCCDD->y = pose->cc; AABBCCDD->z = pose->dd;
    EEFFGGHH->s = pose->ee; EEFFGGHH->x = pose->ff; EEFFGGHH->y = pose->gg; EEFFGGHH->z = pose->hh;
    *OO = pose->oo;
    *MM = pose->mm;
    *NN = pose->nn;
    return EMCPOSE_ERR_OK;
}
int MyXYZCorrect(PmCartesian * const xyz, PmCartesian * const xyz1, double SS, double TT, PmQuaternion * const AABBCCDD, PmQuaternion * const EEFFGGHH)
{
    if (SS == 0 && TT == 0) {
        return EMCPOSE_ERR_OK;
    } else {

    // direction quat
    PmQuaternion q1;
    PmQuaternion q2;
    q1.s = AABBCCDD->s;
    q1.x = AABBCCDD->x;
    q1.y = AABBCCDD->y;
    q1.z = AABBCCDD->z;
    q2.s = EEFFGGHH->s;
    q2.x = EEFFGGHH->x;
    q2.y = EEFFGGHH->y;
    q2.z = EEFFGGHH->z;
    // length (PP)
    double L1 = SS;
    double L2 = TT;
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
    xyz->x -= D1.x * L1;
    xyz->y -= D1.y * L1;
    xyz->z -= D1.z * L1;
    xyz1->x -= D2.x * L2;
    xyz1->y -= D2.y * L2;
    xyz1->z -= D2.z * L2;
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
int pmCartesianToEmcPoseMultyChannel(PmCartesian const * const xyz,
        PmCartesian const * const abc, PmCartesian const * const uvw, EmcPose * const pose, int channel_id){
        #ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
    if (!xyz || !abc || !uvw) {
        return EMCPOSE_ERR_INPUT_MISSING;
   }
#endif
    
    if (channel_id == 0) {
        //Direct copy of translation struct for xyz
        pose->tran = *xyz;

        //Convert ABCUVW axes into 2 pairs of 3D lines
        pose->a = abc->x;
        pose->b = abc->y;
        pose->c = abc->z;

        pose->u = uvw->x;
        pose->v = uvw->y;
        pose->w = uvw->z;
    } else if (channel_id == 1) {
        pose->tran2 = *xyz;
        pose->aa = abc->x;
        pose->bb = abc->y;
        pose->cc = abc->z;

        pose->uu = uvw->x;
        pose->vv = uvw->y;
        pose->ww = uvw->z;
    } else if (channel_id == 2) {
        pose->tran3 = *xyz;
        pose->oo = abc->x;
        pose->pp = abc->y;
        pose->qq = abc->z;

        pose->rr = uvw->x;
        pose->ss = uvw->y;
        pose->tt = uvw->z;
    } else if (channel_id == 3) {
        pose->tran4 = *xyz;
        pose->da = abc->x;
        pose->db = abc->y;
        pose->dc = abc->z;
        pose->gg = uvw->x;
        pose->hh = uvw->y;
        pose->dp = uvw->z;
    } else{
        return EMCPOSE_ERR_INPUT_MISSING;
    }
    return EMCPOSE_ERR_OK;
}
int pmCartesianToEmcPoseMultyChannel_48axis(PmCartesian const * const xyz,
        PmCartesian const * const abc, PmCartesian const * const uvw,PmCartesian const * const def, EmcPose * const pose, int channel_id){
        #ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
    if (!xyz || !abc || !uvw) {
        return EMCPOSE_ERR_INPUT_MISSING;
   }
#endif
    
    if (channel_id == 0) {
        //Direct copy of translation struct for xyz
        pose->tran = *xyz;

        //Convert ABCUVW axes into 2 pairs of 3D lines
        pose->a = abc->x;
        pose->b = abc->y;
        pose->c = abc->z;

        pose->u = uvw->x;
        pose->v = uvw->y;
        pose->w = uvw->z;

        pose->ax = def->x;
        pose->ay = def->y;
        pose->az = def->z;
    } else if (channel_id == 1) {
        pose->tran2 = *xyz;
        pose->aa = abc->x;
        pose->bb = abc->y;
        pose->cc = abc->z;

        pose->uu = uvw->x;
        pose->vv = uvw->y;
        pose->ww = uvw->z;

        pose->bx = def->x;
        pose->by = def->y;
        pose->bz = def->z;
    } else if (channel_id == 2) {
        pose->tran3 = *xyz;
        pose->oo = abc->x;
        pose->pp = abc->y;
        pose->qq = abc->z;

        pose->rr = uvw->x;
        pose->ss = uvw->y;
        pose->tt = uvw->z;

        pose->cx = def->x;
        pose->cy = def->y;
        pose->cz = def->z;
    } else if (channel_id == 3) {
        pose->tran4 = *xyz;
        pose->da = abc->x;
        pose->db = abc->y;
        pose->dc = abc->z;
        pose->gg = uvw->x;
        pose->hh = uvw->y;
        pose->dp = uvw->z;

        pose->dx = def->x;
        pose->dy = def->y;
        pose->dz = def->z;
    } else{
        return EMCPOSE_ERR_INPUT_MISSING;
    }
    return EMCPOSE_ERR_OK;
}
int pmCartesianToEmcPoseMultyChannel_48axisq(PmCartesian const * const xyz,
        PmCartesian const * const abc, PmQuaternion const * const duvw,double const e, double const f,EmcPose * const pose, int channel_id){
        #ifdef EMCPOSE_PEDANTIC
    if (!pose) {
        return EMCPOSE_ERR_OUTPUT_MISSING;
    }
    if (!xyz || !abc || !uvw) {
        return EMCPOSE_ERR_INPUT_MISSING;
   }
#endif
    
    if (channel_id == 0) {
        //Direct copy of translation struct for xyz
        pose->tran = *xyz;

        //Convert ABCUVW axes into 2 pairs of 3D lines
        pose->a = abc->x;
        pose->b = abc->y;
        pose->c = abc->z;

        pose->ax = duvw->s;
        pose->u = duvw->x;
        pose->v = duvw->y;
        pose->w = duvw->z;

        pose->ay = e;
        pose->az = f;
    } else if (channel_id == 1) {
        pose->tran2 = *xyz;
        pose->aa = abc->x;
        pose->bb = abc->y;
        pose->cc = abc->z;

        pose->bx = duvw->s;
        pose->uu = duvw->x;
        pose->vv = duvw->y;
        pose->ww = duvw->z;

        pose->by = e;
        pose->bz = f;
    } else if (channel_id == 2) {
        pose->tran3 = *xyz;
        pose->oo = abc->x;
        pose->pp = abc->y;
        pose->qq = abc->z;

        pose->cx = duvw->s;
        pose->rr = duvw->x;
        pose->ss = duvw->y;
        pose->tt = duvw->z;

        pose->cy = e;
        pose->cz = f;
    } else if (channel_id == 3) {
        pose->tran4 = *xyz;
        pose->da = abc->x;
        pose->db = abc->y;
        pose->dc = abc->z;

        pose->dx = duvw->s;
        pose->gg = duvw->x;
        pose->hh = duvw->y;
        pose->dp = duvw->z;

        pose->dy = e;
        pose->dz = f;
    } else{
        return EMCPOSE_ERR_INPUT_MISSING;
    }
    return EMCPOSE_ERR_OK;
}
int pmCartesianToEmcPose_extra(PmCartesian const * const xyz,
        PmCartesian const * const abc, PmCartesian const * const uvw,
        PmCartesian const * const xyz1,
        PmQuaternion const * const AABBCCDD, PmQuaternion const * const EEFFGGHH,
        double const OO, double const MM, double const NN,
        EmcPose * const pose)
{
#ifdef EMCPOSE_PEDANTIC
    if (!pose || !xyz || !abc || !uvw || !xyz1 || !AABBCCDD || !EEFFGGHH)
        return EMCPOSE_ERR_INPUT_MISSING;
#endif

    // 原有部分
    pose->tran = *xyz;
    pose->a = abc->x; pose->b = abc->y; pose->c = abc->z;
    pose->u = uvw->x; pose->v = uvw->y; pose->w = uvw->z;

    pose->tran2 = *xyz1;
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
