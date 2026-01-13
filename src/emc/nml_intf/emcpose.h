/********************************************************************
* Description: emcpose.h
*
*   Derived from a work by Fred Proctor & Will Shackleford
*
* Author: Robert W. Ellenberg
* License: GPL Version 2
* System: Linux
*    
* Copyright (c) 2004 All rights reserved.
*
********************************************************************/
#ifndef EMCPOSE_H
#define EMCPOSE_H

#include "emcpos.h"
#include "posemath.h"

typedef enum {
    EMCPOSE_ERR_OK = 0,
    EMCPOSE_ERR_FAIL = -1,
    EMCPOSE_ERR_INPUT_MISSING = -2,
    EMCPOSE_ERR_OUTPUT_MISSING = -3,
    EMCPOSE_ERR_ALL
} EmcPoseErr;

void emcPoseZero(EmcPose * const pos);

int emcPoseAdd(EmcPose const * const p1, EmcPose const * const p2, EmcPose * const out);
int emcPoseSub(EmcPose const * const p1, EmcPose const * const p2, EmcPose * const out);

int emcPoseToPmCartesian(EmcPose const * const pose,
        PmCartesian * const xyz, PmCartesian * const abc, PmCartesian * const uvw);
// 新增
int emcPoseToPmCartesian_extraaxis(EmcPose const * const pose,
        PmCartesian * const xyz, PmCartesian * const abc, PmCartesian * const uvw,PmCartesian * const xyz1,
        PmQuaternion * const AABBCCDD, PmQuaternion * const EEFFGGHH,
        double  * const OO, double * const MM, double * const NN, PmCartesian * const abc1, PmCartesian * const uvw1,double * const LL, double * const PP, double * const QQ, double * const RR, double * const SS, double * const TT);
int emcPoseToPmCartesianMultyChannel(EmcPose const * const pose,
        PmCartesian * const xyz, PmCartesian * const abc, PmCartesian * const uvw,int channel_id);
int emcPoseToPmCartesianMultyChannel_48axis(EmcPose const * const pose,
        PmCartesian * const xyz, PmCartesian * const abc, PmCartesian * const uvw,PmCartesian * const def,int channel_id);
int emcPoseToPmCartesianMultyChannel_48axisq(EmcPose const * const pose,
        PmCartesian * const xyz, PmCartesian * const abc, PmQuaternion * const duvw,double* const e,double* const f,int channel_id);
int MyXYZCorrect(PmCartesian * const xyz, PmCartesian * const xyz1, double SS, double TT, PmQuaternion * const AABBCCDD, PmQuaternion * const EEFFGGHH);
int pmCartesianToEmcPose(PmCartesian const * const xyz,
        PmCartesian const * const abc, PmCartesian const * const uvw, EmcPose * const pose);
int pmCartesianToEmcPoseMultyChannel(PmCartesian const * const xyz,
        PmCartesian const * const abc, PmCartesian const * const uvw, EmcPose * const pose, int channel_id);
int pmCartesianToEmcPoseMultyChannel_48axis(PmCartesian const * const xyz,
        PmCartesian const * const abc, PmCartesian const * const uvw,PmCartesian const * const def, EmcPose * const pose, int channel_id);
int pmCartesianToEmcPoseMultyChannel_48axisq(PmCartesian const * const xyz,
        PmCartesian const * const abc, PmQuaternion const * const duvw,double const e, double const f,EmcPose * const pose, int channel_id);
int pmCartesianToEmcPose_extra(PmCartesian const * const xyz,
        PmCartesian const * const abc, PmCartesian const * const uvw,
        PmCartesian const * const xyz1,
        PmQuaternion const * const AABBCCDD, PmQuaternion const * const EEFFGGHH,
        double const OO, double const MM, double const NN,
        EmcPose * const pose);
int emcPoseSelfAdd(EmcPose * const self, EmcPose const * const p2);
int emcPoseSelfSub(EmcPose * const self, EmcPose const * const p2);

int emcPoseSetXYZ(PmCartesian const * const xyz, EmcPose * const pose);
int emcPoseSetABC(PmCartesian const * const abc, EmcPose * const pose);
int emcPoseSetUVW(PmCartesian const * const uvw, EmcPose * const pose);

int emcPoseGetXYZ(EmcPose const * const pose, PmCartesian * const xyz);
int emcPoseGetABC(EmcPose const * const pose, PmCartesian * const abc);
int emcPoseGetUVW(EmcPose const * const pose, PmCartesian * const uvw);

int emcPoseMagnitude(EmcPose const * const pose, double * const out);

int emcPoseValid(EmcPose const * const pose);

#endif
