/********************************************************************
* Description: initraj.cc
*   INI file initialization for trajectory level
*
*   Derived from a work by Fred Proctor & Will Shackleford
*
* Author:
* License: GPL Version 2
* System: Linux
*    
* Copyright (c) 2004 All rights reserved.
********************************************************************/

#include <stdio.h>		// NULL
#include <stdlib.h>		// atol()
#include <string.h>		// strlen()
#include <ctype.h>		// isspace()

#include "emc.hh"
#include "emcpos.h"             // EmcPose
#include "rcs_print.hh"
#include "posemath.h"		// PM_POSE, PM_RPY
#include "emcIniFile.hh"
#include "initraj.hh"		// these decls
#include "emcglb.h"		/*! \todo TRAVERSE_RATE (FIXME) */
#include "inihal.hh"
#include <rtapi_string.h>

extern value_inihal_data old_inihal_data;

/*
  loadKins()

  JOINTS <int>                  number of joints (DOF) in system

  calls:

  emcTrajSetJoints(int joints);
*/

static int loadKins(EmcIniFile *trajInifile)
{
    trajInifile->EnableExceptions(EmcIniFile::ERR_CONVERSION);

    try {
	int joints = 0;
	trajInifile->Find(&joints, "JOINTS", "KINS");

        if (0 != emcTrajSetJoints(joints)) {
            return -1;
        }
    }
   
    catch (EmcIniFile::Exception &e) {
        e.Print();
        return -1;
    }
    
    return 0;
}


/*
  loadTraj()

  Loads INI file params for traj

  COORDINATES <char[]>            axes in system
  LINEAR_UNITS <float>            units per mm
  ANGULAR_UNITS <float>           units per degree
  DEFAULT_LINEAR_VELOCITY <float> default linear velocity
  MAX_LINEAR_VELOCITY <float>     max linear velocity
  DEFAULT_LINEAR_ACCELERATION <float> default linear acceleration
  MAX_LINEAR_ACCELERATION <float>     max linear acceleration

  calls:

  emcTrajSetAxes(int axes, int axismask);
  emcTrajSetUnits(double linearUnits, double angularUnits);
  emcTrajSetVelocity(double vel, double ini_maxvel);
  emcTrajSetAcceleration(double acc);
  emcTrajSetMaxVelocity(double vel);
  emcTrajSetMaxAcceleration(double acc);
  */

static int loadTraj(EmcIniFile *trajInifile)
{
    EmcLinearUnits linearUnits;
    EmcAngularUnits angularUnits;
    double vel;
    double acc;

    trajInifile->EnableExceptions(EmcIniFile::ERR_CONVERSION);

    try{
		int spindles = 1;
		trajInifile->Find(&spindles, "SPINDLES", "TRAJ");
		if (0 != emcTrajSetSpindles(spindles)) {
			return -1;
		}
    }

    catch (EmcIniFile::Exception &e) {
        e.Print();
        return -1;
    }

    try{
	unsigned long long axismask = 0;
    // COORDINATES = X Y Z A B C U V W AA BB CC DD EE FF GG HH LL MM NN OO PP QQ RR SS TT UU VV WW XX YY ZZ
	const char *coord = trajInifile->Find("COORDINATES", "TRAJ");
    
	// if(coord) {
	//     if(strchr(coord, 'x') || strchr(coord, 'X')) {
	//          axismask |= 1;
    //         }
	//     if(strchr(coord, 'y') || strchr(coord, 'Y')) {
	//          axismask |= 2;
    //         }
	//     if(strchr(coord, 'z') || strchr(coord, 'Z')) {
	//          axismask |= 4;
    //         }
	//     if(strchr(coord, 'a') || strchr(coord, 'A')) {
	//          axismask |= 8;
    //         }
	//     if(strchr(coord, 'b') || strchr(coord, 'B')) {
	//          axismask |= 16;
    //         }
	//     if(strchr(coord, 'c') || strchr(coord, 'C')) {
	//          axismask |= 32;
    //         }
	//     if(strchr(coord, 'u') || strchr(coord, 'U')) {
	//          axismask |= 64;
    //         }
	//     if(strchr(coord, 'v') || strchr(coord, 'V')) {
	//          axismask |= 128;
    //         }
	//     if(strchr(coord, 'w') || strchr(coord, 'W')) {
	//          axismask |= 256;
    //         }
	// } else {
	//     axismask = 1 | 2 | 4;		// default: XYZ machine
	// }
    // 修改
    if (coord) {

    char buf[512];
    strncpy(buf, coord, sizeof(buf));
    buf[sizeof(buf)-1] = 0;

    char *token = strtok(buf, " \t");

    while (token) {
        /* 1-letter axes : 0~8 */
        if (!strcasecmp(token, "X"))       axismask |= (1ULL << 0);
        else if (!strcasecmp(token, "Y"))  axismask |= (1ULL << 1);
        else if (!strcasecmp(token, "Z"))  axismask |= (1ULL << 2);
        else if (!strcasecmp(token, "A"))  axismask |= (1ULL << 3);
        else if (!strcasecmp(token, "B"))  axismask |= (1ULL << 4);
        else if (!strcasecmp(token, "C"))  axismask |= (1ULL << 5);
        else if (!strcasecmp(token, "U"))  axismask |= (1ULL << 6);
        else if (!strcasecmp(token, "V"))  axismask |= (1ULL << 7);
        else if (!strcasecmp(token, "W"))  axismask |= (1ULL << 8);
        /* AX / AY / AZ : 9~11 */
        else if (!strcasecmp(token, "AX")) axismask |= (1ULL << 9);
        else if (!strcasecmp(token, "AY")) axismask |= (1ULL << 10);
        else if (!strcasecmp(token, "AZ")) axismask |= (1ULL << 11);
        /* doubled axes : 12~20 */
        else if (!strcasecmp(token, "XX")) axismask |= (1ULL << 12);
        else if (!strcasecmp(token, "YY")) axismask |= (1ULL << 13);
        else if (!strcasecmp(token, "ZZ")) axismask |= (1ULL << 14);
        else if (!strcasecmp(token, "AA")) axismask |= (1ULL << 15);
        else if (!strcasecmp(token, "BB")) axismask |= (1ULL << 16);
        else if (!strcasecmp(token, "CC")) axismask |= (1ULL << 17);
        else if (!strcasecmp(token, "UU")) axismask |= (1ULL << 18);
        else if (!strcasecmp(token, "VV")) axismask |= (1ULL << 19);
        else if (!strcasecmp(token, "WW")) axismask |= (1ULL << 20);
        /* BX / BY / BZ : 21~23 */
        else if (!strcasecmp(token, "BX")) axismask |= (1ULL << 21);
        else if (!strcasecmp(token, "BY")) axismask |= (1ULL << 22);
        else if (!strcasecmp(token, "BZ")) axismask |= (1ULL << 23);
        /* LL ~ TT : 24~32 */
        else if (!strcasecmp(token, "LL")) axismask |= (1ULL << 24);
        else if (!strcasecmp(token, "MM")) axismask |= (1ULL << 25);
        else if (!strcasecmp(token, "NN")) axismask |= (1ULL << 26);
        else if (!strcasecmp(token, "OO")) axismask |= (1ULL << 27);
        else if (!strcasecmp(token, "PP")) axismask |= (1ULL << 28);
        else if (!strcasecmp(token, "QQ")) axismask |= (1ULL << 29);
        else if (!strcasecmp(token, "RR")) axismask |= (1ULL << 30);
        else if (!strcasecmp(token, "SS")) axismask |= (1ULL << 31);
        else if (!strcasecmp(token, "TT")) axismask |= (1ULL << 32);
        /* CX / CY / CZ : 33~35 */
        else if (!strcasecmp(token, "CX")) axismask |= (1ULL << 33);
        else if (!strcasecmp(token, "CY")) axismask |= (1ULL << 34);
        else if (!strcasecmp(token, "CZ")) axismask |= (1ULL << 35);
        /* DD / EE / FF : 36~38 */
        else if (!strcasecmp(token, "DD")) axismask |= (1ULL << 36);
        else if (!strcasecmp(token, "EE")) axismask |= (1ULL << 37);
        else if (!strcasecmp(token, "FF")) axismask |= (1ULL << 38);
        /* DA / DB / DC : 39~41 */
        else if (!strcasecmp(token, "DA")) axismask |= (1ULL << 39);
        else if (!strcasecmp(token, "DB")) axismask |= (1ULL << 40);
        else if (!strcasecmp(token, "DC")) axismask |= (1ULL << 41);
        /* GG / HH / DP : 42~44 */
        else if (!strcasecmp(token, "GG")) axismask |= (1ULL << 42);
        else if (!strcasecmp(token, "HH")) axismask |= (1ULL << 43);
        else if (!strcasecmp(token, "DP")) axismask |= (1ULL << 44);
        /* DX / DY / DZ : 45~47 */
        else if (!strcasecmp(token, "DX")) axismask |= (1ULL << 45);
        else if (!strcasecmp(token, "DY")) axismask |= (1ULL << 46);
        else if (!strcasecmp(token, "DZ")) axismask |= (1ULL << 47);
        token = strtok(NULL, " \t");
    }


    } else {
        /* default
         AXIS_MASK_X =   1ULL << 0, AXIS_MASK_Y =   1ULL << 1, AXIS_MASK_Z =   1ULL << 2,
        AXIS_MASK_A =   1ULL << 3, AXIS_MASK_B =   1ULL << 4, AXIS_MASK_C =   1ULL << 5,
        AXIS_MASK_U =   1ULL << 6, AXIS_MASK_V =   1ULL << 7, AXIS_MASK_W =   1ULL << 8,
        AXIS_MASK_AA = 1ULL << 9, AXIS_MASK_BB =  1ULL << 10, AXIS_MASK_CC =  1ULL << 11,
        AXIS_MASK_DD = 1ULL << 12, AXIS_MASK_EE =  1ULL << 13, AXIS_MASK_FF =  1ULL << 14,
        AXIS_MASK_GG = 1ULL << 15, AXIS_MASK_HH =  1ULL << 16,
        AXIS_MASK_LL = 1ULL << 17, AXIS_MASK_MM =  1ULL << 18, AXIS_MASK_NN =  1ULL << 19,
        AXIS_MASK_OO = 1ULL << 20, AXIS_MASK_PP =  1ULL << 21, AXIS_MASK_QQ =  1ULL << 22,
        AXIS_MASK_RR = 1ULL << 23, AXIS_MASK_SS =  1ULL << 24, AXIS_MASK_TT =  1ULL << 25,
        AXIS_MASK_UU = 1ULL << 26, AXIS_MASK_VV =  1ULL << 27, AXIS_MASK_WW =  1ULL << 28,
        AXIS_MASK_XX = 1ULL << 29, AXIS_MASK_YY =  1ULL << 30, AXIS_MASK_ZZ =  1ULL << 31,
        AXIS_MASK_AX = 1ULL << 32, AXIS_MASK_AY =  1ULL << 33, AXIS_MASK_AZ =  1ULL << 34,
        AXIS_MASK_AT = 1ULL << 35
         */
        axismask = 1 | 2 | 4; // default XYZ
    }
        if (0 != emcTrajSetAxes(axismask)) {
            if (emc_debug & EMC_DEBUG_CONFIG) {
                rcs_print("bad return value from emcTrajSetAxes\n");
            }
            return -1;
        }

        linearUnits = 0;
        trajInifile->FindLinearUnits(&linearUnits, "LINEAR_UNITS", "TRAJ");
        angularUnits = 0;
        trajInifile->FindAngularUnits(&angularUnits, "ANGULAR_UNITS", "TRAJ");
        if (0 != emcTrajSetUnits(linearUnits, angularUnits)) {
            rcs_print("emcTrajSetUnits failed to set "
                      "[TRAJ]LINEAR_UNITS or [TRAJ]ANGULAR_UNITS\n");
            return -1;
        }

        vel = 1.0;
        trajInifile->Find(&vel, "DEFAULT_LINEAR_VELOCITY", "TRAJ");
        old_inihal_data.traj_default_velocity = vel;

        // and set dynamic value
        if (0 != emcTrajSetVelocity(0, vel)) { //default velocity on startup 0
            if (emc_debug & EMC_DEBUG_CONFIG) {
                rcs_print("bad return value from emcTrajSetVelocity\n");
            }
            return -1;
        }

        vel = 1e99; // by default, use AXIS limit
        trajInifile->Find(&vel, "MAX_LINEAR_VELOCITY", "TRAJ");
        // XXX CJR merge question: Set something in TrajConfig here?
        old_inihal_data.traj_max_velocity = vel;

        // and set dynamic value
        if (0 != emcTrajSetMaxVelocity(vel)) {
            if (emc_debug & EMC_DEBUG_CONFIG) {
                rcs_print("bad return value from emcTrajSetMaxVelocity\n");
            }
            return -1;
        }

        acc = 1e99; // let the axis values apply
        trajInifile->Find(&acc, "DEFAULT_LINEAR_ACCELERATION", "TRAJ");
        if (0 != emcTrajSetAcceleration(acc)) {
            if (emc_debug & EMC_DEBUG_CONFIG) {
                rcs_print("bad return value from emcTrajSetAcceleration\n");
            }
            return -1;
        }
        old_inihal_data.traj_default_acceleration = acc;

        acc = 1e99; // let the axis values apply
        trajInifile->Find(&acc, "MAX_LINEAR_ACCELERATION", "TRAJ");
        if (0 != emcTrajSetMaxAcceleration(acc)) {
            if (emc_debug & EMC_DEBUG_CONFIG) {
                rcs_print("bad return value from emcTrajSetMaxAcceleration\n");
            }
            return -1;
        }
        old_inihal_data.traj_max_acceleration = acc;

        int arcBlendEnable = 1;
        int arcBlendFallbackEnable = 0;
        int arcBlendOptDepth = 50;
        int arcBlendGapCycles = 4;
        double arcBlendRampFreq = 100.0;
        double arcBlendTangentKinkRatio = 0.1;

        trajInifile->Find(&arcBlendEnable, "ARC_BLEND_ENABLE", "TRAJ");
        trajInifile->Find(&arcBlendFallbackEnable, "ARC_BLEND_FALLBACK_ENABLE", "TRAJ");
        trajInifile->Find(&arcBlendOptDepth, "ARC_BLEND_OPTIMIZATION_DEPTH", "TRAJ");
        trajInifile->Find(&arcBlendGapCycles, "ARC_BLEND_GAP_CYCLES", "TRAJ");
        trajInifile->Find(&arcBlendRampFreq, "ARC_BLEND_RAMP_FREQ", "TRAJ");
        trajInifile->Find(&arcBlendTangentKinkRatio, "ARC_BLEND_KINK_RATIO", "TRAJ");

        if (0 != emcSetupArcBlends(arcBlendEnable, arcBlendFallbackEnable,
                    arcBlendOptDepth, arcBlendGapCycles, arcBlendRampFreq, arcBlendTangentKinkRatio)) {
            if (emc_debug & EMC_DEBUG_CONFIG) {
                rcs_print("bad return value from emcSetupArcBlends\n");
            }
            return -1;
        } 

        old_inihal_data.traj_arc_blend_enable = arcBlendEnable;
        old_inihal_data.traj_arc_blend_fallback_enable = arcBlendFallbackEnable;
        old_inihal_data.traj_arc_blend_optimization_depth = arcBlendOptDepth;
        old_inihal_data.traj_arc_blend_gap_cycles = arcBlendGapCycles;
        old_inihal_data.traj_arc_blend_ramp_freq = arcBlendRampFreq;
        old_inihal_data.traj_arc_blend_tangent_kink_ratio = arcBlendTangentKinkRatio;
        //TODO update inihal

        double maxFeedScale = 1.0;
        trajInifile->Find(&maxFeedScale, "MAX_FEED_OVERRIDE", "DISPLAY");

        if (0 != emcSetMaxFeedOverride(maxFeedScale)) {
            if (emc_debug & EMC_DEBUG_CONFIG) {
                rcs_print("bad return value from emcSetMaxFeedOverride\n");
            }
            return -1;
        } 
        
        int j_inhibit = 0;
        int h_inhibit = 0;
        trajInifile->Find(&j_inhibit, "NO_PROBE_JOG_ERROR", "TRAJ");
        trajInifile->Find(&h_inhibit, "NO_PROBE_HOME_ERROR", "TRAJ");
        if (0 != emcSetProbeErrorInhibit(j_inhibit, h_inhibit)) {
            if (emc_debug & EMC_DEBUG_CONFIG) {
                rcs_print("bad return value from emcSetProbeErrorInhibit\n");
            }
            return -1;
        }
    }

    catch (EmcIniFile::Exception &e) {
        e.Print();
        return -1;
    }
    try{
        const char *inistring;
        unsigned char coordinateMark[6] = { 1, 1, 1, 0, 0, 0 };
        int t;
        int len;
        char homes[LINELEN];
        char home[LINELEN];
        EmcPose homePose = {0.0};
        double d;
        if (NULL != (inistring = trajInifile->Find("HOME", "TRAJ"))) {
            // [TRAJ]HOME is important for genhexkins.c kinetmaticsForward()
            // and probably other non-identity kins that solve the forward
            // kinematics with an iterative algorithm when the homePose
            // is not all zeros

            // found it, now interpret it according to coordinateMark[]
            rtapi_strxcpy(homes, inistring);
            len = 0;
            for (t = 0; t < 6; t++) {
                if (!coordinateMark[t]) {
                    continue;    // position t at index of next non-zero mark
                }
                // there is a mark, so read the string for a value
                if (1 == sscanf(&homes[len], "%254s", home) &&
                    1 == sscanf(home, "%lf", &d)) {
                    // got an entry, index into coordinateMark[] is 't'
                    if (t == 0)
                        homePose.tran.x = d;
                    else if (t == 1)
                        homePose.tran.y = d;
                    else if (t == 2)
                        homePose.tran.z = d;
                    else if (t == 3)
                        homePose.a = d;
                    else if (t == 4)
                        homePose.b = d;
                    else if (t == 5)
                        homePose.c = d;
/*
 * The following have no effect. The loop only counts [0..5].
                    else if (t == 6)
                        homePose.u = d;
                    else if (t == 7)
                        homePose.v = d;
                    else
                        homePose.w = d;
*/

                    // position string ptr past this value
                    len += strlen(home);
                    // and at start of next value
                    while ((len < LINELEN) && (homes[len] == ' ' || homes[len] == '\t')) {
                        len++;
                    }
                    if (len >= LINELEN) {
                        break;    // out of for loop
                    }
                } else {
                    // badly formatted entry
                    rcs_print("invalid INI file value for [TRAJ] HOME: %s\n",
                          inistring);
                        return -1;
                }
            }  // end of for-loop on coordinateMark[]
        }
        if (0 != emcTrajSetHome(homePose)) {
            if (emc_debug & EMC_DEBUG_CONFIG) {
                rcs_print("bad return value from emcTrajSetHome\n");
            }
            return -1;
        }
     } //try

    catch (EmcIniFile::Exception &e) {
        e.Print();
        return -1;
    }
    return 0;
}

/*
  iniTraj(const char *filename)

  Loads INI file parameters for trajectory, from [TRAJ] section
 */
int iniTraj(const char *filename)
{
    EmcIniFile trajInifile;

    if (trajInifile.Open(filename) == false) {
	return -1;
    }
    // load trajectory values
    if (0 != loadKins(&trajInifile)) {
	return -1;
    }
    // load trajectory values
    if (0 != loadTraj(&trajInifile)) {
	return -1;
    }

    return 0;
}
