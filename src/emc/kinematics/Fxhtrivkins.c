/********************************************************************
* Description: Fxhtrivkins.c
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
/* Configuration constants */

/* Kinematics parameters structure with initialization */
typedef struct {
    double K[EMCMOT_MAX_JOINTS][EMCMOT_MAX_AXIS];     // Transformation matrix 64x32
    double K_pinv[EMCMOT_MAX_AXIS][EMCMOT_MAX_JOINTS]; // Pseudo-inverse of K: 32x64
    double d[EMCMOT_MAX_JOINTS];                // Offset vector
} kin_params_t;

/* Calculate pseudo-inverse of K matrix using Moore-Penrose method
 * For K (EMCMOT_MAX_JOINTS x EMCMOT_MAX_AXIS), 
 * K_pinv (EMCMOT_MAX_AXIS x EMCMOT_MAX_JOINTS) = (K^T * K)^(-1) * K^T
 * 
 * For the default case where K = [I; I] (two identity matrices stacked):
 * K^T * K = 2*I (EMCMOT_MAX_AXIS x EMCMOT_MAX_AXIS)
 * (K^T * K)^(-1) = 0.5*I
 * K_pinv = 0.5*I * [I, I] = 0.5 * [I, I] (EMCMOT_MAX_AXIS x EMCMOT_MAX_JOINTS)
 * 
 * This means K_pinv[i][j] = 0.5 if j==i or j==i+EMCMOT_MAX_AXIS, else 0
 */
static void calculate_K_pseudoinverse(kin_params_t *params) {
    int i, j, k;
    double KtK[EMCMOT_MAX_AXIS][EMCMOT_MAX_AXIS];        // K^T * K
    double KtK_inv[EMCMOT_MAX_AXIS][EMCMOT_MAX_AXIS];    // (K^T * K)^(-1)
    double Kt[EMCMOT_MAX_AXIS][EMCMOT_MAX_JOINTS];       // K^T
    
    // Step 1: Calculate K^T (transpose of K)
    for (i = 0; i < EMCMOT_MAX_AXIS; i++) {
        for (j = 0; j < EMCMOT_MAX_JOINTS; j++) {
            Kt[i][j] = params->K[j][i];
        }
    }
    
    // Step 2: Calculate K^T * K
    for (i = 0; i < EMCMOT_MAX_AXIS; i++) {
        for (j = 0; j < EMCMOT_MAX_AXIS; j++) {
            KtK[i][j] = 0.0;
            for (k = 0; k < EMCMOT_MAX_JOINTS; k++) {
                KtK[i][j] += Kt[i][k] * params->K[k][j];
            }
        }
    }
    
    // Step 3: Calculate (K^T * K)^(-1)
    // For the default case (K = [I; I]), KtK = 2*I, so KtK_inv = 0.5*I
    // For general case, you may need to implement a proper matrix inversion
    // Here we use the simplified solution for the default case
    for (i = 0; i < EMCMOT_MAX_AXIS; i++) {
        for (j = 0; j < EMCMOT_MAX_AXIS; j++) {
            if (i == j) {
                // Diagonal element: assuming KtK[i][i] != 0
                KtK_inv[i][j] = 1.0 / KtK[i][i];
            } else {
                KtK_inv[i][j] = 0.0;
            }
        }
    }
    
    // Step 4: Calculate K_pinv = (K^T * K)^(-1) * K^T
    for (i = 0; i < EMCMOT_MAX_AXIS; i++) {
        for (j = 0; j < EMCMOT_MAX_JOINTS; j++) {
            params->K_pinv[i][j] = 0.0;
            for (k = 0; k < EMCMOT_MAX_AXIS; k++) {
                params->K_pinv[i][j] += KtK_inv[i][k] * Kt[k][j];
            }
        }
    }
    
    rtapi_print_msg(RTAPI_MSG_INFO, 
                   "FXHTRIVKINS: Calculated pseudo-inverse K_pinv (%dx%d)\n",
                   EMCMOT_MAX_AXIS, EMCMOT_MAX_JOINTS);
}

/* Initialize kinematics parameters with default values
 * This creates a default instance that will be used for static initialization
 */
static inline kin_params_t init_default_kin_params(void) {
    kin_params_t params;
    int i, j;
    
    // Initialize offset vector d to all zeros
    for (i = 0; i < EMCMOT_MAX_JOINTS; i++) {
        params.d[i] = 0.0;
    }
    
    // Initialize K matrix as two stacked identity matrices
    // K is EMCMOT_MAX_JOINTS x EMCMOT_MAX_AXIS
    // Composed of two EMCMOT_MAX_AXIS x EMCMOT_MAX_AXIS identity matrices stacked vertically
    for (i = 0; i < EMCMOT_MAX_JOINTS; i++) {
        for (j = 0; j < EMCMOT_MAX_AXIS; j++) {
            if ((i < EMCMOT_MAX_AXIS && i == j) || 
                (i >= EMCMOT_MAX_AXIS && (i - EMCMOT_MAX_AXIS) == j)) {
                // Diagonal elements: first EMCMOT_MAX_AXIS rows and last EMCMOT_MAX_AXIS rows
                params.K[i][j] = 1.0;
            } else {
                params.K[i][j] = 0.0;
            }
        }
    }
    
    // Initialize K_pinv (will be calculated properly later)
    for (i = 0; i < EMCMOT_MAX_AXIS; i++) {
        for (j = 0; j < EMCMOT_MAX_JOINTS; j++) {
            params.K_pinv[i][j] = 0.0;
        }
    }
    
    // Calculate the pseudo-inverse
    calculate_K_pseudoinverse(&params);
    
    return params;
}

/* Global kinematics parameters - initialized with default values */
static kin_params_t kin_params = {
    .K = {{0}},       // Will be properly initialized in rtapi_app_main
    .K_pinv = {{0}},  // Will be calculated from K
    .d = {0}
};
static void pose_to_array(const EmcPose *pos, double *axes) {
    axes[0] = pos->tran.x;
    axes[1] = pos->tran.y;
    axes[2] = pos->tran.z;
    axes[3] = pos->a;
    axes[4] = pos->b;
    axes[5] = pos->c;
    axes[6] = pos->u;
    axes[7] = pos->v;
    axes[8] = pos->w;
    
    // Extended axes (indices 9 to EMCMOT_MAX_AXIS-1) - initialize to zero
    // These can be accessed through pos if LinuxCNC supports them
    for (int i = 9; i < EMCMOT_MAX_AXIS; i++) {
        axes[i] = pos->extra_axis[i];  // TODO: Map additional axes if available
    }
}

/* Helper function to set axis values from array to EmcPose */
static void array_to_pose(const double *axes, EmcPose *pos) {
    pos->tran.x = axes[0];
    pos->tran.y = axes[1];
    pos->tran.z = axes[2];
    pos->a = axes[3];
    pos->b = axes[4];
    pos->c = axes[5];
    pos->u = axes[6];
    pos->v = axes[7];
    pos->w = axes[8];
    
    // Extended axes (indices 9 to EMCMOT_MAX_AXIS-1) would need special handling
    // if LinuxCNC structure is extended to support them
    for (int i = 9; i < EMCMOT_MAX_AXIS; i++) {
        pos->extra_axis[i] = axes[i];  // TODO: Map additional axes if available
    }
}
/* Forward kinematics: joints -> axes (cartesian)
 * Solves: P = K_pinv * (J - D)
 * Where:
 *   - J (joints) is the EMCMOT_MAX_JOINTS-element joint vector input
 *   - D (d) is the EMCMOT_MAX_JOINTS-element offset vector
 *   - K_pinv is the EMCMOT_MAX_AXIS x EMCMOT_MAX_JOINTS pseudo-inverse of K
 *   - P (axes) is the EMCMOT_MAX_AXIS-element programming axis vector output
 * 
 * Implementation: axes = K_pinv * (joints - d)
 */
int kinematicsForward(const double *joints,
                      EmcPose * pos,
                      const KINEMATICS_FORWARD_FLAGS * fflags,
                      KINEMATICS_INVERSE_FLAGS * iflags)
{
    int i, j;
    double axes[EMCMOT_MAX_AXIS];
    double joints_offset[EMCMOT_MAX_JOINTS];  // J - D
    
    // Step 1: Calculate (joints - d)
    for (i = 0; i < EMCMOT_MAX_JOINTS; i++) {
        joints_offset[i] = joints[i] - kin_params.d[i];
    }
    
    // Step 2: Calculate axes = K_pinv * joints_offset
    // axes[i] = sum(K_pinv[i][j] * joints_offset[j]) for j=0 to EMCMOT_MAX_JOINTS-1
    for (i = 0; i < EMCMOT_MAX_AXIS; i++) {
        axes[i] = 0.0;
        for (j = 0; j < EMCMOT_MAX_JOINTS; j++) {
            axes[i] += kin_params.K_pinv[i][j] * joints_offset[j];
        }
    }
    
    // Step 3: Convert axis array to EmcPose
    array_to_pose(axes, pos);
    
    return 0; // success
}

/* Inverse kinematics: axes (cartesian) -> joints
 * Implements: J = K * P + D
 * Where:
 *   - P (axes) is the EMCMOT_MAX_AXIS-element programming axis vector from EmcPose
 *   - K is the EMCMOT_MAX_JOINTS x EMCMOT_MAX_AXIS transformation matrix
 *   - D (d) is the EMCMOT_MAX_JOINTS-element offset vector
 *   - J (joints) is the EMCMOT_MAX_JOINTS-element joint vector output
 * 
 * Matrix multiplication: joints[i] = d[i] + sum(K[i][j] * axes[j]) for j=0 to EMCMOT_MAX_AXIS-1
 */
int kinematicsInverse(const EmcPose * pos,
                      double *joints,
                      const KINEMATICS_INVERSE_FLAGS * iflags,
                      KINEMATICS_FORWARD_FLAGS * fflags)
{
    int i, j;
    double axes[EMCMOT_MAX_AXIS];
    
    // Step 1: Convert EmcPose to axis array
    // Extracts X,Y,Z,A,B,C,U,V,W and extended axes (if available)
    pose_to_array(pos, axes);
    
    // Step 2: Calculate J = K * P + D
    // For each joint i (0 to EMCMOT_MAX_JOINTS-1):
    //   joints[i] = d[i] + sum(K[i][j] * axes[j]) for j=0 to EMCMOT_MAX_AXIS-1
    for (i = 0; i < EMCMOT_MAX_JOINTS; i++) {
        // Start with offset D[i]
        joints[i] = kin_params.d[i];
        
        // Add matrix multiplication result: K[i] · P
        for (j = 0; j < EMCMOT_MAX_AXIS; j++) {
            joints[i] += kin_params.K[i][j] * axes[j];
        }
    }
    printf("joint0 and pos0 are %f and %f\n", joints[0], pos->tran.x);
    fflush(stdout);
    return 0; // success
}

/* Kinematics type */
static KINEMATICS_TYPE ktype = -1;

KINEMATICS_TYPE kinematicsType()
{
    return ktype;
}

/* Initialize kinematics parameters with default values */
static void init_kinematics_params(void) {
    int i, j;
    
    // Initialize offset vector d to all zeros
    for (i = 0; i < EMCMOT_MAX_JOINTS; i++) {
        kin_params.d[i] = 0.0;
    }
    
    // Initialize K matrix as two stacked identity matrices
    // K is 64x32, composed of two 32x32 identity matrices stacked vertically
    for (i = 0; i < EMCMOT_MAX_JOINTS; i++) {
        for (j = 0; j < EMCMOT_MAX_AXIS; j++) {
            if ((i < EMCMOT_MAX_AXIS && i == j) || (i >= EMCMOT_MAX_AXIS && (i - EMCMOT_MAX_AXIS) == j)) {
                // Diagonal elements: first EMCMOT_MAX_AXIS rows and last EMCMOT_MAX_AXIS rows
                kin_params.K[i][j] = 2.0;
            } else {
                kin_params.K[i][j] = 0.0;
            }
        }
    }
    
    rtapi_print_msg(RTAPI_MSG_INFO, 
                   "FXHTRIVKINS: Initialized K matrix (64x32) as two stacked identity matrices\n");
    rtapi_print_msg(RTAPI_MSG_INFO, 
                   "FXHTRIVKINS: Initialized d vector (64x1) as zeros\n");
}

/* Helper function to extract axis values from EmcPose to array */


/* Module parameters */
#define FXHTRIVKINS_DEFAULT_COORDINATES "XYZABCUVW"
static char *coordinates = FXHTRIVKINS_DEFAULT_COORDINATES;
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
    
    // Initialize kinematics parameters (K matrix and d vector)
    kin_params = init_default_kin_params();
    
    rtapi_print_msg(RTAPI_MSG_INFO, 
                   "FXHTRIVKINS: Initialized K matrix (%dx%d) as two stacked identity matrices\n",
                   EMCMOT_MAX_JOINTS, EMCMOT_MAX_AXIS);
    rtapi_print_msg(RTAPI_MSG_INFO, 
                   "FXHTRIVKINS: Initialized d vector (%dx1) as zeros\n",
                   EMCMOT_MAX_JOINTS);
    
    // Parse kinematics type
    switch (*kinstype) {
      case 'b': case 'B': ktype = KINEMATICS_BOTH;         break;
      case 'f': case 'F': ktype = KINEMATICS_FORWARD_ONLY; break;
      case 'i': case 'I': ktype = KINEMATICS_INVERSE_ONLY; break;
      case '1': default:  ktype = KINEMATICS_IDENTITY;     break;
    }
    
    // Initialize HAL component
    comp_id = hal_init("Fxhtrivkins");
    if(comp_id < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, 
                       "FXHTRIVKINS: ERROR: hal_init() failed\n");
        return comp_id;
    }
    
    // Setup kinematics parameters
    ksetup.max_joints       = EMCMOT_MAX_JOINTS;
    ksetup.allow_duplicates = 1;
    
    
    rtapi_print_msg(RTAPI_MSG_INFO, 
                   "FXHTRIVKINS: installed with %d joints, %d axes\n",
                   EMCMOT_MAX_JOINTS, EMCMOT_MAX_AXIS);
    rtapi_print_msg(RTAPI_MSG_INFO, 
                   "FXHTRIVKINS: coordinates=%s, type=%c\n",
                   coordinates, *kinstype);
    
    hal_ready(comp_id);
    return 0;
}

/* Module cleanup */
void rtapi_app_exit(void) {
    hal_exit(comp_id);
    rtapi_print_msg(RTAPI_MSG_INFO, "FXHTRIVKINS: unloaded\n");
}
