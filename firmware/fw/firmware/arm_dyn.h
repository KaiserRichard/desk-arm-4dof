/*
 * ARM_A5 rigid-body model: C port of ARM_A2 a2/dynamics.py (energy form,
 * planar COM Jacobians + yaw inertia gradient). Parameters come from the
 * generated arm_model_tables.h (ARM_A1 model.py). Single precision.
 */
#ifndef ARM_DYN_H
#define ARM_DYN_H

#include "arm_config.h"

typedef struct {
    float mass[3];        /* upper_arm, forearm, gripper(+payload) */
    float coef[3][3];     /* COM radial coefficients per pitch angle */
    float inertia[3][3];  /* principal Ixx, Iyy, Izz per body (Iyy/Izz incl. payload offset) */
    float yaw_izz;
    float armature;
    float gravity;
    float payload_kg;
} ArmDynModel;

/* mass_scale scales structural masses/inertias/armature (1.0 nominal). */
void arm_dyn_init(ArmDynModel *m, float payload_kg, float mass_scale);

/* M(q) and bias h(q,qd) = C(q,qd)qd + g(q). */
void arm_dyn_terms(const ArmDynModel *m, const float q[ARM_NJ], const float qd[ARM_NJ],
                   float mass_matrix[ARM_NJ][ARM_NJ], float bias[ARM_NJ]);

/* g(q) only. */
void arm_dyn_gravity(const ArmDynModel *m, const float q[ARM_NJ], float g[ARM_NJ]);

/* tau = M qdd + h. */
void arm_dyn_inverse(const ArmDynModel *m, const float q[ARM_NJ], const float qd[ARM_NJ],
                     const float qdd[ARM_NJ], float tau[ARM_NJ]);

/* Forward kinematics, pose = [x, y, z, unwrapped pitch] (port of A1 kin.fk). */
void arm_fk(const float q[ARM_NJ], float pose[ARM_NJ]);

#endif /* ARM_DYN_H */
