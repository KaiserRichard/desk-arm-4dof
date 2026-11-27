/*
 * ARM_A5 joint-space trajectory follower.
 *
 * QUINTIC: rest-to-rest s(u) = 10u^3 - 15u^4 + 6u^5 (same progress law as ARM_A2
 *          a2/trajectory.py). Peak |qd| = 1.875 |D|/T, peak |qdd| = 5.7735 |D|/T^2.
 * BRAKE:   controlled stop from velocity v0: qd(t) = v0 (1 - s(u)),
 *          q(t) = q0 + v0 T (u - 2.5u^4 + 3u^5 - u^6); peak |qdd| = 1.875 |v0|/T.
 * A FIFO of ARM_TRAJ_QUEUE segments; when empty the reference holds the tail.
 */
#ifndef ARM_TRAJ_H
#define ARM_TRAJ_H

#include "arm_config.h"

#define ARM_TRAJ_QUEUE 8u

typedef enum {
    ARM_SEG_QUINTIC = 0,
    ARM_SEG_BRAKE = 1
} ArmSegKind;

typedef struct {
    uint8_t kind;
    float   q0[ARM_NJ];
    float   q1[ARM_NJ];
    float   v0[ARM_NJ];
    float   duration_s;
} ArmSegment;

typedef struct {
    float q[ARM_NJ];
    float qd[ARM_NJ];
    float qdd[ARM_NJ];
} ArmRef;

typedef struct {
    ArmSegment queue[ARM_TRAJ_QUEUE];
    uint8_t    head;
    uint8_t    count;
    uint8_t    active;      /* 1 = cur is being followed */
    ArmSegment cur;
    float      t_s;         /* time inside cur */
    float      tail[ARM_NJ];/* end point of the last queued/active segment */
    ArmRef     ref;
} ArmTraj;

/* Rest-to-rest sample (pure). t is clamped to [0, T]. */
void arm_seg_sample(const ArmSegment *seg, float t_s, ArmRef *out);

/* Shortest quintic duration for q0->q1 under fraction*caps (>= min_s, ms-rounded). */
float arm_traj_min_duration(const float q0[ARM_NJ], const float q1[ARM_NJ],
                            const float vel_max[ARM_NJ], const float acc_max[ARM_NJ],
                            float fraction, float min_s);

/* Clear everything and hold at q (zero velocity). */
void arm_traj_reset(ArmTraj *tr, const float q[ARM_NJ]);

/* Append tail -> q1 lasting duration_s. Returns 0 ok, -1 queue full / bad input. */
int arm_traj_push(ArmTraj *tr, const float q1[ARM_NJ], float duration_s);

/* Drop the queue and replace the motion with a BRAKE from the current reference. */
void arm_traj_brake(ArmTraj *tr, const float acc_max[ARM_NJ], float fraction);

/* Advance by dt and refresh tr->ref. */
void arm_traj_step(ArmTraj *tr, float dt_s);

/* 1 when no segment is active or queued. */
uint8_t arm_traj_idle(const ArmTraj *tr);

/* Segments remaining (active + queued). */
uint8_t arm_traj_depth(const ArmTraj *tr);

#endif /* ARM_TRAJ_H */
