#include "arm_config.h"

void adapter_motion_config(double acceleration[ARM_NJ], double options[2])
{
    ArmConfig config;
    arm_config_default(&config);
    for (uint32_t joint = 0; joint < ARM_NJ; ++joint) {
        acceleration[joint] = (double)config.acc_max[joint];
    }
    options[0] = (double)config.plan_fraction;
    options[1] = (double)config.min_segment_s;
}
