/* 
 * Nicole Swierstra
 * ======= Vehicle Dynamics Modeling ======== 
 * Coming soon, maybe 
 */

#ifndef _MODULES_DYNAMICS_H_
#define _MODULES_DYNAMICS_H_

#include "modules/control.h"

#define EFFICIENCY_LUT_LEN 16

/* TODO */
typedef struct {
    float g;

    float vehicle_mass;
    float tire_radius;
    float drive_ratio;
    float max_speed;

    float slip_ratio_target;
    float max_ay;
    float max_ax_pos;
    float max_ax_neg;
    float regen_speed_ramp_start;
    float regen_speed_ramp_end;
    float max_power;

    float torque_pid_kp;
    float torque_pid_ki;

    /* map from rpm / (6500 / 32) -> efficency */
    float cm200efficiency[EFFICIENCY_LUT_LEN];

    uint8_t slip_ratio_limit_enabled;
    uint8_t kw_limit_enabled;
} VehicleDynamicParams_t;

/* TODO */
typedef struct {
    float v_x;
    float a_x;
    float a_y;
    float omega_z;
} VehicleDynamicState_t;

void VD_Init();

VehicleDynamicState_t* VD_updateModel(uint32_t newTime, const ControlReq_t* newControl);

void VD_accelerometerUpdate(uint32_t newTime, float ax, float ay, float az);
void VD_wheelspeedUpdate(uint32_t newTime);
void VD_GNSSupdate(uint32_t newTime, float v_x, float dop);

#endif
