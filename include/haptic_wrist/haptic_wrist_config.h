// HapticWristConfig.h
#pragma once

#include <vector>
#include <limits>
#include <string>
#include <Eigen/Dense>
#include "haptic_wrist/kinematics.h"

struct JointPositionControllerConfig {
    Eigen::Vector3d kp;
    Eigen::Vector3d kd;
};

struct OrientationControllerConfig {
    double kp = 0.0;
    double kd = 0.0;
};

struct AuxPositionControllerConfig {
    double kp = 0.0;
    double kd = 0.0;
};

struct AuxFollowConfig {
    int squeeze_sign = 1;          // trigger direction (relative to J3) that counts as a squeeze
    double squeeze_kp_scale = 0.15; // trigger stiffness on the squeeze side while J3 is slow
    double squeeze_kp_scale_fast = 0.4; // trigger stiffness on the squeeze side while J3 is fast
    double squeeze_preload = 0.2;  // [Nm] constant return torque while squeezed, overcomes friction
    double slow_velocity = 0.2;    // [rad/s] J3 speed at or below which the trigger is squeezable
    double fast_velocity = 0.6;    // [rad/s] J3 speed at or above which the trigger is fully stiff
};

struct MoteusMotorConfig {
    int id = 0;
    int sign = 1; // motor_position.output.sign, 1 or -1
    double reduction = 1.0; // motor turns per output turn
    double max_torque = std::numeric_limits<double>::quiet_NaN(); // [Nm] output side, NaN = firmware default
    double kp = 0.0;
    double kd = 0.0;
    double position_min = std::numeric_limits<double>::quiet_NaN(); // [rev], NaN disables
    double position_max = std::numeric_limits<double>::quiet_NaN(); // [rev], NaN disables
};

struct MoteusConfig {
    std::vector<MoteusMotorConfig> motors; // wrist Z1, Y2, Z3, then auxiliary
    bool zero_on_start = true;
    bool firmware_hold = true;
    double free_kd_scale = 1.0; // firmware kd multiplier for motors not under a position hold
    std::string transport_type;
    std::string transport_usb;
    std::string transport_pcie;
};

struct HapticWristConfig {
    MoteusConfig moteus;
    std::vector<haptic_wrist::DHParameter> dh_parameters;
    Eigen::Matrix4d eef_to_tool;
    Eigen::Matrix3d j2mp;
    Eigen::Vector3d home_position;
    JointPositionControllerConfig joint_position_controller;
    OrientationControllerConfig orientation_controller;
    AuxPositionControllerConfig aux_position_controller;
    AuxFollowConfig aux_follow;
    Eigen::Matrix3d gravity_mus;
};
