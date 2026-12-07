#pragma once

#include "moteus.h"
#include <cmath>
#include <math.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "haptic_wrist/gravity_comp.h"
#include "haptic_wrist/haptic_wrist_config.h"
#include "haptic_wrist/kinematics.h"
#include "haptic_wrist/types.h"
#include "orientation_controller.h"
#include "joint_position_controller.h"
#include <atomic>
#include <boost/optional.hpp>
#include <boost/thread/locks.hpp>
#include <boost/thread/shared_mutex.hpp>
#include <memory>
#include <thread>

namespace haptic_wrist {

// Defines the active control strategy
enum class ControlMode {
    NONE,        // No active control, compliant.
    POSITION,    // Actively controls joint position
    ORIENTATION, // Actively controls end-effector orientation.
};

class HapticWristImpl {
  public:
    HapticWristImpl();
    ~HapticWristImpl();
    void run();
    void stop();
    bool isRunning() const;

    // Control Methods
    void setTarget(const Eigen::Quaterniond& orientation);
    void setTarget(const jp_type& Position);
    void setOrientationGains(double kp, double kd);
    void hold(bool hold);
    void holdAux(bool hold);
    void followAux(bool follow);
    void setAuxTorque(double torque);
    void setAuxSqueezeTorque(double torque);
    void gravityCompensate(bool compensate = true);
    void jointMoveTo(const jp_type& desiredPos, double vel, double accel);
    void moveTo(const Eigen::Quaterniond& desiredOrientation, double vel, double accel);
    void setWristToBase(const Eigen::Matrix4d& transform);


    // Getters
    jp_type getHome() const;
    jp_type getPosition();
    jv_type getVelocity();
    jt_type getTorque();
    double getAuxPosition();
    double getAuxSqueeze();
    boost::optional<handle_type> getHandle();
    void setTriggerHaptics(uint8_t stiffness);
    const Kinematics& getKinematics() const;
    Eigen::Quaterniond getOrientation();

  private:
    // Moteus hardware interface
    static constexpr size_t kNumWristMotors = 3; // first 3 entries drive the wrist; any extra is auxiliary
    std::vector<std::shared_ptr<mjbots::moteus::Controller>> controllers_;
    std::vector<int> controller_ids_;
    std::vector<double> max_torques_; // [Nm] per controller, sent with every command
    bool firmware_hold_ = true;
    std::shared_ptr<mjbots::moteus::Transport> transport_;
    std::vector<mjbots::moteus::CanFdFrame> send_frames_;
    std::vector<mjbots::moteus::CanFdFrame> receive_frames_;
    mjbots::moteus::PositionMode::Command cmd_;
    int missed_replies_ = 0;

    // Control state
    jp_type home_;
    const double control_rate_ = 250.0;
    const std::chrono::duration<double> control_period_;
    std::atomic<ControlMode> control_mode_{ControlMode::NONE};
    Eigen::Quaterniond orientation_des_;
    jp_type position_des_;
    jt_type torque_des_;

    // Auxiliary (trigger) motor hold
    std::atomic<bool> aux_hold_{false};
    double aux_position_des_ = 0.0;
    // Trigger tracks J3 at the trigger-J3 offset seen on the first state update (both down at startup)
    std::atomic<bool> aux_follow_{false};
    double aux_follow_offset_ = 0.0; // control thread only
    bool aux_follow_offset_valid_ = false; // control thread only
    AuxFollowConfig follow_cfg_;
    double j3_speed_filt_ = 0.0;   // [rad/s] control thread only
    double j3_vel_filt_ = 0.0;     // [rad/s] control thread only
    double blend_filt_ = 0.0;      // control thread only
    double aux_torque_ff_filt_ = 0.0; // [Nm] control thread only
    double aux_kp_scale_cmd_ = 1.0; // control thread only
    double aux_vel_cmd_ = 0.0;     // [rev/s] control thread only
    double aux_torque_ff_ = 0.0; // [Nm] haptic feedforward, always applied
    double aux_kp_ = 0.0;
    double aux_kd_ = 0.0;
    double free_kd_scale_ = 1.0; // firmware kd scale for motors without a position target

    // handle control
    uint8_t current_stiffness_ = 0;
    
    // Controllers and Kinematics
    std::unique_ptr<OrientationController> orientation_controller_;
    std::unique_ptr<JointPositionController> joint_position_controller_;
    Kinematics kinematics_;
    GravityComp gravity_compensator_;
    
    // Physical state variables
    jp_type handle_theta_;
    jv_type handle_dtheta_;
    jt_type handle_torque_;
    Eigen::Quaterniond handle_orientation_;
    double aux_theta_ = 0.0; // motor id 4 position [rad]
    double aux_dtheta_ = 0.0; // motor id 4 velocity [rad/s]
    double aux_squeeze_ = 0.0; // [rad] trigger squeeze past its J3 follow position, >= 0
    
    // Configuration and settings
    std::atomic<bool> gravity_compensate_{false};
    Eigen::Matrix4d base_to_wrist_ = Eigen::Matrix4d::Identity();

    // Coordinate transformation matrices
    Eigen::Matrix3d jtmp_matrix_; // Joint to motor
    Eigen::Matrix3d mtjp_matrix_; // Motor to joint

    // Threading and synchronization
    std::atomic<bool> running_{false};
    std::thread control_thread_;
    boost::mutex set_mutex_;
    boost::shared_mutex state_mutex_;

    // Main control loop
    bool entryPoint();
    // Hardware command execution. des_motor_pos entries are output revolutions, NaN = no position target
    bool executeControl(const mt_type& des_motor_torque, double des_aux_torque,
                        const std::vector<double>& des_motor_pos);
    
    // Helper methods
    static std::string confSet(const std::string& key, double value);
    jp_type compute_pos(const mp_type& motor_theta);
    jv_type compute_vel(const mv_type& motor_dtheta);
    jt_type compute_torque(const mt_type& motor_torque);
    boost::optional<mjbots::moteus::Query::Result> FindServo(const std::vector<mjbots::moteus::CanFdFrame>& frames, int id);

    static constexpr double radiansPerRotation = 2.0 * M_PI;
};

} // namespace haptic_wrist
