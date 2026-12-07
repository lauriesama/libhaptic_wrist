#include "haptic_wrist_impl.h"
#include "haptic_wrist/haptic_wrist_config.h"
#include "utils.h"
#include "yaml-cpp/yaml.h"
#include <boost/filesystem.hpp>
#include <iostream>
#include "trajectory.h"
#include "config_loader.h"
#include <boost/optional.hpp>

using namespace mjbots;

namespace haptic_wrist {

HapticWristImpl::HapticWristImpl()
    : handle_theta_(Eigen::Vector3d::Zero())
    , handle_dtheta_(Eigen::Vector3d::Zero())
    , handle_torque_(Eigen::Vector3d::Zero())
    , handle_orientation_(Eigen::Quaterniond::Identity())
    , orientation_des_(Eigen::Quaterniond::Identity())
    , control_period_(1.0 / control_rate_) {


    std::string config_dir = get_config_directory();
    if (config_dir.empty()) {
        throw std::runtime_error("No valid configuration directory found.");
    }

    HapticWristConfig config = load_config(config_dir);

    home_ = config.home_position;

    kinematics_ = Kinematics(config.dh_parameters, config.eef_to_tool, Eigen::Matrix4d::Identity());
    gravity_compensator_ = GravityComp(config.gravity_mus);

    orientation_controller_ =
        std::make_unique<OrientationController>(config.orientation_controller.kp, config.orientation_controller.kd);

    joint_position_controller_ = std::make_unique<JointPositionController>(
        config.joint_position_controller.kp, config.joint_position_controller.kd, control_period_.count());

    aux_kp_ = config.aux_position_controller.kp;
    aux_kd_ = config.aux_position_controller.kd;
    follow_cfg_ = config.aux_follow;
    firmware_hold_ = config.moteus.firmware_hold;
    free_kd_scale_ = config.moteus.free_kd_scale;

    // Transformation matrices for motor/joint conversions
    jtmp_matrix_ = config.j2mp;
    mtjp_matrix_ = jtmp_matrix_.inverse();

    // Configure Moteus controllers for TORQUE control
    moteus::Controller::Options options_common;
    auto& pf = options_common.position_format;
    // NaN position means "hold wherever you are" so this is harmless when not in firmware hold
    pf.position = moteus::kFloat;
    pf.velocity = moteus::kFloat; // trigger velocity feedforward while following J3
    pf.feedforward_torque = moteus::kFloat;
    pf.maximum_torque = moteus::kFloat;
    // scaled per command: kp only when a position target is sent, kd reduced on free motors
    pf.kd_scale = moteus::kFloat;
    pf.kp_scale = moteus::kFloat;
    
    auto& qf = options_common.query_format;
    qf.voltage = moteus::kIgnore;
    qf.temperature = moteus::kIgnore;

    if (config.moteus.transport_type == "pcie") {
        moteus::Socketcan::Options can_opts;
        can_opts.ifname = config.moteus.transport_pcie;
        transport_ = std::make_shared<moteus::Socketcan>(can_opts);
    } else if (config.moteus.transport_type == "usb") {
        transport_ = std::make_shared<moteus::Fdcanusb>(config.moteus.transport_usb);
    } else {
        throw std::runtime_error("Invalid transport_type in config. Must be 'usb' or 'pcie'.");
    }
    options_common.transport = transport_;

    if (config.moteus.motors.size() < kNumWristMotors) {
        throw std::runtime_error("moteus.motors must list at least the 3 wrist motors.");
    }
    for (const auto& m : config.moteus.motors) {
        auto opts = options_common;
        opts.id = m.id;
        controllers_.push_back(std::make_shared<moteus::Controller>(opts));
        controller_ids_.push_back(m.id);
        max_torques_.push_back(m.max_torque);
    }

    // Set moteus params and initialize motors to a stopped state
    for (size_t i = 0; i < controllers_.size(); ++i) {
        auto& c = controllers_[i];
        const auto& m = config.moteus.motors[i];
        c->DiagnosticWrite("tel stop\n");
        c->DiagnosticFlush();
        c->DiagnosticCommand(confSet("motor_position.output.sign", m.sign));
        // moteus wants output turns per rotor turn
        c->DiagnosticCommand(confSet("motor_position.rotor_to_output_ratio", 1.0 / m.reduction));
        c->DiagnosticCommand(confSet("servo.pid_position.kp", m.kp));
        c->DiagnosticCommand("conf set servo.pid_position.ki 0");
        c->DiagnosticCommand(confSet("servo.pid_position.kd", m.kd));
        c->DiagnosticCommand(confSet("servopos.position_min", m.position_min));
        c->DiagnosticCommand(confSet("servopos.position_max", m.position_max));
        // SetStop clears any latched fault; zeroing must happen after so limits are measured from here
        c->SetStop();
        if (config.moteus.zero_on_start) {
            moteus::OutputExact::Command zero;
            zero.position = 0.0;
            c->SetOutputExact(zero);
        }
    }
};

std::string HapticWristImpl::confSet(const std::string& key, double value) {
    std::ostringstream ostr;
    ostr << "conf set " << key << " ";
    if (std::isnan(value)) {
        ostr << "nan";
    } else {
        ostr << value;
    }
    return ostr.str();
}

HapticWristImpl::~HapticWristImpl() {
    stop();
}

void HapticWristImpl::setTarget(const Eigen::Quaterniond& orientation) {
    boost::lock_guard<boost::mutex> lock(set_mutex_);
    orientation_des_ = orientation.normalized();
    control_mode_.store(ControlMode::ORIENTATION);
};

void HapticWristImpl::setTarget(const jp_type& position) {
    boost::lock_guard<boost::mutex> lock(set_mutex_);
    position_des_ = position;
    control_mode_.store(ControlMode::POSITION);
};

void HapticWristImpl::setOrientationGains(double kp, double kd) {
    boost::lock_guard<boost::mutex> lock(set_mutex_);
    orientation_controller_->setGains(kp, kd);
}

// stiffness is between 0 - 255
// NOTE: in EE wrist this wont do anyting
void HapticWristImpl::setTriggerHaptics(uint8_t stiffness) {
    boost::unique_lock<boost::shared_mutex> lock(state_mutex_);
    current_stiffness_ = stiffness;
}

void HapticWristImpl::hold(bool hold) {
    boost::lock_guard<boost::mutex> lock(set_mutex_);
    if (hold) {
        // Capture the current orientation as the setpoint
        position_des_ = getPosition();
        control_mode_.store(ControlMode::POSITION);
    } else {
        // Release control
        control_mode_.store(ControlMode::NONE);
    }
}

void HapticWristImpl::holdAux(bool hold) {
    boost::lock_guard<boost::mutex> lock(set_mutex_);
    if (hold) {
        aux_position_des_ = getAuxPosition();
    }
    aux_hold_.store(hold);
}

void HapticWristImpl::followAux(bool follow) {
    aux_follow_.store(follow);
}

void HapticWristImpl::setAuxSqueezeTorque(double torque) {
    boost::lock_guard<boost::mutex> lock(set_mutex_);
    aux_torque_ff_ = follow_cfg_.squeeze_sign * torque;
}

void HapticWristImpl::setAuxTorque(double torque) {
    boost::lock_guard<boost::mutex> lock(set_mutex_);
    aux_torque_ff_ = torque;
}

void HapticWristImpl::setWristToBase(const Eigen::Matrix4d& transform) {
    boost::lock_guard<boost::mutex> lock(set_mutex_);
    base_to_wrist_ = transform;
}

void HapticWristImpl::gravityCompensate(bool compensate) {
    gravity_compensate_.store(compensate);
}

void HapticWristImpl::jointMoveTo(const jp_type& desiredPos, double vel, double accel) {
    jp_type startPos = getPosition();
    Trajectory<jp_type> trajectory(startPos, desiredPos, vel, accel); 

    auto start_time = std::chrono::steady_clock::now();
    double elapsed_seconds = 0.0;
    double duration = trajectory.get_duration();
    while (elapsed_seconds < duration) {
        auto elapsed_time = std::chrono::steady_clock::now() - start_time;
        elapsed_seconds = std::chrono::duration<double>(elapsed_time).count();
        jp_type target = trajectory.get_setpoint_at(elapsed_seconds);
        setTarget(target);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

void HapticWristImpl::moveTo(const Eigen::Quaterniond& desiredOrientation, double vel, double accel) {
    Eigen::Quaterniond startOrientation = getOrientation();
    Trajectory<Eigen::Quaterniond> trajectory(startOrientation, desiredOrientation, vel, accel); 

    auto start_time = std::chrono::steady_clock::now();
    double elapsed_seconds = 0.0;
    double duration = trajectory.get_duration();
    while (elapsed_seconds < duration) {
        auto elapsed_time = std::chrono::steady_clock::now() - start_time;
        elapsed_seconds = std::chrono::duration<double>(elapsed_time).count();
        Eigen::Quaterniond target = trajectory.get_setpoint_at(elapsed_seconds);
        setTarget(target);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

void HapticWristImpl::run() {
    if (!running_.load()) {
        running_.store(true);
        control_thread_ = std::thread(&HapticWristImpl::entryPoint, this);
    }
}

void HapticWristImpl::stop() {
    running_.store(false);
    if (control_thread_.joinable()) {
        control_thread_.join();
    }
}

bool HapticWristImpl::isRunning() const {
    return running_.load();
}

// --- Main Control Loop ---
bool HapticWristImpl::entryPoint() {
    while (running_.load()) {

        const auto loop_start_time = std::chrono::steady_clock::now();
        jt_type total_joint_torques = jt_type::Zero();
        std::vector<double> des_motor_pos(controllers_.size(), std::numeric_limits<double>::quiet_NaN());
        
        // --- State Snapshot ---
        jp_type current_pos;
        jv_type current_vel;
        Eigen::Quaterniond current_orientation;
        double current_aux_pos;
        double current_aux_vel;
        {
            boost::shared_lock<boost::shared_mutex> lock(state_mutex_);
            current_pos = handle_theta_;
            current_vel = handle_dtheta_;
            current_orientation = handle_orientation_;
            current_aux_pos = aux_theta_;
            current_aux_vel = aux_dtheta_;
        }

        // --- Auxiliary (trigger) hold ---
        double aux_torque;
        {
            boost::lock_guard<boost::mutex> lock(set_mutex_);
            aux_torque = aux_torque_ff_;
        }
        // haptic feedforward often arrives in steps from slower loops (gripper ~50 Hz)
        aux_torque_ff_filt_ += 0.1 * (aux_torque - aux_torque_ff_filt_);
        aux_torque = aux_torque_ff_filt_;
        const bool aux_follow = aux_follow_.load() && aux_follow_offset_valid_;
        double aux_kp_scale = 1.0;
        double aux_vel_des = 0.0;
        if (aux_follow || aux_hold_.load()) {
            double aux_des;
            if (aux_follow) {
                // blend 0 = J3 slow (light squeeze spring), 1 = J3 fast (firm spring so the trigger keeps up)
                j3_vel_filt_ += 0.2 * (current_vel(2) - j3_vel_filt_);
                j3_speed_filt_ += 0.15 * (std::abs(current_vel(2)) - j3_speed_filt_);
                const double blend_raw = std::min(1.0, std::max(0.0, (j3_speed_filt_ - follow_cfg_.slow_velocity) /
                                                                       (follow_cfg_.fast_velocity - follow_cfg_.slow_velocity)));
                // ease stiffness changes so brief J3 motion (e.g. from the squeeze itself) doesn't jolt the trigger
                blend_filt_ += 0.05 * (blend_raw - blend_filt_);
                const int sgn = follow_cfg_.squeeze_sign;
                const double base = current_pos(2) + aux_follow_offset_;
                const double squeeze = std::max(0.0, sgn * (current_aux_pos - base));
                aux_des = base;
                aux_vel_des = j3_vel_filt_;
                if (squeeze > 0.0) {
                    aux_kp_scale = follow_cfg_.squeeze_kp_scale +
                                   blend_filt_ * (follow_cfg_.squeeze_kp_scale_fast - follow_cfg_.squeeze_kp_scale);
                    // preload beats gearbox friction so a released trigger returns; faded in to avoid chatter at rest
                    aux_torque -= sgn * follow_cfg_.squeeze_preload * std::min(1.0, squeeze / 0.01);
                }
                boost::unique_lock<boost::shared_mutex> lock(state_mutex_);
                aux_squeeze_ = squeeze;
            } else {
                boost::lock_guard<boost::mutex> lock(set_mutex_);
                aux_des = aux_position_des_;
            }
            if (firmware_hold_) {
                if (des_motor_pos.size() > kNumWristMotors) {
                    des_motor_pos[kNumWristMotors] = aux_des / radiansPerRotation;
                }
            } else {
                aux_torque += aux_kp_ * aux_kp_scale * (aux_des - current_aux_pos) -
                              aux_kd_ * (current_aux_vel - aux_vel_des);
            }
        }
        aux_kp_scale_cmd_ = aux_kp_scale;
        aux_vel_cmd_ = aux_vel_des / radiansPerRotation;

        // --- Control Law Calculation ---
        ControlMode current_mode = control_mode_.load();
        if (current_mode == ControlMode::POSITION) {
            Eigen::Vector3d local_desired_position;
            {
                boost::lock_guard<boost::mutex> lock(set_mutex_);
                local_desired_position = position_des_;
            }

            if (firmware_hold_) {
                const double rad_per_rev = radiansPerRotation; // local copy: Eigen takes scalars by reference
                mp_type motor_pos_des = jtmp_matrix_ * local_desired_position / rad_per_rev;
                for (size_t i = 0; i < kNumWristMotors; ++i) {
                    des_motor_pos[i] = motor_pos_des(i);
                }
            } else {
                total_joint_torques += joint_position_controller_->compute_torque(
                    local_desired_position, current_pos);
            }

        } else if (current_mode == ControlMode::ORIENTATION) {
            Eigen::Quaterniond desired_orientation;
            {
                boost::lock_guard<boost::mutex> lock(set_mutex_);
                desired_orientation = orientation_des_;
            }

            // 1. Calculate the Jacobian
            Eigen::Matrix<double, 3, 3> J_omega = kinematics_.jacobian_omega(current_pos);
            
            // 2. Calculate tool angular velocity in the base frame
            cv_type tool_vel_base_frame = J_omega * current_vel;

            // 3. Get Cartesian acceleration command from the orientation controller.
            // Note: We are re-interpreting the output of the PD controller as a desired
            //       acceleration, which is the standard formulation for operational space control.
            ct_type cartesian_accel_des = orientation_controller_->compute_torque(
                desired_orientation, current_orientation, tool_vel_base_frame);

            // 4. Map Cartesian acceleration to joint torques using Operational Space Control.
            Eigen::Matrix3d M;
            M << 1.0, 0.0, 0.0,
                 0.0, 0.6, 0.0,
                 0.0, 0.0, 0.1; // m3 is smaller than m1 and m2

            Eigen::Matrix3d M_inv = M.inverse(); // For a diagonal matrix, this is just 1/m_ii

            // Calculate the operational space inertia matrix, Lambda = (J * M^-1 * J^T)^-1
            Eigen::Matrix3d JM_invJT = J_omega * M_inv * J_omega.transpose();

            // Add a small amount of damping for numerical stability, especially near singularities.
            double damping = 1e-5;
            JM_invJT += Eigen::Matrix3d::Identity() * damping;

            Eigen::Matrix<double, 3, 3> Lambda = JM_invJT.inverse();

            // Calculate the Cartesian force required to achieve the desired acceleration
            ct_type cartesian_force_cmd = Lambda * cartesian_accel_des;

            // Map the dynamically-scaled Cartesian force to joint torques
            total_joint_torques += J_omega.transpose() * cartesian_force_cmd;
        }

        // --- Add Optional Gravity Compensation ---
        if (gravity_compensate_.load()) {
            Eigen::Matrix4d local_wrist_to_base;
            {
                boost::lock_guard<boost::mutex> lock(set_mutex_);
                local_wrist_to_base = base_to_wrist_;
            }
            std::array<Kin, 4> kin = kinematics_.eval(current_pos, local_wrist_to_base);
            total_joint_torques += gravity_compensator_.eval(kin);
        }
        

        // --- Command Execution ---
        mt_type motor_torques = jtmp_matrix_ * total_joint_torques;
        if (executeControl(motor_torques, aux_torque, des_motor_pos)) {
            // A fault occurred, stop the loop
            running_.store(false);
        }


        const auto elapsed_time = std::chrono::steady_clock::now() - loop_start_time;
        const auto time_to_sleep = control_period_ - elapsed_time;

        // std::cout << "Total Time: " << std::chrono::duration_cast<std::chrono::microseconds>(elapsed_time).count() << " us" << std::endl;
        if (time_to_sleep > std::chrono::seconds::zero()) {
            std::this_thread::sleep_for(time_to_sleep);
        } else {
            // std::cerr << "Warning: Loop overrun detected! Consider lowering the control rate "
            //           << "Desired period: "
            //           << std::chrono::duration_cast<std::chrono::microseconds>(control_period_).count() << " us, "
            //           << "Actual time: "
            //           << std::chrono::duration_cast<std::chrono::microseconds>(elapsed_time).count() << " us"
            //           << std::endl;
        }
    }

    // On exit, stop the motors so they spin freely (SetBrake would short the windings and leave them stiff)
    std::cout << "Control loop stopping. Releasing motors." << std::endl;
    for (auto& c : controllers_) {
        c->SetStop();
    }
    return true;
}


bool HapticWristImpl::executeControl(const mt_type& des_motor_torque, double des_aux_torque,
                                     const std::vector<double>& des_motor_pos) {
    send_frames_.clear();
    for (size_t i = 0; i < controllers_.size(); i++) {
        const bool has_target = !std::isnan(des_motor_pos[i]);
        const bool is_aux = (i == kNumWristMotors);
        cmd_.position = des_motor_pos[i];
        cmd_.velocity = (has_target && is_aux) ? aux_vel_cmd_ : 0.0;
        cmd_.kp_scale = has_target ? (is_aux ? aux_kp_scale_cmd_ : 1.0) : 0.0;
        cmd_.kd_scale = has_target ? 1.0 : free_kd_scale_;
        cmd_.feedforward_torque = (i < kNumWristMotors) ? des_motor_torque(i) : des_aux_torque;
        cmd_.maximum_torque = max_torques_[i];
        send_frames_.push_back(controllers_[i]->MakePosition(cmd_));
    }

    receive_frames_.clear();
    
    const auto can_start_time = std::chrono::steady_clock::now();
    transport_->BlockingCycle(&send_frames_[0], send_frames_.size(), &receive_frames_);
    const auto elapsed_time = std::chrono::steady_clock::now() - can_start_time;
    // std::cout << "Can period: " << std::chrono::duration_cast<std::chrono::microseconds>(elapsed_time).count() << " us" << std::endl;

    // --- Parse Responses and Update State ---
    std::vector<moteus::Query::Result> servos;
    servos.reserve(controllers_.size());
    for (size_t i = 0; i < controllers_.size(); i++) {
        auto maybe_servo = FindServo(receive_frames_, controller_ids_[i]);
        if (!maybe_servo) {
            missed_replies_++;
            if (missed_replies_ > 5) {
                std::cerr << "ERROR: Servos not responding. Halting." << std::endl;
                return true; // Return true for error
            }
            return false;
        }
        servos.push_back(*maybe_servo);
    }
    missed_replies_ = 0;

    bool fault = false;
    for (const auto& v : servos) {
        fault |= (v.mode == moteus::Mode::kFault);
    }
    if (fault) {
        std::cerr << "ERROR: Servo fault detected.";
        for (size_t i = 0; i < servos.size(); i++) {
            std::cerr << " S" << controller_ids_[i] << ":" << static_cast<int>(servos[i].fault);
        }
        std::cerr << std::endl;
        return true; // Return true for error
    }

    mp_type motor_theta;
    mv_type motor_dtheta;
    mt_type motor_torque;
    for (size_t i = 0; i < kNumWristMotors; i++) {
        motor_theta(i) = servos[i].position * radiansPerRotation;
        motor_dtheta(i) = servos[i].velocity * radiansPerRotation;
        motor_torque(i) = servos[i].torque;
    }


    // Lock and update the shared state variables
    {
        boost::unique_lock<boost::shared_mutex> lock(state_mutex_);
        handle_theta_ = compute_pos(motor_theta);
        handle_dtheta_ = compute_vel(motor_dtheta);
        handle_torque_ = compute_torque(motor_torque);
        if (servos.size() > kNumWristMotors) {
            aux_theta_ = servos[kNumWristMotors].position * radiansPerRotation;
            aux_dtheta_ = servos[kNumWristMotors].velocity * radiansPerRotation;
            if (!aux_follow_offset_valid_) {
                aux_follow_offset_ = aux_theta_ - handle_theta_(2);
                aux_follow_offset_valid_ = true;
            }
        }

        // Update orientation from new joint positions
        std::array<Kin, 4> kin = kinematics_.eval(handle_theta_);
        Eigen::Matrix3d rotation_matrix = kin[3].to_world_frame.block<3, 3>(0, 0);
        handle_orientation_ = Eigen::Quaterniond(rotation_matrix);
        handle_orientation_.normalize();
    }
    
    return false; // No error
}

// --- Getters and Helper Methods ---
jp_type HapticWristImpl::getHome() const {
    return home_;
}

jp_type HapticWristImpl::getPosition() {
    boost::shared_lock<boost::shared_mutex> lock(state_mutex_);
    return handle_theta_;
}
jv_type HapticWristImpl::getVelocity() {
    boost::shared_lock<boost::shared_mutex> lock(state_mutex_);
    return handle_dtheta_;
}
jt_type HapticWristImpl::getTorque() {
    boost::shared_lock<boost::shared_mutex> lock(state_mutex_);
    return handle_torque_;
}
double HapticWristImpl::getAuxPosition() {
    boost::shared_lock<boost::shared_mutex> lock(state_mutex_);
    return aux_theta_;
}

double HapticWristImpl::getAuxSqueeze() {
    boost::shared_lock<boost::shared_mutex> lock(state_mutex_);
    return aux_squeeze_;
}

const Kinematics& HapticWristImpl::getKinematics() const {
    return kinematics_;
}

Eigen::Quaterniond HapticWristImpl::getOrientation() {
    boost::shared_lock<boost::shared_mutex> lock(state_mutex_);
    return handle_orientation_;
}
jp_type HapticWristImpl::compute_pos(const mp_type& motor_theta) {
    return mtjp_matrix_ * motor_theta;
}
jv_type HapticWristImpl::compute_vel(const mv_type& motor_dtheta) {
    return mtjp_matrix_ * motor_dtheta;
}
jt_type HapticWristImpl::compute_torque(const mt_type& motor_torque) {
    return mtjp_matrix_ * motor_torque;
}
boost::optional<moteus::Query::Result>
HapticWristImpl::FindServo(const std::vector<moteus::CanFdFrame>& frames, int id) {
    for (auto it = frames.rbegin(); it != frames.rend(); ++it) {
        if (it->source == id) {
            return moteus::Query::Parse(it->data, it->size);
        }
    }
    return {};
}

} // namespace haptic_wrist
