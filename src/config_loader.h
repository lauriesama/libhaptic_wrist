#include "haptic_wrist/haptic_wrist_config.h"
#include <boost/filesystem.hpp>
#include <iostream>
#include <limits>

#include "yaml-cpp/yaml.h"

namespace YAML {

template <>
struct convert<MoteusMotorConfig> {
    static bool decode(const Node& node, MoteusMotorConfig& m) {
        m.id = node["id"].as<int>();
        m.sign = node["sign"] ? node["sign"].as<int>() : 1;
        if (m.sign != 1 && m.sign != -1) {
            throw YAML::Exception(node.Mark(), "moteus motor sign must be 1 or -1");
        }
        m.reduction = node["reduction"] ? node["reduction"].as<double>() : 1.0;
        if (!(m.reduction > 0.0)) {
            throw YAML::Exception(node.Mark(), "moteus motor reduction must be > 0");
        }
        if (node["max_torque"]) {
            m.max_torque = node["max_torque"].as<double>();
            if (!(m.max_torque > 0.0)) {
                throw YAML::Exception(node.Mark(), "moteus motor max_torque must be > 0");
            }
        }
        m.kp = node["kp"] ? node["kp"].as<double>() : 0.0;
        m.kd = node["kd"] ? node["kd"].as<double>() : 0.0;
        // yaml is in multiples of pi; moteus wants output revolutions (1 rev = 2 pi)
        if (node["position_min_pi"]) {
            m.position_min = node["position_min_pi"].as<double>() * 0.5;
        }
        if (node["position_max_pi"]) {
            m.position_max = node["position_max_pi"].as<double>() * 0.5;
        }
        return true;
    }
};

template <>
struct convert<MoteusConfig> {
    static bool decode(const Node& node, MoteusConfig& c) {
        c.motors = node["motors"].as<std::vector<MoteusMotorConfig>>();
        c.zero_on_start = node["zero_on_start"] ? node["zero_on_start"].as<bool>() : true;
        c.firmware_hold = node["firmware_hold"] ? node["firmware_hold"].as<bool>() : true;
        c.free_kd_scale = node["free_kd_scale"] ? node["free_kd_scale"].as<double>() : 1.0;

        // fallback to usbfd
        if (node["transport_type"]) {
            c.transport_type = node["transport_type"].as<std::string>();
        } else {
            c.transport_type = "usb"; 
        }

        // Decode specific transport arguments
        if (node["transport_usb"]) {
            c.transport_usb = node["transport_usb"].as<std::string>();
        }
        if (node["transport_pcie"]) {
            c.transport_pcie = node["transport_pcie"].as<std::string>();
        }
        return true;
    }
};
template <>
struct convert<haptic_wrist::DHParameter> {
    static bool decode(const Node& node, haptic_wrist::DHParameter& p) {
        p.alpha_pi = node["alpha_pi"].as<double>();
        p.a = node["a"].as<double>();
        p.d = node["d"].as<double>();
        // theta_pi is optional in legacy configs; default to zero when omitted
        p.theta_pi = node["theta_pi"] ? node["theta_pi"].as<double>() : 0.0;
        return true;
    }
};

template <>
struct convert<JointPositionControllerConfig> {
    static bool decode(const Node& node, JointPositionControllerConfig& c) {
        c.kp = node["kp"].as<Eigen::Vector3d>();
        c.kd = node["kd"].as<Eigen::Vector3d>();
        return true;
    }
};

template <>
struct convert<OrientationControllerConfig> {
    static bool decode(const Node& node, OrientationControllerConfig& c) {
        c.kp = node["kp"].as<double>();
        c.kd = node["kd"].as<double>();
        return true;
    }
};

template <>
struct convert<AuxPositionControllerConfig> {
    static bool decode(const Node& node, AuxPositionControllerConfig& c) {
        c.kp = node["kp"].as<double>();
        c.kd = node["kd"].as<double>();
        return true;
    }
};

template <>
struct convert<AuxFollowConfig> {
    static bool decode(const Node& node, AuxFollowConfig& c) {
        if (node["squeeze_sign"]) c.squeeze_sign = node["squeeze_sign"].as<int>();
        if (node["squeeze_kp_scale"]) c.squeeze_kp_scale = node["squeeze_kp_scale"].as<double>();
        if (node["squeeze_kp_scale_fast"]) c.squeeze_kp_scale_fast = node["squeeze_kp_scale_fast"].as<double>();
        if (node["squeeze_preload"]) c.squeeze_preload = node["squeeze_preload"].as<double>();
        if (node["slow_velocity"]) c.slow_velocity = node["slow_velocity"].as<double>();
        if (node["fast_velocity"]) c.fast_velocity = node["fast_velocity"].as<double>();
        if (c.squeeze_sign != 1 && c.squeeze_sign != -1) {
            throw YAML::Exception(node.Mark(), "aux_follow.squeeze_sign must be 1 or -1");
        }
        if (!(c.fast_velocity > c.slow_velocity)) {
            throw YAML::Exception(node.Mark(), "aux_follow.fast_velocity must be > slow_velocity");
        }
        return true;
    }
};

template <>
struct convert<HapticWristConfig> {
    static bool decode(const Node& node, HapticWristConfig& config) {
        config.moteus = node["moteus"].as<MoteusConfig>();
        config.dh_parameters = node["kinematics"]["dh"].as<std::vector<haptic_wrist::DHParameter>>();
        config.eef_to_tool = node["kinematics"]["eef_to_tool"].as<Eigen::Matrix4d>();
        config.j2mp = node["j2mp"].as<Eigen::Matrix3d>();
        config.home_position = node["home"].as<Eigen::Vector3d>();
        config.joint_position_controller = node["joint_position_controller"].as<JointPositionControllerConfig>();
        config.orientation_controller = node["orientation_controller"].as<OrientationControllerConfig>();
        if (node["aux_position_controller"]) {
            config.aux_position_controller = node["aux_position_controller"].as<AuxPositionControllerConfig>();
        }
        if (node["aux_follow"]) {
            config.aux_follow = node["aux_follow"].as<AuxFollowConfig>();
        }
        return true;
    }
};

template <typename T, int Rows>
struct convert<Eigen::Matrix<T, Rows, 1>> {
    static bool decode(const Node& node, Eigen::Matrix<T, Rows, 1>& v) {
        // A vector should be a sequence
        if (!node.IsSequence() || node.size() != Rows) {
            return false;
        }

        // Loop through the flat list and fill the vector
        for (int i = 0; i < Rows; ++i) {
            v(i) = node[i].as<T>();
        }
        return true;
    }
};

// Generic Eigen::Matrix decoder
template <typename T, int Rows, int Cols>
struct convert<Eigen::Matrix<T, Rows, Cols>> {
    static bool decode(const Node& node, Eigen::Matrix<T, Rows, Cols>& m) {
        if (!node.IsSequence() || node.size() != Rows)
            return false;
        for (int i = 0; i < Rows; ++i) {
            const Node& row = node[i];
            if (!row.IsSequence() || row.size() != Cols)
                return false;
            for (int j = 0; j < Cols; ++j) {
                m(i, j) = row[j].as<T>();
            }
        }
        return true;
    }
};
} // namespace YAML

HapticWristConfig load_config(const std::string& config_dir) {
    try {

        boost::filesystem::path main_config_path = boost::filesystem::path(config_dir) / "haptic_wrist.yaml";
        YAML::Node main_yaml = YAML::LoadFile(main_config_path.string());

        HapticWristConfig config = main_yaml.as<HapticWristConfig>();

        boost::filesystem::path gravity_config_path = boost::filesystem::path(config_dir) / "gravity_cal.yaml";
        YAML::Node gravity_yaml = YAML::LoadFile(gravity_config_path.string());
        config.gravity_mus = gravity_yaml["mus"].as<Eigen::Matrix3d>();

        return config;
    } catch (const YAML::Exception& e) {
        std::cerr << "Error loading configuration file: " << e.what() << std::endl;
        throw;
    }
}
