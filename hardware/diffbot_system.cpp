// diffbot_system.hpp should declare this class with all members used below
#include "diffdrive_arduino/diffbot_system.hpp"

#include <chrono>
#include <cmath>
#include <vector>
#include <memory>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace diffdrive_arduino
{

hardware_interface::CallbackReturn DiffDriveAuduinoHardware::on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params)
{
    if (hardware_interface::SystemInterface::on_init(params) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    // Load parameters
    cfg_.left_wheel_name = info_.hardware_parameters["left_wheel_name"];
    cfg_.right_wheel_name = info_.hardware_parameters["right_wheel_name"];
    cfg_.loop_rate = std::stof(info_.hardware_parameters["loop_rate"]);
    cfg_.device = info_.hardware_parameters["device"];
    cfg_.baud_rate = std::stoi(info_.hardware_parameters["baud_rate"]);
    cfg_.timeout_ms = std::stoi(info_.hardware_parameters["timeout_ms"]);
    cfg_.enc_counts_per_rev = std::stoi(info_.hardware_parameters["enc_counts_per_rev"]);

    wheel_l_.setup(cfg_.left_wheel_name, cfg_.enc_counts_per_rev);
    wheel_r_.setup(cfg_.right_wheel_name, cfg_.enc_counts_per_rev);

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveAuduinoHardware::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(get_logger(), "Configuring hardware...");

    // Reset commands and states
    wheel_l_.pos = wheel_l_.vel = wheel_l_.cmd = 0.0;
    wheel_r_.pos = wheel_r_.vel = wheel_r_.cmd = 0.0;

    // Connect to Arduino
    comms_.connect(cfg_.device, cfg_.baud_rate, cfg_.timeout_ms);

    RCLCPP_INFO(get_logger(), "Successfully configured!");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveAuduinoHardware::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(get_logger(), "Activating hardware...");

    // Sync commands with current state
    wheel_l_.cmd = wheel_l_.pos;
    wheel_r_.cmd = wheel_r_.pos;

    comms_.set_pid_values(30, 20, 0, 100);

    RCLCPP_INFO(get_logger(), "Hardware activated!");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveAuduinoHardware::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(get_logger(), "Deactivating hardware...");
    wheel_l_.cmd = wheel_r_.cmd = 0.0;
    comms_.set_motor_values(0, 0);
    RCLCPP_INFO(get_logger(), "Hardware deactivated!");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveAuduinoHardware::on_cleanup(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(get_logger(), "Cleaning up hardware...");
    comms_.disconnect();
    RCLCPP_INFO(get_logger(), "Cleanup done!");
    return hardware_interface::CallbackReturn::SUCCESS;
}

// === Export command interfaces ===
std::vector<hardware_interface::CommandInterface>
DiffDriveAuduinoHardware::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    command_interfaces.emplace_back(
        cfg_.left_wheel_name, hardware_interface::HW_IF_VELOCITY, &wheel_l_.cmd);
    command_interfaces.emplace_back(
        cfg_.right_wheel_name, hardware_interface::HW_IF_VELOCITY, &wheel_r_.cmd);

    return command_interfaces;
}

// === Export state interfaces ===
std::vector<hardware_interface::StateInterface>
DiffDriveAuduinoHardware::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;

    state_interfaces.emplace_back(
        cfg_.left_wheel_name, hardware_interface::HW_IF_POSITION, &wheel_l_.pos);
    state_interfaces.emplace_back(
        cfg_.left_wheel_name, hardware_interface::HW_IF_VELOCITY, &wheel_l_.vel);
    state_interfaces.emplace_back(
        cfg_.right_wheel_name, hardware_interface::HW_IF_POSITION, &wheel_r_.pos);
    state_interfaces.emplace_back(
        cfg_.right_wheel_name, hardware_interface::HW_IF_VELOCITY, &wheel_r_.vel);

    return state_interfaces;
}


// === Read sensor values (encoders) ===
hardware_interface::return_type DiffDriveAuduinoHardware::read(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
    comms_.read_encoder_values(wheel_l_.enc, wheel_r_.enc);

    double dt = period.seconds();

    double prev = wheel_l_.pos;
    wheel_l_.pos = wheel_l_.calc_enc_angle();
    wheel_l_.vel = (wheel_l_.pos - prev) / dt;

    prev = wheel_r_.pos;
    wheel_r_.pos = wheel_r_.calc_enc_angle();
    wheel_r_.vel = (wheel_r_.pos - prev) / dt;

    return hardware_interface::return_type::OK;
}

// === Write commands to motors ===
hardware_interface::return_type DiffDriveAuduinoHardware::write(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
    int left_counts = static_cast<int>(std::round(wheel_l_.cmd / wheel_l_.rads_per_count / cfg_.loop_rate));
    int right_counts = static_cast<int>(std::round(wheel_r_.cmd / wheel_r_.rads_per_count / cfg_.loop_rate));

    // Debug print
    RCLCPP_INFO(rclcpp::get_logger("DiffDriveAuduinoHardware"),
                "Writing motor commands: Left=%d, Right=%d", left_counts, right_counts);

    comms_.set_motor_values(left_counts, right_counts);

    return hardware_interface::return_type::OK;
}

}  // namespace diffdrive_arduino

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(diffdrive_arduino::DiffDriveAuduinoHardware, hardware_interface::SystemInterface)
