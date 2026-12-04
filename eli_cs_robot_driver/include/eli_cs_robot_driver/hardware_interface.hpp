#ifndef __ELITE_CS_ROBOT_ROS_DRIVER__HARDWARE_INTERFACE_HPP__
#define __ELITE_CS_ROBOT_ROS_DRIVER__HARDWARE_INTERFACE_HPP__

// System
#include <algorithm>
#include <atomic>
#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <vector>

// ROS
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/macros.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// ros2_control hardware_interface
#include <hardware_interface/visibility_control.h>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>

#include <Elite/DataType.hpp>
#include <Elite/EliteDriver.hpp>
#include <Elite/RtsiClientInterface.hpp>

#include "eli_cs_robot_driver/rtsi_reuse_stats.hpp"

namespace ELITE_CS_ROBOT_ROS_DRIVER {

// Other command mode
constexpr char ELITE_HW_IF_FREEDRIVE[] = "freedrive_mode";

/**
 * @brief Handles the interface between the ROS system and the main driver.
 *
 * Resilience mechanisms implemented in this class:
 *
 * Lifecycle idempotency: on_configure() may be called multiple times by the
 * controller_manager (e.g. after read() returns ERROR). A cleanup block at the
 * start of on_configure() tears down all resources — async thread, RTSI session,
 * EliteDriver, controller-mode tracking state — before rebuilding them, preventing
 * port-binding failures and stale controller state on re-entry.
 *
 * Post-interruption reconnection: when read() detects a failed RTSI receive, it
 * arms a reconnection state machine (reconnection_needed_, reconnect_start_time_).
 * The async thread drives fixed-interval reconnection attempts via reconnectAll()
 * for up to connect_grace_period_s_ seconds. If the grace period expires,
 * reconnect_failed_ is set and read() returns ERROR on its next invocation.
 *
 * Thread-safe RTSI teardown: rtsi_reconnecting_ guards read() from calling
 * receiveData() while reconnectAll() is tearing down or rebuilding the RTSI
 * interface. On every reconnectAll() failure path, rtsi_interface_ is reset
 * before rtsi_reconnecting_ is cleared, so read()'s null-guard always sees a
 * null pointer before it can observe the cleared flag.
 *
 * Mode transition logging: robot_mode_copy_ and safety_mode_copy_ track the
 * arm's operating mode across read() cycles and emit human-readable log messages
 * whenever a transition occurs, providing clear indicators of power cycles,
 * e-stops, protective stops, and remote/local mode switches.
 *
 * Log throttling: write failures, async-thread exceptions, and RTSI reconnection
 * messages are gated to at most one log entry per 5 seconds.
 */
class EliteCSPositionHardwareInterface : public hardware_interface::SystemInterface {
public:
    RCLCPP_SHARED_PTR_DEFINITIONS(EliteCSPositionHardwareInterface)
    virtual ~EliteCSPositionHardwareInterface();

    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& system_info) final;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() final;

    std::vector<hardware_interface::CommandInterface> export_command_interfaces() final;

    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) final;
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) final;
    hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) final;

    hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) final;
    hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) final;

    hardware_interface::return_type prepare_command_mode_switch(const std::vector<std::string>& start_interfaces,
                                                                const std::vector<std::string>& stop_interfaces) final;

    hardware_interface::return_type perform_command_mode_switch(const std::vector<std::string>& start_interfaces,
                                                                const std::vector<std::string>& stop_interfaces) final;

protected:
    std::unique_ptr<ELITE::EliteDriver> eli_driver_;
    std::unique_ptr<ELITE::RtsiClientInterface> rtsi_interface_;
    ELITE::RtsiRecipeSharedPtr rtsi_out_recipe_;
    ELITE::RtsiRecipeSharedPtr rtsi_in_recipe_;
    std::unique_ptr<std::thread> async_thread_;
    std::atomic<bool> async_thread_alive_{ false };

    // Post-interruption reconnection state machine.
    // reconnection_needed_: armed by read() when receiveData() fails; drives updateAsyncIO().
    // reconnect_failed_: set by updateAsyncIO() when the grace period expires; read() returns ERROR.
    // rtsi_reconnecting_: guards read() from calling receiveData() during RTSI teardown/rebuild.
    // Ordering invariant: rtsi_interface_ must be reset BEFORE rtsi_reconnecting_ is cleared
    // so read()'s null-guard observes null before it observes the cleared flag.
    std::atomic<bool> reconnection_needed_{ false };
    std::atomic<bool> reconnect_failed_{ false };
    std::chrono::steady_clock::time_point reconnect_start_time_;
    std::chrono::steady_clock::time_point reconnect_last_attempt_time_{};
    std::atomic<bool> rtsi_reconnecting_{ false };
    // Set by async_thread_ whenever the external control script is resent, by the resend
    // command or by reconnectAll(). write() (realtime thread) consumes it and performs the
    // actual position_commands_/velocity_commands_ reset itself, so the reset — like every
    // other write to those members — only ever happens on the realtime thread.
    std::atomic<bool> command_reset_pending_{ false };
    // True when this cycle's read() received a fresh RTSI frame. write() consumes
    // command_reset_pending_ only then, so a reset never uses a pose from before a dropout.
    bool joint_positions_fresh_{ false };
    // read() reuses the last RTSI state up to this age while no whole data package is buffered,
    // so a late package doesn't stall the control loop. Past it, read() waits on the socket
    // again: a package that arrives within the SDK's receive timeout (1 s) is read normally;
    // if none does, the read throws, the SDK drops the socket and reconnection is armed. These times are
    // steady_clock on purpose: they measure the age of the arm's network data, which is wall
    // time even when ROS time is simulated, and steady_clock is a lock-free call on the
    // realtime thread. The rest of this file times its reconnects the same way.
    static constexpr double kRtsiReuseLimitSeconds = 0.5;
    std::chrono::steady_clock::time_point last_rtsi_receive_time_{};
    // Opened by the first reused cycle after a report; the report comes kLogThrottleSeconds later.
    std::chrono::steady_clock::time_point rtsi_reuse_window_start_{};
    RtsiReuseStats rtsi_reuse_stats_{};
    // Standard throttle interval (s) for all repeated log messages. One log per this many
    // seconds prevents flooding during extended connection outages or write failures.
    static constexpr double kLogThrottleSeconds = 10.0;

    // Log throttle gates — each caps its message category to 1 per kLogThrottleSeconds.
    std::chrono::steady_clock::time_point async_exception_log_time_{};
    std::chrono::steady_clock::time_point write_failure_log_time_{};
    std::chrono::steady_clock::time_point reconnect_log_time_{};    // all reconnection-family logs (consolidated)

    // Connection timing — both startup loops and post-interruption retries use these values.
    // Sourced from URDF hardware parameters connect_grace_period_s / connect_retry_interval_s.
    double connect_grace_period_s_{ 30.0 };
    double connect_retry_interval_s_{ 2.0 };

    // Robot mode tracking for logging transitions
    ELITE::RobotMode  prev_robot_mode_{ ELITE::RobotMode::UNKNOWN };
    ELITE::SafetyMode prev_safety_mode_{ ELITE::SafetyMode::UNKNOWN };
    ELITE::TaskStatus runtime_state_;
    ELITE::TaskStatus prev_runtime_state_{ ELITE::TaskStatus::UNKNOWN };
    // resources switching aux vars
    std::vector<std::vector<std::string>> stop_modes_;
    std::vector<std::vector<std::string>> start_modes_;
    bool position_controller_running_;
    bool velocity_controller_running_;
    bool controllers_initialized_;

    bool is_robot_connected_;
    bool is_last_power_on_;

    // param
    double recv_timeout_;

    static constexpr int STANDARD_DIG_GPIO_NUM = 16;
    static constexpr int CONF_DIG_GPIO_NUM = 8;
    static constexpr int TOOL_DIG_GPIO_NUM = 4;
    static constexpr int SAFETY_STATUS_BITS_NUM = 11;
    static constexpr int STANARD_ANALOG_IO_NUM = 2;
    static constexpr int ROBOT_STATUS_BITS_NUM = 4;
    static constexpr int ALL_DIG_GPIO_NUM = STANDARD_DIG_GPIO_NUM + CONF_DIG_GPIO_NUM + TOOL_DIG_GPIO_NUM;
    static constexpr double NO_NEW_CMD = std::numeric_limits<double>::quiet_NaN();

    // command
    ELITE::vector6d_t position_commands_;
    ELITE::vector6d_t velocity_commands_;
    ELITE::vector6d_t joint_positions_;
    ELITE::vector6d_t joint_velocities_;
    ELITE::vector6d_t joint_efforts_;
    ELITE::vector6d_t ft_sensor_measurements_;
    ELITE::vector6d_t tcp_pose_;
    double tool_analog_input_;
    double tool_analog_output_;
    std::array<double, STANARD_ANALOG_IO_NUM> standard_analog_input_types_;
    std::array<double, STANARD_ANALOG_IO_NUM> standard_analog_input_;
    std::array<double, STANARD_ANALOG_IO_NUM> standard_analog_output_types_;
    std::array<double, STANARD_ANALOG_IO_NUM> standard_analog_output_;
    double speed_scaling_combined_;
    double tool_output_voltage_copy_;
    double tool_output_current_;
    double tool_temperature_;
    
    // copy of non double values
    std::array<double, STANDARD_DIG_GPIO_NUM> standard_dig_out_;
    std::array<double, STANDARD_DIG_GPIO_NUM> standard_dig_in_;
    std::array<double, CONF_DIG_GPIO_NUM> config_dig_out_;
    std::array<double, CONF_DIG_GPIO_NUM> config_dig_in_;
    std::array<double, TOOL_DIG_GPIO_NUM> tool_dig_out_;
    std::array<double, TOOL_DIG_GPIO_NUM> tool_dig_in_;

    std::array<double, SAFETY_STATUS_BITS_NUM> safety_status_bits_copy_;
    std::array<double, ROBOT_STATUS_BITS_NUM> robot_status_bits_copy_;

    double tool_analog_input_type_copy_;
    double tool_analog_output_type_copy_;
    ELITE::RobotMode  robot_mode_copy_{ ELITE::RobotMode::UNKNOWN };
    ELITE::SafetyMode safety_mode_copy_{ ELITE::SafetyMode::UNKNOWN };
    double robot_mode_iface_{ 0.0 };   // double proxy for StateInterface binding only
    double safety_mode_iface_{ 0.0 };  // double proxy for StateInterface binding only
    double tool_mode_copy_;
    double system_interface_initialized_;
    double robot_task_running_copy_;
    double io_async_success_;
    double target_speed_fraction_cmd_;
    double scaling_async_success_;
    double resend_external_script_cmd_;
    double resend_external_script_async_success_;
    double hand_back_control_cmd_;
    double hand_back_control_async_success_;

    // payload stuff
    ELITE::vector3d_t payload_center_of_gravity_;
    double payload_mass_;
    double payload_async_success_;

    std::array<double, STANDARD_DIG_GPIO_NUM> standard_dig_out_bits_cmd_;
    std::array<double, CONF_DIG_GPIO_NUM> conf_dig_out_bits_cmd_;
    std::array<double, CONF_DIG_GPIO_NUM> tool_dig_out_bits_cmd_;
    std::array<double, STANARD_ANALOG_IO_NUM> standard_analog_output_cmd_;
    std::array<double, STANARD_ANALOG_IO_NUM> standard_analog_output_types_cmd_;
    double tool_voltage_cmd_;
    // The tool_voltage hardware parameter. -1 means none, or an unsupported value.
    int configured_tool_voltage_{ -1 };
    // Set by read() each time the task starts. Cleared by updateAsyncIO() once the
    // script accepts the configured voltage.
    std::atomic<bool> tool_voltage_apply_pending_{ false };
    double zero_ftsensor_cmd_;
    double zero_ftsensor_async_success_;

    // Initial startup: true from on_configure() until the external control script is
    // confirmed running for the first time. Cleared permanently in read() when
    // runtime_state_ first reaches PLAYING. Never reset by reconnection logic.
    bool initial_script_needed_{ false };
    std::chrono::steady_clock::time_point initial_script_send_attempt_time_{};

    // Freedrive interface values
    bool freedrive_activated_;
    bool freedrive_controller_running_;
    double freedrive_async_success_;
    double freedrive_start_cmd_;
    double freedrive_end_cmd_;

    // transform stuff
    tf2::Vector3 tcp_force_;
    tf2::Vector3 tcp_torque_;
    geometry_msgs::msg::TransformStamped tcp_transform_;

    bool timeoutExpired(std::chrono::time_point<std::chrono::steady_clock>, int);
    void resetCommandsToActualPose();
    void asyncThread();
    void updateAsyncIO();
    bool reconnectAll();
    bool updateStandardIO(bool* is_update);
    bool updateConfigIO(bool* is_update);
    bool updateToolDigital(bool* is_update);
    bool updateStandardAnalog(bool* is_update);
    bool updateToolVoltage(bool* is_update);

    void extractToolPose();
    void transformForceTorque();
    bool rtsiInit(const std::string& output_file, const std::string& input_file);
    std::vector<std::string> readRecipe(const std::string& recipe_file);

    static const char* robotModeToString(ELITE::RobotMode mode);
    static const char* safetyModeToString(ELITE::SafetyMode mode);

    template <const char*... Args>
    bool containsAnyOfString(const std::vector<std::string>& input) {
        return std::any_of(input.begin(), input.end(), [&](const std::string& item) { return ((item == Args) || ...); });
    }

    template <typename T>
    void removeVectorElements(std::vector<T>& vec, const T& key) {
        vec.erase(std::remove_if(vec.begin(), vec.end(), [&](const T& item) { return item == key; }), vec.end());
    }
};
}  // namespace ELITE_CS_ROBOT_ROS_DRIVER

#endif
