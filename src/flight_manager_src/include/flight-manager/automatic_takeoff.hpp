#pragma once

#include <memory>
#include <string>

#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/control/setpoint_types/experimental/attitude.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <px4_ros2/vehicle_state/land_detected.hpp>
#include <rclcpp/rclcpp.hpp>

static const std::string AUTOMATIC_TAKEOFF_NAME = "axon_takeoff";

/**

 */
class AutomaticTakeoff : public px4_ros2::ModeBase {
public:
    explicit AutomaticTakeoff();
    explicit AutomaticTakeoff(rclcpp::Node & node);
    ~AutomaticTakeoff() override = default;

    void onActivate() override;
    void onDeactivate() override;
    void updateSetpoint(float dt_s) override;

private:
    ///[m] target altitude for takeoff
    static constexpr float TAKEOFF_ALTITUDE = 1.5f;
    /// [norm] if the difference between the current altitude and the target altitude is less than
    /// this value in percentage, the takeoff is ended
    static constexpr float TAKEOFF_TRESHOLD = 0.1f;
    /// [norm] initial thrust before takeoff when the drone still touches the ground
    static constexpr float STARTUP_THR = 0.8f;
    /// [norm] manual deadzone: if the sticks have a higher value than this treshold the drone exits automatic takeoff
    static constexpr float MANUAL_DEADZONE = 0.4f;

    std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
    std::shared_ptr<px4_ros2::OdometryLocalPosition> _vehicle_local_position;
    std::shared_ptr<px4_ros2::AttitudeSetpointType> _attitude_setpoint;
    std::shared_ptr<px4_ros2::LandDetected> _land_detector;
    std::shared_ptr<px4_ros2::ManualControlInput> _manual_control_input;

    float _yaw_setpoint;
    float _altitude_setpoint;
    float _x_position_setpoint;
    float _y_position_setpoint;
    float _current_altitude;
    bool _exited;

    bool takeoffIsDone() const;

    enum class State {
        Takeoff,
        ClimbWithLocalPosition,
        ClimbStabilised,
        ReachedAltitudeLocalPosition,
        ReachedAltitudeStabilised
    } _state;
};
