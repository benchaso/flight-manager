#include <Eigen/Core>

#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/odometry/attitude.hpp>
#include <px4_ros2/odometry/local_position.hpp>
using namespace px4_ros2;

static constexpr float CONSTANTS_ONE_G = 9.80665f;  // [m/s^2]
inline Eigen::Vector2f _last_stick_xy{};

/// returns true is the throttle stick is higher in absolute value than the specified treshold
inline bool isThrottleTouched(
    const std::shared_ptr<px4_ros2::ManualControlInput>& manual_control_input,
    const float manual_deadzone
) {
    return (abs(manual_control_input->throttle()) >= manual_deadzone);
}

/// returns true is the yaw stick is higher in absolute value than the specified treshold
inline bool isYawTouched(
    const std::shared_ptr<px4_ros2::ManualControlInput>& manual_control_input,
    const float manual_deadzone
) {
    return (abs(manual_control_input->yaw()) >= manual_deadzone);
}

/// returns true is the pitch stick is higher in absolute value than the specified treshold
inline bool isPitchTouched(
    const std::shared_ptr<px4_ros2::ManualControlInput>& manual_control_input,
    const float manual_deadzone
) {
    return (abs(manual_control_input->pitch()) >= manual_deadzone);
}

/// returns true is the roll stick is higher in absolute value than the specified treshold
inline bool isRollTouched(
    const std::shared_ptr<px4_ros2::ManualControlInput>& manual_control_input,
    const float manual_deadzone
) {
    return (abs(manual_control_input->roll()) >= manual_deadzone);
}

/// returns true is the any stick is higher in absolute value than the specified treshold
inline bool areStickTouched(
    const std::shared_ptr<px4_ros2::ManualControlInput>& manual_control_input,
    const float manual_deadzone
) {
    return (
        isThrottleTouched(manual_control_input, manual_deadzone)
        || isYawTouched(manual_control_input, manual_deadzone)
        || isPitchTouched(manual_control_input, manual_deadzone)
        || isRollTouched(manual_control_input, manual_deadzone)
    );
}

/// returns a vector with the horizontal accelerations for manual flight
inline Eigen::Vector2f setTargetAccelerations(
    const std::shared_ptr<px4_ros2::ManualControlInput>& manual_control_input,
    float max_tilt_angle, float yaw, float manual_tilt_tau, float dt
) {
    float maximum_acceleration = max_tilt_angle / 5.61f;

    Eigen::Vector2f stick_xy;
    stick_xy(0) = manual_control_input->pitch();
    stick_xy(1) = manual_control_input->roll();

    float alpha = dt / (manual_tilt_tau + dt);
    Eigen::Vector2f stick_xy_filt = _last_stick_xy + alpha * (stick_xy - _last_stick_xy);;

    Eigen::Vector2f stick_xy_rotated;
    Eigen::Vector2f acceleration_setpoint;
    //float yaw_rotation = vehicle_local_position->heading();
    const float yaw_rotate = yaw;
    stick_xy_rotated(0) =
        cosf(yaw_rotate) * stick_xy_filt(0) - sinf(yaw_rotate) * stick_xy_filt(1);
    stick_xy_rotated(1) =
        sinf(yaw_rotate) * stick_xy_filt(0) + cosf(yaw_rotate) * stick_xy_filt(1);

    acceleration_setpoint(0) = stick_xy_rotated(0) * maximum_acceleration;
    acceleration_setpoint(1) = stick_xy_rotated(1) * maximum_acceleration;

    _last_stick_xy = stick_xy_filt;

    return acceleration_setpoint;
}
