
#include <px4_ros2/components/node_with_mode.hpp>
#include <rclcpp/rclcpp.hpp>

#include "flight-manager/flight-manager-executor.hpp"
#include "flight-manager/automatic_takeoff.hpp"
#include "flight-manager/mode_idle.hpp"

static const std::string kNodeIdleName = "example_mode_idle";
static const std::string kNodeTakeoffName = "example_mode_takeoff";
static const bool kEnableDebugOutput = false;

int main(int argc, char* argv[]) {
    RCLCPP_INFO(rclcpp::get_logger("flight-manager"), "starting flight-manager");

    rclcpp::init(argc, argv);

    rclcpp::experimental::executors::EventsExecutor executor;

    auto automatic_takeoff_node = std::make_shared<px4_ros2::NodeWithMode<AutomaticTakeoff>>(kNodeTakeoffName, kEnableDebugOutput);
    executor.add_node(automatic_takeoff_node);

    auto idle_node = std::make_shared<px4_ros2::NodeWithMode<IdleMode>>(kNodeIdleName, kEnableDebugOutput);
    executor.add_node(idle_node);

    auto flight_manager_node = std::make_shared<px4_ros2::NodeWithModeExecutor<
        FlightModeExecutor,
        IdleMode,
        AutomaticTakeoff>>("flight_manager", true);

    executor.add_node(flight_manager_node);

    executor.spin();

    rclcpp::shutdown();
    return 0;
}
