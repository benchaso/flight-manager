#include <chrono>
#include <memory>
#include <iostream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "flight_mode_msgs/msg/flight_mode_request.hpp"

using namespace std::chrono_literals;

class MinimalPublisher : public rclcpp::Node
{
public:
  MinimalPublisher()
  : Node("minimal_publisher")
  {
    publisher_ = this->create_publisher<flight_mode_msgs::msg::FlightModeRequest>("flight/mode/request", 10);

    timer_ = this->create_wall_timer(1s, std::bind(&MinimalPublisher::timer_callback, this));
  }

private:
  void timer_callback()
  {
    /**
    uint32 IDLE = 0
    uint32 AUTO_TAKEOFF  = 1
    uint32 AUTO_LAND  = 2
    uint32 STABILIZED = 3
    uint32 ALTITUDE = 4
    uint32 POSITION = 5
    */

    while (true)
    {
      std::vector<std::string> choices = {"IDLME", "AUTO_TAKEOFF", "AUTO_LAND",
                                          "STABILIZED", "ALTITUDE", "POSITION"};
      std::cout << "Choose one of the following values:\n";
      for (size_t i = 0; i < choices.size(); ++i)
      {
          std::cout << i << ". " << choices[i] << "\n";
      }

        std::cout << "Enter the number of your choice: ";
        uint32_t choice = 0;
        std::cin >> choice;

        if (std::cin.fail() || choice > static_cast<uint32_t>(choices.size()))
        {
            std::cin.clear(); // Clear error flags
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n'); // Discard bad input
            std::cout << "Invalid selection. Please restart the node and try again.\n";
            rclcpp::shutdown();
            return;
        }

        auto message = flight_mode_msgs::msg::FlightModeRequest();
        message.mode = choice;
        publisher_->publish(message);
        RCLCPP_INFO(this->get_logger(), "Published: '%i'", message.mode);
        //value_published_ = true;
    }
    rclcpp::shutdown();
  }

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<flight_mode_msgs::msg::FlightModeRequest>::SharedPtr publisher_;
  //bool value_published_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MinimalPublisher>());
  rclcpp::shutdown();
  return 0;
}
