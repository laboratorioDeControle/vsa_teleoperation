#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <iostream>
#include <boost/algorithm/clamp.hpp>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "../include/sbus_serial/sbus_serial_driver.h"
#include "vsa_teleoperation/msg/sbus.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

class TeleOperationNode : public rclcpp::Node
{
  public:
    TeleOperationNode()
    : Node("teleoperation"), count_(0)
    {
      declare_parameters();

      std::string port = this->get_parameter("port").as_string();
      int refresh_rate_hz = this->get_parameter("refresh_rate_hz").as_int();
      int rxMinValue = this->get_parameter("rxMinValue").as_int();
      int rxMaxValue = this->get_parameter("rxMaxValue").as_int();
      int outMinValue = this->get_parameter("outMinValue").as_int();
      int outMaxValue = this->get_parameter("outMaxValue").as_int();
      bool silentOnFailsafe = this->get_parameter("silentOnFailsafe").as_bool();
      int enableChannelNum = this->get_parameter("enableChannelNum").as_int();
      double enableChannelProportionalMin = this->get_parameter("enableChannelProportionalMin").as_double();
      double enableChannelProportionalMax = this->get_parameter("enableChannelProportionalMax").as_double();


	    // Used for mapping raw values
	    float rawSpan = static_cast<float>(rxMaxValue-rxMinValue);
	    float outSpan = static_cast<float>(outMaxValue-outMinValue);

      rclcpp::Rate loop_rate( refresh_rate_hz );
      pub_teleoperation = this->create_publisher<std_msgs::msg::Float64MultiArray>(this->get_parameter("teleoperation_out_topic").as_string(), 10);
      pub_teleoperation_debug = this->create_publisher<vsa_teleoperation::msg::Sbus>(this->get_parameter("teleoperation_debug_out_topic").as_string(), 10);

      // Initialize SBUS port (using pointer to have only the initialization in the try-catch block)
      sbus_serial::SBusSerialPort *sbusPort;
      try {
        sbusPort = new sbus_serial::SBusSerialPort( port, true );
      }
      catch( ... ) {
        // TODO: add error message in exception and report
        std::cout << "Unable to initalize SBUS port" << std::endl;
        return;
      }

      // Create Sbus message instance and set invariant properties. Other properties will be set in the callback lambda
	    vsa_teleoperation::msg::Sbus sbus;
	    sbus.header.stamp = rclcpp::Time( 0 );

      // Callback (auto-capture by reference)
      auto callback = [&]( const sbus_serial::SBusMsg sbusMsg ) {
        // First check if we should be silent on failsafe and failsafe is set. If so, do nothing
        if( silentOnFailsafe && sbusMsg.failsafe )
          return;

        // Next check if we have an "enable channel" specified. If so, return immediately if the value of the specified channel is outside of the specified min/max
        if( enableChannelNum >= 1 && enableChannelNum <= 16 ) {
          double enableChannelProportionalValue = (sbusMsg.channels[ enableChannelNum-1 ] - rxMinValue) / rawSpan;
          if( enableChannelProportionalValue < enableChannelProportionalMin || enableChannelProportionalValue > enableChannelProportionalMax )
            return;
        }

        sbus.header.stamp = this->get_clock()->now();
        sbus.frame_lost = sbusMsg.frame_lost;
        sbus.failsafe = sbusMsg.failsafe;

        // Assign raw channels
        std::transform( sbusMsg.channels.begin(), sbusMsg.channels.end(), sbus.raw_channels.begin(), [&]( uint16_t rawChannel ) {
              return boost::algorithm::clamp( rawChannel, rxMinValue, rxMaxValue );   // Clamp to min/max raw values
            } );

        // Map to min/max values
        std::transform( sbusMsg.channels.begin(), sbusMsg.channels.end(), sbus.mapped_channels.begin(), [&]( uint16_t rawChannel ) {
              int16_t mappedValue = (rawChannel - rxMinValue) / rawSpan * outSpan + outMinValue;
              return boost::algorithm::clamp( mappedValue, outMinValue, outMaxValue );        // Clamp to min/max output values
            } );
      };
      sbusPort->setCallback( callback );

      std::cout << "SBUS node started..." << std::endl;

      rclcpp::Time lastPublishedTimestamp( 0 );
      while( rclcpp::ok())
      {
        // Only publish if we have a new sample
        if( lastPublishedTimestamp.nanoseconds() != sbus.header.stamp.nanosec )
        {
          pub_teleoperation_debug->publish( sbus );

          std_msgs::msg::Float64MultiArray teleoperation_output;

          float thruster_value = map( sbus.mapped_channels[2], 0, 234, -1.0, 1.0 );
          float yaw_rudders_value = map( sbus.mapped_channels[0], 202, 0, -1.0, 1.0 );
          float pitch_rudders_value = map( sbus.mapped_channels[1], 199, 0, -1.0, 1.0 );
    
          teleoperation_output.layout.dim.push_back(std_msgs::msg::MultiArrayDimension());
          teleoperation_output.layout.dim[0].size = 4;
          teleoperation_output.data.resize(4);
          teleoperation_output.data[0] = (float)sbus.mapped_channels[6];
          teleoperation_output.data[1] = thruster_value; // Thruster value
          teleoperation_output.data[2] = yaw_rudders_value; // Vertical rudders value
          teleoperation_output.data[3] = pitch_rudders_value; // Horizontal rudders value

          pub_teleoperation->publish(teleoperation_output);

          lastPublishedTimestamp = sbus.header.stamp;
        }

        loop_rate.sleep();
      }

      delete sbusPort;        // Cleanup
    }

  private:
    void declare_parameters(void)
    {
      this->declare_parameter("port", std::string("/dev/ttyUSB0"));
      this->declare_parameter("refresh_rate_hz", 5);
      this->declare_parameter("rxMinValue", 172);
      this->declare_parameter("rxMaxValue", 1811);
      this->declare_parameter("outMinValue", 0);
      this->declare_parameter("outMaxValue", 255);
      this->declare_parameter("silentOnFailsafe", false);
      this->declare_parameter("enableChannelNum", -1);
      this->declare_parameter("enableChannelProportionalMin", -1.0);
      this->declare_parameter("enableChannelProportionalMax", -1.0);

      this->declare_parameter("teleoperation_out_topic", std::string("/teleoperation"));
      this->declare_parameter("teleoperation_debug_out_topic", std::string("/teleoperation_debug"));
    }

    float map(float x, float in_min, float in_max, float out_min, float out_max)
    {
      return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
    }

    rclcpp::Publisher<vsa_teleoperation::msg::Sbus>::SharedPtr pub_teleoperation_debug;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_teleoperation;
    size_t count_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TeleOperationNode>());
  rclcpp::shutdown();
  return 0;
}