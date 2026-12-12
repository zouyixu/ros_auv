#include "sonar_pub/sonarclient.h"


#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sonar_interfaces/msg/ping.hpp"

class SonarPublisher : public rclcpp::Node {
public:
    SonarPublisher() : Node("sonar_publisher") {
        sonar_ip_ = declare_parameter<std::string>("sonar_ip", "192.168.5.21");
        sonar_port_ = declare_parameter<int>("sonar_port", 52100);
        frequency_mode_ = declare_parameter<int>("frequency_mode", 2);
        range_ = declare_parameter<double>("range", 10.0);
        gain_ = declare_parameter<double>("gain", 50.0);
        sonar_frame_ = declare_parameter<std::string>("sonar_frame", "base_sonar");
        sound_speed_ = declare_parameter<double>("sound_speed", 1500.0);
        topic_name_ = declare_parameter<std::string>("topic_name", "/sonar/ping");

        publisher_ = create_publisher<sonar_interfaces::msg::Ping>(
            topic_name_, rclcpp::SensorDataQoS());

        sdk_.setServerInfo(sonar_ip_, sonar_port_);
        sdk_.registerCallback(&SonarPublisher::sdkCallback, this);

        RCLCPP_INFO(get_logger(), "Starting SDK: %s:%d",
                    sonar_ip_.c_str(), sonar_port_);
        bool started = false;

        // Try connecting to sonar until successful or ctrl-c pressed.
        // rclcpp won't be ok if ctrl-c is pressed
        while (rclcpp::ok() && !started) {
            started = sdk_.start();
            if (!started && rclcpp::ok()) {
                RCLCPP_WARN(get_logger(),
                            "Connecting to sonar failed; retrying in 1 seconds");
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
        }
        // sonar not connected and ctrl-c pressed, exit
        if (!started) {
            RCLCPP_INFO(get_logger(),
                        "Sonar startup cancelled before a connection was established");
            return;
        }

        // Config and Start Sonar 
        sonarpara para{};
        para.freqMode = frequency_mode_;
        para.range = range_;
        para.gain = gain_;
        para.soundSpeed = sound_speed_;
        sdk_.fireSonar(para);
        RCLCPP_INFO(get_logger(),
                    "Sonar configured: range=%.2f gain=%.1f mode=%d; publishing %s",
                    range_, gain_, frequency_mode_, topic_name_.c_str());
    }

    ~SonarPublisher() override {
        sdk_.close();
    }

private:
    static void sdkCallback(sonarping ping, void *context) {
        auto *self = static_cast<SonarPublisher *>(context);
        if (self) self->publishPing(ping);
    }

    void publishPing(const sonarping &ping) {
        // SDK callback runs on its receive thread. Copy all SDK-owned memory
        // before releasing it; never store the raw pointers in a ROS message.
        if (ping.nBeams <= 0 || ping.nRows <= 0 ||
            ping.nBeams > std::numeric_limits<uint16_t>::max() ||
            ping.nRows > std::numeric_limits<uint16_t>::max() ||
            ping.pData == nullptr) {
            delete[] ping.pBrgs;
            delete[] ping.pData;
            RCLCPP_WARN(get_logger(), "SDK returned an empty/invalid ping");
            return;
        }

        const size_t data_size =
            static_cast<size_t>(ping.nBeams) * static_cast<size_t>(ping.nRows);
        sonar_interfaces::msg::Ping msg;
        msg.header.stamp = now();
        msg.header.frame_id = sonar_frame_;
        msg.n_beams = static_cast<uint16_t>(ping.nBeams);
        msg.n_ranges = static_cast<uint16_t>(ping.nRows);
        msg.range_resolution = ping.resolution;
        msg.frequency_mode = static_cast<uint8_t>(frequency_mode_);
        msg.range = range_;
        msg.gain_percent = gain_;
        msg.sound_speed = sound_speed_;
        msg.ping_data.assign(ping.pData, ping.pData + data_size);
        if (ping.pBrgs) {
            msg.bearings.assign(ping.pBrgs, ping.pBrgs + ping.nBeams);
        }

        delete[] ping.pBrgs;
        delete[] ping.pData;

        const auto beams = msg.n_beams;
        const auto rows = msg.n_ranges;
        publisher_->publish(std::move(msg));
        const auto n = ++ping_count_;
        if (n == 1 || n % 20 == 0) {
            RCLCPP_INFO(get_logger(), "Published ping #%lu (%u x %u, %zu bytes)",
                        static_cast<unsigned long>(n), beams, rows, data_size);
        }
    }

    std::string sonar_ip_, topic_name_, sonar_frame_;
    int sonar_port_{52100}, frequency_mode_{2};
    double range_{40.0}, gain_{50.0}, sound_speed_{0.0};
    std::atomic<uint64_t> ping_count_{0};
    rclcpp::Publisher<sonar_interfaces::msg::Ping>::SharedPtr publisher_;
    THSonarSDK sdk_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<SonarPublisher>());
    } catch (const std::exception &e) {
        std::cerr << "Sonar node error: " << e.what() << std::endl;
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
