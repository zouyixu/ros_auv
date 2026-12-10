#include "sonarclient.h"

#include <atomic>
#include <cstdint>
#include <memory>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "oculus_interfaces/msg/sonar_ping.hpp"

class SonarPublisher : public rclcpp::Node {
public:
    SonarPublisher() : Node("sonar_publisher") {
        sonar_ip_ = declare_parameter<std::string>("sonar_ip", "192.168.5.20");
        sonar_port_ = declare_parameter<int>("sonar_port", 52100);
        frequency_mode_ = declare_parameter<int>("frequency_mode", 2);
        range_ = declare_parameter<double>("range", 40.0);
        gain_ = declare_parameter<double>("gain", 50.0);
        sound_speed_ = declare_parameter<double>("sound_speed", 0.0);
        topic_name_ = declare_parameter<std::string>("topic_name", "/sonar/ping");

        if (sonar_port_ <= 0 || sonar_port_ > 65535 ||
            frequency_mode_ < 1 || frequency_mode_ > 2 ||
            gain_ < 0.0 || gain_ > 100.0 || range_ <= 0.0) {
            throw std::runtime_error("Invalid sonar parameters");
        }

        publisher_ = create_publisher<oculus_interfaces::msg::SonarPing>(
            topic_name_, rclcpp::SensorDataQoS());

        sdk_.setServerInfo(sonar_ip_, sonar_port_);
        sdk_.registerCallback(&SonarPublisher::sdkCallback, this);

        RCLCPP_INFO(get_logger(), "Starting SDK: %s:%d",
                    sonar_ip_.c_str(), sonar_port_);
        if (!sdk_.start()) {
            throw std::runtime_error("THSonarSDK::start() returned false");
        }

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
            ping.pData == nullptr) {
            delete[] ping.pBrgs;
            delete[] ping.pData;
            RCLCPP_WARN(get_logger(), "SDK returned an empty/invalid ping");
            return;
        }

        const size_t data_size =
            static_cast<size_t>(ping.nBeams) * static_cast<size_t>(ping.nRows);
        oculus_interfaces::msg::SonarPing msg;
        msg.header.stamp = now();
        msg.header.frame_id = "sonar";
        msg.n_beams = static_cast<uint32_t>(ping.nBeams);
        msg.n_rows = static_cast<uint32_t>(ping.nRows);
        msg.resolution = ping.resolution;
        msg.frequency_mode = static_cast<uint8_t>(frequency_mode_);
        msg.range = range_;
        msg.gain = gain_;
        msg.sound_speed = sound_speed_;
        msg.data.assign(ping.pData, ping.pData + data_size);
        if (ping.pBrgs) {
            msg.bearings.assign(ping.pBrgs, ping.pBrgs + ping.nBeams);
        }

        delete[] ping.pBrgs;
        delete[] ping.pData;

        const auto beams = msg.n_beams;
        const auto rows = msg.n_rows;
        publisher_->publish(std::move(msg));
        const auto n = ++ping_count_;
        if (n == 1 || n % 20 == 0) {
            RCLCPP_INFO(get_logger(), "Published ping #%lu (%u x %u, %zu bytes)",
                        static_cast<unsigned long>(n), beams, rows, data_size);
        }
    }

    std::string sonar_ip_, topic_name_;
    int sonar_port_{52100}, frequency_mode_{2};
    double range_{40.0}, gain_{50.0}, sound_speed_{0.0};
    std::atomic<uint64_t> ping_count_{0};
    rclcpp::Publisher<oculus_interfaces::msg::SonarPing>::SharedPtr publisher_;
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
