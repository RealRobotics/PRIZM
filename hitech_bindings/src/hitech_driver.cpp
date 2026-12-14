#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <thread>

#include "hitech_bindings/hitech_bindings.hpp"

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    std::string nodeName = "hitech_driver";

    auto driver = std::make_shared<HitechBindings>(nodeName, options);

    // Runs on Ctrl-C or rclcpp::shutdown(), before the context is
    // invalidated, so the zero frames can still be published.
    rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback(
        [weak = std::weak_ptr<HitechBindings>(driver)]() {
            if (auto d = weak.lock()) {
                d->zeroServos();
                // give DDS a moment to send before the process exits
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        });

    rclcpp::spin(driver);

    rclcpp::shutdown();

    return 0;
}
