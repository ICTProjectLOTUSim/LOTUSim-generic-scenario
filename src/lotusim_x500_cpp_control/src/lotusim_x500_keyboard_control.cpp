#include <algorithm>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <filesystem>
#include <iostream>
#include <linux/input.h>
#include <memory>
#include <string>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "lotusim_msgs/action/mas_cmd.hpp"
#include "lotusim_msgs/msg/mas_cmd.hpp"
#include "lotusim_msgs/msg/vessel_position_array.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;

/*
 * ROS2 controller for the LOTUSim X500 aerial agent.
 *
 * This node reads keyboard input from a Linux input device and sends
 * MASCmd MOVE_CMD actions to /aerialWorld/mas_cmd.
 *
 * It controls the X500 model named "x5000" inside the LOTUSim Unity scenario.
 */
class LotusimX500GlobalKeyboardController : public rclcpp::Node
{
public:
    using MASCmdAction = lotusim_msgs::action::MASCmd;
    using GoalHandleMASCmd = rclcpp_action::ClientGoalHandle<MASCmdAction>;

    LotusimX500GlobalKeyboardController()
        : Node("lotusim_x500_global_keyboard_controller")
    {
        // Target vessel and world name used by LOTUSim.
        vessel_name_ = "x5000";
        world_name_ = "aerialWorld";

        // Default starting position. This will be replaced when /aerialWorld/poses is received.
        x_ = 20.0;
        y_ = 150.0;
        z_ = 20.0;

        // Visual attitude values for the Unity model.
        yaw_ = 0.0;
        roll_ = 0.0;
        pitch_ = 0.0;

        // Slow speed for smoother visual flight.
        speed_xy_ = 1.5;   // metres per second
        speed_z_ = 0.8;    // metres per second

        // Current velocity values calculated from keyboard input.
        vx_ = 0.0;
        vy_ = 0.0;
        vz_ = 0.0;

        pose_received_ = false;

        // Store the pressed/released state of Linux key codes.
        key_down_.resize(KEY_MAX + 1, false);

        // Action client used to send MOVE_CMD commands to LOTUSim.
        action_client_ = rclcpp_action::create_client<MASCmdAction>(
            this,
            "/" + world_name_ + "/mas_cmd"
        );

        // Subscribe to current poses so the controller starts from the real X500 position.
        pose_subscriber_ = this->create_subscription<lotusim_msgs::msg::VesselPositionArray>(
            "/" + world_name_ + "/poses",
            10,
            std::bind(&LotusimX500GlobalKeyboardController::poseCallback, this, std::placeholders::_1)
        );

        // Timer updates the drone position regularly while movement keys are pressed.
        timer_ = this->create_wall_timer(
            100ms,
            std::bind(&LotusimX500GlobalKeyboardController::updateAndSendCommand, this)
        );

        RCLCPP_INFO(this->get_logger(), "LOTUSim X500 global keyboard controller started.");
        RCLCPP_INFO(this->get_logger(), "Target: /aerialWorld/mas_cmd -> x5000");
        RCLCPP_INFO(this->get_logger(), "Use Unity Target Follower Mode to follow x5000.");
    }

    // Update the pressed/released state for one key.
    void setKeyState(int key_code, bool pressed)
    {
        if (key_code >= 0 && key_code <= KEY_MAX) {
            key_down_[key_code] = pressed;
        }
    }

    // Clear movement keys when entering/leaving control mode.
    void clearMovementKeys()
    {
        setKeyState(KEY_W, false);
        setKeyState(KEY_A, false);
        setKeyState(KEY_S, false);
        setKeyState(KEY_D, false);
        setKeyState(KEY_Q, false);
        setKeyState(KEY_E, false);

        vx_ = 0.0;
        vy_ = 0.0;
        vz_ = 0.0;
    }

    bool isKeyDown(int key_code) const
    {
        if (key_code >= 0 && key_code <= KEY_MAX) {
            return key_down_[key_code];
        }
        return false;
    }

    void printPosition()
    {
        std::cout << "Current x5000 position: "
                  << "x=" << x_
                  << ", y=" << y_
                  << ", z=" << z_
                  << std::endl;
    }

    // Increase movement speed during the demo.
    void increaseSpeed()
    {
        speed_xy_ += 0.5;
        speed_z_ += 0.2;

        std::cout << "Speed increased: XY=" << speed_xy_
                  << " m/s, Z=" << speed_z_ << " m/s" << std::endl;
    }

    // Decrease movement speed, with a lower limit to avoid zero/negative speed.
    void decreaseSpeed()
    {
        speed_xy_ = std::max(0.3, speed_xy_ - 0.5);
        speed_z_ = std::max(0.2, speed_z_ - 0.2);

        std::cout << "Speed decreased: XY=" << speed_xy_
                  << " m/s, Z=" << speed_z_ << " m/s" << std::endl;
    }

private:
    // Read the current X500 pose from LOTUSim.
    void poseCallback(const lotusim_msgs::msg::VesselPositionArray::SharedPtr msg)
    {
        for (const auto & vessel : msg->vessels) {
            if (vessel.vessel_name == vessel_name_) {
                // Only initialise once, so manual control will not be overwritten later.
                if (!pose_received_) {
                    x_ = vessel.pose.position.x;
                    y_ = vessel.pose.position.y;
                    z_ = vessel.pose.position.z;
                    pose_received_ = true;

                    RCLCPP_INFO(
                        this->get_logger(),
                        "Initial x5000 position received: x=%.2f, y=%.2f, z=%.2f",
                        x_, y_, z_
                    );
                }
                return;
            }
        }
    }

    // Convert roll, pitch, yaw into a quaternion for geometry_msgs::msg::Pose.
    geometry_msgs::msg::Quaternion quaternionFromEuler(double roll, double pitch, double yaw)
    {
        geometry_msgs::msg::Quaternion q;

        double cy = std::cos(yaw * 0.5);
        double sy = std::sin(yaw * 0.5);
        double cp = std::cos(pitch * 0.5);
        double sp = std::sin(pitch * 0.5);
        double cr = std::cos(roll * 0.5);
        double sr = std::sin(roll * 0.5);

        q.w = cr * cp * cy + sr * sp * sy;
        q.x = sr * cp * cy - cr * sp * sy;
        q.y = cr * sp * cy + sr * cp * sy;
        q.z = cr * cp * sy - sr * sp * cy;

        return q;
    }

    // Convert pressed keys into velocity values.
    void updateVelocityFromKeys()
    {
        vx_ = 0.0;
        vy_ = 0.0;
        vz_ = 0.0;

        // W/S control forward and backward movement.
        if (isKeyDown(KEY_W)) {
            vy_ += speed_xy_;
        }
        if (isKeyDown(KEY_S)) {
            vy_ -= speed_xy_;
        }

        // A/D control left and right movement.
        if (isKeyDown(KEY_A)) {
            vx_ -= speed_xy_;
        }
        if (isKeyDown(KEY_D)) {
            vx_ += speed_xy_;
        }

        // Q/E control altitude.
        if (isKeyDown(KEY_Q)) {
            vz_ += speed_z_;
        }
        if (isKeyDown(KEY_E)) {
            vz_ -= speed_z_;
        }
    }

    // Add simple visual roll/pitch/yaw so the drone looks more natural in Unity.
    // This is not PX4 flight physics; it is only for visual movement.
    void updateAttitude()
    {
        const double max_tilt = 0.12; // about 7 degrees

        // Face the direction of horizontal movement.
        if (std::abs(vx_) > 0.01 || std::abs(vy_) > 0.01) {
            yaw_ = std::atan2(vy_, vx_);
        }

        pitch_ = 0.0;
        roll_ = 0.0;

        // Simulate forward/backward tilt.
        if (vy_ > 0.01) {
            pitch_ = -max_tilt;
        } else if (vy_ < -0.01) {
            pitch_ = max_tilt;
        }

        // Simulate left/right tilt.
        if (vx_ > 0.01) {
            roll_ = -max_tilt;
        } else if (vx_ < -0.01) {
            roll_ = max_tilt;
        }
    }

    // Timer callback: update position and send a new MOVE_CMD while keys are pressed.
    void updateAndSendCommand()
    {
        if (!pose_received_) {
            return;
        }

        updateVelocityFromKeys();

        // If no movement key is pressed, do not send new commands.
        if (std::abs(vx_) < 0.001 &&
            std::abs(vy_) < 0.001 &&
            std::abs(vz_) < 0.001) {
            return;
        }

        const double dt = 0.1;

        x_ += vx_ * dt;
        y_ += vy_ * dt;
        z_ += vz_ * dt;

        // Prevent the drone from going below the scene floor/water surface.
        if (z_ < 1.0) {
            z_ = 1.0;
        }

        updateAttitude();
        sendMoveCommand();
    }

    // Send MASCmd MOVE_CMD to LOTUSim.
    void sendMoveCommand()
    {
        if (!action_client_->wait_for_action_server(100ms)) {
            return;
        }

        auto goal_msg = MASCmdAction::Goal();

        lotusim_msgs::msg::MASCmd cmd;
        cmd.cmd_type = lotusim_msgs::msg::MASCmd::MOVE_CMD;
        cmd.vessel_name = vessel_name_;

        geometry_msgs::msg::Pose pose;
        pose.position.x = x_;
        pose.position.y = y_;
        pose.position.z = z_;
        pose.orientation = quaternionFromEuler(roll_, pitch_, yaw_);

        cmd.vessel_position = pose;
        goal_msg.cmd = cmd;

        auto send_goal_options = rclcpp_action::Client<MASCmdAction>::SendGoalOptions();

        // The result is intentionally ignored here because this node sends frequent commands.
        send_goal_options.result_callback =
            [](const GoalHandleMASCmd::WrappedResult & result)
            {
                (void)result;
            };

        action_client_->async_send_goal(goal_msg, send_goal_options);
    }

    std::string vessel_name_;
    std::string world_name_;

    double x_;
    double y_;
    double z_;

    double yaw_;
    double roll_;
    double pitch_;

    double speed_xy_;
    double speed_z_;

    double vx_;
    double vy_;
    double vz_;

    bool pose_received_;
    std::vector<bool> key_down_;

    rclcpp_action::Client<MASCmdAction>::SharedPtr action_client_;
    rclcpp::Subscription<lotusim_msgs::msg::VesselPositionArray>::SharedPtr pose_subscriber_;
    rclcpp::TimerBase::SharedPtr timer_;
};

// Try to find a keyboard device automatically from /dev/input/by-id.
std::string findKeyboardDevice()
{
    const std::string by_id_path = "/dev/input/by-id";
    std::vector<std::string> candidates;

    try {
        for (const auto & entry : std::filesystem::directory_iterator(by_id_path)) {
            std::string path = entry.path().string();

            if (path.find("kbd") != std::string::npos) {
                candidates.push_back(path);
            }
        }
    } catch (const std::exception & e) {
        std::cerr << "Failed to scan " << by_id_path << ": " << e.what() << std::endl;
    }

    if (candidates.empty()) {
        return "";
    }

    std::sort(candidates.begin(), candidates.end());

    std::cout << "Detected keyboard device candidates:" << std::endl;
    for (const auto & candidate : candidates) {
        std::cout << "  " << candidate << std::endl;
    }

    // Prefer ASUS ROG FALCHION if it exists, because it worked correctly on the test machine.
    for (const auto & candidate : candidates) {
        if (candidate.find("ROG_FALCHION") != std::string::npos &&
            candidate.find("event-kbd") != std::string::npos) {
            std::cout << "Auto-selected keyboard device: " << candidate << std::endl;
            return candidate;
        }
    }

    // Otherwise use the first normal event-kbd device.
    for (const auto & candidate : candidates) {
        if (candidate.find("event-kbd") != std::string::npos) {
            std::cout << "Auto-selected keyboard device: " << candidate << std::endl;
            return candidate;
        }
    }

    std::cout << "Auto-selected keyboard device: " << candidates.front() << std::endl;
    return candidates.front();
}

// Open the selected Linux keyboard input device.
int openKeyboardDevice(const std::string & device_path)
{
    int fd = open(device_path.c_str(), O_RDONLY | O_NONBLOCK);

    if (fd < 0) {
        std::cerr << "Failed to open keyboard device: " << device_path << std::endl;
        std::cerr << "Try:" << std::endl;
        std::cerr << "  sudo chmod a+r " << device_path << std::endl;
    }

    return fd;
}

// Grab/release keyboard input.
// When grabbed, Unity will not receive WASD/QE at the same time.
bool grabKeyboard(int fd, bool grab)
{
    int result = ioctl(fd, EVIOCGRAB, grab ? 1 : 0);

    if (result == 0) {
        if (grab) {
            std::cout << "[CONTROL MODE ON] Keyboard grabbed. Unity will no longer receive WASD/QE." << std::endl;
        } else {
            std::cout << "[CONTROL MODE OFF] Keyboard released. Unity can receive keys again." << std::endl;
        }
        return true;
    }

    std::cerr << "Failed to " << (grab ? "grab" : "release") << " keyboard." << std::endl;
    return false;
}

int main(int argc, char ** argv)
{
    std::string keyboard_device;

    // Use user-provided keyboard device if supplied.
    // Otherwise try to auto-detect one.
    if (argc >= 2) {
        keyboard_device = argv[1];
        std::cout << "Using keyboard device from argument: " << keyboard_device << std::endl;
    } else {
        keyboard_device = findKeyboardDevice();

        if (keyboard_device.empty()) {
            std::cerr << "No keyboard device found automatically." << std::endl;
            std::cerr << "Please find it manually with:" << std::endl;
            std::cerr << "  ls -l /dev/input/by-id/*kbd*" << std::endl;
            std::cerr << "Then run:" << std::endl;
            std::cerr << "  ros2 run lotusim_x500_cpp_control lotusim_x500_keyboard_control /dev/input/eventX" << std::endl;
            return 1;
        }
    }

    int keyboard_fd = openKeyboardDevice(keyboard_device);
    if (keyboard_fd < 0) {
        return 1;
    }

    rclcpp::init(argc, argv);

    auto node = std::make_shared<LotusimX500GlobalKeyboardController>();

    std::cout << "\n========== LOTUSim X500 Global Keyboard Control ==========\n";
    std::cout << "Keyboard device: " << keyboard_device << "\n";
    std::cout << "Use Unity Target Follower Mode, then switch camera to x5000.\n";
    std::cout << "\n";
    std::cout << "T   : enable / disable drone control mode\n";
    std::cout << "W/S : forward/backward when control mode is ON\n";
    std::cout << "A/D : left/right when control mode is ON\n";
    std::cout << "Q/E : increase/decrease flight altitude when control mode is ON\n";
    std::cout << "+/- : increase/decrease speed when control mode is ON\n";
    std::cout << "H   : print current position when control mode is ON\n";
    std::cout << "ESC : exit controller\n";
    std::cout << "\n";
    std::cout << "Recommended workflow:\n";
    std::cout << "1. In Unity, use Target Follower Mode and switch camera to x5000.\n";
    std::cout << "2. Press T to start drone control mode.\n";
    std::cout << "3. Use WASD/QE to fly the drone.\n";
    std::cout << "4. Press T again to release keyboard control.\n";
    std::cout << "==========================================================\n\n";

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    bool running = true;
    bool control_enabled = false;

    while (running && rclcpp::ok()) {
        input_event ev;

        // Read all pending keyboard events.
        while (read(keyboard_fd, &ev, sizeof(ev)) == sizeof(ev)) {
            if (ev.type == EV_KEY) {
                bool pressed = (ev.value != 0);

                // T toggles drone control mode.
                // When enabled, the keyboard is grabbed so Unity does not also move the camera.
                if (ev.code == KEY_T && pressed) {
                    control_enabled = !control_enabled;
                    grabKeyboard(keyboard_fd, control_enabled);
                    node->clearMovementKeys();
                    continue;
                }

                // ESC exits the controller and releases the keyboard.
                if (ev.code == KEY_ESC && pressed) {
                    if (control_enabled) {
                        grabKeyboard(keyboard_fd, false);
                        control_enabled = false;
                    }
                    running = false;
                    continue;
                }

                // Only update drone control keys when control mode is enabled.
                if (control_enabled) {
                    node->setKeyState(ev.code, pressed);

                    if (ev.code == KEY_H && pressed) {
                        node->printPosition();
                    }

                    if ((ev.code == KEY_EQUAL || ev.code == KEY_KPPLUS) && pressed) {
                        node->increaseSpeed();
                    }

                    if ((ev.code == KEY_MINUS || ev.code == KEY_KPMINUS) && pressed) {
                        node->decreaseSpeed();
                    }
                }
            }
        }

        executor.spin_some();
        std::this_thread::sleep_for(10ms);
    }

    // Make sure the keyboard is released before exit.
    if (control_enabled) {
        grabKeyboard(keyboard_fd, false);
    }

    close(keyboard_fd);
    executor.cancel();
    rclcpp::shutdown();

    return 0;
}
