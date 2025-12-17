#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <iostream>
#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

static bool send_all(int fd, const void* data, size_t len) {
    const char* p = (const char*)data;
    while (len > 0) {
        ssize_t n = send(fd, p, len, MSG_NOSIGNAL);
        if (n <= 0) return false;
        p += n;
        len -= (size_t)n;
    }
    return true;
}

// 简单读取并丢弃浏览器发来的 HTTP 请求（直到 \r\n\r\n）
static void drain_http_request(int fd) {
    char buf[1024];
    std::string acc;
    while (acc.find("\r\n\r\n") == std::string::npos) {
        ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) break;
        acc.append(buf, buf + n);
        if (acc.size() > 8192) break;
    }
}

class ArucoPublisher : public rclcpp::Node
{
public:
    ArucoPublisher() : Node("aruco_publisher"), count_(0) {
        publisher_ = this->create_publisher<std_msgs::msg::String>("aruco_ids", 10);
    }

    void publish_ids(const std::vector<int>& ids) {
        auto message = std_msgs::msg::String();
        for (int id : ids) {
            message.data += std::to_string(id) + " ";
        }
        RCLCPP_INFO(this->get_logger(), "Publishing ArUco IDs: '%s'", message.data.c_str());
        publisher_->publish(message);
        count_++;
    }

private:
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
    size_t count_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArucoPublisher>();

    cv::VideoCapture cap(0, cv::CAP_V4L2);
    if (!cap.isOpened()) {
        RCLCPP_ERROR(node->get_logger(), "Failed to open /dev/video0");
        rclcpp::shutdown();
        return -1;
    }
    cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 720);

    auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_7X7_1000);
    auto params = cv::aruco::DetectorParameters::create();

    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        RCLCPP_ERROR(node->get_logger(), "socket failed: %s", strerror(errno));
        rclcpp::shutdown();
        return -1;
    }

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;      // 监听所有网卡
    addr.sin_port = htons(8080);

    if (bind(server_fd, (sockaddr*)&addr, sizeof(addr)) != 0) {
        RCLCPP_ERROR(node->get_logger(), "bind failed: %s", strerror(errno));
        close(server_fd);
        rclcpp::shutdown();
        return -1;
    }
    if (listen(server_fd, 5) != 0) {
        RCLCPP_ERROR(node->get_logger(), "listen failed: %s", strerror(errno));
        close(server_fd);
        rclcpp::shutdown();
        return -1;
    }

    RCLCPP_INFO(node->get_logger(), "MJPEG server on 0.0.0.0:8080");
    RCLCPP_INFO(node->get_logger(), "LAN访问: http://<这台机器的IP>:8080");

    while (rclcpp::ok()) {
        sockaddr_in caddr{};
        socklen_t clen = sizeof(caddr);
        int client_fd = accept(server_fd, (sockaddr*)&caddr, &clen);
        if (client_fd < 0) {
            RCLCPP_ERROR(node->get_logger(), "accept failed: %s", strerror(errno));
            continue;
        }

        RCLCPP_INFO(node->get_logger(), "Client connected: %s", inet_ntoa(caddr.sin_addr));

        // 读掉浏览器请求
        drain_http_request(client_fd);

        std::string header =
            "HTTP/1.0 200 OK\r\n"
            "Connection: close\r\n"
            "Cache-Control: no-cache\r\n"
            "Pragma: no-cache\r\n"
            "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
        if (!send_all(client_fd, header.c_str(), header.size())) {
            close(client_fd);
            continue;
        }

        cv::Mat frame;
        while (rclcpp::ok()) {
            cap >> frame;
            if (frame.empty()) break;

            std::vector<int> ids;
            std::vector<std::vector<cv::Point2f>> corners, rejected;
            cv::aruco::detectMarkers(frame, dict, corners, ids, params, rejected);
            
            if (!ids.empty()) {
                node->publish_ids(ids);
                cv::aruco::drawDetectedMarkers(frame, corners, ids);
            }

            std::vector<uchar> jpg;
            cv::imencode(".jpg", frame, jpg, {cv::IMWRITE_JPEG_QUALITY, 80});

            std::string part =
                "--frame\r\n"
                "Content-Type: image/jpeg\r\n"
                "Content-Length: " + std::to_string(jpg.size()) + "\r\n\r\n";

            if (!send_all(client_fd, part.c_str(), part.size())) break;
            if (!send_all(client_fd, jpg.data(), jpg.size())) break;
            if (!send_all(client_fd, "\r\n", 2)) break;

            // Process ROS callbacks
            rclcpp::spin_some(node);

            usleep(33000);
        }

        RCLCPP_INFO(node->get_logger(), "Client disconnected");
        close(client_fd);
    }

    close(server_fd);
    rclcpp::shutdown();
    return 0;
}
