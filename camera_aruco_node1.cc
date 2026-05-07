#include <gz/msgs/image.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>
#include <opencv2/opencv.hpp>
#include <iostream>

gz::transport::Node node;
auto pub = node.Advertise<gz::msgs::Twist>("/cmd_vel");

double last_error   = 0.0;
int    lost_counter = 0;
int    sign_hold    = 0;
int    sign_action  = 0;  // 0=none 1=left 2=right 3=stop

//////////////////////////////////////////////////
// Detect a specific colour in upper 50% of frame
// Returns true if that colour is prominently visible
bool detectColour(const cv::Mat &hsv, int width, int height,
                  cv::Scalar low, cv::Scalar high)
{
    // Check upper half of image where signs appear
    cv::Rect roi(0, 0, width, height / 2);
    cv::Mat region = hsv(roi);
    cv::Mat mask;
    cv::inRange(region, low, high, mask);
    int pixels = cv::countNonZero(mask);
    return pixels > 300;   // threshold — adjust if needed
}

//////////////////////////////////////////////////
void cb(const gz::msgs::Image &_msg)
{
    int width  = _msg.width();
    int height = _msg.height();

    cv::Mat img(height, width, CV_8UC3,
                const_cast<char*>(_msg.data().c_str()));
    cv::Mat img_bgr;
    cv::cvtColor(img, img_bgr, cv::COLOR_RGB2BGR);

    gz::msgs::Twist cmd;

    // ═══════════════════════════════════════════
    // STEP 1 — Colour Sign Detection
    // GREEN  → Turn Left
    // YELLOW → Turn Right
    // BLUE   → Stop
    // ═══════════════════════════════════════════
    cv::Mat hsv;
    cv::cvtColor(img_bgr, hsv, cv::COLOR_BGR2HSV);

    // HSV ranges
    // GREEN:  hue 40–80
    bool green  = detectColour(hsv, width, height,
                               cv::Scalar(40, 100, 100),
                               cv::Scalar(80, 255, 255));
    // YELLOW: hue 20–35
    bool yellow = detectColour(hsv, width, height,
                               cv::Scalar(20, 100, 100),
                               cv::Scalar(35, 255, 255));
    // BLUE:   hue 100–130
    bool blue   = detectColour(hsv, width, height,
                               cv::Scalar(100, 100, 100),
                               cv::Scalar(130, 255, 255));

    if (green && sign_hold == 0)
    {
        sign_action = 1;
        sign_hold   = 40;
        std::cout << "GREEN sign detected → TURN LEFT" << std::endl;
    }
    else if (yellow && sign_hold == 0)
    {
        sign_action = 2;
        sign_hold   = 40;
        std::cout << "YELLOW sign detected → TURN RIGHT" << std::endl;
    }
    else if (blue && sign_hold == 0)
    {
        sign_action = 3;
        sign_hold   = 40;
        std::cout << "BLUE sign detected → STOP" << std::endl;
    }

    // ── Execute held action ──
    if (sign_hold > 0)
    {
        sign_hold--;

        if (sign_action == 1)        // Turn Left
        {
            cmd.mutable_linear() ->set_x(0.0);
            cmd.mutable_angular()->set_z(0.6);
        }
        else if (sign_action == 2)   // Turn Right
        {
            cmd.mutable_linear() ->set_x(0.0);
            cmd.mutable_angular()->set_z(-0.6);
        }
        else if (sign_action == 3)   // Stop
        {
            cmd.mutable_linear() ->set_x(0.0);
            cmd.mutable_angular()->set_z(0.0);
        }

        pub.Publish(cmd);
        return;   // Skip line following while acting on sign
    }

    // ═══════════════════════════════════════════
    // STEP 2 — Red Line Following
    // ═══════════════════════════════════════════

    // Red mask (hue wraps 0/180)
    cv::Mat mask1, mask2, mask;
    cv::inRange(hsv, cv::Scalar(0,   100, 50), cv::Scalar(10,  255, 255), mask1);
    cv::inRange(hsv, cv::Scalar(165, 100, 50), cv::Scalar(180, 255, 255), mask2);
    mask = mask1 | mask2;

    cv::erode (mask, mask, cv::Mat(), cv::Point(-1,-1), 2);
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1,-1), 2);

    // Focus on lower 40% — ground / line region
    cv::Rect roi(0, (int)(height * 0.6), width, (int)(height * 0.4));
    cv::Mat  mask_roi = mask(roi);
    cv::Moments m = cv::moments(mask_roi, true);

    if (m.m00 > 500)
    {
        int cx     = (int)(m.m10 / m.m00);
        int center = width / 2;

        double error   = (double)(cx - center);
        last_error     = error;
        lost_counter   = 0;

        double angular = -0.003 * error;
        angular = std::max(-0.5, std::min(0.5, angular));

        cmd.mutable_linear() ->set_x(0.25);
        cmd.mutable_angular()->set_z(angular);
    }
    else
    {
        lost_counter++;
        if (lost_counter < 15)
        {
            double angular = -0.003 * last_error;
            angular = std::max(-0.4, std::min(0.4, angular));
            cmd.mutable_linear() ->set_x(0.15);
            cmd.mutable_angular()->set_z(angular);
        }
        else
        {
            cmd.mutable_linear() ->set_x(0.0);
            cmd.mutable_angular()->set_z(last_error > 0 ? -0.4 : 0.4);
        }
    }

    pub.Publish(cmd);
}

//////////////////////////////////////////////////
int main()
{
    std::cout << "Camera sign detection node started." << std::endl;
    std::cout << "GREEN=Left  YELLOW=Right  BLUE=Stop" << std::endl;

    if (!node.Subscribe("/camera/image", cb))
    {
        std::cerr << "Error subscribing to /camera/image" << std::endl;
        return -1;
    }

    gz::transport::waitForShutdown();
    return 0;
}
