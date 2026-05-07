#include <gz/msgs/image.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>       // OLD API — works with OpenCV 4.5.4

gz::transport::Node node;
auto pub = node.Advertise<gz::msgs::Twist>("/cmd_vel");

double last_error    = 0.0;
int    lost_counter  = 0;
int    aruco_hold    = 0;
int    aruco_id_held = -1;

// 180° rotation time calculation:
// angular speed = 0.6 rad/s
// 180° = π radians
// time = π / 0.6 = ~5.2 seconds
// callback runs at ~30fps → 5.2 * 30 = ~156 frames
const int ROTATE_180_FRAMES = 156;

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
    // STEP 1 — ArUco Detection  (OLD API for OpenCV 4.5.4)
    // ═══════════════════════════════════════════
    std::vector<int>                      ids;
    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<std::vector<cv::Point2f>> rejected;

    cv::Ptr<cv::aruco::Dictionary> dictionary =
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);

    cv::Ptr<cv::aruco::DetectorParameters> params =
        cv::aruco::DetectorParameters::create();

    // Relax parameters so tags detected from further away
    params->adaptiveThreshWinSizeMin    = 3;
    params->adaptiveThreshWinSizeMax    = 53;
    params->adaptiveThreshWinSizeStep   = 4;
    params->minMarkerPerimeterRate      = 0.02;
    params->maxMarkerPerimeterRate      = 4.0;
    params->polygonalApproxAccuracyRate = 0.05;

    cv::aruco::detectMarkers(img_bgr, dictionary, corners, ids,
                             params, rejected);

    // When a new tag is detected, set hold frames based on ID
    if (!ids.empty() && aruco_hold == 0)
    {
        aruco_id_held = ids[0];

        // ID 3 needs more frames to complete 180° turn
        aruco_hold = (aruco_id_held == 3) ? ROTATE_180_FRAMES : 30;

        std::cout << ">>> ArUco ID detected: " << aruco_id_held << std::endl;
    }

    // ── Execute held action ──
    if (aruco_hold > 0)
    {
        aruco_hold--;

        if (aruco_id_held == 1)
        {
            // Turn LEFT
            std::cout << "Action: TURN LEFT" << std::endl;
            cmd.mutable_linear() ->set_x(0.0);
            cmd.mutable_angular()->set_z(-0.6);
        }
        else if (aruco_id_held == 2)
        {
            // Turn RIGHT
            std::cout << "Action: TURN RIGHT" << std::endl;
            cmd.mutable_linear() ->set_x(0.0);
            cmd.mutable_angular()->set_z(0.6);
        }
        else if (aruco_id_held == 3) // RIGHT
        {
            // 180° ROTATION — spin in place until frames run out
            std::cout << "Action: 180° ROTATE (frames left: "
                      << aruco_hold << ")" << std::endl;
            cmd.mutable_linear() ->set_x(0.0);
            cmd.mutable_angular()->set_z(0.6);  // spin left
        }
        else
        {
            cmd.mutable_linear() ->set_x(0.2);
            cmd.mutable_angular()->set_z(0.0);
        }

        pub.Publish(cmd);
        return;
    }

    // ═══════════════════════════════════════════
    // STEP 2 — Red Line Following
    // ═══════════════════════════════════════════
    cv::Mat hsv;
    cv::cvtColor(img_bgr, hsv, cv::COLOR_BGR2HSV);

    cv::Mat mask1, mask2, mask;
    cv::inRange(hsv, cv::Scalar(0,   100, 50), cv::Scalar(10,  255, 255), mask1);
    cv::inRange(hsv, cv::Scalar(165, 100, 50), cv::Scalar(180, 255, 255), mask2);
    mask = mask1 | mask2;

    cv::erode (mask, mask, cv::Mat(), cv::Point(-1,-1), 2);
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1,-1), 2);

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
    std::cout << "Camera ArUco node started (OpenCV "
              << CV_VERSION << ")" << std::endl;
    std::cout << "ID 1 = Turn Left | ID 2 = Turn Right | ID 3 = 180° Rotate"
              << std::endl;

    if (!node.Subscribe("/camera/image", cb))
    {
        std::cerr << "Error subscribing to /camera/image" << std::endl;
        return -1;
    }

    gz::transport::waitForShutdown();
    return 0;
}
