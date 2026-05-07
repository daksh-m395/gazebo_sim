#include <gz/msgs/image.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>

#include <opencv2/opencv.hpp>

gz::transport::Node node;
auto pub = node.Advertise<gz::msgs::Twist>("/cmd_vel");

double last_error = 0.0;
int lost_counter = 0;

//////////////////////////////////////////////////
void cb(const gz::msgs::Image &_msg)
{
    int width  = _msg.width();
    int height = _msg.height();

    // Convert raw image data to OpenCV Mat (RGB)
    cv::Mat img(height, width, CV_8UC3, (void*)_msg.data().c_str());
    cv::Mat img_bgr;
    cv::cvtColor(img, img_bgr, cv::COLOR_RGB2BGR);

    // Convert to HSV for colour-based masking
    cv::Mat hsv;
    cv::cvtColor(img_bgr, hsv, cv::COLOR_BGR2HSV);

    // --- Red mask (red wraps around hue 0/180 in HSV) ---
    cv::Mat mask1, mask2, mask;
    cv::inRange(hsv, cv::Scalar(0,   120, 70), cv::Scalar(10,  255, 255), mask1);
    cv::inRange(hsv, cv::Scalar(170, 120, 70), cv::Scalar(180, 255, 255), mask2);
    mask = mask1 | mask2;

    // Noise removal
    cv::erode (mask, mask, cv::Mat(), cv::Point(-1,-1), 2);
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1,-1), 2);

    // Focus on the lower 40% of the frame (ground region)
    cv::Rect roi(0, (int)(height * 0.6), width, (int)(height * 0.4));
    cv::Mat mask_roi = mask(roi);

    cv::Moments m = cv::moments(mask_roi, true);

    gz::msgs::Twist cmd;
    double error = 0.0;

    if (m.m00 > 0)
    {
        // ----- Line detected -----
        int cx     = (int)(m.m10 / m.m00);   // centroid x in ROI
        int center = width / 2;

        error       = (double)(cx - center);
        last_error  = error;
        lost_counter = 0;

        double Kp      = 0.002;
        double angular = -Kp * error;

        // Clamp angular velocity
        if (angular >  0.5) angular =  0.5;
        if (angular < -0.5) angular = -0.5;

        cmd.mutable_linear() ->set_x(0.3);
        cmd.mutable_angular()->set_z(angular);
    }
    else
    {
        // ----- Line lost -----
        lost_counter++;

        if (lost_counter < 10)
        {
            // Short loss → keep last correction and crawl forward
            double Kp      = 0.002;
            double angular = -Kp * last_error;

            cmd.mutable_linear() ->set_x(0.2);
            cmd.mutable_angular()->set_z(angular);
        }
        else
        {
            // Long loss → rotate in place to search for the line
            cmd.mutable_linear()->set_x(0.0);

            if (last_error > 0)
                cmd.mutable_angular()->set_z(-0.5);  // turn right
            else
                cmd.mutable_angular()->set_z( 0.5);  // turn left
        }
    }

    pub.Publish(cmd);
}

//////////////////////////////////////////////////
int main(int argc, char **argv)
{
    if (!node.Subscribe("/camera/image", cb))
    {
        std::cerr << "Error subscribing to camera topic" << std::endl;
        return -1;
    }

    gz::transport::waitForShutdown();
    return 0;
}
