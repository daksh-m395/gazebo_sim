#include <gz/msgs/twist.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/transport/Node.hh>
#include <iostream>
#include <chrono>
#include <cmath>
#include <limits>

// ── Publisher ──────────────────────────────────────────────────────
std::string topic_pub = "/cmd_vel";
gz::transport::Node node;
auto pub = node.Advertise<gz::msgs::Twist>(topic_pub);

// ── State machine ──────────────────────────────────────────────────
enum State { FORWARD, BACKUP, TURN };
State state = FORWARD;
auto  state_start = std::chrono::steady_clock::now();

// ── Timings ────────────────────────────────────────────────────────
const int BACKUP_MS = 1000;   // back up for 1 second
const int TURN_MS   = 2000;   // turn for 2 seconds

// ── Thresholds ─────────────────────────────────────────────────────
const float FRONT_DANGER = 1.2f;  // metres — obstacle too close ahead
const float SIDE_CHECK   = 3.0f;  // metres — compare left vs right space

// Direction chosen when backing up
float chosen_turn_dir = 0.5f;   // +z = left,  -z = right

// ── Helpers ────────────────────────────────────────────────────────
// Return average range in a sector [start_idx, end_idx)
float sector_avg(const gz::msgs::LaserScan &msg, int start, int end)
{
    float sum   = 0.0f;
    int   count = 0;
    for (int i = start; i < end && i < msg.ranges_size(); ++i)
    {
        float r = msg.ranges(i);
        if (std::isfinite(r) && r > 0.01f)
        {
            sum += (r > SIDE_CHECK ? SIDE_CHECK : r);
            ++count;
        }
    }
    return (count > 0) ? sum / count : SIDE_CHECK;
}

// ── LiDAR callback ─────────────────────────────────────────────────
void cb(const gz::msgs::LaserScan &_msg)
{
    gz::msgs::Twist cmd;
    auto now = std::chrono::steady_clock::now();

    int total = _msg.ranges_size();
    if (total == 0) return;

    // ── Divide scan into sectors ──────────────────────────────────
    // Scan is 360° with 720 samples → 2 samples per degree
    // Index 0 = -180°, index 360 = 0° (front), index 720 = +180°
    //
    // Front  sector: ±45°  → index 270..449  (180 samples)
    // Left   sector: 45°..135°  → index 450..629
    // Right  sector: -135°..-45° → index 90..269

    int front_start = (int)(total * 0.375f);  // index ~270
    int front_end   = (int)(total * 0.625f);  // index ~450
    int left_start  = front_end;
    int left_end    = (int)(total * 0.875f);  // index ~630
    int right_start = (int)(total * 0.125f);  // index ~90
    int right_end   = front_start;

    // Count blocked beams in front sector
    int blocked = 0;
    for (int i = front_start; i < front_end; ++i)
    {
        float r = _msg.ranges(i);
        if (std::isfinite(r) && r > 0.01f && r < FRONT_DANGER)
            ++blocked;
    }

    bool obstacle_ahead = (blocked > (front_end - front_start) * 0.1f);

    // ── State machine ─────────────────────────────────────────────
    switch (state)
    {
        // ─────────── FORWARD ───────────
        case FORWARD:
            if (obstacle_ahead)
            {
                // Choose turn direction toward side with MORE space
                float left_space  = sector_avg(_msg, left_start,  left_end);
                float right_space = sector_avg(_msg, right_start, right_end);

                chosen_turn_dir = (left_space >= right_space) ? 0.6f : -0.6f;

                std::cout << "Obstacle ahead! Left space: " << left_space
                          << "  Right space: " << right_space
                          << "  Turning: " << (chosen_turn_dir > 0 ? "LEFT" : "RIGHT")
                          << std::endl;

                state       = BACKUP;
                state_start = now;

                // Stop immediately
                cmd.mutable_linear() ->set_x(0.0);
                cmd.mutable_angular()->set_z(0.0);
            }
            else
            {
                cmd.mutable_linear() ->set_x(0.4);
                cmd.mutable_angular()->set_z(0.0);
            }
            break;

        // ─────────── BACKUP ───────────
        case BACKUP:
        {
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>
                           (now - state_start).count();
            if (elapsed < BACKUP_MS)
            {
                cmd.mutable_linear() ->set_x(-0.25);
                cmd.mutable_angular()->set_z(0.0);
            }
            else
            {
                std::cout << "Turning " << (chosen_turn_dir > 0 ? "LEFT" : "RIGHT")
                          << "..." << std::endl;
                state       = TURN;
                state_start = now;
            }
            break;
        }

        // ─────────── TURN ───────────
        case TURN:
        {
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>
                           (now - state_start).count();
            if (elapsed < TURN_MS)
            {
                cmd.mutable_linear() ->set_x(0.0);
                cmd.mutable_angular()->set_z(chosen_turn_dir);
            }
            else
            {
                // Only go back to FORWARD if path is clear
                int still_blocked = 0;
                for (int i = front_start; i < front_end; ++i)
                {
                    float r = _msg.ranges(i);
                    if (std::isfinite(r) && r > 0.01f && r < FRONT_DANGER)
                        ++still_blocked;
                }

                if (still_blocked > (front_end - front_start) * 0.1f)
                {
                    // Still blocked → keep turning
                    std::cout << "Still blocked, keep turning..." << std::endl;
                    state_start = now;  // reset timer, keep turning
                }
                else
                {
                    std::cout << "Path clear! Resuming forward." << std::endl;
                    state = FORWARD;
                }
            }
            break;
        }
    }

    pub.Publish(cmd);
}

// ── Main ───────────────────────────────────────────────────────────
int main(int argc, char **argv)
{
    std::cout << "LiDAR obstacle avoidance node started." << std::endl;

    if (!node.Subscribe("/lidar", cb))
    {
        std::cerr << "Error subscribing to /lidar" << std::endl;
        return -1;
    }

    gz::transport::waitForShutdown();
    return 0;
}
