//
// Created by qiayuan on 2022/7/24.
//

#include "ocs2_go2_commands/Go2VelCommandNode.h"

#include <ocs2_core/Types.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <angles/angles.h>

using namespace ocs2;
using namespace quadruped;
using vector3_t = Eigen::Matrix<scalar_t, 3, 1>;
using namespace std::chrono_literals;

class CmdVelScorer : public rclcpp::Node
{
    public:
        CmdVelScorer() : Node("cmd_vel_scorer")
        {
            // RCLCPP_INFO(this->get_logger(), "CmdVelScorer Node has been started.");
            cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
                "/cmd_vel", 10, std::bind(&CmdVelScorer::cmdVelCallback, this, std::placeholders::_1));

            mpc_observation_sub_ = this->create_subscription<ocs2_msgs::msg::MpcObservation>(
                "/go2_mpc_observation", 10, std::bind(&CmdVelScorer::mpcObservationCallback, this, std::placeholders::_1));

            // Call reportCmdVelTrackingError function every second
            timer_ = this->create_wall_timer(0.5s, std::bind(&CmdVelScorer::reportCmdVelTrackingError, this));
        }

        void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(latest_cmd_vel_mutex_);
            latest_cmd_vel_ = *msg;
            // RCLCPP_INFO(this->get_logger(), "Received cmd_vel: [%f, %f, %f]",
            //             latest_cmd_vel_.linear.x, latest_cmd_vel_.linear.y, latest_cmd_vel_.linear.z);
        }

        void mpcObservationCallback(const ocs2_msgs::msg::MpcObservation::SharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(latest_observation_mutex_);
            latest_observation_ = ros_msg_conversions::readObservationMsg(*msg);

            scalar_t time = latest_observation_.time;

            // remove old observations
            scalar_t time_window = 3.0; // seconds, around three gait cycles
            for (auto it = observations_.begin(); it != observations_.end();)
            {
                if (it->time < time - time_window)
                {
                    observations_.erase(it, observations_.end());
                    
                    // always pushing to back, so can erase once we find first old observation
                    break;
                }
                else
                {
                    ++it;
                }
            }

            // add new observation
            observations_.push_back(latest_observation_);

            // RCLCPP_INFO(this->get_logger(), "Received mpc_observation at time: %f", time);
            // RCLCPP_INFO(this->get_logger(), "State: [%f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f]",
            //             latest_observation_.state(0), latest_observation_.state(1), latest_observation_.state(2),
            //             latest_observation_.state(3), latest_observation_.state(4), latest_observation_.state(5),
            //             latest_observation_.state(6), latest_observation_.state(7), latest_observation_.state(8),
            //             latest_observation_.state(9), latest_observation_.state(10), latest_observation_.state(11));
        }

        void reportCmdVelTrackingError()
        {
            std::lock_guard<std::mutex> lock(latest_cmd_vel_mutex_);
            std::lock_guard<std::mutex> lock_obs(latest_observation_mutex_);

            // calculate running average of observations
            if (observations_.empty())
                return;

            vector3_t avg_lin_vel = vector3_t::Zero();
            vector3_t avg_ang_vel = vector3_t::Zero();

            for (const auto& obs : observations_)
            {
                avg_ang_vel += obs.state.segment(6, 3); // assuming angular velocity is in the state vector
                avg_lin_vel += obs.state.segment(9, 3); // assuming linear velocity is in the state vector
            }
            avg_lin_vel /= observations_.size();
            avg_ang_vel /= observations_.size();

            RCLCPP_INFO(this->get_logger(), "Average Linear Velocity: [%f, %f, %f]", avg_lin_vel(0), avg_lin_vel(1), avg_lin_vel(2));
            RCLCPP_INFO(this->get_logger(), "Average Angular Velocity: [%f, %f, %f]", avg_ang_vel(0), avg_ang_vel(1), avg_ang_vel(2));

            vector3_t cmd_vel_lin = { latest_cmd_vel_.linear.x,
                                      latest_cmd_vel_.linear.y,
                                      latest_cmd_vel_.linear.z };
            vector3_t cmd_vel_ang = { latest_cmd_vel_.angular.x,
                                      latest_cmd_vel_.angular.y,
                                      latest_cmd_vel_.angular.z };

            RCLCPP_INFO(this->get_logger(), "Commanded Linear Velocity: [%f, %f, %f]", cmd_vel_lin(0), cmd_vel_lin(1), cmd_vel_lin(2));
            RCLCPP_INFO(this->get_logger(), "Commanded Angular Velocity: [%f, %f, %f]", cmd_vel_ang(0), cmd_vel_ang(1), cmd_vel_ang(2));
            vector3_t lin_error = cmd_vel_lin - avg_lin_vel;
            vector3_t ang_error = cmd_vel_ang - avg_ang_vel;

            vector3_t lin_error_percentage = vector3_t::Zero();
            vector3_t ang_error_percentage = vector3_t::Zero();
            if (cmd_vel_lin.norm() > 0.0)
            {
                lin_error_percentage = lin_error.cwiseAbs() / cmd_vel_lin.norm();
            }

            if (cmd_vel_ang.norm() > 0.0)
            {
                ang_error_percentage = ang_error.cwiseAbs() / cmd_vel_ang.norm();
            }

            // only print three decimal places
            // lin_error = (lin_error * 1000.0).array().round() / 1000.0;
            // ang_error = (ang_error * 1000.0).array().round() / 1000.0;

            lin_error_percentage = (lin_error_percentage * 1000.0).array().round() / 1000.0;
            ang_error_percentage = (ang_error_percentage * 1000.0).array().round() / 1000.0;

            RCLCPP_INFO(this->get_logger(), "Linear Velocity Error: [%f, %f, %f] (percentage: [%f%, %f%, %f%])",
                        lin_error(0), lin_error(1), lin_error(2),
                        lin_error_percentage(0) * 100.0, lin_error_percentage(1) * 100.0, lin_error_percentage(2) * 100.0);
            RCLCPP_INFO(this->get_logger(), "Angular Velocity Error: [%f, %f, %f] (percentage: [%f%, %f%, %f%])",
                        ang_error(0), ang_error(1), ang_error(2),
                        ang_error_percentage(0) * 100.0, ang_error_percentage(1) * 100.0, ang_error_percentage(2) * 100.0);

        }

    private:
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
        geometry_msgs::msg::Twist latest_cmd_vel_;

        rclcpp::TimerBase::SharedPtr timer_{nullptr};

        rclcpp::Subscription<ocs2_msgs::msg::MpcObservation>::SharedPtr mpc_observation_sub_;
        SystemObservation latest_observation_;

        std::vector<SystemObservation> observations_;

        std::mutex latest_cmd_vel_mutex_;
        std::mutex latest_observation_mutex_;

};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::Node::SharedPtr node = std::make_shared<CmdVelScorer>();

    // RCLCPP_INFO(node->get_logger(), "CmdVelScorer Node instantiated.");

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
};