#include <rclcpp/rclcpp.hpp>
#include <turtlesim/msg/pose.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <vector>
#include <algorithm>
#include <limits>

// 구조체 정의
struct Point
{
    double x = 0.0;
    double y = 0.0;
};

class PurePursuitController : public rclcpp::Node
{
public:
    PurePursuitController() : Node("pure_pursuit_controller")
    {
        // 파라미터 선언
        this->declare_parameter("lookahead_distance", 1.0);   // Lookahead distance
        this->declare_parameter("min_lookahead_distance", 0.5); // Minimum lookahead
        this->declare_parameter("max_lookahead_distance", 2.0); // Maximum lookahead
        this->declare_parameter("lookahead_gain", 0.5);       // Lookahead gain (velocity dependent)
        this->declare_parameter("max_linear_vel", 2.0);       // Maximum linear velocity
        this->declare_parameter("min_linear_vel", 0.5);       // Minimum linear velocity
        this->declare_parameter("max_angular_vel", 2.0);      // Maximum angular velocity
        this->declare_parameter("goal_tolerance", 0.1);       // Goal reached tolerance
        this->declare_parameter("wheelbase", 0.1);            // Vehicle wheelbase
        this->declare_parameter("use_adaptive_lookahead", true); // Adaptive lookahead
        
        // 파라미터 가져오기
        lookahead_distance_ = this->get_parameter("lookahead_distance").as_double();
        min_lookahead_distance_ = this->get_parameter("min_lookahead_distance").as_double();
        max_lookahead_distance_ = this->get_parameter("max_lookahead_distance").as_double();
        lookahead_gain_ = this->get_parameter("lookahead_gain").as_double();
        max_linear_vel_ = this->get_parameter("max_linear_vel").as_double();
        min_linear_vel_ = this->get_parameter("min_linear_vel").as_double();
        max_angular_vel_ = this->get_parameter("max_angular_vel").as_double();
        goal_tolerance_ = this->get_parameter("goal_tolerance").as_double();
        wheelbase_ = this->get_parameter("wheelbase").as_double();
        use_adaptive_lookahead_ = this->get_parameter("use_adaptive_lookahead").as_bool();
        
        // Subscriber 생성
        pose_subscription_ = this->create_subscription<turtlesim::msg::Pose>(
            "/turtle1/pose",
            10,
            std::bind(&PurePursuitController::pose_callback, this, std::placeholders::_1));
        
        path_subscription_ = this->create_subscription<nav_msgs::msg::Path>(
            "/desired_path",
            10,
            std::bind(&PurePursuitController::path_callback, this, std::placeholders::_1));
        
        // Publisher 생성
        cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "/turtle1/cmd_vel", 10);
        
        // 타이머 생성 (제어 루프, 10Hz)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&PurePursuitController::control_loop, this));
        
        RCLCPP_INFO(this->get_logger(), "Pure Pursuit Controller started");
        RCLCPP_INFO(this->get_logger(), "  lookahead_distance: %.2f m", lookahead_distance_);
        RCLCPP_INFO(this->get_logger(), "  max_linear_vel: %.2f m/s", max_linear_vel_);
        RCLCPP_INFO(this->get_logger(), "  goal_tolerance: %.2f m", goal_tolerance_);
        RCLCPP_INFO(this->get_logger(), "  adaptive_lookahead: %s", 
                   use_adaptive_lookahead_ ? "enabled" : "disabled");
    }

private:
    void pose_callback(const turtlesim::msg::Pose::SharedPtr msg)
    {
        current_pose_ = *msg;
        pose_received_ = true;
    }
    
    void path_callback(const nav_msgs::msg::Path::SharedPtr msg)
    {
        if (msg->poses.empty())
        {
            RCLCPP_WARN(this->get_logger(), "Received empty path");
            return;
        }
        
        desired_path_ = *msg;
        path_received_ = true;
        goal_reached_ = false;
        
        RCLCPP_INFO(this->get_logger(), 
                   "Received path with %zu poses", 
                   desired_path_.poses.size());
    }
    
    void control_loop()
    {
        if (!pose_received_ || !path_received_)
        {
            // 데이터가 없으면 대기
            return;
        }
        
        if (goal_reached_)
        {
            // 목표에 도달하면 정지
            publish_cmd_vel(0.0, 0.0);
            return;
        }
        
        // Pure Pursuit 제어 알고리즘 실행
        pure_pursuit_control();
    }
    
    void pure_pursuit_control()
    {
        // 1. 목표 지점까지의 거리 확인
        double dist_to_goal = distance_to_point(
            desired_path_.poses.back().pose.position.x,
            desired_path_.poses.back().pose.position.y);
        
        /*if (dist_to_goal < goal_tolerance_)
        {
            RCLCPP_INFO(this->get_logger(), "Goal reached!");
            goal_reached_ = true;
            publish_cmd_vel(0.0, 0.0);
            return;
        }*/
        
        // 2. 속도 계산
        double velocity = calculate_velocity(dist_to_goal);
        
        // 3. Adaptive lookahead distance 계산
        double current_lookahead = lookahead_distance_;
        if (use_adaptive_lookahead_)
        {
            current_lookahead = calculate_adaptive_lookahead(velocity);
        }
        
        // 4. Lookahead 포인트 찾기
        auto [lookahead_point, found] = find_lookahead_point(current_lookahead);
        
        if (!found)
        {
            RCLCPP_WARN(this->get_logger(), "No valid lookahead point found");
            publish_cmd_vel(0.0, 0.0);
            return;
        }
        
        // 5. Pure Pursuit 조향 각도 계산
        double steering_angle = calculate_pure_pursuit_steering(
            lookahead_point.x, lookahead_point.y, current_lookahead);
        
        // 6. 각속도 계산
        double angular_velocity = calculate_angular_velocity(steering_angle, velocity);
        
        // 7. 제어 명령 발행
        publish_cmd_vel(velocity, angular_velocity);
        
        // 로그 출력 (5초마다)
        static int log_counter = 0;
        if (++log_counter % 50 == 0)
        {
            double alpha = std::atan2(
                lookahead_point.y - current_pose_.y,
                lookahead_point.x - current_pose_.x) - current_pose_.theta;
            
            RCLCPP_INFO(this->get_logger(), 
                       "Lookahead: %.2fm, Alpha: %.1f°, Vel: %.2f, Ang_vel: %.2f",
                       current_lookahead, normalize_angle(alpha) * 180.0 / M_PI,
                       velocity, angular_velocity);
        }
    }
    
    std::pair<Point, bool> find_lookahead_point(double lookahead_distance)
    {
        Point lookahead_point;
        bool found = false;
        
        // 현재 위치에서 가장 가까운 경로 점 찾기
        int closest_idx = find_closest_point();
        if (closest_idx < 0)
        {
            return {lookahead_point, false};
        }
        
        // Lookahead distance 안에 있는 경로 점 찾기
        // 방법 1: 경로를 따라 누적 거리로 찾기
        double accumulated_dist = 0.0;
        
        for (size_t i = closest_idx; i < desired_path_.poses.size() - 1; ++i)
        {
            double x1 = desired_path_.poses[i].pose.position.x;
            double y1 = desired_path_.poses[i].pose.position.y;
            double x2 = desired_path_.poses[i + 1].pose.position.x;
            double y2 = desired_path_.poses[i + 1].pose.position.y;
            
            // 현재 세그먼트 길이
            double segment_length = std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
            
            // 현재 위치에서 세그먼트 시작점까지의 거리
            double dist_to_segment_start = distance_to_point(x1, y1);
            
            // Lookahead circle과의 교점 찾기
            auto [intersection, has_intersection] = find_circle_line_intersection(
                x1, y1, x2, y2, lookahead_distance);
            
            if (has_intersection)
            {
                lookahead_point = intersection;
                found = true;
                break;
            }
            
            accumulated_dist += segment_length;
            
            // Lookahead distance를 초과하면 마지막 점 사용
            if (accumulated_dist >= lookahead_distance * 2.0)
            {
                lookahead_point.x = x2;
                lookahead_point.y = y2;
                found = true;
                break;
            }
        }
        
        // 교점을 못 찾으면 경로의 마지막 점 사용
        if (!found && !desired_path_.poses.empty())
        {
            lookahead_point.x = desired_path_.poses.back().pose.position.x;
            lookahead_point.y = desired_path_.poses.back().pose.position.y;
            found = true;
        }
        
        return {lookahead_point, found};
    }
    
    std::pair<Point, bool> find_circle_line_intersection(
        double x1, double y1, double x2, double y2, double radius)
    {
        // 현재 위치를 원점으로 하는 좌표계로 변환
        double dx = x2 - x1;
        double dy = y2 - y1;
        double fx = x1 - current_pose_.x;
        double fy = y1 - current_pose_.y;
        
        // 2차 방정식의 계수
        double a = dx * dx + dy * dy;
        double b = 2.0 * (fx * dx + fy * dy);
        double c = fx * fx + fy * fy - radius * radius;
        
        double discriminant = b * b - 4.0 * a * c;
        
        Point intersection;
        
        if (discriminant < 0)
        {
            // 교점 없음
            return {intersection, false};
        }
        
        // 두 개의 t 값 계산
        double t1 = (-b - std::sqrt(discriminant)) / (2.0 * a);
        double t2 = (-b + std::sqrt(discriminant)) / (2.0 * a);
        
        // 선분 범위 내의 t 선택 (0 <= t <= 1)
        double t = -1.0;
        
        if (t2 >= 0.0 && t2 <= 1.0)
        {
            t = t2;  // 더 먼 교점 선택
        }
        else if (t1 >= 0.0 && t1 <= 1.0)
        {
            t = t1;
        }
        
        if (t >= 0.0 && t <= 1.0)
        {
            intersection.x = x1 + t * dx;
            intersection.y = y1 + t * dy;
            return {intersection, true};
        }
        
        return {intersection, false};
    }
    
    double calculate_pure_pursuit_steering(double goal_x, double goal_y, double lookahead_dist)
    {
        // 차량 좌표계에서 목표 점까지의 각도 (alpha)
        double alpha = std::atan2(goal_y - current_pose_.y, goal_x - current_pose_.x) - current_pose_.theta;
        alpha = normalize_angle(alpha);
        
        // Pure Pursuit 조향 각도
        // δ = atan(2 * L * sin(α) / l_d)
        // L: wheelbase
        // α: 차량에서 lookahead point까지의 각도
        // l_d: lookahead distance
        
        double steering_angle = std::atan2(2.0 * wheelbase_ * std::sin(alpha), lookahead_dist);
        
        return steering_angle;
    }
    
    double calculate_adaptive_lookahead(double velocity)
    {
        // 속도에 비례하는 lookahead distance
        // l_d = k_dd * v + l_d_min
        double adaptive_lookahead = lookahead_gain_ * velocity + min_lookahead_distance_;
        
        // 최소/최대 제한
        adaptive_lookahead = std::clamp(adaptive_lookahead, 
                                        min_lookahead_distance_,
                                        max_lookahead_distance_);
        
        return adaptive_lookahead;
    }
    
    double calculate_velocity(double dist_to_goal)
    {
        // 목표 지점에 가까워질수록 감속
        double velocity = max_linear_vel_;
        
        // 목표 지점 근처에서 감속
        /*if (dist_to_goal < 1.0)
        {
            velocity = std::max(
                min_linear_vel_,
                max_linear_vel_ * dist_to_goal);
        }*/
        
        return velocity;
    }
    
    double calculate_angular_velocity(double steering_angle, double velocity)
    {
        // Ackermann 조향을 차동 구동으로 근사
        // ω = v * tan(δ) / L
        
        double angular_velocity = velocity * std::tan(steering_angle) / wheelbase_;
        
        // 각속도 제한
        angular_velocity = std::clamp(angular_velocity, 
                                     -max_angular_vel_, 
                                     max_angular_vel_);
        
        return angular_velocity;
    }
    
    int find_closest_point()
    {
        double min_distance = std::numeric_limits<double>::max();
        int closest_idx = -1;
        
        for (size_t i = 0; i < desired_path_.poses.size(); ++i)
        {
            double dist = distance_to_point(
                desired_path_.poses[i].pose.position.x,
                desired_path_.poses[i].pose.position.y);
            
            if (dist < min_distance)
            {
                min_distance = dist;
                closest_idx = i;
            }
        }
        
        return closest_idx;
    }
    
    void publish_cmd_vel(double linear, double angular)
    {
        geometry_msgs::msg::Twist cmd_vel;
        cmd_vel.linear.x = linear;
        cmd_vel.angular.z = angular;
        
        cmd_vel_publisher_->publish(cmd_vel);
    }
    
    double distance_to_point(double x, double y)
    {
        double dx = current_pose_.x - x;
        double dy = current_pose_.y - y;
        return std::sqrt(dx * dx + dy * dy);
    }
    
    double normalize_angle(double angle)
    {
        // 각도를 -π ~ π 범위로 정규화
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }


    
    // 멤버 변수
    rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_subscription_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscription_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    turtlesim::msg::Pose current_pose_;
    nav_msgs::msg::Path desired_path_;
    
    bool pose_received_ = false;
    bool path_received_ = false;
    bool goal_reached_ = false;
    
    // 제어 파라미터
    double lookahead_distance_;
    double min_lookahead_distance_;
    double max_lookahead_distance_;
    double lookahead_gain_;
    double max_linear_vel_;
    double min_linear_vel_;
    double max_angular_vel_;
    double goal_tolerance_;
    double wheelbase_;
    bool use_adaptive_lookahead_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<PurePursuitController>();
    
    try
    {
        rclcpp::spin(node);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Exception: %s", e.what());
    }
    
    rclcpp::shutdown();
    
    return 0;
}
