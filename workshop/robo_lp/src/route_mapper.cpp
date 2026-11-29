// Aula 3 — route_mapper
// Faz o robô percorrer uma lista de pontos (waypoints) usando a odometria, para o
// Cartographer mapear a sala sozinho.
// Compile com: cd ~/workshop_ws && colcon build --packages-select robo_lp

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

class RouteMapper : public rclcpp::Node {
public:
  RouteMapper() : Node("route_mapper") {
    // TODO 1: parâmetros
    std::vector<double> waypoints = declare_parameter(
      "waypoints", std::vector<double>{6.0, 0.0, 6.0, 6.0, 0.0, 6.0, 0.0, 0.0});
    v_max_ = declare_parameter("v_max", 0.3);
    w_max_ = declare_parameter("w_max", 0.5);
    tol_   = declare_parameter("tolerance", 0.10);
    k_lin_ = declare_parameter("k_lin", 0.5);
    k_ang_ = declare_parameter("k_ang", 1.5);

    // TODO 2: converter o vetor de waypoints (pares x, y) em route_
    for (size_t i = 0; i + 1 < waypoints.size(); i += 2) {
      route_.push_back({waypoints[i], waypoints[i + 1]});
    }
    RCLCPP_INFO(get_logger(), "Percurso com %zu pontos", route_.size());

    // TODO 3: assinar /odom e guardar x_, y_ e yaw_
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        x_ = msg->pose.pose.position.x;
        y_ = msg->pose.pose.position.y;
        const auto & q = msg->pose.pose.orientation;
        yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        have_odom_ = true;
      });

    // TODO 4: publisher de /cmd_vel
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // TODO 5: timer de 100 ms que chama step()
    timer_ = create_wall_timer(100ms, [this]() { step(); });
  }

private:
  struct Point { double x, y; };

  void step() {
    geometry_msgs::msg::Twist cmd;  // começa zerado = robô parado

    // TODO 6: sem odometria, ou com o percurso terminado, publicar parado e sair
    if (!have_odom_ || idx_ >= route_.size()) {
      if (have_odom_ && idx_ >= route_.size() && !done_) {
        RCLCPP_INFO(get_logger(), "Percurso concluído");
        done_ = true;
      }
      cmd_pub_->publish(cmd);
      return;
    }

    // TODO 7: distância até o ponto atual e erro de rumo
    const double dx = route_[idx_].x - x_;
    const double dy = route_[idx_].y - y_;
    const double dist = std::hypot(dx, dy);
    double erro = std::atan2(dy, dx) - yaw_;
    erro = std::atan2(std::sin(erro), std::cos(erro));  // normaliza para [-pi, pi]

    // TODO 8: escolher a ação
    if (dist < tol_) {
      RCLCPP_INFO(get_logger(), "Ponto %zu alcançado (%.1f, %.1f)",
                  idx_ + 1, route_[idx_].x, route_[idx_].y);
      ++idx_;                       // próximo ponto; cmd continua zerado
    } else if (std::fabs(erro) > 0.2) {
      // rumo muito errado: gira no lugar
      cmd.angular.z = std::clamp(k_ang_ * erro, -w_max_, w_max_);
    } else {
      // rumo bom: anda corrigindo o rumo
      cmd.linear.x = std::min(k_lin_ * dist, v_max_);
      cmd.angular.z = std::clamp(k_ang_ * erro, -w_max_, w_max_);
    }

    cmd_pub_->publish(cmd);
  }

  // TODO 9 (extensão): assinar /scan e não andar se algo estiver a menos de 0,3 m.

  std::vector<Point> route_;
  size_t idx_ = 0;
  double x_ = 0, y_ = 0, yaw_ = 0;
  double v_max_ = 0, w_max_ = 0, tol_ = 0, k_lin_ = 0, k_ang_ = 0;
  bool have_odom_ = false, done_ = false;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RouteMapper>());
  rclcpp::shutdown();
  return 0;
}