// Aula 5 — cylinder_detector
// Recebe a imagem da câmera e as quatro máscaras do color_masks (Aula 4), casadas pelo
// instante em que foram capturadas, acha cada cilindro em cada máscara e publica:
//   /vision/detections  vision_msgs/Detection2DArray: cor, caixa e centro de cada cilindro
//   /vision/annotated   a imagem crua da câmera, republicada com as caixas e os centroides
// Compile com: cd ~/workshop_ws && colcon build --packages-select robo_lp

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "cv_bridge/cv_bridge.hpp"
#include "message_filters/subscriber.hpp"
#include "message_filters/time_synchronizer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

using sensor_msgs::msg::Image;
using vision_msgs::msg::Detection2DArray;

// A ordem importa: é a ordem em que as máscaras chegam no callback on_sync.
static const std::array<std::string, 4> kCores = {"vermelho", "verde", "azul", "amarelo"};
// Cor (BGR) usada para desenhar cada cilindro na imagem anotada
static const std::map<std::string, cv::Scalar> kCorDesenho = {
  {"vermelho", {0, 0, 255}}, {"verde", {0, 200, 0}}, {"azul", {255, 0, 0}}, {"amarelo", {0, 220, 255}},
};

// Um cilindro achado numa máscara: centroide (cx, cy) e caixa
struct Achado {
  double cx, cy;
  cv::Rect caixa;
};

class CylinderDetector : public rclcpp::Node {
public:
  // Imagem + 4 máscaras, casadas pelo header.stamp exato
  using Sync = message_filters::TimeSynchronizer<Image, Image, Image, Image, Image>;

  CylinderDetector() : Node("cylinder_detector") {
    declare_parameter("min_area", 200.0);   // px²: manchas menores são ignoradas

    // TODO 1: publishers das detecções e da imagem anotada
    det_pub_ = create_publisher<Detection2DArray>("/vision/detections", 10);
    img_pub_ = create_publisher<Image>("/vision/annotated", 10);

    // TODO 2: casar a imagem com as quatro máscaras do mesmo instante
    img_sub_.subscribe(this, "/camera/image_raw", rmw_qos_profile_sensor_data);
    for (size_t i = 0; i < kCores.size(); ++i) {
      mask_sub_[i].subscribe(this, "/vision/mask/" + kCores[i], rmw_qos_profile_sensor_data);
    }
    sync_ = std::make_shared<Sync>(img_sub_, mask_sub_[0], mask_sub_[1],
                                   mask_sub_[2], mask_sub_[3], 10);
    sync_->registerCallback(std::bind(&CylinderDetector::on_sync, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3,
      std::placeholders::_4, std::placeholders::_5));

    // TODO 9 (extensão): guardar fx e cx do camera_info para calcular o ângulo do cilindro
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/camera_info", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        fx_ = msg->k[0];
        cx0_ = msg->k[2];
      });
  }

private:
  // Devolve um Achado por mancha branca da máscara.
  std::vector<Achado> detectar(const cv::Mat & mask) {
    const double min_area = get_parameter("min_area").as_double();
    std::vector<Achado> achados;

    // TODO 4: contornos externos das manchas brancas
    std::vector<std::vector<cv::Point>> contornos;
    cv::findContours(mask, contornos, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    for (const auto & c : contornos) {
      // TODO 5: ignorar manchas pequenas (ruído, cilindro muito longe)
      if (cv::contourArea(c) < min_area) continue;

      // TODO 6: centroide pelos momentos da imagem
      const cv::Moments m = cv::moments(c);
      if (m.m00 == 0.0) continue;
      const double cx = m.m10 / m.m00;
      const double cy = m.m01 / m.m00;

      // TODO 7: caixa delimitadora
      achados.push_back({cx, cy, cv::boundingRect(c)});
    }
    return achados;
  }

  void on_sync(const Image::ConstSharedPtr & img,
               const Image::ConstSharedPtr & m0, const Image::ConstSharedPtr & m1,
               const Image::ConstSharedPtr & m2, const Image::ConstSharedPtr & m3) {
    const std::array<Image::ConstSharedPtr, 4> masks = {m0, m1, m2, m3};
    cv::Mat anotada;
    Detection2DArray deteccoes;

    // TODO 3: cópia BGR da imagem, onde vamos desenhar, e header das detecções
    try {
      anotada = cv_bridge::toCvCopy(img, "bgr8")->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge: %s", e.what());
      return;
    }
    deteccoes.header = img->header;
    std::string resumo;

    for (size_t i = 0; i < kCores.size(); ++i) {
      const std::string & cor = kCores[i];
      const cv::Scalar & desenho = kCorDesenho.at(cor);
      const cv::Mat mask = cv_bridge::toCvShare(masks[i], "mono8")->image;
      for (const auto & a : detectar(mask)) {
        const cv::Rect & r = a.caixa;

        // TODO 8a: preencher um Detection2D por cilindro
        vision_msgs::msg::Detection2D d;
        d.header = img->header;
        d.id = cor;
        vision_msgs::msg::ObjectHypothesisWithPose hip;
        hip.hypothesis.class_id = cor;
        hip.hypothesis.score = 1.0;
        d.results.push_back(hip);
        d.bbox.center.position.x = r.x + r.width / 2.0;
        d.bbox.center.position.y = r.y + r.height / 2.0;
        d.bbox.size_x = r.width;
        d.bbox.size_y = r.height;
        deteccoes.detections.push_back(d);

        // TODO 8b: desenhar a caixa e o centroide
        cv::rectangle(anotada, r, desenho, 2);
        cv::circle(anotada, cv::Point(cvRound(a.cx), cvRound(a.cy)), 4, desenho, -1);

        std::string rotulo = cor;

        // TODO 9 (extensão): ângulo do cilindro em relação ao eixo da câmera
        if (fx_ > 0.0) {
          const double ang = std::atan2(cx0_ - a.cx, fx_) * 180.0 / M_PI;
          char buf[24];
          std::snprintf(buf, sizeof(buf), " %.0f deg", ang);
          rotulo += buf;
        }

        cv::putText(anotada, rotulo, cv::Point(r.x, std::max(r.y - 6, 12)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, desenho, 1);
        resumo += (resumo.empty() ? "" : ", ") + rotulo;
      }
    }

    // TODO 8c: publicar as detecções e a imagem anotada
    det_pub_->publish(deteccoes);
    img_pub_->publish(*cv_bridge::CvImage(img->header, "bgr8", anotada).toImageMsg());

    if (!resumo.empty()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "cilindros: %s", resumo.c_str());
    }
  }

  rclcpp::Publisher<Detection2DArray>::SharedPtr det_pub_;
  rclcpp::Publisher<Image>::SharedPtr img_pub_;
  message_filters::Subscriber<Image> img_sub_;
  std::array<message_filters::Subscriber<Image>, 4> mask_sub_;
  std::shared_ptr<Sync> sync_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  double fx_ = 0.0, cx0_ = 0.0;   // distância focal e centro óptico, em pixels (TODO 9)
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CylinderDetector>());
  rclcpp::shutdown();
  return 0;
}