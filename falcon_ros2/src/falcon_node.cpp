// ROS2 driver cho Novint Falcon dung libnifalcon.
//  - Vong IO 1 kHz (thread rieng): doc vi tri, gui luc
//  - Publish  /falcon/pose    (geometry_msgs/PoseStamped, don vi m)
//             /falcon/buttons (sensor_msgs/Joy, 4 nut)
//  - Subscribe /falcon/force  (geometry_msgs/WrenchStamped, don vi N)
//              /falcon/limits (std_msgs/Float64MultiArray [xmin,xmax,ymin,ymax,zmin,zmax], m)
//                -> tuong ao cung chay o 1 kHz
//              /falcon/center (geometry_msgs/PointStamped, m)
//                -> doi tam lo xo (dan huong bang luc cho dieu khien chia se)
//  - Lo xo + giam chan cuc bo chay o 1 kHz (on dinh hon tinh o 50 Hz qua ROS)
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

#include "falcon/core/FalconDevice.h"
#include "falcon/firmware/FalconFirmwareNovintSDK.h"
#include "falcon/grip/FalconGripFourButton.h"
#include "falcon/kinematic/FalconKinematicStamper.h"
#include "falcon/util/FalconFirmwareBinaryNvent.h"

using namespace std::chrono_literals;
using libnifalcon::FalconDevice;
using libnifalcon::FalconFirmware;
using Vec3 = std::array<double, 3>;

class FalconNode : public rclcpp::Node
{
public:
  FalconNode() : Node("falcon_node")
  {
    device_index_ = declare_parameter<int>("device_index", 0);
    spring_k_ = declare_parameter<double>("spring_k", 100.0);     // N/m, 0 = tat
    damping_ = declare_parameter<double>("damping", 1.0);         // N.s/m
    max_force_ = declare_parameter<double>("max_force", 7.0);     // N (Falcon toi da ~9 N)
    wall_k_ = declare_parameter<double>("wall_k", 1000.0);        // N/m: do cung tuong ao
    wall_b_ = declare_parameter<double>("wall_damping", 4.0);     // N.s/m: giam chan khi cham tuong
    limits_timeout_ = declare_parameter<double>("limits_timeout", 0.5);  // s
    center_ = {declare_parameter<double>("center_x", 0.0),
               declare_parameter<double>("center_y", 0.0),
               declare_parameter<double>("center_z", 0.11)};      // tam workspace
    force_timeout_ = declare_parameter<double>("force_timeout", 0.1);  // s
    double pub_rate = declare_parameter<double>("publish_rate", 100.0);

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/falcon/pose", 10);
    joy_pub_ = create_publisher<sensor_msgs::msg::Joy>("/falcon/buttons", 10);
    force_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
      "/falcon/force", 10,
      [this](geometry_msgs::msg::WrenchStamped::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        ext_force_ = {m->wrench.force.x, m->wrench.force.y, m->wrench.force.z};
        last_force_ = std::chrono::steady_clock::now();
      });
    default_center_ = center_;
    center_timeout_ = declare_parameter<double>("center_timeout", 0.3);  // s
    center_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/falcon/center", 10,
      [this](geometry_msgs::msg::PointStamped::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        dyn_center_ = {m->point.x, m->point.y, m->point.z};
        last_center_ = std::chrono::steady_clock::now();
      });
    limits_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/falcon/limits", 10,
      [this](std_msgs::msg::Float64MultiArray::SharedPtr m) {
        if (m->data.size() != 6) return;
        std::lock_guard<std::mutex> lk(mtx_);
        for (int i = 0; i < 6; ++i) limits_[i] = m->data[i];
        last_limits_ = std::chrono::steady_clock::now();
      });

    if (!openDevice()) {
      throw std::runtime_error("Khong mo duoc Falcon");
    }
    running_ = true;
    io_thread_ = std::thread(&FalconNode::ioLoop, this);
    pub_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / pub_rate), std::bind(&FalconNode::publish, this));
  }

  ~FalconNode() override
  {
    running_ = false;
    if (io_thread_.joinable()) io_thread_.join();
    dev_.setForce(Vec3{0.0, 0.0, 0.0});
    dev_.getFalconFirmware()->setLEDStatus(0);
    dev_.runIOLoop();
    dev_.close();
  }

private:
  bool openDevice()
  {
    dev_.setFalconFirmware<libnifalcon::FalconFirmwareNovintSDK>();
    dev_.setFalconKinematic<libnifalcon::FalconKinematicStamper>();
    dev_.setFalconGrip<libnifalcon::FalconGripFourButton>();

    unsigned int count = 0;
    dev_.getDeviceCount(count);
    RCLCPP_INFO(get_logger(), "Tim thay %u Falcon", count);
    if (count == 0) {
      RCLCPP_ERROR(get_logger(), "Khong thay Falcon. Kiem tra nguon, cap USB, udev rule.");
      return false;
    }
    if (!dev_.open(device_index_)) {
      RCLCPP_ERROR(get_logger(), "Khong mo duoc Falcon %d (quyen USB?)", device_index_);
      return false;
    }
    if (!dev_.isFirmwareLoaded()) {
      bool ok = false;
      for (int i = 1; i <= 10 && !ok; ++i) {
        RCLCPP_INFO(get_logger(), "Nap firmware lan %d...", i);
        bool sent = dev_.getFalconFirmware()->loadFirmware(
          false, libnifalcon::NOVINT_FALCON_NVENT_FIRMWARE_SIZE,
          const_cast<uint8_t *>(libnifalcon::NOVINT_FALCON_NVENT_FIRMWARE));
        if (!sent) {
          // 2000+: loi USB (2006 ghi, 2007 doc); 3000+: loi firmware
          RCLCPP_WARN(get_logger(),
            "  Gui firmware qua USB THAT BAI: fw_err=%d comm_err=%d usb_err=%d",
            dev_.getFalconFirmware()->getErrorCode(),
            dev_.getFalconComm()->getErrorCode(),
            dev_.getFalconComm()->getDeviceErrorCode());
          continue;
        }
        RCLCPP_INFO(get_logger(), "  Da gui firmware, dang kiem tra phan hoi...");
        ok = dev_.isFirmwareLoaded();
        if (!ok) {
          RCLCPP_WARN(get_logger(),
            "  Falcon KHONG phan hoi sau khi nap (kiem tra adapter nguon!) comm_err=%d",
            dev_.getFalconComm()->getErrorCode());
        }
      }
      if (!ok) {
        RCLCPP_ERROR(get_logger(), "Nap firmware that bai sau 10 lan.");
        return false;
      }
    }
    RCLCPP_INFO(get_logger(), "Firmware OK");
    dev_.getFalconFirmware()->setHomingMode(true);
    return true;
  }

  bool reconnect()
  {
    dev_.close();
    std::this_thread::sleep_for(200ms);
    unsigned int count = 0;
    dev_.getDeviceCount(count);
    if (count == 0 || !dev_.open(device_index_)) {
      RCLCPP_ERROR(get_logger(), "Khong mo lai duoc Falcon (kiem tra cap USB / nguon)");
      return false;
    }
    if (!dev_.isFirmwareLoaded()) {
      for (int i = 0; i < 5 && !dev_.isFirmwareLoaded(); ++i) {
        dev_.getFalconFirmware()->loadFirmware(
          false, libnifalcon::NOVINT_FALCON_NVENT_FIRMWARE_SIZE,
          const_cast<uint8_t *>(libnifalcon::NOVINT_FALCON_NVENT_FIRMWARE));
      }
      if (!dev_.isFirmwareLoaded()) return false;
    }
    dev_.getFalconFirmware()->resetFirmwareState();
    dev_.getFalconFirmware()->setHomingMode(true);
    return true;
  }

  void ioLoop()
  {
    auto fw = dev_.getFalconFirmware();
    bool was_homed = false;
    Vec3 prev{0, 0, 0}, vel{0, 0, 0};
    auto t_prev = std::chrono::steady_clock::now();
    auto next = t_prev;

    auto last_ok = std::chrono::steady_clock::now();
    auto last_reset = last_ok;
    auto last_stat = last_ok;
    long ok_count = 0, reset_count = 0;

    while (running_ && rclcpp::ok()) {
      next += 1ms;
      auto tnow = std::chrono::steady_clock::now();
      if (tnow > next + 50ms) next = tnow;   // tre qua nhieu -> khong duoi theo

      // Thong ke moi 10 s
      if (tnow - last_stat > 10s) {
        RCLCPP_INFO(get_logger(), "IO: %.0f Hz, so lan go ket: %ld",
                    ok_count / std::chrono::duration<double>(tnow - last_stat).count(), reset_count);
        ok_count = 0;
        last_stat = tnow;
      }

      if (!dev_.runIOLoop()) {
        double stall = std::chrono::duration<double>(tnow - last_ok).count();
        // Mat goi tra loi -> libnifalcon cho mai -> ep gui goi moi
        if (stall > 0.01 && tnow - last_reset > 10ms) {
          fw->resetFirmwareState();
          last_reset = tnow;
          ++reset_count;
        }
        // Ket qua lau -> ket noi lai toan bo
        if (stall > 1.0) {
          RCLCPP_ERROR(get_logger(), "Falcon khong phan hoi %.1f s -> ket noi lai...", stall);
          was_homed = false;
          homed_ = false;
          if (reconnect()) {
            RCLCPP_INFO(get_logger(), "Ket noi lai thanh cong");
          } else {
            std::this_thread::sleep_for(2s);
          }
          last_ok = std::chrono::steady_clock::now();
          next = last_ok;
          continue;
        }
        std::this_thread::sleep_until(next);
        continue;
      }
      last_ok = tnow;
      last_io_ns_ = tnow.time_since_epoch().count();
      ++ok_count;
      bool homed = fw->isHomed();
      Vec3 pos = dev_.getPosition();
      auto now = std::chrono::steady_clock::now();
      double dt = std::chrono::duration<double>(now - t_prev).count();
      t_prev = now;

      if (!homed) {
        fw->setLEDStatus(FalconFirmware::RED_LED);
        dev_.setForce(Vec3{0.0, 0.0, 0.0});
        // Chan doan: in encoder moi 1 s de xem tay cam co duoc doc khong
        if (now - last_enc_log_ > std::chrono::seconds(1)) {
          auto enc = fw->getEncoderValues();
          RCLCPP_INFO(get_logger(), "Cho homing | encoder: %6d %6d %6d | homing_status: 0x%02x",
                      enc[0], enc[1], enc[2], fw->getHomingModeStatus());
          last_enc_log_ = now;
        }
        if (was_homed || !warned_) {
          RCLCPP_WARN(get_logger(), "Chua homing: keo tay cam ra HET co roi day vao HET co");
          warned_ = true;
        }
        was_homed = false;
        homed_ = false;
        std::this_thread::sleep_until(next);
        continue;
      }
      if (!was_homed) {
        RCLCPP_INFO(get_logger(), "Homing xong — san sang");
        fw->setLEDStatus(FalconFirmware::GREEN_LED);
        prev = pos;
        vel = {0, 0, 0};
      }
      was_homed = true;

      // Van toc loc thong thap (cho giam chan)
      if (dt > 1e-5) {
        for (int i = 0; i < 3; ++i) {
          vel[i] = 0.9 * vel[i] + 0.1 * (pos[i] - prev[i]) / dt;
        }
      }
      prev = pos;

      Vec3 ext{0, 0, 0};
      std::array<double, 6> lim{-1, 1, -1, 1, -1, 1};
      {
        std::lock_guard<std::mutex> lk(mtx_);
        double age = std::chrono::duration<double>(now - last_force_).count();
        if (age < force_timeout_) ext = ext_force_;
        double lage = std::chrono::duration<double>(now - last_limits_).count();
        if (lage < limits_timeout_) lim = limits_;
        double cage = std::chrono::duration<double>(now - last_center_).count();
        Vec3 target = (cage < center_timeout_) ? dyn_center_ : default_center_;
        // Tam lo xo truot dan toi dich (toi da 0.2 m/s) -> khong giat tay cam
        const double step = 0.2 * 0.001;
        for (int i = 0; i < 3; ++i) {
          double d = target[i] - center_[i];
          center_[i] += (d > step) ? step : (d < -step ? -step : d);
        }
        pos_ = pos;
        buttons_ = dev_.getFalconGrip()->getDigitalInputs();
      }
      homed_ = true;

      Vec3 f;
      double n2 = 0.0;
      for (int i = 0; i < 3; ++i) {
        f[i] = ext[i] - spring_k_ * (pos[i] - center_[i]) - damping_ * vel[i];
        // Tuong ao: vuot gioi han -> lo xo cung day ve + giam chan khi di ra ngoai
        const double lo = lim[2 * i], hi = lim[2 * i + 1];
        if (pos[i] > hi) {
          f[i] -= wall_k_ * (pos[i] - hi) + (vel[i] > 0 ? wall_b_ * vel[i] : 0.0);
        } else if (pos[i] < lo) {
          f[i] += wall_k_ * (lo - pos[i]) - (vel[i] < 0 ? wall_b_ * vel[i] : 0.0);
        }
        n2 += f[i] * f[i];
      }
      double n = std::sqrt(n2);
      if (n > max_force_) {
        for (auto & c : f) c *= max_force_ / n;
      }
      dev_.setForce(f);
      std::this_thread::sleep_until(next);
    }
  }

  void publish()
  {
    if (!homed_) return;  // chua homing -> khong publish (tranh lay sai tam)
    // Du lieu cu (Falcon dang ket) -> khong publish, teleop se tu dung xe
    auto age_ns = std::chrono::steady_clock::now().time_since_epoch().count() - last_io_ns_.load();
    if (age_ns > 100000000LL) return;
    Vec3 pos;
    unsigned int b;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      pos = pos_;
      b = buttons_;
    }
    auto stamp = now();
    geometry_msgs::msg::PoseStamped p;
    p.header.stamp = stamp;
    p.header.frame_id = "falcon";
    p.pose.position.x = pos[0];
    p.pose.position.y = pos[1];
    p.pose.position.z = pos[2];
    p.pose.orientation.w = 1.0;
    pose_pub_->publish(p);

    sensor_msgs::msg::Joy j;
    j.header.stamp = stamp;
    for (int i = 0; i < 4; ++i) j.buttons.push_back((b >> i) & 1);
    joy_pub_->publish(j);
  }

  FalconDevice dev_;
  int device_index_;
  double spring_k_, damping_, max_force_, force_timeout_;
  double wall_k_, wall_b_, limits_timeout_;
  std::array<double, 6> limits_{-1, 1, -1, 1, -1, 1};
  std::chrono::steady_clock::time_point last_limits_{};
  Vec3 center_, default_center_, dyn_center_{0, 0, 0.11};
  double center_timeout_;
  std::chrono::steady_clock::time_point last_center_{};
  std::mutex mtx_;
  Vec3 ext_force_{0, 0, 0}, pos_{0, 0, 0};
  unsigned int buttons_{0};
  std::chrono::steady_clock::time_point last_force_{};
  std::atomic<bool> running_{false}, homed_{false};
  std::atomic<long long> last_io_ns_{0};
  std::chrono::steady_clock::time_point last_enc_log_{};
  bool warned_{false};
  std::thread io_thread_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr force_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr limits_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr center_sub_;
  rclcpp::TimerBase::SharedPtr pub_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<FalconNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("falcon_node"), "%s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
