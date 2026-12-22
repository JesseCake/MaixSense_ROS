#include <cv_bridge/cv_bridge.hpp>

#include <cctype>
#include <chrono>
#include <limits>
#include <memory>
#include <opencv2/opencv.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <stdexcept>
#include <string>
#include <thread>

#include "cJSON.h"
#include "frame_struct.h"
#include "serial.hh"

extern frame_t *handle_process(std::string s);

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

// Reads the number after "KEY=". The sensor pads some values with spaces.
static std::optional<int> parse_value(const std::string &reply,
                                      const std::string &key) {
  auto pos = reply.find("+" + key + "=");
  if (pos == std::string::npos) return std::nullopt;
  pos += key.size() + 2;
  while (pos < reply.size() && reply[pos] == ' ') ++pos;
  int val = 0;
  bool has_digit = false;
  while (pos < reply.size() &&
         std::isdigit(static_cast<unsigned char>(reply[pos]))) {
    has_digit = true;
    val = val * 10 + (reply[pos] - '0');
    ++pos;
  }
  if (!has_digit) return std::nullopt;
  return val;
}

static inline float pixel_to_metres(uint8_t p, int unit_mm) {
  // 0 = no return, 254 and up = saturated or beyond range
  if (p == 0 || p >= 254) return std::numeric_limits<float>::quiet_NaN();

  if (unit_mm == 0) {
    // Default non-linear mapping: distance_mm = (p / 5.1)^2
    const float t = static_cast<float>(p) / 5.1f;
    return (t * t) / 1000.0f;
  }
  // Linear mapping: distance_mm = p * unit_mm
  return (static_cast<float>(p) * static_cast<float>(unit_mm)) / 1000.0f;
}

class SipeedTOF_MSA010_Publisher : public rclcpp::Node {
 private:
  std::unique_ptr<Serial> ser_;
  float uvf_parms[4];
  int camera_unit_mm_{0};  // 0 = non-linear; >0 = mm per step
  int resolution_;
  bool screen_;
  bool start_enabled_;
  bool streaming_{false};
  int failed_checks_{0};
  Clock::time_point last_check_;
  bool mid_frame_{false};
  int last_id_{-1};
  rclcpp::Time frame_start_;
  Clock::time_point last_frame_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_depth;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      publisher_pointcloud;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;

 public:
  SipeedTOF_MSA010_Publisher() : Node("sipeed_tof_ms_a010") {
    const std::string device =
        this->declare_parameter<std::string>("device", "/dev/ttyUSB0");
    resolution_ = this->declare_parameter<int>("resolution", 100);
    if (resolution_ != 100 && resolution_ != 50 && resolution_ != 25) {
      throw std::runtime_error("resolution must be 100, 50 or 25");
    }

    screen_ = this->declare_parameter<bool>("screen", false);
    // false: set up the sensor but leave its light off until ~/enable is
    // called, for robots that bring their USB devices up one at a time
    start_enabled_ = this->declare_parameter<bool>("start_enabled", true);

    ser_ = std::make_unique<Serial>(device);
    if (!ser_->is_open()) throw std::runtime_error("can't open " + device);

    const int attempts = 4;
    for (int i = 1; !set_up_sensor(); i++) {
      if (i == attempts || !rclcpp::ok()) {
        throw std::runtime_error("no usable reply from the sensor on " +
                                 device);
      }
      RCLCPP_WARN(this->get_logger(), "Sensor setup failed, trying again");
    }
    RCLCPP_INFO(this->get_logger(),
                "Sensor ready: %dx%d, unit %d, fx %.1f fy %.1f u0 %.1f v0 %.1f",
                resolution_, resolution_, camera_unit_mm_, uvf_parms[0],
                uvf_parms[1], uvf_parms[2], uvf_parms[3]);

    publisher_depth =
        this->create_publisher<sensor_msgs::msg::Image>("depth", 10);
    publisher_pointcloud =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("cloud", 10);
    enable_service_ = this->create_service<std_srvs::srv::SetBool>(
        "~/enable",
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
               std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
          res->success = req->data ? resume() : pause();
          res->message = streaming_ ? "streaming" : "paused";
          RCLCPP_INFO(this->get_logger(), "%s %s",
                      req->data ? "Enable:" : "Pause:", res->message.c_str());
        });
    last_check_ = Clock::now();
    if (start_enabled_ && !resume()) {
      throw std::runtime_error("the sensor would not start streaming");
    }
    if (!start_enabled_) {
      RCLCPP_INFO(this->get_logger(), "Paused until ~/enable is called");
    }
  }

  ~SipeedTOF_MSA010_Publisher() {
    if (!ser_ || !ser_->is_open()) return;
    if (start_enabled_) {
      // Back to how it was bought: picture on the screen
      command("AT+ISP=0");
      command("AT+DISP=1");
      command("AT+ISP=1");
    } else {
      pause();  // light off until it is next wanted
    }
  }

  // Waits briefly for data and publishes any complete frames. Throws if the
  // sensor goes quiet, so a launch file can restart the node.
  void poll() {
    std::string s;
    *ser_ >> s;
    if (!streaming_) {
      // Paused: check now and then that the sensor still answers
      if (s.empty()) std::this_thread::sleep_for(20ms);
      if (Clock::now() - last_check_ > 10s) {
        last_check_ = Clock::now();
        failed_checks_ = ok(command("AT")) ? 0 : failed_checks_ + 1;
        if (failed_checks_ >= 2) {
          throw std::runtime_error("the paused sensor stopped answering");
        }
      }
      return;
    }
    if (!s.empty()) {
      if (!mid_frame_) {
        frame_start_ = this->get_clock()->now();
        mid_frame_ = true;
      }
      while (frame_t *f = handle_process(s)) {
        s.clear();
        mid_frame_ = false;
        const bool expected = f->frame_head.resolution_rows == resolution_ &&
                              f->frame_head.resolution_cols == resolution_;
        // Frames still in the pipe from before setup can be another size, and
        // small frames are sent several times over with the same number.
        if (expected && f->frame_head.frame_id != last_id_) {
          last_id_ = f->frame_head.frame_id;
          last_frame_ = Clock::now();
          publish_frame(f, frame_start_);
        }
        free(f);
      }
    } else {
      // An unplugged port returns at once instead of waiting.
      std::this_thread::sleep_for(5ms);
    }
    if (Clock::now() - last_frame_ > 3s) {
      throw std::runtime_error("no frames from the sensor for 3 seconds");
    }
  }

 private:
  // Collects incoming data until it has been quiet for the given time.
  std::string read_until_quiet(std::chrono::milliseconds quiet,
                               std::chrono::milliseconds limit) {
    std::string all, s;
    const auto start = Clock::now();
    auto last = start;
    while (Clock::now() - last < quiet && Clock::now() - start < limit) {
      *ser_ >> s;
      if (!s.empty()) {
        all += s;
        last = Clock::now();
      } else {
        std::this_thread::sleep_for(5ms);
      }
    }
    return all;
  }

  std::string command(const std::string &cmd) {
    *ser_ << cmd + "\r";
    return read_until_quiet(300ms, 2000ms);
  }

  static bool ok(const std::string &reply) {
    return reply.find("OK\r\n") != std::string::npos;
  }

  // Turns off the sensor's light and its stream, and checks it did. The
  // sensor ignores most other commands while streaming.
  bool pause() {
    for (int i = 0; i < 3; i++) {
      command("AT+ISP=0");
      if (parse_value(command("AT+ISP?"), "ISP") == 0) {
        streaming_ = mid_frame_ = false;
        return true;
      }
    }
    return false;
  }

  bool resume() {
    if (streaming_) return true;
    // 3 = screen and USB, 2 = USB only. The screen slows the sensor down.
    if (!ok(command(screen_ ? "AT+DISP=3" : "AT+DISP=2"))) return false;
    // The reply is mixed in with the first frames, so it isn't checked; the
    // frame watchdog in poll() notices if streaming doesn't start.
    *ser_ << "AT+ISP=1\r";
    streaming_ = true;
    last_id_ = -1;
    last_frame_ = Clock::now();
    return true;
  }

  // Runs with the light off, so it draws little power while starting.
  bool set_up_sensor() {
    if (!pause()) return false;
    if (!ok(command("AT+DISP=0"))) return false;
    if (!ok(command("AT"))) return false;
    if (!read_calibration(command("AT+COEFF?"))) return false;

    if (!ok(command("AT+BINN=" + std::to_string(100 / resolution_)))) {
      return false;
    }
    const auto binning = parse_value(command("AT+BINN?"), "BINN");
    if (binning != 100 / resolution_) return false;

    // The buttons on the sensor can change these, so don't rely on what it was
    // left with. Unit 0 gives the finest steps up close.
    if (!ok(command("AT+UNIT=0")) || !ok(command("AT+FPS=15")) ||
        !ok(command("AT+AE=1"))) {
      return false;
    }
    const auto unit = parse_value(command("AT+UNIT?"), "UNIT");
    if (unit != 0) return false;
    camera_unit_mm_ = *unit;
    return true;
  }

  bool read_calibration(const std::string &reply) {
    const auto start = reply.find('{');
    const auto end = reply.rfind('}');
    if (start == std::string::npos || end == std::string::npos || end < start) {
      return false;
    }
    cJSON *json = cJSON_ParseWithLength(reply.c_str() + start, end - start + 1);
    if (!json) return false;
    const char *names[4] = {"fx", "fy", "u0", "v0"};
    bool good = true;
    for (int i = 0; i < 4; i++) {
      const cJSON *item = cJSON_GetObjectItem(json, names[i]);
      if (!cJSON_IsNumber(item) || item->valueint <= 0) {
        good = false;
        break;
      }
      uvf_parms[i] = item->valueint / 262144.0f;
    }
    cJSON_Delete(json);
    return good;
  }

  void publish_frame(frame_t *f, const rclcpp::Time &stamp) {
    const uint8_t rows = f->frame_head.resolution_rows;
    const uint8_t cols = f->frame_head.resolution_cols;
    uint8_t *depth = f->payload;
    cv::Mat md(rows, cols, CV_8UC1, depth);

    std_msgs::msg::Header header;
    header.stamp = stamp;
    header.frame_id = "tof";

    sensor_msgs::msg::Image msg_depth =
        *cv_bridge::CvImage(header, "mono8", md).toImageMsg().get();
    publisher_depth->publish(msg_depth);

    sensor_msgs::msg::PointCloud2 pcmsg;
    pcmsg.header = header;
    pcmsg.height = rows;
    pcmsg.width = cols;
    pcmsg.is_bigendian = false;
    pcmsg.point_step = 16;
    pcmsg.row_step = pcmsg.point_step * pcmsg.width;
    pcmsg.is_dense = false;
    pcmsg.fields.resize(pcmsg.point_step / 4);
    pcmsg.fields[0].name = "x";
    pcmsg.fields[0].offset = 0;
    pcmsg.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pcmsg.fields[0].count = 1;
    pcmsg.fields[1].name = "y";
    pcmsg.fields[1].offset = 4;
    pcmsg.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pcmsg.fields[1].count = 1;
    pcmsg.fields[2].name = "z";
    pcmsg.fields[2].offset = 8;
    pcmsg.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pcmsg.fields[2].count = 1;
    pcmsg.fields[3].name = "rgb";
    pcmsg.fields[3].offset = 12;
    pcmsg.fields[3].datatype = sensor_msgs::msg::PointField::UINT32;
    pcmsg.fields[3].count = 1;

    // The calibration is always for 100x100, so scale it to this frame. Each
    // pixel of a smaller frame covers several of the original ones.
    const float sx = 100.0f / cols;
    const float sy = 100.0f / rows;
    float fox = uvf_parms[0] / sx;
    float foy = uvf_parms[1] / sy;
    float u0 = (uvf_parms[2] + 0.5f) / sx - 0.5f;
    float v0 = (uvf_parms[3] + 0.5f) / sy - 0.5f;

    pcmsg.data.resize((pcmsg.height) * (pcmsg.width) * (pcmsg.point_step),
                      0x00);
    uint8_t *ptr = pcmsg.data.data();
    for (uint32_t j = 0; j < pcmsg.height; j++)
      for (uint32_t i = 0; i < pcmsg.width; i++) {
        float cx = (((float)i) - u0) / fox;
        float cy = (((float)j) - v0) / foy;
        const uint8_t p = depth[j * (pcmsg.width) + i];
        float dst = pixel_to_metres(p, camera_unit_mm_);
        float x = dst * cx;
        float y = dst * cy;
        float z = dst;

        *((float *)(ptr + 0)) = x;
        *((float *)(ptr + 4)) = y;
        *((float *)(ptr + 8)) = z;
        const uint8_t *color = color_lut_jet[depth[j * (pcmsg.width) + i]];
        uint32_t color_r = color[0];
        uint32_t color_g = color[1];
        uint32_t color_b = color[2];
        *((uint32_t *)(ptr + 12)) =
            (color_r << 16) | (color_g << 8) | (color_b << 0);
        ptr += pcmsg.point_step;
      }
    publisher_pointcloud->publish(pcmsg);
  }

  const uint8_t color_lut_jet[256][3] = {
      {128, 0, 0},     {132, 0, 0},     {136, 0, 0},     {140, 0, 0},
      {144, 0, 0},     {148, 0, 0},     {152, 0, 0},     {156, 0, 0},
      {160, 0, 0},     {164, 0, 0},     {168, 0, 0},     {172, 0, 0},
      {176, 0, 0},     {180, 0, 0},     {184, 0, 0},     {188, 0, 0},
      {192, 0, 0},     {196, 0, 0},     {200, 0, 0},     {204, 0, 0},
      {208, 0, 0},     {212, 0, 0},     {216, 0, 0},     {220, 0, 0},
      {224, 0, 0},     {228, 0, 0},     {232, 0, 0},     {236, 0, 0},
      {240, 0, 0},     {244, 0, 0},     {248, 0, 0},     {252, 0, 0},
      {255, 0, 0},     {255, 4, 0},     {255, 8, 0},     {255, 12, 0},
      {255, 16, 0},    {255, 20, 0},    {255, 24, 0},    {255, 28, 0},
      {255, 32, 0},    {255, 36, 0},    {255, 40, 0},    {255, 44, 0},
      {255, 48, 0},    {255, 52, 0},    {255, 56, 0},    {255, 60, 0},
      {255, 64, 0},    {255, 68, 0},    {255, 72, 0},    {255, 76, 0},
      {255, 80, 0},    {255, 84, 0},    {255, 88, 0},    {255, 92, 0},
      {255, 96, 0},    {255, 100, 0},   {255, 104, 0},   {255, 108, 0},
      {255, 112, 0},   {255, 116, 0},   {255, 120, 0},   {255, 124, 0},
      {255, 128, 0},   {255, 132, 0},   {255, 136, 0},   {255, 140, 0},
      {255, 144, 0},   {255, 148, 0},   {255, 152, 0},   {255, 156, 0},
      {255, 160, 0},   {255, 164, 0},   {255, 168, 0},   {255, 172, 0},
      {255, 176, 0},   {255, 180, 0},   {255, 184, 0},   {255, 188, 0},
      {255, 192, 0},   {255, 196, 0},   {255, 200, 0},   {255, 204, 0},
      {255, 208, 0},   {255, 212, 0},   {255, 216, 0},   {255, 220, 0},
      {255, 224, 0},   {255, 228, 0},   {255, 232, 0},   {255, 236, 0},
      {255, 240, 0},   {255, 244, 0},   {255, 248, 0},   {255, 252, 0},
      {254, 255, 1},   {250, 255, 6},   {246, 255, 10},  {242, 255, 14},
      {238, 255, 18},  {234, 255, 22},  {230, 255, 26},  {226, 255, 30},
      {222, 255, 34},  {218, 255, 38},  {214, 255, 42},  {210, 255, 46},
      {206, 255, 50},  {202, 255, 54},  {198, 255, 58},  {194, 255, 62},
      {190, 255, 66},  {186, 255, 70},  {182, 255, 74},  {178, 255, 78},
      {174, 255, 82},  {170, 255, 86},  {166, 255, 90},  {162, 255, 94},
      {158, 255, 98},  {154, 255, 102}, {150, 255, 106}, {146, 255, 110},
      {142, 255, 114}, {138, 255, 118}, {134, 255, 122}, {130, 255, 126},
      {126, 255, 130}, {122, 255, 134}, {118, 255, 138}, {114, 255, 142},
      {110, 255, 146}, {106, 255, 150}, {102, 255, 154}, {98, 255, 158},
      {94, 255, 162},  {90, 255, 166},  {86, 255, 170},  {82, 255, 174},
      {78, 255, 178},  {74, 255, 182},  {70, 255, 186},  {66, 255, 190},
      {62, 255, 194},  {58, 255, 198},  {54, 255, 202},  {50, 255, 206},
      {46, 255, 210},  {42, 255, 214},  {38, 255, 218},  {34, 255, 222},
      {30, 255, 226},  {26, 255, 230},  {22, 255, 234},  {18, 255, 238},
      {14, 255, 242},  {10, 255, 246},  {6, 255, 250},   {2, 255, 254},
      {0, 252, 255},   {0, 248, 255},   {0, 244, 255},   {0, 240, 255},
      {0, 236, 255},   {0, 232, 255},   {0, 228, 255},   {0, 224, 255},
      {0, 220, 255},   {0, 216, 255},   {0, 212, 255},   {0, 208, 255},
      {0, 204, 255},   {0, 200, 255},   {0, 196, 255},   {0, 192, 255},
      {0, 188, 255},   {0, 184, 255},   {0, 180, 255},   {0, 176, 255},
      {0, 172, 255},   {0, 168, 255},   {0, 164, 255},   {0, 160, 255},
      {0, 156, 255},   {0, 152, 255},   {0, 148, 255},   {0, 144, 255},
      {0, 140, 255},   {0, 136, 255},   {0, 132, 255},   {0, 128, 255},
      {0, 124, 255},   {0, 120, 255},   {0, 116, 255},   {0, 112, 255},
      {0, 108, 255},   {0, 104, 255},   {0, 100, 255},   {0, 96, 255},
      {0, 92, 255},    {0, 88, 255},    {0, 84, 255},    {0, 80, 255},
      {0, 76, 255},    {0, 72, 255},    {0, 68, 255},    {0, 64, 255},
      {0, 60, 255},    {0, 56, 255},    {0, 52, 255},    {0, 48, 255},
      {0, 44, 255},    {0, 40, 255},    {0, 36, 255},    {0, 32, 255},
      {0, 28, 255},    {0, 24, 255},    {0, 20, 255},    {0, 16, 255},
      {0, 12, 255},    {0, 8, 255},     {0, 4, 255},     {0, 0, 255},
      {0, 0, 252},     {0, 0, 248},     {0, 0, 244},     {0, 0, 240},
      {0, 0, 236},     {0, 0, 232},     {0, 0, 228},     {0, 0, 224},
      {0, 0, 220},     {0, 0, 216},     {0, 0, 212},     {0, 0, 208},
      {0, 0, 204},     {0, 0, 200},     {0, 0, 196},     {0, 0, 192},
      {0, 0, 188},     {0, 0, 184},     {0, 0, 180},     {0, 0, 176},
      {0, 0, 172},     {0, 0, 168},     {0, 0, 164},     {0, 0, 160},
      {0, 0, 156},     {0, 0, 152},     {0, 0, 148},     {0, 0, 144},
      {0, 0, 140},     {0, 0, 136},     {0, 0, 132},     {0, 0, 128}};
};

int main(int argc, char const *argv[]) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<SipeedTOF_MSA010_Publisher>();
    while (rclcpp::ok()) {
      node->poll();
      if (rclcpp::ok()) rclcpp::spin_some(node);
    }
  } catch (const std::exception &e) {
    // Being stopped with Ctrl-C part-way through something isn't a failure.
    if (rclcpp::ok()) {
      RCLCPP_FATAL(rclcpp::get_logger("sipeed_tof_ms_a010"), "%s", e.what());
      result = 1;
    }
  }
  rclcpp::shutdown();
  return result;
}
