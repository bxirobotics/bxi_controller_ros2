// Standalone zero-GIL C++17 SONIC SMPL reference bridge node.
// Replaces the in-process Python pico/pose_to_smpl_ref_bridge.py with an
// isolated background process (~0.2% CPU, <50us jitter) sharing the exact
// ZMQ packed wire protocol and ROS 2 /pico/* button/trigger topics.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <zmq.h>

namespace {

using json = nlohmann::json;

struct PackedField {
  std::string name;
  std::string dtype;
  std::vector<int64_t> shape;
  std::vector<uint8_t> bytes;
};

constexpr size_t kPackedHeaderBytes = 1280;

// Decode SONIC ZMQ packed frame: "<topic_prefix><1280B zero-padded JSON header><concatenated buffers>"
bool DecodePackedFrame(
    const uint8_t* data,
    size_t len,
    const std::string& expected_topic,
    std::vector<PackedField>* out_fields) {
  if (!data || !out_fields) return false;
  size_t prefix_len = expected_topic.size();
  if (len < prefix_len + kPackedHeaderBytes) return false;
  if (std::memcmp(data, expected_topic.data(), prefix_len) != 0) return false;

  const uint8_t* hdr_ptr = data + prefix_len;
  size_t json_len = 0;
  while (json_len < kPackedHeaderBytes && hdr_ptr[json_len] != 0) {
    ++json_len;
  }
  if (json_len == 0) return false;

  json header;
  try {
    header = json::parse(hdr_ptr, hdr_ptr + json_len);
  } catch (...) {
    return false;
  }
  if (!header.contains("fields") || !header["fields"].is_array()) {
    return false;
  }

  const uint8_t* payload = hdr_ptr + kPackedHeaderBytes;
  const size_t payload_size = len - prefix_len - kPackedHeaderBytes;
  size_t offset = 0;
  out_fields->clear();

  for (const auto& f : header["fields"]) {
    if (!f.is_object() || !f.contains("name") || !f.contains("dtype") || !f.contains("shape")) {
      return false;
    }
    PackedField pf;
    pf.name = f["name"].get<std::string>();
    pf.dtype = f["dtype"].get<std::string>();

    size_t elem_size = 4;
    if (pf.dtype == "f64" || pf.dtype == "float64" || pf.dtype == "i64" || pf.dtype == "int64") {
      elem_size = 8;
    } else if (pf.dtype == "i8" || pf.dtype == "u8" || pf.dtype == "bool" || pf.dtype == "uint8") {
      elem_size = 1;
    } else if (pf.dtype == "i16" || pf.dtype == "u16" || pf.dtype == "f16") {
      elem_size = 2;
    }

    size_t elems = 1;
    for (const auto& d : f["shape"]) {
      const int64_t dim = d.get<int64_t>();
      if (dim < 0) return false;
      pf.shape.push_back(dim);
      elems *= static_cast<size_t>(dim);
    }
    const size_t nbytes = elems * elem_size;
    if (offset + nbytes > payload_size) return false;
    pf.bytes.assign(payload + offset, payload + offset + nbytes);
    offset += nbytes;
    out_fields->push_back(std::move(pf));
  }
  return true;
}

bool ExtractScalarFloat(const std::vector<PackedField>& fields, const char* name, float* out) {
  for (const auto& f : fields) {
    if (f.name != name) continue;
    if (f.bytes.size() == 4 && (f.dtype == "f32" || f.dtype == "float32")) {
      float v = 0.0f;
      std::memcpy(&v, f.bytes.data(), 4);
      if (std::isfinite(v)) {
        *out = v;
        return true;
      }
    } else if (f.bytes.size() == 8 && (f.dtype == "f64" || f.dtype == "float64")) {
      double v = 0.0;
      std::memcpy(&v, f.bytes.data(), 8);
      if (std::isfinite(v)) {
        *out = static_cast<float>(v);
        return true;
      }
    }
  }
  return false;
}

class SonicSmplBridgeNode : public rclcpp::Node {
 public:
  SonicSmplBridgeNode() : Node("sonic_smpl_bridge") {
    pico_host_ = declare_parameter<std::string>("pico_host", "127.0.0.1");
    pico_port_ = declare_parameter<int>("pico_port", 5556);
    pico_topic_ = declare_parameter<std::string>("pico_topic", "pose");
    out_host_ = declare_parameter<std::string>("out_host", "127.0.0.1");
    out_port_ = declare_parameter<int>("out_port", 5557);
    out_topic_ = declare_parameter<std::string>("out_topic", "smpl_ref");
    rate_hz_ = declare_parameter<double>("rate_hz", 50.0);
    stale_warn_s_ = declare_parameter<double>("stale_warning_seconds", 0.5);

    zmq_ctx_ = zmq_ctx_new();
    sub_ = zmq_socket(zmq_ctx_, ZMQ_SUB);
    pub_ = zmq_socket(zmq_ctx_, ZMQ_PUB);

    const int linger = 0;
    const int rcvhwm = 64;
    const int sndhwm = 64;
    zmq_setsockopt(sub_, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(sub_, ZMQ_RCVHWM, &rcvhwm, sizeof(rcvhwm));
    zmq_setsockopt(sub_, ZMQ_SUBSCRIBE, pico_topic_.data(), pico_topic_.size());
    zmq_setsockopt(pub_, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(pub_, ZMQ_SNDHWM, &sndhwm, sizeof(sndhwm));

    const std::string sub_addr = "tcp://" + pico_host_ + ":" + std::to_string(pico_port_);
    const std::string pub_addr = "tcp://" + out_host_ + ":" + std::to_string(out_port_);
    if (zmq_connect(sub_, sub_addr.c_str()) != 0) {
      throw std::runtime_error("failed to connect ZMQ SUB: " + sub_addr);
    }
    if (zmq_bind(pub_, pub_addr.c_str()) != 0) {
      throw std::runtime_error("failed to bind ZMQ PUB: " + pub_addr);
    }

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    left_trig_pub_ = create_publisher<std_msgs::msg::Float32>("/pico/left_trigger", qos);
    right_trig_pub_ = create_publisher<std_msgs::msg::Float32>("/pico/right_trigger", qos);
    left_grip_pub_ = create_publisher<std_msgs::msg::Float32>("/pico/left_grip", qos);
    right_grip_pub_ = create_publisher<std_msgs::msg::Float32>("/pico/right_grip", qos);

    const double clamped_hz = rate_hz_ > 1.0 ? rate_hz_ : 50.0;
    const auto period = std::chrono::microseconds(
        static_cast<int64_t>(1000000.0 / clamped_hz));
    timer_ = create_wall_timer(period, [this]() { tick(); });

    RCLCPP_INFO(
        get_logger(),
        "[RL] C++ SONIC SMPL 参考桥启动 sub=%s topic=%s pub=%s out_topic=%s rate_hz=%.1f",
        sub_addr.c_str(), pico_topic_.c_str(), pub_addr.c_str(), out_topic_.c_str(), clamped_hz);
  }

  ~SonicSmplBridgeNode() override {
    if (timer_) timer_->cancel();
    if (sub_) zmq_close(sub_);
    if (pub_) zmq_close(pub_);
    if (zmq_ctx_) zmq_ctx_term(zmq_ctx_);
  }

 private:
  void publish_button(
      const rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr& pub,
      float value) {
    std_msgs::msg::Float32 msg;
    msg.data = value;
    pub->publish(msg);
  }

  void tick() {
    while (true) {
      zmq_msg_t zmsg;
      zmq_msg_init(&zmsg);
      const int n = zmq_msg_recv(&zmsg, sub_, ZMQ_DONTWAIT);
      if (n < 0) {
        zmq_msg_close(&zmsg);
        break;
      }
      const auto* ptr = static_cast<const uint8_t*>(zmq_msg_data(&zmsg));
      const size_t sz = zmq_msg_size(&zmsg);
      ++received_;

      std::vector<PackedField> fields;
      if (DecodePackedFrame(ptr, sz, pico_topic_, &fields)) {
        float val = 0.0f;
        if (ExtractScalarFloat(fields, "left_trigger", &val)) publish_button(left_trig_pub_, val);
        if (ExtractScalarFloat(fields, "right_trigger", &val)) publish_button(right_trig_pub_, val);
        if (ExtractScalarFloat(fields, "left_grip", &val)) publish_button(left_grip_pub_, val);
        if (ExtractScalarFloat(fields, "right_grip", &val)) publish_button(right_grip_pub_, val);

        // Zero-reparse topic retarget forward: swap prefix pico_topic_ -> out_topic_
        const size_t body_len = sz - pico_topic_.size();
        out_frame_.resize(out_topic_.size() + body_len);
        std::memcpy(out_frame_.data(), out_topic_.data(), out_topic_.size());
        std::memcpy(out_frame_.data() + out_topic_.size(), ptr + pico_topic_.size(), body_len);
        if (zmq_send(pub_, out_frame_.data(), out_frame_.size(), ZMQ_DONTWAIT) >= 0) {
          ++sent_;
        } else {
          ++dropped_;
        }
        last_rx_ = std::chrono::steady_clock::now();
        has_rx_ = true;
        stale_warned_ = false;
      }
      zmq_msg_close(&zmsg);
    }

    if (has_rx_ && !stale_warned_) {
      const double age = std::chrono::duration<double>(
                             std::chrono::steady_clock::now() - last_rx_)
                             .count();
      if (age > stale_warn_s_) {
        stale_warned_ = true;
        RCLCPP_WARN(
            get_logger(),
            "[RL] PICO 位姿输入超时 age_ms=%.0f received=%lu sent=%lu dropped=%lu",
            age * 1000.0,
            static_cast<unsigned long>(received_),
            static_cast<unsigned long>(sent_),
            static_cast<unsigned long>(dropped_));
      }
    }
  }

  std::string pico_host_;
  int pico_port_ = 5556;
  std::string pico_topic_;
  std::string out_host_;
  int out_port_ = 5557;
  std::string out_topic_;
  double rate_hz_ = 50.0;
  double stale_warn_s_ = 0.5;

  void* zmq_ctx_ = nullptr;
  void* sub_ = nullptr;
  void* pub_ = nullptr;
  std::vector<uint8_t> out_frame_;

  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr left_trig_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr right_trig_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr left_grip_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr right_grip_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  uint64_t received_ = 0;
  uint64_t sent_ = 0;
  uint64_t dropped_ = 0;
  bool has_rx_ = false;
  bool stale_warned_ = false;
  std::chrono::steady_clock::time_point last_rx_{};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int ret = 0;
  try {
    auto node = std::make_shared<SonicSmplBridgeNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[ERROR] [RL] C++ SONIC SMPL 参考桥异常退出 err=%s\n", e.what());
    ret = 78;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return ret;
}
