// Bins event-camera packets into fixed windows of sensor time and publishes one
// image per window, so a frame viewer (web_video_server, rqt) can show the event
// stream. The default window is 1/30 s: the event camera's equivalent of 30 Hz.
//
// A pixel takes the colour of the last event it saw in the window: white for ON
// (brighter), blue for OFF (darker), dark where nothing changed.
//
// Decoding costs CPU in proportion to the event rate, so the node subscribes to
// the events only while something subscribes to the image.

#include <event_camera_codecs/decoder_factory.h>
#include <event_camera_msgs/msg/event_packet.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float32.hpp>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using event_camera_msgs::msg::EventPacket;
using sensor_msgs::msg::Image;
using std_msgs::msg::Float32;

namespace
{
constexpr uint8_t kBackground[3] = {30, 37, 52};
constexpr uint8_t kColor[2][3] = {{64, 126, 201}, {255, 255, 255}};  // OFF, ON
// A step in sensor time larger than this (either way) restarts the windows.
constexpr uint64_t kResyncNs = 1000000000ULL;
}  // namespace

class EventFrameNode final : public rclcpp::Node, public event_camera_codecs::EventProcessor
{
public:
  EventFrameNode() : Node("event_frame_node")
  {
    const double fps = declare_parameter("fps", 30.0);
    if (!(fps > 0.0)) {
      throw std::invalid_argument("fps must be positive");
    }
    period_ns_ = static_cast<uint64_t>(1e9 / fps);
    events_topic_ = declare_parameter("events_topic", std::string("/event_camera/events"));
    // Reliable, so web_video_server's default subscription matches.
    image_pub_ = create_publisher<Image>(
      declare_parameter("image_topic", std::string("/event_camera/image")), rclcpp::QoS(2));
    rate_pub_ = create_publisher<Float32>(
      declare_parameter("rate_topic", std::string("/event_camera/event_rate")), rclcpp::QoS(1));
    last_tick_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { tick(); });
    RCLCPP_INFO(
      get_logger(), "binning %s into %.1f Hz frames; idle until the image is viewed",
      events_topic_.c_str(), fps);
  }

  // ---- event_camera_codecs::EventProcessor ----
  void eventCD(uint64_t t, uint16_t x, uint16_t y, uint8_t polarity) override
  {
    // Unsigned: also true when t is before the open window.
    if (t - bin_start_ >= period_ns_) {
      advance(t);
    }
    if (x < width_ && y < height_) {
      uint8_t * px = &frame_[3u * (static_cast<size_t>(y) * width_ + x)];
      const uint8_t * c = kColor[polarity & 1];
      px[0] = c[0];
      px[1] = c[1];
      px[2] = c[2];
    }
    ++events_;
  }
  bool eventExtTrigger(uint64_t, uint8_t, uint8_t) override { return true; }
  void finished() override {}
  void rawData(const char *, size_t) override {}

private:
  void tick()
  {
    const bool wanted = image_pub_->get_subscription_count() > 0;
    if (wanted && !sub_) {
      started_ = false;
      sub_ = create_subscription<EventPacket>(
        events_topic_, rclcpp::QoS(100).best_effort(),
        [this](EventPacket::ConstSharedPtr msg) { onPacket(*msg); });
      RCLCPP_INFO(get_logger(), "image has a viewer: decoding events");
    } else if (!wanted && sub_) {
      sub_.reset();
      RCLCPP_INFO(get_logger(), "no viewer: idle");
    }
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - last_tick_).count();
    if (sub_ && dt > 0.0) {
      Float32 rate;
      rate.data = static_cast<float>(events_ / dt);
      rate_pub_->publish(rate);
    }
    events_ = 0;
    last_tick_ = now;
  }

  void onPacket(const EventPacket & msg)
  {
    if (msg.width != width_ || msg.height != height_) {
      width_ = msg.width;
      height_ = msg.height;
      background_.resize(3u * static_cast<size_t>(width_) * height_);
      for (size_t i = 0; i < background_.size(); i += 3) {
        background_[i] = kBackground[0];
        background_[i + 1] = kBackground[1];
        background_[i + 2] = kBackground[2];
      }
      frame_ = background_;
      started_ = false;
    }
    auto * decoder = factory_.getInstance(msg);
    if (!decoder) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "no decoder for encoding '%s'", msg.encoding.c_str());
      return;
    }
    stamp_ = msg.header.stamp;
    frame_id_ = msg.header.frame_id;
    decoder->decode(msg, this);
  }

  // Sensor time t fell outside the open window [bin_start_, bin_start_ + period).
  void advance(uint64_t t)
  {
    if (!started_) {
      started_ = true;
      frame_ = background_;
      bin_start_ = t;
      return;
    }
    if (t < bin_start_) {
      // A slightly late event stays in the open window. A large step back means
      // the camera restarted its clock.
      if (bin_start_ - t > kResyncNs) {
        frame_ = background_;
        bin_start_ = t;
      }
      return;
    }
    const uint64_t windows = (t - bin_start_) / period_ns_;
    publishFrame();
    if ((t - bin_start_) > kResyncNs) {
      bin_start_ = t;  // a gap in the stream: start again here
      return;
    }
    for (uint64_t i = 1; i < windows; ++i) {
      publishFrame();  // windows with no events are still frames
    }
    bin_start_ += windows * period_ns_;
  }

  void publishFrame()
  {
    auto img = std::make_unique<Image>();
    img->header.stamp = stamp_;
    img->header.frame_id = frame_id_;
    img->height = height_;
    img->width = width_;
    img->encoding = "rgb8";
    img->is_bigendian = false;
    img->step = 3u * width_;
    img->data.swap(frame_);
    frame_ = background_;
    image_pub_->publish(std::move(img));
  }

  event_camera_codecs::DecoderFactory<EventPacket, EventFrameNode> factory_;
  rclcpp::Subscription<EventPacket>::SharedPtr sub_;
  rclcpp::Publisher<Image>::SharedPtr image_pub_;
  rclcpp::Publisher<Float32>::SharedPtr rate_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string events_topic_;
  std::string frame_id_;
  builtin_interfaces::msg::Time stamp_;
  std::vector<uint8_t> frame_;
  std::vector<uint8_t> background_;
  uint32_t width_{0};
  uint32_t height_{0};
  uint64_t period_ns_{0};
  uint64_t bin_start_{0};
  uint64_t events_{0};
  bool started_{false};
  std::chrono::steady_clock::time_point last_tick_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EventFrameNode>());
  rclcpp::shutdown();
  return 0;
}
