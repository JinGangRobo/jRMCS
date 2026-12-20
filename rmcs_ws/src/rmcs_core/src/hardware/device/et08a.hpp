#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>

#include <eigen3/Eigen/Core>
#include <rmcs_msgs/switch.hpp>

namespace rmcs_core::hardware::device {

class Et08a {
 public:
  using Clock = std::chrono::steady_clock;
  static constexpr auto kFreshTimeout = std::chrono::milliseconds(100);

  // Right X/Y, left X/Y, SB, SC, SA, SD.
  static constexpr std::array<std::int64_t, 8> kDefaultChannels = {2, -1, 3, -4,
                                                                   5, 6,  7, 8};

  struct Status {
    Eigen::Vector2d joystick_right = Eigen::Vector2d::Zero();
    Eigen::Vector2d joystick_left = Eigen::Vector2d::Zero();
    rmcs_msgs::Switch switch_right = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Switch switch_left = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Switch switch_sa = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Switch switch_sd = rmcs_msgs::Switch::UNKNOWN;
    bool valid = false;
  };

  explicit Et08a(std::span<const std::int64_t> channels = kDefaultChannels) {
    if (channels.size() != channels_.size() &&
        channels.size() != channels_.size() - 1) {
      throw std::invalid_argument(
          "et08a_channels must contain seven or eight signed channel numbers");
    }

    std::array<bool, kDefaultChannels.size()> used{};
    for (std::size_t i = 0; i < channels.size(); ++i) {
      const auto channel = channels[i];
      if (channel < -8 || channel > 8 || channel == 0) {
        throw std::invalid_argument("et08a_channels must use CH1 through CH8");
      }
      const auto index = static_cast<std::size_t>(std::abs(channel) - 1);
      if (used[index]) {
        throw std::invalid_argument(
            "et08a_channels must use distinct channels");
      }
      used[index] = true;
      channels_[i] = {.index = index, .direction = channel < 0 ? -1.0 : 1.0};
    }
    if (channels.size() < channels_.size()) {
      // A seven-channel map has one unused channel for SD.
      const auto unused = std::find(used.begin(), used.end(), false);
      channels_.back() = {
          .index = static_cast<std::size_t>(unused - used.begin()),
          .direction = 1.0};
    }
  }

  void store_status(std::span<const std::byte> bytes, bool idle_delimited,
                    Clock::time_point now = Clock::now()) {
    if (frame_size_ != 0 && now - last_chunk_at_ >= kFreshTimeout) {
      frame_size_ = 0;
    }

    if (!bytes.empty()) {
      const auto appended = bytes.last(std::min(bytes.size(), frame_.size()));
      const auto retained =
          std::min(frame_size_, frame_.size() - appended.size());
      std::memmove(frame_.data(), frame_.data() + (frame_size_ - retained),
                   retained);
      std::copy(appended.begin(), appended.end(), frame_.data() + retained);
      frame_size_ = retained + appended.size();
      last_chunk_at_ = now;
    }
    if (idle_delimited) {
      if (frame_size_ == frame_.size()) {
        store_frame(last_chunk_at_);
      }
      frame_size_ = 0;
    }
  }

  Status status(Clock::time_point now = Clock::now()) const {
    const std::scoped_lock lock(status_mutex_);
    if (!last_frame_at_ || now - *last_frame_at_ >= kFreshTimeout) {
      return {};
    }
    return status_;
  }

 private:
  static constexpr std::byte kHeader{0x0f};
  static constexpr std::size_t kFrameSize = 25;

  struct Channel {
    std::size_t index;
    double direction;
  };

  void store_frame(Clock::time_point now) {
      const auto flags = std::to_integer<unsigned int>(frame_[kFrameSize - 2]);
      if (frame_.front() != kHeader || frame_.back() != std::byte{0x00} || (flags & 0xf0) != 0) {
          return;
      }

      constexpr unsigned int kFrameLost = 0x04;
      constexpr unsigned int kFailsafe = 0x08;
      if ((flags & kFailsafe) != 0) {
          const std::scoped_lock lock(status_mutex_);
          status_ = {};
          last_frame_at_ = now;
          return;
      }
      if ((flags & kFrameLost) != 0) {
          // Ignore isolated frame-lost flags without refreshing timestamp;
          // sustained loss still trips kFreshTimeout (100 ms) and disables output.
          return;
      }

      Status status;
      status.joystick_right = {stick_axis(0), stick_axis(1)};
      status.joystick_left = {stick_axis(2), stick_axis(3)};
      status.switch_right = to_switch(channel_value(4));
      status.switch_left = to_switch(channel_value(5));
      status.switch_sa = to_switch(channel_value(6), rmcs_msgs::Switch::UNKNOWN);
      status.switch_sd = to_switch(channel_value(7), rmcs_msgs::Switch::UNKNOWN);
      status.valid = true;

      const std::scoped_lock lock(status_mutex_);
      status_ = status;
      last_frame_at_ = now;
  }

  double channel_value(std::size_t control) const {
    const auto [index, direction] = channels_[control];
    const auto bit = index * 11;
    const auto byte = 1 + bit / 8;
    const auto word = std::to_integer<unsigned int>(frame_[byte]) |
                      (std::to_integer<unsigned int>(frame_[byte + 1]) << 8) |
                      (std::to_integer<unsigned int>(frame_[byte + 2]) << 16);
    const auto raw = static_cast<int>((word >> (bit % 8)) & 0x7ff);
    constexpr int kMinimum = 172;
    constexpr int kCenter = 992;
    constexpr int kMaximum = 1811;
    const double range =
        raw < kCenter ? kCenter - kMinimum : kMaximum - kCenter;
    return direction * std::clamp((raw - kCenter) / range, -1.0, 1.0);
  }

  double stick_axis(std::size_t control) const {
    constexpr double kDeadband = 0.05;
    const auto value = channel_value(control);
    const auto magnitude =
        std::max(0.0, std::abs(value) - kDeadband) / (1.0 - kDeadband);
    return std::copysign(magnitude, value);
  }

  static rmcs_msgs::Switch to_switch(
      double value, rmcs_msgs::Switch center = rmcs_msgs::Switch::MIDDLE) {
    constexpr double kThreshold = 0.5;
    if (value < -kThreshold) {
      return rmcs_msgs::Switch::UP;
    }
    if (value > kThreshold) {
      return rmcs_msgs::Switch::DOWN;
    }
    return center;
  }

  std::array<Channel, kDefaultChannels.size()> channels_{};
  std::array<std::byte, kFrameSize> frame_{};
  std::size_t frame_size_ = 0;
  Clock::time_point last_chunk_at_{};

  mutable std::mutex status_mutex_;
  Status status_;
  std::optional<Clock::time_point> last_frame_at_;
};

}  // namespace rmcs_core::hardware::device
