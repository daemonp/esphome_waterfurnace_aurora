// Minimal ESPHome Number mock for unit testing
#pragma once
#include <cmath>

namespace esphome {
namespace number {

class Number {
 public:
  void publish_state(float state) {
    this->state = state;
    this->has_state_ = true;
    this->publish_count_++;
  }

  bool has_state() const { return this->has_state_; }

  float state{NAN};
  bool has_state_{false};
  int publish_count_{0};

 protected:
  virtual void control(float value) = 0;
};

}  // namespace number
}  // namespace esphome
