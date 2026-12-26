#pragma once

#include <array>
#include <cstdint>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "esphome/core/frame_reader.h"

namespace esphome::lufft_umb {

static constexpr uint8_t MAX_CHANNELS = 20;
static constexpr uint16_t MAX_FRAME_SIZE = 255;
static constexpr uint16_t MASTER_ADDRESS = 0xF001;
static constexpr uint16_t PRECIPITATION_TYPE_CHANNEL = 700;
static constexpr uint8_t CMD_ONLINE = 0x23;
static constexpr uint8_t STATUS_UNKNOWN_CMD = 0x10;

using UmbFrame =
    FrameFormat<FrameHeader<0x01>, PayloadLengthU8<LengthField{.offset = 6, .payload_at = 8, .trailer = 4}>>;

struct ChannelBinding {
  uint16_t channel{0};
  sensor::Sensor *sensor{nullptr};
};

class LufftUmbComponent final : public PollingComponent, public uart::UARTDevice {
 public:
  void setup() override;
  void dump_config() override;
  void loop() override;
  void update() override;

  void set_device_address(uint16_t address) { this->device_address_ = address; }
  void add_channel(uint16_t channel);
  void add_sensor_channel(uint16_t channel, sensor::Sensor *sensor);
  void set_precipitation_type_text_sensor(text_sensor::TextSensor *sensor) {
    this->precipitation_type_text_sensor_ = sensor;
  }
  void set_online_binary_sensor(binary_sensor::BinarySensor *sensor) { this->online_binary_sensor_ = sensor; }

 protected:
  enum class State : uint8_t {
    STATE_IDLE,
    STATE_REQUEST_DUE,
    STATE_AWAITING_ANSWER,
  };

  void send_request_(uint32_t now);
  void finish_request_(bool success);
  bool handle_frame_(const uint8_t *frame, size_t len);
  bool parse_multichannel_(const uint8_t *payload, size_t len);
  bool parse_online_(const uint8_t *payload, size_t len);
  void start_single_channel_fallback_();
  void advance_channel_();
  void publish_channel_(uint16_t channel, float value);
  void publish_unavailable_();
  ChannelBinding *find_channel_(uint16_t channel);
  static bool decode_value_(uint8_t type, const uint8_t *data, size_t len, float *value);
  static const char *precipitation_type_name_(uint8_t code);
  static uint8_t value_size_(uint8_t type);

  uint16_t device_address_{0x7001};
  std::array<ChannelBinding, MAX_CHANNELS> channels_{};
  uint8_t channel_count_{0};
  text_sensor::TextSensor *precipitation_type_text_sensor_{nullptr};
  binary_sensor::BinarySensor *online_binary_sensor_{nullptr};
  LengthFrameReader<MAX_FRAME_SIZE, UmbFrame> reader_;
  State state_{State::STATE_IDLE};
  uint32_t request_sent_ms_{0};
  uint32_t last_rx_ms_{0};
  uint8_t attempt_{0};
  uint8_t channel_index_{0};
  bool frame_ok_{false};
  bool use_multi_channel_{true};
  bool poll_ok_{false};
};

}  // namespace esphome::lufft_umb
