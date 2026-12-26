#pragma once

#include <array>
#include <cmath>
#include <cstdint>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "esphome/core/frame_reader.h"
#include "esphome/core/preferences.h"

namespace esphome::lufft_umb {

static constexpr uint8_t MAX_CHANNELS = 20;
static constexpr uint16_t MAX_FRAME_SIZE = 255;
static constexpr uint16_t MASTER_ADDRESS = 0xF001;
static constexpr uint16_t PRECIPITATION_TYPE_CHANNEL = 700;
static constexpr uint16_t ABSOLUTE_PRESSURE_CHANNEL = 300;
static constexpr uint16_t RELATIVE_PRESSURE_CHANNEL = 305;
static constexpr uint16_t PRECIPITATION_CHANNEL = 620;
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
  void set_altitude(int16_t altitude) {
    this->altitude_ = altitude;
    this->altitude_configured_ = true;
  }
  void add_channel(uint16_t channel);
  void add_sensor_channel(uint16_t channel, sensor::Sensor *sensor);
  void set_precipitation_type_text_sensor(text_sensor::TextSensor *sensor) {
    this->precipitation_type_text_sensor_ = sensor;
  }
  void set_online_binary_sensor(binary_sensor::BinarySensor *sensor) { this->online_binary_sensor_ = sensor; }
  void set_station_altitude_sensor(sensor::Sensor *sensor) { this->station_altitude_sensor_ = sensor; }
  void set_config_status_text_sensor(text_sensor::TextSensor *sensor) { this->config_status_text_sensor_ = sensor; }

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
  void publish_relative_pressure_();
  float corrected_relative_pressure_() const;
  ChannelBinding *find_channel_(uint16_t channel);
  static bool decode_value_(uint8_t type, const uint8_t *data, size_t len, float *value);
  static const char *precipitation_type_name_(uint8_t code);
  static uint8_t value_size_(uint8_t type);
  static float sea_level_pressure_(float pressure_hpa, float temperature_c, int16_t altitude_m);

  void publish_station_altitude_(int16_t altitude);
  void publish_config_status_(const char *status);
  void restore_precipitation_();
  void save_precipitation_();
  float accumulate_precipitation_(float station_mm);

  struct PrecipitationState {
    uint32_t magic;
    float total_mm;
    float last_station_mm;
  };

  uint16_t device_address_{0x7001};
  std::array<ChannelBinding, MAX_CHANNELS> channels_{};
  uint8_t channel_count_{0};
  text_sensor::TextSensor *precipitation_type_text_sensor_{nullptr};
  binary_sensor::BinarySensor *online_binary_sensor_{nullptr};
  sensor::Sensor *station_altitude_sensor_{nullptr};
  text_sensor::TextSensor *config_status_text_sensor_{nullptr};
  LengthFrameReader<MAX_FRAME_SIZE, UmbFrame> reader_;
  State state_{State::STATE_IDLE};
  uint32_t request_sent_ms_{0};
  uint32_t last_rx_ms_{0};
  uint8_t attempt_{0};
  uint8_t channel_index_{0};
  bool frame_ok_{false};
  bool use_multi_channel_{true};
  bool poll_ok_{false};
  bool altitude_configured_{false};
  bool altitude_published_{false};
  int16_t altitude_{0};
  float last_temperature_{NAN};
  float last_pressure_{NAN};
  float last_relative_pressure_{NAN};
  float precipitation_total_mm_{NAN};
  float last_station_precipitation_mm_{NAN};
  ESPPreferenceObject precipitation_pref_;
};

}  // namespace esphome::lufft_umb
