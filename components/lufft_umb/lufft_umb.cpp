#include "lufft_umb.h"

#include <cmath>
#include <cstring>

#include "esphome/core/application.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::lufft_umb {

ESPHOME_LOG_TAG(TAG, "lufft_umb");

static constexpr uint8_t SOH = 0x01;
static constexpr uint8_t STX = 0x02;
static constexpr uint8_t ETX = 0x03;
static constexpr uint8_t EOT = 0x04;
static constexpr uint8_t HEADER_VERSION = 0x10;
static constexpr uint8_t CMD_MULTI_CHANNEL = 0x2F;
static constexpr uint8_t CMD_VERSION = 0x10;
static constexpr uint8_t STATUS_OK = 0x00;
static constexpr uint8_t MAX_ATTEMPTS = 3;
static constexpr uint32_t RESPONSE_TIMEOUT_MS = 800;
static constexpr uint16_t CRC_INIT = 0xFFFF;
static constexpr uint16_t CRC_POLY = 0x8408;

void LufftUmbComponent::add_channel(uint16_t channel) {
  if (this->find_channel_(channel) != nullptr)
    return;
  if (this->channel_count_ >= MAX_CHANNELS) {
    ESP_LOGE(TAG, "Too many UMB channels, max is %u", MAX_CHANNELS);
    return;
  }
  this->channels_[this->channel_count_++].channel = channel;
}

void LufftUmbComponent::add_sensor_channel(uint16_t channel, sensor::Sensor *sensor) {
  this->add_channel(channel);
  if (ChannelBinding *binding = this->find_channel_(channel))
    binding->sensor = sensor;
}

void LufftUmbComponent::setup() {
  this->disable_loop();
  if (this->state_ != State::STATE_IDLE)
    this->enable_loop();
}

void LufftUmbComponent::update() {
  if (this->state_ != State::STATE_IDLE) {
    ESP_LOGV(TAG, "Previous request not finished, skipping update");
    return;
  }
  if (this->channel_count_ == 0) {
    ESP_LOGW(TAG, "No UMB channels configured");
    return;
  }
  this->attempt_ = 0;
  this->channel_index_ = 0;
  this->poll_ok_ = false;
  this->state_ = State::STATE_REQUEST_DUE;
  this->enable_loop();
}

void LufftUmbComponent::loop() {
  const uint32_t now = App.get_loop_component_start_time();
  if (this->state_ == State::STATE_REQUEST_DUE) {
    this->send_request_(now);
    return;
  }
  if (this->state_ != State::STATE_AWAITING_ANSWER)
    return;

  this->frame_ok_ = false;
  this->read_frames(this->reader_, [this](const uint8_t *frame, size_t len) {
    if (this->handle_frame_(frame, len)) {
      this->frame_ok_ = true;
      return true;
    }
    return false;
  }, now, this->last_rx_ms_);

  if (this->frame_ok_) {
    if (this->state_ == State::STATE_REQUEST_DUE)
      return;
    this->finish_request_(this->poll_ok_);
    return;
  }
  if (now - this->request_sent_ms_ >= RESPONSE_TIMEOUT_MS) {
    if (this->attempt_ < MAX_ATTEMPTS) {
      ESP_LOGW(TAG, "No valid UMB reply, retry %u/%u", this->attempt_, MAX_ATTEMPTS);
      this->state_ = State::STATE_REQUEST_DUE;
      return;
    }
    ESP_LOGW(TAG, "UMB request timed out");
    if (!this->use_multi_channel_) {
      this->publish_channel_(this->channels_[this->channel_index_].channel, NAN);
      this->advance_channel_();
      if (this->state_ != State::STATE_REQUEST_DUE)
        this->finish_request_(this->poll_ok_);
      return;
    }
    this->finish_request_(false);
  }
}

void LufftUmbComponent::send_request_(uint32_t now) {
  this->discard_available();
  this->reader_.drop_kept();

  uint8_t frame[64];
  size_t i = 0;
  frame[i++] = SOH;
  frame[i++] = HEADER_VERSION;
  frame[i++] = this->device_address_ & 0xFF;
  frame[i++] = this->device_address_ >> 8;
  frame[i++] = MASTER_ADDRESS & 0xFF;
  frame[i++] = MASTER_ADDRESS >> 8;
  if (this->use_multi_channel_) {
    const uint8_t payload_len = static_cast<uint8_t>(3 + (this->channel_count_ * 2));
    frame[i++] = payload_len;
    frame[i++] = STX;
    frame[i++] = CMD_MULTI_CHANNEL;
    frame[i++] = CMD_VERSION;
    frame[i++] = this->channel_count_;
    for (uint8_t n = 0; n < this->channel_count_; n++) {
      frame[i++] = this->channels_[n].channel & 0xFF;
      frame[i++] = this->channels_[n].channel >> 8;
    }
  } else {
    const uint16_t channel = this->channels_[this->channel_index_].channel;
    frame[i++] = 4;
    frame[i++] = STX;
    frame[i++] = CMD_ONLINE;
    frame[i++] = CMD_VERSION;
    frame[i++] = channel & 0xFF;
    frame[i++] = channel >> 8;
  }
  frame[i++] = ETX;
  const uint16_t crc = crc16(frame, i, CRC_INIT, CRC_POLY);
  frame[i++] = crc & 0xFF;
  frame[i++] = crc >> 8;
  frame[i++] = EOT;

  ESP_LOGV_HEX(TAG, frame, i, sizeof(frame), "UMB request: %s");
  this->write_array(frame, i);
  this->flush();
  this->attempt_++;
  this->request_sent_ms_ = now;
  this->last_rx_ms_ = now;
  this->state_ = State::STATE_AWAITING_ANSWER;
}

bool LufftUmbComponent::handle_frame_(const uint8_t *frame, size_t len) {
  if (len < 12)
    return false;
  const uint8_t payload_len = frame[6];
  if (payload_len < 2 || len != static_cast<size_t>(12 + payload_len))
    return false;
  if (frame[1] != HEADER_VERSION || frame[7] != STX || frame[8 + payload_len] != ETX || frame[len - 1] != EOT)
    return false;

  const uint16_t crc_rx = frame[9 + payload_len] | (static_cast<uint16_t>(frame[10 + payload_len]) << 8);
  const uint16_t crc_calc = crc16(frame, 9 + payload_len, CRC_INIT, CRC_POLY);
  if (crc_rx != crc_calc) {
    ESP_LOGW(TAG, "UMB CRC mismatch: got %04X, calculated %04X", crc_rx, crc_calc);
    return false;
  }

  const uint16_t to = frame[2] | (static_cast<uint16_t>(frame[3]) << 8);
  const uint16_t from = frame[4] | (static_cast<uint16_t>(frame[5]) << 8);
  if (to != MASTER_ADDRESS || from != this->device_address_) {
    ESP_LOGV(TAG, "Ignoring UMB frame from %04X to %04X", from, to);
    return false;
  }

  ESP_LOGV_HEX(TAG, frame, len, MAX_FRAME_SIZE, "UMB reply: %s");
  const uint8_t *payload = frame + 8;
  if (payload_len >= 3 && payload[0] == CMD_MULTI_CHANNEL && payload[2] == STATUS_UNKNOWN_CMD) {
    this->start_single_channel_fallback_();
    return true;
  }
  if (payload[0] == CMD_MULTI_CHANNEL)
    return this->parse_multichannel_(payload, payload_len);
  if (payload[0] == CMD_ONLINE)
    return this->parse_online_(payload, payload_len);
  return false;
}

bool LufftUmbComponent::parse_multichannel_(const uint8_t *payload, size_t len) {
  if (len < 4 || payload[0] != CMD_MULTI_CHANNEL || payload[1] != CMD_VERSION)
    return false;
  if (payload[2] != STATUS_OK) {
    ESP_LOGW(TAG, "UMB command status %u", payload[2]);
    return false;
  }

  const uint8_t count = payload[3];
  size_t pos = 4;
  uint8_t published = 0;
  for (uint8_t n = 0; n < count; n++) {
    if (pos >= len)
      return false;
    const uint8_t sub_len = payload[pos++];
    if (pos + sub_len > len || sub_len < 3)
      return false;
    const uint8_t *sub = payload + pos;
    pos += sub_len;

    const uint8_t status = sub[0];
    const uint16_t channel = sub[1] | (static_cast<uint16_t>(sub[2]) << 8);
    if (status != STATUS_OK) {
      ESP_LOGW(TAG, "Channel %u status %u", channel, status);
      this->publish_channel_(channel, NAN);
      continue;
    }
    if (sub_len < 4) {
      ESP_LOGW(TAG, "Channel %u reply is missing a value", channel);
      this->publish_channel_(channel, NAN);
      continue;
    }
    const uint8_t type = sub[3];

    const uint8_t size = value_size_(type);
    if (size == 0 || sub_len < static_cast<uint8_t>(4 + size)) {
      ESP_LOGW(TAG, "Channel %u has unsupported type %u", channel, type);
      this->publish_channel_(channel, NAN);
      continue;
    }

    float value = NAN;
    if (!decode_value_(type, sub + 4, size, &value) || !std::isfinite(value)) {
      ESP_LOGW(TAG, "Channel %u value could not be decoded", channel);
      this->publish_channel_(channel, NAN);
      continue;
    }
    this->publish_channel_(channel, value);
    published++;
  }
  ESP_LOGV(TAG, "Published %u of %u channels", published, count);
  this->poll_ok_ = true;
  return true;
}

bool LufftUmbComponent::parse_online_(const uint8_t *payload, size_t len) {
  if (len < 3 || payload[0] != CMD_ONLINE || payload[1] != CMD_VERSION)
    return false;

  const uint16_t requested = this->channels_[this->channel_index_].channel;
  if (payload[2] != STATUS_OK) {
    ESP_LOGW(TAG, "Channel %u status %u", requested, payload[2]);
    this->publish_channel_(requested, NAN);
    this->advance_channel_();
    return true;
  }
  if (len < 8)
    return false;

  const uint16_t channel = payload[3] | (static_cast<uint16_t>(payload[4]) << 8);
  const uint8_t type = payload[5];
  const uint8_t size = value_size_(type);
  if (channel != requested || size == 0 || len < static_cast<size_t>(6 + size)) {
    ESP_LOGW(TAG, "Channel %u reply could not be decoded", requested);
    this->publish_channel_(requested, NAN);
    this->advance_channel_();
    return true;
  }

  float value = NAN;
  if (!decode_value_(type, payload + 6, size, &value) || !std::isfinite(value)) {
    ESP_LOGW(TAG, "Channel %u value could not be decoded", requested);
    this->publish_channel_(requested, NAN);
    this->advance_channel_();
    return true;
  }
  this->publish_channel_(channel, value);
  this->poll_ok_ = true;
  this->advance_channel_();
  return true;
}

void LufftUmbComponent::start_single_channel_fallback_() {
  ESP_LOGW(TAG, "Station rejected multi-channel request, switching to single-channel polling");
  this->use_multi_channel_ = false;
  this->channel_index_ = 0;
  this->attempt_ = 0;
  this->poll_ok_ = false;
  this->state_ = State::STATE_REQUEST_DUE;
}

void LufftUmbComponent::advance_channel_() {
  this->attempt_ = 0;
  if (this->channel_index_ + 1 < this->channel_count_) {
    this->channel_index_++;
    this->state_ = State::STATE_REQUEST_DUE;
  }
}

void LufftUmbComponent::publish_channel_(uint16_t channel, float value) {
  if (ChannelBinding *binding = this->find_channel_(channel); binding != nullptr && binding->sensor != nullptr)
    binding->sensor->publish_state(value);

  if (channel == PRECIPITATION_TYPE_CHANNEL && this->precipitation_type_text_sensor_ != nullptr) {
    if (std::isnan(value)) {
      this->precipitation_type_text_sensor_->publish_state("unavailable");
    } else {
      this->precipitation_type_text_sensor_->publish_state(precipitation_type_name_(static_cast<uint8_t>(value)));
    }
  }

  if (!std::isnan(value)) {
    ESP_LOGV(TAG, "Channel %u = %.3f", channel, value);
  }
}

void LufftUmbComponent::publish_unavailable_() {
  for (uint8_t n = 0; n < this->channel_count_; n++)
    this->publish_channel_(this->channels_[n].channel, NAN);
}

void LufftUmbComponent::finish_request_(bool success) {
  this->disable_loop();
  this->state_ = State::STATE_IDLE;
  if (!success)
    this->publish_unavailable_();
  if (this->online_binary_sensor_ != nullptr)
    this->online_binary_sensor_->publish_state(success);
  this->status_comm_result(success);
}

ChannelBinding *LufftUmbComponent::find_channel_(uint16_t channel) {
  for (uint8_t n = 0; n < this->channel_count_; n++) {
    if (this->channels_[n].channel == channel)
      return &this->channels_[n];
  }
  return nullptr;
}

uint8_t LufftUmbComponent::value_size_(uint8_t type) {
  switch (type) {
    case 0x10:
    case 0x11:
      return 1;
    case 0x12:
    case 0x13:
      return 2;
    case 0x14:
    case 0x15:
    case 0x16:
      return 4;
    case 0x17:
      return 8;
    default:
      return 0;
  }
}

bool LufftUmbComponent::decode_value_(uint8_t type, const uint8_t *data, size_t len, float *value) {
  switch (type) {
    case 0x10:
      *value = data[0];
      return len >= 1;
    case 0x11:
      *value = static_cast<int8_t>(data[0]);
      return len >= 1;
    case 0x12:
      *value = data[0] | (static_cast<uint16_t>(data[1]) << 8);
      return len >= 2;
    case 0x13:
      *value = static_cast<int16_t>(data[0] | (static_cast<uint16_t>(data[1]) << 8));
      return len >= 2;
    case 0x14: {
      const uint32_t raw = data[0] | (static_cast<uint32_t>(data[1]) << 8) | (static_cast<uint32_t>(data[2]) << 16) |
                           (static_cast<uint32_t>(data[3]) << 24);
      *value = static_cast<float>(raw);
      return len >= 4;
    }
    case 0x15: {
      const uint32_t raw = data[0] | (static_cast<uint32_t>(data[1]) << 8) | (static_cast<uint32_t>(data[2]) << 16) |
                           (static_cast<uint32_t>(data[3]) << 24);
      *value = static_cast<float>(static_cast<int32_t>(raw));
      return len >= 4;
    }
    case 0x16: {
      uint32_t raw = data[0] | (static_cast<uint32_t>(data[1]) << 8) | (static_cast<uint32_t>(data[2]) << 16) |
                     (static_cast<uint32_t>(data[3]) << 24);
      memcpy(value, &raw, sizeof(float));
      return len >= 4;
    }
    case 0x17: {
      uint64_t raw = 0;
      for (uint8_t i = 0; i < 8; i++)
        raw |= static_cast<uint64_t>(data[i]) << (8 * i);
      double decoded = 0;
      memcpy(&decoded, &raw, sizeof(double));
      *value = static_cast<float>(decoded);
      return len >= 8;
    }
    default:
      return false;
  }
}

const char *LufftUmbComponent::precipitation_type_name_(uint8_t code) {
  switch (code) {
    case 0:
      return "none";
    case 40:
      return "unspecified";
    case 60:
      return "rain";
    case 67:
      return "freezing rain";
    case 69:
      return "sleet";
    case 70:
      return "snow";
    case 90:
      return "hail";
    default:
      return "unknown";
  }
}

void LufftUmbComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "Lufft UMB:");
  ESP_LOGCONFIG(TAG, "  Device address: 0x%04X", this->device_address_);
  ESP_LOGCONFIG(TAG, "  Channels: %u", this->channel_count_);
  LOG_UPDATE_INTERVAL(this);
  for (uint8_t n = 0; n < this->channel_count_; n++) {
    if (this->channels_[n].sensor != nullptr)
      LOG_SENSOR("  ", "Channel", this->channels_[n].sensor);
  }
  LOG_TEXT_SENSOR("  ", "Precipitation type", this->precipitation_type_text_sensor_);
  LOG_BINARY_SENSOR("  ", "Online", this->online_binary_sensor_);
}

}  // namespace esphome::lufft_umb
