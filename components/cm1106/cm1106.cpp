#include "cm1106.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <cinttypes>

namespace esphome::cm1106 {

ESPHOME_LOG_TAG(TAG, "cm1106");
static constexpr uint8_t C_M1106_CMD_GET_CO2[4] = {0x11, 0x01, 0x01, 0xED};
static constexpr uint8_t C_M1106_CMD_SET_CO2_CALIB[6] = {0x11, 0x03, 0x03, 0x00, 0x00, 0x00};
static constexpr uint8_t C_M1106_CMD_SET_CO2_CALIB_RESPONSE[4] = {0x16, 0x01, 0x03, 0xE6};
// The factory default ABC calibration cycle differs between CM1106 models, so
// every ABC write applies the configured cycle and baseline explicitly.
static constexpr uint8_t C_M1106_CMD_SET_ABC_STATUS[10] = {0x11, 0x07, 0x10, 0x64, 0x00, 0x0F, 0x01, 0x90, 0x64, 0x00};
static constexpr uint8_t C_M1106_CMD_SET_ABC_STATUS_RESPONSE[4] = {0x16, 0x01, 0x10, 0xD9};

static constexpr uint8_t CM1106_ABC_FLAG_ENABLE = 0x0;
static constexpr uint8_t CM1106_ABC_FLAG_DISABLE = 0x2;
// The datasheet allows roughly three minutes of preheating. After this grace
// period a still-latched preheating bit is treated as stuck (which is the case
// on some CM1106 units) and the valid ppm reading is published anyway.
static constexpr uint32_t CM1106_PREHEAT_GRACE_SECONDS = 300;
uint8_t cm1106_checksum(const uint8_t *response, size_t len) {
  return static_cast<uint8_t>(-sum_bytes(response, len - 1));
}

void CM1106Component::setup() {
  uint8_t response[8] = {0};
  if (!this->cm1106_write_command_(C_M1106_CMD_GET_CO2, sizeof(C_M1106_CMD_GET_CO2), response, sizeof(response))) {
    this->mark_failed(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return;
  }

  if (this->abc_boot_logic_ != CM1106_ABC_NONE) {
    this->abc_set_(this->abc_boot_logic_ == CM1106_ABC_ENABLED);
  }
}

void CM1106Component::update() {
  uint8_t response[8] = {0};
  if (!this->cm1106_write_command_(C_M1106_CMD_GET_CO2, sizeof(C_M1106_CMD_GET_CO2), response, sizeof(response))) {
    ESP_LOGW(TAG, "Reading data failed!");
    this->status_set_warning();
    return;
  }

  if (response[0] != 0x16 || response[1] != 0x05 || response[2] != 0x01) {
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_WARN
    char hex_buf[format_hex_pretty_size(4)];
    ESP_LOGW(TAG, "Unexpected response: %s", format_hex_pretty_to(hex_buf, response, 4, ' '));
#endif
    this->status_set_warning();
    return;
  }

  uint8_t checksum = cm1106_checksum(response, sizeof(response));
  if (response[7] != checksum) {
    ESP_LOGW(TAG, "Checksum doesn't match: 0x%02X!=0x%02X", response[7], checksum);
    this->status_set_warning();
    return;
  }

  const uint16_t ppm = encode_uint16(response[3], response[4]);
  const uint8_t status = response[5];
  // Upstream ESPHome refuses to publish while the preheating bit (bit0) is set.
  // Some CM1106 units (such as the one inside the DAIKIN BRY88AB151K) keep that
  // bit latched forever even though the ppm reading itself is valid and
  // gradually changing. Publish anyway after a bounded grace period so the CO2
  // entity does not stay "unknown" in Home Assistant, and keep warning status
  // so the anomaly is still visible in the device logs.
  if (status & 0x1) {
    const uint32_t uptime_s = millis() / 1000;
    if (uptime_s < CM1106_PREHEAT_GRACE_SECONDS) {
      ESP_LOGW(TAG, "Preheating; CO2=%uppm (%us/%us)", ppm, uptime_s, CM1106_PREHEAT_GRACE_SECONDS);
      this->status_set_warning();
      return;
    }
    ESP_LOGW(TAG, "Preheating bit stuck; CO2=%uppm (publishing after %us grace)", ppm,
             CM1106_PREHEAT_GRACE_SECONDS);
    this->status_set_warning();
  } else {
    if (status) {
      ESP_LOGW(TAG, "Status: %02X", status);
    }
    this->status_clear_warning();
  }

  ESP_LOGD(TAG, "CO2=%uppm DF4=%02X status=%02X", ppm, response[6], status);
  PUBLISH_STATE(this->co2_sensor_, ppm);
}

void CM1106Component::calibrate_zero(uint16_t ppm) {
  uint8_t cmd[6];
  memcpy(cmd, C_M1106_CMD_SET_CO2_CALIB, sizeof(cmd));
  cmd[3] = ppm >> 8;
  cmd[4] = ppm & 0xFF;
  if (this->send_command_expect_ack_(cmd, sizeof(cmd), C_M1106_CMD_SET_CO2_CALIB_RESPONSE)) {
    ESP_LOGD(TAG, "Successfully calibrated sensor to %uppm", ppm);
  }
}

void CM1106Component::abc_set_(bool enabled) {
  ESP_LOGD(TAG, "%sabling automatic baseline calibration", enabled ? LOG_STR_LITERAL("En") : LOG_STR_LITERAL("Dis"));
  uint8_t cmd[10];
  memcpy(cmd, C_M1106_CMD_SET_ABC_STATUS, sizeof(cmd));
  cmd[4] = enabled ? CM1106_ABC_FLAG_ENABLE : CM1106_ABC_FLAG_DISABLE;
  cmd[5] = this->abc_cycle_;
  cmd[6] = this->abc_baseline_ >> 8;
  cmd[7] = this->abc_baseline_ & 0xFF;
  if (this->send_command_expect_ack_(cmd, sizeof(cmd), C_M1106_CMD_SET_ABC_STATUS_RESPONSE)) {
    ESP_LOGD(TAG, "Successfully set ABC status");
  }
}

bool CM1106Component::send_command_expect_ack_(const uint8_t *command, size_t command_len, const uint8_t *ack) {
  uint8_t response[4] = {0};
  if (!this->cm1106_write_command_(command, command_len, response, sizeof(response))) {
    ESP_LOGW(TAG, "Command %02X failed", command[2]);
    this->status_set_warning(LOG_STR(ESP_LOG_MSG_COMM_FAIL));
    return false;
  }
  if (!this->status_comm_result(memcmp(response, ack, sizeof(response)) == 0)) {
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_WARN
    char hex_buf[format_hex_pretty_size(4)];
    ESP_LOGW(TAG, "Unexpected response: %s", format_hex_pretty_to(hex_buf, response, 4, ' '));
#endif
    return false;
  }
  return true;
}

bool CM1106Component::cm1106_write_command_(const uint8_t *command, size_t command_len, uint8_t *response,
                                            size_t response_len) {
  this->discard_available();
  this->write_array(command, command_len - 1);
  this->write_byte(cm1106_checksum(command, command_len));
  this->flush();

  if (response == nullptr)
    return true;

  return this->read_array(response, response_len);
}

void CM1106Component::dump_config() {
  ESP_LOGCONFIG(TAG, "CM1106:");
  LOG_SENSOR("  ", "CO2", this->co2_sensor_);
  if (this->abc_boot_logic_ != CM1106_ABC_NONE) {
    ESP_LOGCONFIG(TAG,
                  "  Automatic baseline calibration on boot: %s\n"
                  "  ABC calibration cycle: %u days\n"
                  "  ABC baseline: %uppm",
                  ONOFF(this->abc_boot_logic_ == CM1106_ABC_ENABLED), this->abc_cycle_, this->abc_baseline_);
  }
}

}  // namespace esphome::cm1106
