#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/core/preferences.h"
#include "esphome/core/time.h"

class WalkingPadController : public esphome::ble_client::BLEClientNode {
 public:
  void setup(esphome::ble_client::BLEClient *client, esphome::sensor::Sensor *steps) {
    steps_ = steps;
    preference_ = esphome::global_preferences->make_preference<Steps>(0x5E0F4751);
    preference_.load(&count_);
    client->register_ble_node(this);
    steps_->publish_state(count_.total);
  }

  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t,
                          esp_ble_gattc_cb_param_t *param) override {
    switch (event) {
      case ESP_GATTC_SEARCH_CMPL_EVT:
        discover_characteristics();
        break;
      case ESP_GATTC_REG_FOR_NOTIFY_EVT:
        if (notify_handle_ && param->reg_for_notify.handle == notify_handle_) {
          if (param->reg_for_notify.status == ESP_GATT_OK) {
            node_state = esphome::esp32_ble_tracker::ClientState::ESTABLISHED;
            subscribed_ = true;
          } else {
            parent()->disconnect();
          }
        }
        break;
      case ESP_GATTC_NOTIFY_EVT:
        if (subscribed_ && param->notify.handle == notify_handle_) {
          receive_status(param->notify.value, param->notify.value_len);
        }
        break;
      case ESP_GATTC_CLOSE_EVT:
      case ESP_GATTC_DISCONNECT_EVT:
        subscribed_ = false;
        have_status_ = false;
        running_ = false;
        actual_speed_ = 0;
        stage_ = Stage::Idle;
        pending_speed_ = false;
        notify_handle_ = 0;
        command_handle_ = 0;
        save_steps();
        break;
      default:
        break;
    }
  }

  void update_buttons(bool start, bool down, bool up) {
    if (!buttons_seen_) {
      buttons_seen_ = true;
      ESP_LOGI("walkingpad", "Button inputs ready: start=%d down=%d up=%d", start, down, up);
    } else {
      if (start && !start_down_) {
        ESP_LOGI("walkingpad", "Start/stop pressed");
        toggle();
      }
      if (down != speed_down_ || up != speed_up_) {
        speed_buttons(down, up);
      }
    }
    start_down_ = start;
    speed_down_ = down;
    speed_up_ = up;
  }

  void toggle() {
    const uint32_t now = esphome::millis();
    if (!subscribed_ || !have_status_) {
      ESP_LOGW("walkingpad", "Waiting for WalkingPad Bluetooth status");
      return;
    }
    if (stage_ == Stage::Manual || stage_ == Stage::Start) {
      stage_ = Stage::Idle;
    } else if (stage_ == Stage::ApplySpeed || running_) {
      stage_ = Stage::Stop;
      pending_speed_ = false;
    } else if (stage_ == Stage::Idle && status_is_recent(now)) {
      stage_ = Stage::Manual;
    }
  }

  void speed_buttons(bool down, bool up) {
    const uint32_t now = esphome::millis();
    if (down && up) {
      speed_button_delta_ = 0;
      if (stage_ == Stage::Idle && !running_) {
        count_.display_base = count_.total;
        dirty_steps_ = true;
        save_steps();
        speed_display_ = false;
      }
    } else if (!speed_down_ && !speed_up_ && (down || up)) {
      speed_button_delta_ = up ? 5 : -5;
      speed_button_at_ = now;
    }
  }

  void tick() {
    const uint32_t now = esphome::millis();
    if (speed_button_delta_ && now - speed_button_at_ >= 25) {
      selected_speed_ = std::clamp(selected_speed_ + speed_button_delta_, 5, 60);
      ESP_LOGI("walkingpad", "Selected speed %.1f km/h", selected_speed());
      pending_speed_ = stage_ == Stage::Idle && status_is_recent(now) && running_;
      speed_display_ = true;
      show_speed_at_ = now;
      speed_button_delta_ = 0;
    }
    if (dirty_steps_ && now - last_save_at_ >= 15000) {
      save_steps();
    }
    if (!subscribed_ || (command_sent_ && now - last_command_at_ < 690)) {
      return;
    }

    switch (stage_) {
      case Stage::Manual:
        if (!status_is_recent(now) || running_) {
          stage_ = Stage::Idle;
        } else if (send(0x02, 1, now)) {
          stage_ = Stage::Start;
          stage_at_ = now;
        }
        return;
      case Stage::Start:
        if (!status_is_recent(now) || running_) {
          stage_ = Stage::Idle;
        } else if (now - stage_at_ >= 1000 && send(0x04, 1, now)) {
          started_seen_ = false;
          stage_ = Stage::ApplySpeed;
          stage_at_ = now;
        }
        return;
      case Stage::ApplySpeed:
        if (now - stage_at_ >= 20000 ||
            (started_seen_ && status_is_recent(now) && !running_)) {
          stage_ = Stage::Idle;
        } else if (now - stage_at_ >= 10000 && status_is_recent(now) && running_) {
          if (actual_speed_ == selected_speed_ || send(0x01, selected_speed_, now)) {
            stage_ = Stage::Idle;
            started_seen_ = false;
          }
          return;
        }
        break;
      case Stage::Stop:
        if (send(0x01, 0, now)) {
          stage_ = Stage::Stopping;
        }
        return;
      case Stage::Stopping:
        break;
      case Stage::Idle:
        if (pending_speed_) {
          if (!status_is_recent(now) || !running_ || send(0x01, selected_speed_, now)) {
            pending_speed_ = false;
          }
          return;
        }
        break;
    }
    if (now - last_status_request_at_ >= 750 && send(0x00, 0, now)) {
      last_status_request_at_ = now;
    }
  }

  void update_day(const esphome::ESPTime &time) {
    if (!time.is_valid()) {
      return;
    }
    const uint32_t date = time.year * 1000 + time.day_of_year;
    if (count_.date && date != count_.date) {
      count_.display_base = count_.total;
    }
    if (date != count_.date) {
      count_.date = date;
      dirty_steps_ = true;
      save_steps();
    }
  }

  bool show_selected_speed() const {
    return speed_display_ && esphome::millis() - show_speed_at_ < 1500;
  }

  bool display_changed() {
    const bool showing_selected = show_selected_speed();
    const int value = showing_selected ? selected_speed_ : static_cast<int>(display_steps());
    const int speed = showing_selected ? 0 : actual_speed_;
    if (showing_selected == display_showed_selected_ && value == displayed_value_ &&
        speed == displayed_speed_) {
      return false;
    }
    display_showed_selected_ = showing_selected;
    displayed_value_ = value;
    displayed_speed_ = speed;
    return true;
  }

  float selected_speed() const { return selected_speed_ / 10.0f; }
  float actual_speed() const { return actual_speed_ / 10.0f; }
  unsigned display_steps() const { return std::min<uint32_t>(count_.total - count_.display_base, 99999); }

 private:
  enum class Stage { Idle, Manual, Start, ApplySpeed, Stop, Stopping };

  struct Steps {
    uint32_t total = 0;
    uint32_t last_raw = UINT32_MAX;
    uint32_t display_base = 0;
    uint32_t date = 0;
  };

  void discover_characteristics() {
    auto *command = parent()->get_characteristic(0xFE00, 0xFE02);
    auto *notify = parent()->get_characteristic(0xFE00, 0xFE01);
    if (!command || !notify || !(notify->properties & ESP_GATT_CHAR_PROP_BIT_NOTIFY) ||
        !(command->properties & (ESP_GATT_CHAR_PROP_BIT_WRITE_NR | ESP_GATT_CHAR_PROP_BIT_WRITE))) {
      ESP_LOGW("walkingpad", "WalkingPad command or status characteristic unavailable");
      parent()->disconnect();
      return;
    }
    command_handle_ = command->handle;
    notify_handle_ = notify->handle;
    write_type_ = (command->properties & ESP_GATT_CHAR_PROP_BIT_WRITE_NR)
                      ? ESP_GATT_WRITE_TYPE_NO_RSP
                      : ESP_GATT_WRITE_TYPE_RSP;
    if (parent()->register_for_notify(notify_handle_) != ESP_OK) {
      parent()->disconnect();
    }
  }

  bool status_is_recent(uint32_t now) const {
    return have_status_ && now - last_status_at_ < 3000;
  }

  bool send(uint8_t operation, uint8_t value, uint32_t now) {
    if (!subscribed_ || (command_sent_ && now - last_command_at_ < 690)) {
      return false;
    }
    uint8_t packet[] = {0xF7, 0xA2, operation, value,
                        static_cast<uint8_t>(0xA2 + operation + value), 0xFD};
    const auto result = esp_ble_gattc_write_char(
        parent()->get_gattc_if(), parent()->get_conn_id(), command_handle_,
        sizeof(packet), packet, write_type_, ESP_GATT_AUTH_REQ_NONE);
    command_sent_ = true;
    last_command_at_ = now;
    if (result != ESP_OK) {
      ESP_LOGW("walkingpad", "Command 0x%02x failed to queue: %d",
               static_cast<unsigned>(operation), static_cast<int>(result));
    }
    return result == ESP_OK;
  }

  void receive_status(const uint8_t *data, size_t length) {
    if (length < 20 || data[0] != 0xF8 || data[1] != 0xA2 || data[length - 1] != 0xFD) {
      return;
    }
    uint8_t checksum = 0;
    for (size_t i = 1; i < length - 2; ++i) {
      checksum += data[i];
    }
    if (checksum != data[length - 2]) {
      return;
    }

    const bool was_running = running_;
    actual_speed_ = data[3];
    running_ = data[2] == 1 || actual_speed_ > 0;
    if (!have_status_ || was_running != running_) {
      ESP_LOGI("walkingpad", "Belt status: %s at %.1f km/h", running_ ? "running" : "stopped",
               actual_speed());
    }
    last_status_at_ = esphome::millis();
    have_status_ = true;
    if (stage_ == Stage::ApplySpeed && running_) {
      started_seen_ = true;
    }
    if (stage_ == Stage::Stopping && !running_) {
      stage_ = Stage::Idle;
    }

    const uint32_t raw = (static_cast<uint32_t>(data[11]) << 16) |
                         (static_cast<uint32_t>(data[12]) << 8) | data[13];
    if (raw != count_.last_raw) {
      if (count_.last_raw != UINT32_MAX) {
        const uint32_t delta = raw < count_.last_raw ? raw : raw - count_.last_raw;
        if (delta) {
          count_.total += delta;
          steps_->publish_state(count_.total);
        }
      }
      count_.last_raw = raw;
      dirty_steps_ = true;
    }
    if (was_running && !running_) {
      save_steps();
    }
  }

  void save_steps() {
    if (dirty_steps_ && preference_.save(&count_) && esphome::global_preferences->sync()) {
      dirty_steps_ = false;
    }
    last_save_at_ = esphome::millis();
  }

  esphome::sensor::Sensor *steps_ = nullptr;
  esphome::ESPPreferenceObject preference_;
  Steps count_;
  Stage stage_ = Stage::Idle;
  esp_gatt_write_type_t write_type_ = ESP_GATT_WRITE_TYPE_NO_RSP;
  uint16_t notify_handle_ = 0;
  uint16_t command_handle_ = 0;
  uint32_t last_command_at_ = 0;
  uint32_t last_status_request_at_ = 0;
  uint32_t stage_at_ = 0;
  uint32_t last_status_at_ = 0;
  uint32_t show_speed_at_ = 0;
  uint32_t speed_button_at_ = 0;
  uint32_t last_save_at_ = 0;
  int selected_speed_ = 20;
  int actual_speed_ = 0;
  int speed_button_delta_ = 0;
  int displayed_value_ = -1;
  int displayed_speed_ = 0;
  bool subscribed_ = false;
  bool have_status_ = false;
  bool running_ = false;
  bool started_seen_ = false;
  bool command_sent_ = false;
  bool pending_speed_ = false;
  bool buttons_seen_ = false;
  bool start_down_ = false;
  bool speed_down_ = false;
  bool speed_up_ = false;
  bool speed_display_ = false;
  bool display_showed_selected_ = false;
  bool dirty_steps_ = false;
};

static WalkingPadController walkingpad;
