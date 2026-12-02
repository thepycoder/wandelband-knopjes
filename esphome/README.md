# Wandelband Knopjes

Use ESPHome 2026.11 or later with [wandelband-knopjes.yaml](wandelband-knopjes.yaml). The ESP32 controls the belt over BLE. Home Assistant receives step counts over the encrypted ESPHome API.

## First flash

Keep `secrets.yaml` beside the node config. It needs `walkingpad_api_key` (a base64-encoded 32-byte key) and `walkingpad_setup_password` (an 8–63 character Wi-Fi password for the setup network). Keep this file private and retain the API key for future updates.

1. With the belt stopped, connect the ESP32 via its USB data cable and run `esphome run esphome/wandelband-knopjes.yaml --device /dev/ttyUSB0` from the project root. Use your board's actual serial port.
2. Join the **Wandelband Setup** Wi-Fi network using the setup password, then open `http://192.168.4.1` and enter your 2.4 GHz Wi-Fi credentials.
3. In **Settings → Devices & services** in Home Assistant, add the discovered **Wandelband Knopjes** ESPHome device and enter the API key from `secrets.yaml`. The expected sensor ID is `sensor.wandelband_knopjes_steps_counter`.

Later updates use `esphome run esphome/wandelband-knopjes.yaml --device wandelband-knopjes.local` while the belt is stopped. Use the ESP32's IP address if local hostname resolution is unavailable.

## Buttons and steps

Select a speed with the two speed buttons before pressing Start. The belt starts at its native 2.0 km/h and the controller applies the selected speed after 10 seconds, once the belt has reported that it is moving. Pressing Stop cancels the pending speed change. Holding both speed buttons while stopped resets the local OLED count.

The ESP32 reports a cumulative count so Home Assistant can catch up after a Wi-Fi interruption. The **WalkingPad ESP32 step sync** automation adds increases to `input_number.total_steps_all_time`, which feeds the existing `sensor.daily_steps` meter. Home Assistant credits offline steps when it receives them. If you replace the ESP32 or erase its flash, reset `input_number.walkingpad_esp32_steps_synced` to zero before the new device starts reporting. Keep the lifetime counter as it is.

Close Walking Pad GUI while using the ESP32 so the buttons can connect to the belt over BLE. The older PlatformIO build remains available from the project root.
