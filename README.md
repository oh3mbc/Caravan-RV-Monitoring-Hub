### ESP32 Touchscreen Caravan/RV Monitoring Hub

Firmware for the ESP32-2432S028R 2.8-inch "Cheap Yellow Display" (CYD). It combines a portrait TFT dashboard, Ruuvi and Senso4s sensor monitoring, Wi-Fi configuration, and optional UniFi Protect privacy control.

## Features

- ILI9341 240 x 320 TFT dashboard
- RuuviTag, Ruuvi Air, and unencrypted BTHome v2 BLE sensor support
- Senso4s Basic and Plus gas scale monitoring: gas percentage and scale battery for two cylinders (Gas L and Gas R), read passively over BLE
- Local battery-voltage polling from a Gen1 Shelly UNI
- Unified nearby-device scanning and selection for supported sensors and Senso4s gas scales
- UniFi Protect privacy control using BLE, Classic Bluetooth, or IP ping presence
- XPT2046 resistive touchscreen
- Wi-Fi station mode with an on-device setup portal
- Credential storage in NVS
- HTTP status and configuration page

## Screenshots

<p align="center">
  <img src="images/booting.jpg" alt="Startup screen" width="220">
  <img src="images/got-ip.jpg" alt="Startup screen showing the hub's IP address" width="220">
  <img src="images/air-quality.jpg" alt="Air quality page" width="220">
  <img src="images/environment-sensors.jpg" alt="Environment sensor readings" width="220">
  <img src="images/resources.jpg" alt="Gas levels and RV battery voltage" width="220">
  <img src="images/camera-privacy.jpg" alt="UniFi Protect camera privacy controls" width="220">
  <img src="images/clock.jpg" alt="Clock page showing the time, date, and weekday" width="220">
</p>

## Hardware

This project assumes the common ESP32-2432S028R pinout:

| Function | GPIO |
| --- | ---: |
| TFT MOSI | 13 |
| TFT MISO | 12 |
| TFT SCLK | 14 |
| TFT CS | 15 |
| TFT DC | 2 |
| TFT RST | 4 |
| TFT backlight | 21 |
| Touch CS | 33 |
| Touch IRQ | 36 |
| Touch MOSI | 32 |
| Touch MISO | 39 |
| Touch CLK | 25 |
| MicroSD CS | 5 |

Board revisions may use different pins. If a peripheral does not respond, verify the board silkscreen and revision, then update `platformio.ini` and `include/config.h`.

## Build and Flash

Install PlatformIO, open the project directory, and run:

```sh
pio run
pio run --target upload
pio device monitor
```

The `esp32dev` environment uses the included `partitions_single_app.csv` layout. It provides a 3.75 MiB firmware app partition and retains NVS, SPIFFS, and coredump storage. It does not include an OTA app slot.

Fonts are embedded in the firmware, so a separate filesystem upload is not required. DejaVu Sans Mono is used for the LCD and includes Scandinavian characters. The font is distributed under the DejaVu font license in [licenses/DejaVu-LICENSE.txt](./licenses/DejaVu-LICENSE.txt).

## Initial Wi-Fi Setup

With no saved credentials, the device starts an access point named `ESP32-IoT` with password `iotsetup123`.

1. Connect to `ESP32-IoT`.
2. Open `http://192.168.4.1`.
3. Sign in with username `admin` and password `admin`.

The setup portal opens a dedicated Wi-Fi page so you can enter your network name and password. Save the credentials, then reboot the device to connect. After a factory reset, the LCD shows the setup SSID, password, address, and web login together. If saved Wi-Fi cannot connect, or the setup credentials are too long to fit, the LCD cycles through this information; touch the screen to advance. Join lines when an address or credential spans multiple lines.

After Wi-Fi credentials are saved and the device is rebooted, the configuration page is available at `http://<device-ip>/`. Authentication uses the saved SSID as the username and the saved Wi-Fi password as the password. An open network uses a blank password.

The authenticated status endpoint is available at `http://<device-ip>/status`.
Ruuvi readings are shown on the LCD; the web interface is for sensor and device configuration.

## Configuration

The home page provides the **Scan nearby** button and links to configuration
pages. **Networking** contains Wi-Fi and MQTT; **Presence monitoring**
contains discovered BLE and Classic Bluetooth devices and IP ping targets;
**UniFi Protect** contains camera settings. RV battery and display/system
settings have their own pages. Links for Ruuvi, BTHome, and Senso4s appear
when devices of that type have been discovered or configured.
On narrow screens, open **Setup pages** to navigate; on wider screens the
navigation remains visible.
After a successful save, the confirmation page returns to the main page after
five seconds. Errors remain visible until you navigate away.

### Wi-Fi

The Wi-Fi form on **Networking** shows the currently connected SSID, or the saved SSID while disconnected.

- Leave both credential fields blank to keep the saved credentials.
- Enter a new SSID and password to change networks.
- Select **Use an open network** to clear the saved password.
- **Save WiFi settings** applies the values without rebooting.
- Use **Reboot** to restart and connect with the new settings.

### Touchscreen

Start touch calibration from **Display & system**. Follow the four targets shown on the LCD. Calibration data is saved in NVS, and the browser then returns to the main page after 5 seconds.

At startup, the LCD shows **Caravan RV Monitoring Hub** and **Booting**, followed by the IP address once available. The address remains visible briefly before the normal screen appears. In setup mode this is the access point address; after connecting to Wi-Fi it is the device's local IP address.

### Factory Reset

From **Display & system**, select **Factory reset** and confirm. When Protect settings can be restored, the firmware attempts to retain those camera settings. It clears Wi-Fi, sensor, Protect, and touchscreen calibration settings, then reboots into setup mode.

As a physical alternative, hold the ESP32 **BOOT** button for five seconds. Release it when prompted to reboot into setup mode.

## Sensors

Open `http://<device-ip>/`.

1. Select **Scan nearby**.
2. Open the **Ruuvi** or **BTHome** page and select up to four supported sensors in total, including at most two Environment sensors across both pages.
3. Assign Environment sensors a name of up to seven characters and select the measurements to show. Ruuvi Air is always named **Air quality**.
4. On **Senso4s**, assign discovered scales to **Gas L** (left) or **Gas R** (right). Optionally assign device names of up to seven characters for Home Assistant. Use the Senso4s app for scale configuration and calibration.

Ruuvi and Senso4s monitor selections, names, and scale positions are saved across restarts. Existing scales default to left then right when upgrading. The hub passively reads Senso4s BLE advertisements and does not connect to scales or modify their settings. The **Resources** page shows advertised gas percentage and scale battery level under each position, with `--` for an empty or unavailable slot; cylinder weights and precise gas-mass history are managed in the Senso4s app.

To show RV battery voltage and a charging indicator, enter the Gen1 Shelly UNI's IPv4 address in **RV battery (Shelly UNI)** on the configuration page. The hub polls its local `/status` endpoint every 10 seconds and displays the ADC voltage on the **Resources** page. Give the Shelly a reserved IP address and configure its ADC range appropriately. The status shows **Charging** in green at or above the configured voltage threshold, and **Not charging** in red below it. The threshold defaults to 13.2 V, is configurable from 0.1 to 30.0 V in the same web form, and is saved across restarts. This voltage-based indicator does not measure charging current or battery state of charge.

### Home Assistant

The hub supports [Home Assistant MQTT discovery](https://www.home-assistant.io/integrations/mqtt/), not the ESPHome native API. Home Assistant's MQTT integration must connect to the same broker, with discovery enabled and its default `homeassistant` discovery prefix and `homeassistant/status` birth topic. Both subnets must be able to reach the broker.

1. In the hub's web page, open **Home Assistant MQTT** and enter the broker's hostname or IPv4 address, port (usually `1883`), and broker username and password if required. Leave the password blank to keep the existing one.
2. Save the settings and check that the connection shows **connected** after refreshing the page.
3. In Home Assistant, open **Settings > Devices & services > MQTT** and find **Caravan RV Monitoring Hub**. Its entities appear automatically; readings can take up to a minute to arrive.

The integration exposes configured Ruuvi/BTHome measurements, reported sensor batteries, Senso4s gas and scale batteries, and RV battery voltage and threshold-based charging status. It publishes all supported measurements, regardless of which are selected for the LCD. Readings are not retained, and old BLE readings stop being published after five minutes; entities expire after three minutes without an update. A removed sensor's existing Home Assistant entities expire and can be removed manually. Discovery is republished after a hub reconnect or the default Home Assistant MQTT birth message.

**Security:** This connection uses unencrypted MQTT; broker credentials and readings are visible on the network path. Use it only on a trusted network or an encrypted tunnel, not directly over the internet. TLS-enabled brokers are not supported. The configuration page also uses HTTP. Leave the broker hostname blank to disable MQTT.

Both Senso4s Basic and Plus are supported for passive gas monitoring. Plus additionally reports temperature, incline, and motion anomalies and supports Caravanning mode. Basic is intended for stationary installations and does not provide those Plus-only features.

Senso4s discovery uses community-documented advertisement fields and should be validated with the target scales:

- [Senso4s BLE protocol reference and integration by Ken Sanislo (Apache-2.0)](https://github.com/ksanislo/senso4s_ble)
- [GOK Basic vs. Plus comparison](https://www.gok-blog.de/en/blue-or-green-differences-between-senso4s-basic-and-senso4s-plus-explained-simply/)
- [ESPHome BLE reader](https://github.com/JonasO75/Senso4s-ble-reader)

### Display

- The **Air quality** page shows the color-coded score and up to four selected readings. CO2, PM2.5, temperature and humidity are selected by default. The selection form counts readings live and replaces the oldest selection when a fifth is selected; saved selections initially follow their listed order. The page appears after a valid reading is received.
- The **Environment** page shows up to two regular RuuviTags or BTHome v2 thermometers, including selected measurements and available batteries. Temperature and humidity share a row when both are selected.
- Ruuvi Air uses the fixed name **Air quality**. Regular tags, including one named **Outside**, remain on their own page.
- Sensor and scale names are left-aligned.
- The **Resources** page shows **Gas L** and **Gas R** side by side with their readings left- and right-aligned below. **RV Battery**, voltage and charging status are aligned at the bottom. Scale batteries are shown in blue when available.
- The **Security** page provides Protect privacy controls; the brighter button indicates the selected control mode.
- The rear RGB LED shows green when all selected cameras report privacy on, red when any camera reports privacy off or a mixed state, and stays off when the status is unknown or no camera is selected. Camera statuses refresh promptly after hub privacy changes and in the background otherwise, so external changes may take time to appear.
- A dedicated clock page spreads time, date and weekday vertically, with a Wi-Fi warning when offline.
- Sensor and scale battery voltage is shown where available; Ruuvi Air format 6 does not report battery information. When only a percentage is reported, the LCD estimates voltage by mapping it linearly to 2.0–3.0 V for coin cells and 3.0–4.5 V for three AAA cells. Home Assistant continues to receive the original reported values.

Temperature readings are green; other sensor readings are yellow. The portrait dashboard uses a dark, top-aligned layout.
The LCD shows humidity as whole percentages and voltages to one decimal place; published readings retain their original precision. The charging indicator compares the unrounded voltage with the threshold.

Choose Environment sensors and cameras on their respective setup pages. Each selection is limited to two, with a live count; selecting a third replaces the oldest selection. Saved selections initially follow their listed order. Selected devices are monitored or controlled and shown on the LCD. If upgrading with more than two Environment sensors, all remain monitored until you reduce the selection and save; the prior LCD selection remains in use until then. Names may be shortened and readings rounded when necessary to fit the larger text.

Display pages advance every ten seconds. Touching a non-control area advances immediately. Tapping a Protect or page control performs its action without advancing the page.

### Supported Sensor Formats

| Format | Measurements |
| --- | --- |
| 6: Ruuvi Air | Temperature, humidity, pressure, PM2.5 (µg/m³), CO2 (ppm), VOC index, NOx index |
| 5: RAWv2 RuuviTag | Temperature, humidity, pressure |
| 3: RAWv1 RuuviTag | Temperature, humidity, pressure |
| BTHome v2 (unencrypted) | Temperature, humidity, battery percentage; intended for LYWSD03MMC B1.4 |

## UniFi Protect Privacy Control

The web configuration includes **UniFi Protect** and **Presence monitoring** pages.

1. Enter the UniFi OS console host and Protect account credentials.
2. Save the settings.
3. Select **Discover cameras**.
4. Select up to two cameras.

Selected camera IDs and names are saved in NVS. If upgrading from a version with more than two selected cameras, reduce the selection to two and save it. Until then, all previously selected cameras remain controlled, and the prior LCD selection remains in use. The web page displays a warning.

### Presence Sources

Configured presence sources can use BLE, Classic Bluetooth, or IP ping targets.

- Select saved or nearby BLE and Classic Bluetooth candidates with their checkboxes.
- Each nearby BLE and Classic Bluetooth scan list holds up to 32 devices.
- Enter IP targets as a comma-separated list, or leave it empty to disable ping checks.
- IP checks run sequentially.
- Up to 12 targets are supported per presence type.

Saved addresses remain available and can be deselected. Nearby-device lists include the number of unselected candidates. BLE devices with randomized addresses should be checked for address stability. Background Bluetooth scans run only when at least one address of that type is selected.

When presence is detected, the selected cameras switch to a full-frame privacy zone and microphone volume zero. The firmware saves existing privacy zones and microphone levels in NVS before changing them.

After four consecutive five-second checks without presence, the firmware restores the saved settings. If a camera change cannot be confirmed, it is logged over serial and retried. Camera settings are not cleared merely because a request failed.
If privacy was already active before the firmware saved the camera's original settings, turning privacy off clears its privacy zones and sets microphone volume to 100%.

### LCD Privacy Controls

> **Note:** The Protect screen buttons are not likely to work until the touchscreen calibration is completed. Calibrate the touchscreen from the web configuration page first.

The LCD Protect page provides:

- Camera names and privacy statuses on separate lines; **PRIV ON** is green and **PRIV OFF** is blue. Up to two cameras are shown together on one Protect page.
- **ON** - manually enable privacy
- **OFF** - manually disable privacy
- **AUTO** - restore presence-based control

When a status check fails, the LCD shows **RETRY** and attempts another check after five seconds while the Protect page is active. If that check also fails, it shows **NO DATA**. Request failures and incomplete privacy data are logged over serial.

Manual mode persists across restarts and suspends presence-based changes until **AUTO** is selected.

## Security Notes

- Keep the configuration page on a trusted LAN and do not expose it to the internet.
- The status and configuration pages use HTTP Basic Authentication. Credentials and form data are sent over plain HTTP and can be exposed to other clients or network sniffers.
- Protect credentials and saved camera settings are stored in device NVS.
- Protect account credentials should belong to a dedicated account with only the permissions required for the selected cameras.
- Protect connections use HTTPS but skip certificate verification to support consoles with self-signed certificates. This permits a local man-in-the-middle attack.
- The Bluetooth stack is paused during Protect HTTPS requests to reduce memory pressure, so scans may briefly pause.

## Testing Status

All tests have passed. Senso4s monitoring has been checked with one real scale in the **Gas L** position; two scales at once have not been tested.
