<img width="1438" height="2343" alt="20261212_231342" src="https://github.com/user-attachments/assets/fc7adf35-4042-454b-b824-d61bfa837216" />
<img width="1558" height="2347" alt="20261212_231338" src="https://github.com/user-attachments/assets/c354e508-5f6b-4779-9246-02a4d7593140" />
<img width="1631" height="2539" alt="20261212_231335" src="https://github.com/user-attachments/assets/3e933efa-f435-4afb-aad2-86eb4f09c2e2" />
# ESP32 Touchscreen Caravan/RV Monitoring Hub

An ESP32 touchscreen dashboard for monitoring sensors, climate, and privacy in a caravan or RV.

## Features

- ILI9341 240 x 320 TFT UI
- RuuviTag and Ruuvi Air BLE sensor support
- BLE scanning and selection for up to two Senso4s gas scales
- UniFi Protect privacy control using BLE, Classic Bluetooth, and/or IP ping presence
- Portrait LCD dashboard with up to three regular RuuviTags together, a Ruuvi Air page when the sensor has been heard, and a dedicated time/date/weekday page
- Ruuvi BLE device scanning with multi-sensor selection through the web status page
- Ruuvi BLE discovery while the Wi-Fi setup portal is active
- XPT2046 resistive touch input
- Wi-Fi station mode with setup portal fallback
- NVS credential storage
- Web status/configuration at port 80

## Hardware assumptions

This revision uses the common ESP32-2432S028R pin assignment:

| Function | GPIO |
| --- | --- |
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

Clone pin assignments vary. If hardware does not respond, confirm the silkscreen/revision and adjust `platformio.ini` and `include/config.h`.

## Build and flash

Install PlatformIO, open this directory, then run:

```sh
pio run
pio run --target upload
pio device monitor
```

The custom partition layout provides a single 3.75 MiB firmware app partition while retaining NVS, SPIFFS, and coredump storage. It does not provide an OTA app slot.

Antialiased DejaVu Sans Mono fonts are embedded in the firmware for the entire LCD, including support for Scandinavian characters. No separate filesystem upload is needed. The fonts are distributed under the DejaVu font license in [licenses/DejaVu-LICENSE.txt](./licenses/DejaVu-LICENSE.txt).

For Wi-Fi setup, a board with no saved credentials starts an access point named `ESP32-IoT` with password `iotsetup123`. While the setup access point is active, the LCD shows its SSID and password, the configuration URL, and the web username and password. Open `http://192.168.4.1` and sign in to the configuration page with username `admin` and password `admin`. After saved Wi-Fi credentials are applied by rebooting, the configuration page uses the saved SSID as its username and the saved Wi-Fi password as its password (blank for an open network).

The authenticated status page is available at `http://<device-ip>/status`.

Open `http://<device-ip>/` and use the **Nearby sensors** section. Select **Scan nearby** to scan Classic Bluetooth first, then BLE for Ruuvi devices, Senso4s scales, and BLE presence candidates. Selected Ruuvi sensors and Senso4s scales remain visible; expand each nearby-device list to find new devices, with the count of unselected discoveries in its summary. Select up to four Ruuvi devices to monitor, including no more than three regular RuuviTags; assign each a name of up to seven characters and choose which available measurements to display in the horizontal row. Select up to two Senso4s scales and assign each a name of up to seven characters; gas level, battery, and signal strength help distinguish nearby units. The Ruuvi Air page appears only after a valid reading has been received; it uses the upper two-thirds for the sensor labeled **Inside** and the bottom third for a regular tag named **Outside**, if present. Other regular tags appear together on a second page. Until a Ruuvi Air reading is received, all regular tags appear together on one three-slot page, and no Air page is shown. Inside and regular-tag measurements appear on separate lines, with full field names left-aligned and values right-aligned. When a regular tag's BLE format includes battery voltage, it appears in small blue text beside the centered tag name. A dedicated clock page shows antialiased time, date, and weekday centered in three vertical sections, with Wi-Fi shown as **offline** when unavailable. When one or more cameras are selected, the LCD Protect page shows their live privacy state and offers privacy-on, privacy-off, and automatic controls; these controls are on the unit, not the web page. Tapping one performs the action without advancing the page. Pages otherwise change every five seconds; touching a non-control area advances immediately. Touch calibration is started from the web configuration page; follow the four targets shown on the LCD. Temperature readings are green, and other sensor readings are yellow. The portrait dashboard uses a dark, centered layout with larger names and readings.

Selected Senso4s scales appear on a separate page after the Ruuvi pages and show their assigned names, gas level, and battery percentage. Scale selections and names are saved across restarts. This uses community-documented advertisement fields; validate it with the incoming devices, as they have not been tested with this firmware yet. See the [Senso4s Home Assistant integration](https://github.com/ksanislo/senso4s_ble) and [ESPHome BLE reader](https://github.com/JonasO75/Senso4s-ble-reader) for protocol notes.

The Wi-Fi form shows the currently connected SSID (or the saved SSID when disconnected) in its SSID box. It keeps saved credentials when fields are left blank. Enter new credentials to change networks, or select **Use an open network** to clear a saved password. **Save WiFi settings** stores changes without rebooting; use the separate **Reboot** button to apply them. **Factory reset** asks for confirmation, restores saved Protect camera settings when possible, clears Wi-Fi, sensor, Protect, and touchscreen calibration settings, and reboots into setup mode. As a physical alternative, hold the ESP32 **BOOT** button for five seconds to start a factory reset, then release it when prompted so the board can reboot.

## UniFi Protect privacy controller

The web page includes a **UniFi Protect privacy** configuration section. Enter the UniFi OS console host, a Protect account, and save those settings first; **Discover cameras** displays each camera's name and ID with a checkbox. Select up to eight cameras to control. Selected camera names are saved with their IDs and shown on the LCD Protect page.

Select monitored presence targets using their checkboxes. Saved BLE and Classic Bluetooth addresses appear as checked entries and can be deselected; **Scan nearby** scans Classic Bluetooth first, then BLE, and displays additional candidates to select in expandable nearby-device lists, with the number of unselected candidates shown in each summary. Background scans run only while at least one address of that type is selected. There are no manual Bluetooth-address entry fields. Enter IP targets as a comma-separated list; leave it empty to disable IP pings. Up to twelve targets of each type are supported. Saved camera IDs remain listed with checkboxes so they can be deselected without rediscovering cameras; **Discover cameras** refreshes the list with camera names and IDs. Select up to eight cameras.

BLE devices may use randomized addresses, so confirm that a selected device uses a stable address. IP ping targets are checked in sequence.

When any configured source detects a device, selected cameras are set to a full-frame privacy zone and microphone volume zero. The firmware saves each camera's existing privacy zones and microphone level in NVS before changing them. After four consecutive five-second checks without presence, it restores those saved values. Camera changes that cannot be confirmed are logged over serial and retried; camera settings are not cleared as a success-shaped fallback.

The LCD Protect page also provides global **PRIV ON**, **PRIV OFF**, and **AUTO** controls. A manual mode persists across restarts and suspends presence-based changes until **AUTO** is selected. Touch controls are disabled until touchscreen calibration is completed from the web configuration page; calibration data is saved in NVS.

Protect credentials and saved camera settings are stored in device NVS. The configuration page uses HTTP Basic Authentication, but its credentials and form data are still sent over plain HTTP and can be seen by clients able to access or sniff local-network traffic. Keep the page on a trusted LAN and do not expose it to the internet. Connections from the ESP32 to the Protect console use HTTPS but currently skip certificate verification to support consoles with self-signed certificates; this permits a local man-in-the-middle attack. The Bluetooth stack is paused during Protect HTTPS requests to reduce TLS memory pressure, so scans may be briefly interrupted. The account should be dedicated and have only the permissions needed to manage the selected cameras.

This controller has been build-validated only. Protect API behavior, camera state restoration, Classic Bluetooth coexistence, and actual presence-device scanning still require testing with the target UniFi console and hardware.

- Ruuvi Air format 6: temperature, humidity, pressure, PM2.5 and CO2
- RuuviTag RAWv2 format 5: temperature, humidity and pressure
- RuuviTag RAWv1 format 3: temperature, humidity and pressure
