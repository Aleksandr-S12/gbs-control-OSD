# GBS-Control STV9426 Hardware OSD & IR Remote Mod

> **⚠️ Warning / Предупреждение:**
> 
> **EN:** This firmware is designed for classic **GBS-8200 / GBS-8220** boards with the **STV9426** OSD mod. If you flash it onto commercial hybrid clones (such as **RetroScaler GBSC Pro**), **Composite and S-Video inputs may stop working** if their switching is controlled by the factory-modified firmware rather than hardware auto-detection. Always back up your stock firmware before flashing.
> 
> **RU:** Прошивка предназначена для классических плат **GBS-8200 / GBS-8220** с модом **STV9426**. При установке на коммерческие гибридные клоны (например, **RetroScaler GBSC Pro**) **входы Composite и S-Video могут перестать работать**, если их переключение завязано на заводскую модифицированную прошивку, а не на аппаратный автовыбор. Обязательно сделайте бэкап стоковой прошивки перед обновлением.

**Created by Aleksandr Karabanov** — [YouTube Channel (Karabanov Aleksandr)](https://www.youtube.com/channel/UCkNk5gQMIu8k9xW-uENsBzw)

**Official open-source release by the original developer of the GBS-Control OSD mod.**

This firmware extends the legendary  [ramapcsx2/gbs-control](https://github.com/ramapcsx2/gbs-control) scaler with a full-featured, hardware-rendered On-Screen Display (OSD) powered by an external **STV9426** OSD generator chip (via I2C) and full **IR remote control** support (NEC).

Unlike simplified clones, this version unlocks direct, real-time access to deep low-level video processor registers of the **Tvia Trueview5725** directly from your TV/monitor screen—no smartphone or Wi-Fi connection required.

![GBS-Control STV9426 OSD Menu Overview](images/osd_menu_overview.png)

## Key Features

* **Real-Time Signal Info Overlay:** Displays exact output resolution, refresh rate (`Hz`), input signal standard (`SDTV/EDTV/HDTV`, `RGB/YPbPr`, `interlace/progressive`), and line/pixel counts (`V` / `H`).
* **On-Screen Profile Manager:** Load, save, and **rename custom preset slots directly via the OSD** using the remote control.
* **Deep Video & ADC Calibration:**
* **ADC Gain & Offset:** Independent per-channel calibration (`R/Pr`, `G/Y`, `B/Pb`).
* **Sharpness & Peaking Engine:** Multi-band contour & detail enhancement (`LB`, `LH`, `HB`, `HH` gains), noise thresholds, and filter tap selection (`tap5`).
* **Step Response Control:** Fine-tuning of `Step gain`, `Step clip`, and `Step delay`.
* **Advanced Color Processing:** `Contrast`, `Saturation`, `Hue/Sat` (independent `R/V` & `B/U` gain), `Black/White level`, `Non-linear saturation`, `Color focus U/V`, `Skin tone`, and `Blue stretch`.
* **Scanlines & Line Filter:** Quick toggle and intensity adjustment right from the screen.
* **Full Web UI Compatibility:** Retains 100% compatibility with the original ESP8266 Wi-Fi web interface.
* **Built-in IR Remote Key Learning (Web UI):** Easily map and customize button codes for any compatible IR remote directly from the `gbscontrol.local` web interface (`IR Remote Control: Key Codes`):

![IR Remote Key Learning in Web UI](images/ir_key_codes_webui.png)

  
## Hardware & Wiring Schematics

### Pinout Summary (Wemos D1 Mini / ESP8266)

| Peripheral / IC | Signal | Wemos D1 Mini Pin | Notes |
| :--- | :--- | :--- | :--- |
| **STV9426** (OSD IC) | `SCL` (Pin 9) | **`D1`** (GPIO5) | Via `470 Ω` resistor (`R3`), `5V` power (`Vdd` Pin 4, min `4.80V`) |
| **STV9426** (OSD IC) | `SDA` (Pin 10) | **`D2`** (GPIO4) | Via `470 Ω` resistor (`R2`) |
| **IR Receiver** (VS1838B) | `DATA (S)` | **`D4`** (GPIO2) | `3.3V` power (`+`), `GND` (`-`), NEC protocol |
| **PT2257** (Volume IC) | `SCL` / `SDA` | **`D1`** / **`D2`** | Shared I2C bus, `5V` power |

### 1. STV9426 OSD Generator Wiring (DIP16)

![STV9426 Hardware OSD Wiring Diagram](images/osd_stv9426_wiring.png)

### 2. IR Receiver Wiring (VS1838B)

![IR Receiver Wiring Diagram](images/ir_receiver_wiring.png)

### 3. Hardware Audio Volume Control (PT2257)

Optional I2C stereo volume controller stage with discrete emitter-follower buffers (`BCW60` / `BC846B`):

![PT2257 Audio Volume Control Schematic](images/audio_pt2257_schematic.png)

## Compilation & Required Libraries (Arduino IDE)

To compile the firmware from source in **Arduino IDE**:
1. Install the **ESP8266 Board Package** (e.g., Wemos D1 R1 / D1 mini or NodeMCU 1.0 ESP-12E).
2. Open **Tools → Manage Libraries...** and install:
   * **`IRremoteESP8266`** by David Conran (tested with **v2.8.4**)
   * **`ESP8266 and ESP32 OLED driver for SSD1306 displays`** (standard dependency from the original `gbs-control` project)
3. If you downloaded the repository as a ZIP archive, rename the extracted folder from `gbs-control-OSD-master` to **`gbs-control-OSD`**.
4. Open **`gbs-control-OSD.ino`**, select your board (`4MB (FS:1MB OTA:~1019KB)` flash layout), and compile/upload.

---
# gbs-control

Documentation: https://ramapcsx2.github.io/gbs-control/

Gbscontrol is an alternative firmware for Tvia Trueview5725 based upscalers / video converter boards.  
Its growing list of features includes:   
- very low lag
- sharp and defined upscaling, comparing well to other -expensive- units
- no synchronization loss switching 240p/480i (output runs independent from input, sync to display never drops)
- on demand motion adaptive deinterlacer that engages automatically and only when needed
- works with almost anything: 8 bit consoles, 16/32 bit consoles, 2000s consoles, home computers, etc
- little compromise, eventhough the hardware is very affordable (less than $30 typically)
- lots of useful features and image enhancements
- optional control interface via web browser, utilizing the ESP8266 WiFi capabilities
- good color reproduction with auto gain and auto offset for the tripple 8 bit @ 160MHz ADC
- optional bypass capability to, for example, transcode Component to RGB/HV in high quality
 
Supported standards are NTSC / PAL, the EDTV and HD formats, as well as VGA from 192p to 1600x1200 (earliest DOS, home computers, PC).
Sources can be connected via RGB/HV (VGA), RGBS (game consoles, SCART) or Component Video (YUV).
Various variations are supported, such as the PlayStation 2's VGA modes that run over Component cables.

Gbscontrol is a continuation of previous work by dooklink, mybook4, Ian Stedman and others.  

Bob from RetroRGB did an overview video on the project. This is a highly recommended watch!   
https://www.youtube.com/watch?v=fmfR0XI5czI

Development threads:  
https://shmups.system11.org/viewtopic.php?f=6&t=52172   
https://circuit-board.de/forum/index.php/Thread/15601-GBS-8220-Custom-Firmware-in-Arbeit/   
