**English** | [日本語](README_ja.md)

# Meridian_LITE v1.4.0

Meridian_LITE is part of the Meridian flow system, which turns a robot into a real-time digital twin.
You write the files in this repository to a microcontroller board with WiFi, such as an ESP32, and mount the board on the robot.
While controlling sensors and servos, the board shares the robot's state with a PC or other devices at 100Hz.  

<img width="100%" alt="Meridian flow system lite" src="https://raw.githubusercontent.com/Ninagawa123/Meridian_LITE/main/docs/images/Meridian_flowsystem_lite.png">

## What is the Meridian flow system?

The core of the system is [**Meridim90**](https://ninagawa123.github.io/Meridian_info/#Protocol/Meridim90/overview90/) (Japanese), a compact, general-purpose data array.
This array circulates between devices at high speed as an intermediate protocol, so the devices share state data in real time.
The main advantage is that, through Meridim90, command servos and sensors from different manufacturers can coexist and work together with existing development environments and simulators such as Mujoco and ROS.    
The whole system that handles the Meridim array is called the Meridian flow system, or Meridian for short.    

[![sync](https://img.youtube.com/vi/4ymSV_Dot-U/0.jpg)](https://www.youtube.com/watch?v=4ymSV_Dot-U)

Meridian_LITE is the ESP32 (ESP32-DevKitC) version of it.  
Meridian started as an open-source project in 2021, and support for more hardware and software is still being added.

<br><hr>  

# Getting Started

This section explains how to set up the development environment with the setup script, write to the ESP32 from the settings page that opens in the browser (Config Editor), and check communication with the browser console.  
The steps are almost the same on Windows / Mac / Ubuntu. Only the parts that differ by OS are described separately.

## 0. What you need
- [ESP32-DevKitC](https://www.espressif.com/en/products/devkits/esp32-devkitc/overview) (ESP32-WROOM-32 / ESP32-WROVER-E)
- A USB cable that supports data transfer (a charge-only cable cannot be used for writing)
- A PC that connects to WiFi (Windows 10 / 11, macOS, Ubuntu 22.04 / 24.04)
- A **2.4GHz** WiFi access point (the ESP32 cannot connect to 5GHz)
- [Google Chrome](https://www.google.com/chrome/) (Edge also works on Windows). Used to write to the ESP32
- [Visual Studio Code](https://code.visualstudio.com/) (VS Code). On Windows, the setup script can also install it

## 1. Download the files
Click "Code" → "Download ZIP" at the top right of this page, and extract the ZIP to a location that is easy to find (`git clone` also works).  
The extracted folder (the "Meridian_LITE folder" below) contains the following files.

```
Meridian_LITE folder
├── setup_windows.bat          // Setup for Windows
├── setup_mac.command          // Setup for Mac
├── setup_ubuntu.sh            // Setup for Ubuntu
├── meridian_config_editor.html // Settings page (Config Editor)
├── Meridian_console_lite.html  // Browser console
└── Meridian_LITE_for_ESP32     // ESP32 program (config.h, keys.h, etc.)
```

## 2. Run the setup script
The script installs PlatformIO (the tool used to build and write the ESP32 program) and the ESP32 tools and libraries in one go.

| OS | How to start |
|---|---|
| Windows | Double-click `setup_windows.bat` |
| Mac | Open Terminal, type `bash ` (with a trailing space), drag and drop `setup_mac.command` into Terminal, and press Enter |
| Ubuntu | Open a terminal, type `bash ` (with a trailing space), drag and drop `setup_ubuntu.sh` into the terminal, and press Enter (if it says zenity is missing, run `sudo apt install zenity` and try again) |

> **Mac / Ubuntu:** Do not double-click the script. Double-clicking may show "The file “setup_mac.command” could not be executed because you do not have appropriate access privileges." or a message that macOS cannot verify the developer. If that happens, press "OK" and start it from Terminal as shown above (`bash` runs the script without the execute permission).

1. A list of tasks (checklist) appears. **Leave the tasks that are checked from the start as they are** and run it. Tasks marked `［済］` (done) are already finished.
2. Also check the last item, "**Open the project in VS Code at the end**".
3. If a confirmation dialog appears along the way, press "Run". Administrator tasks (such as the firewall) ask for a password or show the Windows confirmation screen (UAC).
4. Downloading "the ESP32 tools and libraries" takes a few minutes to over ten minutes. Wait while the progress bar is moving.
5. A list of results appears at the end. If everything is "✔", setup is complete. If there is a "✗", check the log in the same folder (`setup_windows.log` / `setup_mac.log` / `setup_ubuntu.log`) and run the script again (it is safe to run it any number of times).

- **Ubuntu**: If you added yourself to the "dialout group", log out and log in again (this enables writing over USB).
- **Mac**: Opening the script by double-clicking may be blocked by macOS, so run it from Terminal as described above.

## 3. Turn off Restricted Mode in VS Code (important)
At the end of the script, VS Code opens the `Meridian_LITE_for_ESP32` folder.  
VS Code opens a folder in "**Restricted Mode**" the first time. **PlatformIO does not run in Restricted Mode**, and "Open Config Editor" in the next step does not appear. Turn it off in one of the following ways.

**A. When a confirmation screen appears (first time the folder is opened)**  
When "Do you trust the authors of the files in this folder?" appears,  
→ press "**Yes, I trust the authors**".  
(If you pressed "No, I don't trust the authors", go to B.)

**B. When the folder is already open in Restricted Mode**  
You are in Restricted Mode if you see either of the following.
- A banner at the top of the window that says "Restricted Mode is intended for safe code browsing…"
- "**Restricted Mode**" at the bottom left of the window (left end of the status bar)

How to turn it off:
1. Press "**Manage**" in the banner, or "**Restricted Mode**" at the bottom left.
2. The "Workspace Trust" tab opens.
3. Press the "**Trust**" button.  
   (If you cannot find the banner or the button: press `Ctrl+Shift+P` (`Cmd+Shift+P` on Mac), type "Workspaces: Manage Workspace Trust" and select it. The same tab opens.)

When Restricted Mode is off, the banner and the "Restricted Mode" indicator at the bottom left disappear.

**Wait for PlatformIO to get ready**  
1. Wait until the **ant-face icon** (PlatformIO) appears on the left edge of the window. The first time, PlatformIO may take several minutes to get ready (progress is shown at the bottom right).
2. Press the ant icon and wait until `esp32dev` appears under "PROJECT TASKS".

## 4. Configure with the Config Editor and write to the ESP32
First, check operation with **the ESP32-DevKitC alone** (not inserted in the board).

1. Connect the ESP32-DevKitC to the PC with a USB cable.
2. In VS Code, press the ant icon → "PROJECT TASKS" → `esp32dev` → `Custom` → **`Open Config Editor`**.  
   The Config Editor opens in Chrome (the program that helps with the build (helper) starts at the same time).  
   If the OS is set to reduce animations (for example "Reduce Animation" in the Ubuntu accessibility settings), the opening animation is not shown. This does not affect operation.
3. Press "**Load Config**" at the top of the page and select `Meridian_LITE_for_ESP32` → `src` → `config.h`.  
   If the browser asks for permission to read and write the file, allow it. The `keys.h` next to it is loaded as well (the first time, if there is no `keys.h`, press "New keys.h" to create it).
4. Select **`ESP32_TEST`** in "**Preset:**" at the top of the page (see "About the presets" below).
5. Enter the WiFi settings in "**keys.h Settings**".
   - `WIFI_AP_SSID`: the name (SSID) of the 2.4GHz access point
   - `WIFI_AP_PASS`: its password
   - `WIFI_SEND_IP`: the IP address of this PC. Press "**My IP**" next to it to show the command for finding it (Windows: `ipconfig | findstr IPv4`, Mac: `ipconfig getifaddr en0`, Ubuntu: `hostname -I`). Run it in a terminal and enter the `192.168.…` address it shows.
6. Press "**Save Config**" at the top of the page. `config.h` is overwritten. If you are asked "Save keys.h?", press "**Save keys.h**".
7. In the writing area, check that the selection on the left matches your ESP32 type (`ESP32_DevKitC(WROOM-32E)` for ESP32-WROOM-32, `ESP32_DevKitC(WROVER-E)` for ESP32-WROVER-E).
8. Press "**Build & Write**". When the build finishes, a port selection screen appears. Select the ESP32 port and press "Connect".  
   (Example port names: `COM3` etc. on Windows, `cu.usbserial-…` / `cu.SLAB_USBtoUART` on Mac, `ttyUSB0` on Ubuntu)  
   The first build takes several minutes. Wait until writing is finished.
9. Press "**Read**" in "**ESP32 IP (Serial)**". The ESP32 restarts, and the ESP32's IP address (for example `192.168.1.12`) is read from its startup output and shown.

<details>
<summary>If writing does not work</summary>

- Try pressing "Build & Write" again.
- On older ESP32-DevKitC boards, writing may work if you hold down the ESP32's **BOOT** button (IO0) when writing starts.
- If no port appears, check the USB cable (one that supports data transfer) and the USB serial driver (CP210x / CH340).
- On Ubuntu, check that you logged in again after joining the dialout group.
</details>

## 5. Check communication with the browser console
1. Press "**Open Console**" at the top of the Config Editor page. `Meridian_console_lite.html` opens in another tab, with the IP read in step 4-9 already entered in "**Board IP**".  
   (If it is not entered, type the IP from step 4-9 by hand. Leave `Network:` at `WIFI(DHCP)`.)
2. Press "**Connect**".
3. Communication is working when the status display on the right shows "**Receiving**", the numbers of `FRAME PC: … BOARD: …` in Message keep increasing, and the rate is **around `100Hz`**.
4. With `ESP32_TEST`, the ESP32 returns sine-curve values for L line No. 0 (**L0**), so the **L0** slider in Axis Monitor moves left and right.

<details>
<summary>If communication does not work</summary>

- If "Connect" says the helper does not start, run `Open Console` (`esp32dev` → `Custom`) once in VS Code.
- Check that `WIFI_SEND_IP` in `keys.h` matches the IP of this PC (the PC's IP can change). After fixing it, do Save Config → Build & Write again.
- Check that the PC and the ESP32 are connected to the same access point (the same network). The ESP32 can connect only to 2.4GHz.
- The firewall may be blocking incoming data. Run the firewall task of the setup script.
- Try restarting the ESP32 by pressing its **EN** button.
</details>

## 6. About the presets
"Preset:" in the Config Editor switches a set of commonly used settings at once. After selecting one, apply it to the ESP32 with "Save Config" → "Build & Write".

### ESP32_TEST (first operation check)
Settings for checking communication with the ESP32-DevKitC alone. No servos are used.
- `MODE_ESP32_STANDALONE 1`: runs without being inserted in the board. Instead of servos, returns sine-curve values for L0
- `MOUNT_SERVO_TYPE_L` / `_R`: `0` (no servos)
- `MOUNT_IMUAHRS NO_IMU`, `MOUNT_SD 0`, `MOUNT_PAD PC` (no sensor, SD card or remote controller)

### BOARD_TEST(One Servo) (move one servo on the board)
After checking communication with ESP32_TEST, insert the ESP32-DevKitC into the **Meridian Board -LITE-**, connect just one servo, and move it.

**Differences from ESP32_TEST**

| Item | ESP32_TEST | BOARD_TEST | Meaning |
|---|---|---|---|
| `MODE_ESP32_STANDALONE` | 1 | **0** | Inserted in the board; moves real servos |
| `MRD_BOARD_SERVO_IF` | 0 | **1** | Servo circuit of the board. 1: SN74LXC1T45 version (current), 0: old 3-state buffer version (the R line pins are different. [docs/Meridian_Board_LITE_pinassign_20250407.png](docs/Meridian_Board_LITE_pinassign_20250407.png)) |
| `MOUNT_SERVO_TYPE_L` | 0 | **43** | Servo type of the L line. 43 = KONDO ICS 3.5 / 3.6 |
| Slot No. 0 of the L line (`IXL_MT`) | None | **43** (ID 0, forward, trim 0) | Connect one servo to L0 |
| `SERVO_BAUDRATE_L` / `_R` | 115200 | **1250000** | Communication speed of ICS servos |
| `SERVO_TIMEOUT_L` / `_R` | 4 | **2** | Time to wait for a servo reply (ms) |
| `MONITOR_FRAME_DELAY` | 0 | **1** | Shows on the serial monitor when processing is delayed |
| `CHECK_EEPROM_RW` | 1 | **0** | Does not show the EEPROM pages at startup |

The R line (`MOUNT_SERVO_TYPE_R`) stays at 0 (not used).

**What to connect**
- One KONDO ICS 3.5 / 3.6 servo (KRS series, etc.). Set its **ID to 0** beforehand (set the ID with KONDO's ICS Manager or similar).
- Connect the servo to the **ICS_L** (L line) connector on the board.
- Connect a power supply suitable for the servo (the battery included with the KHR, a regulated power supply, etc.) to **12Vin** on the board. USB power alone cannot move servos.
- If you use the old 3-state buffer version of the board, set `MRD_BOARD_SERVO_IF` to `0` before Save Config.

**How to move it**
1. Turn on the board power, do steps 6 to 9 of section 4 (Save Config → Build & Write → Read), and Connect as in section 5.
2. Check "**Power**" in the console to apply torque to the servo (it holds its current angle).
3. Check "**Demo**" to make the L0 servo swing back and forth by about ±30°.  
   To move it with the slider, uncheck Demo, check "**Enable**", and move the **L0** slider in Axis Monitor.
4. When finished, uncheck "Power" (the servo torque is released).

### KHR_3HV (mount on a KHR-3HV)
Settings for mounting the Meridian Board -LITE- on Kondo Kagaku's biped robot **KHR-3HV**. The main differences from BOARD_TEST are as follows.
- Both the L line and the R line use ICS servos (`MOUNT_SERVO_TYPE_L` / `_R` = 43), and slots are registered for each joint
- Uses the 9-axis sensor BNO055 (`MOUNT_IMUAHRS BNO055_AHRS`) and the SD card (`MOUNT_SD 1`)
- `EEPROM_LOAD 1`: loads the servo settings saved from the console (trim, etc.) at startup

For assembly and adjusting servo IDs, rotation directions and trims, see "Getting started 2 (old version, to be revised)" below and "Trim" in the console.

<br><hr>  

# Running the ROS demo  
Meridian_TWIN can be linked with Unity.  
Try "Running the ROS demo" in the repository below.  
[https://github.com/Ninagawa123/Meridian_TWIN/tree/main](https://github.com/Ninagawa123/Meridian_TWIN/tree/main)  
  
# Using a remote controller  
**KRR-5FH/KRC5-FH**  
Set "#define MOUNT_PAD KRR5FH" in config.h and upload it to the board.  
Connect the KRR-5FH receiver to the **R line** of the board. Pair the KRC-5FH as described in the product manual.  
The received signal is stored in Meridian, so you can check the button input in Meridian_console.py.  
  
**Wii Remote**  
The Wii Remote is a bonus feature. (Meridian communication becomes slightly slower.)  
Set "#define MOUNT_PAD WIIMOTE" in config.h and upload it to the board.  
Pressing the 1 and 2 buttons of the Wii Remote together right after startup establishes pairing. The Nunchuk stick also works as the left analog stick.  
The HOME button works as calibration (reset) of the analog stick.  
  
# Version history  

### 2026.11.03 v1.4.0  
Supports editing config.h in HTML.  
Supports servos from various manufacturers.  
Also includes features from v1.2.0.  

### 2026.04.26 v1.1.1  
Merged the hotfix.  

### 2025.06.14 v1.1.1  
Supports WiFi fixed IP and wired LAN.  
Supports trim mode.  
  
### 2024.08.18 v1.1.1  
Split the code into modules, with the same structure as Meridian_TWIN v1.1.0.  
Introduced naming rules and did a large refactoring.  
Increased the code shared with Meridian_TWIN v1.1.1.  
  
### 2024.08.19 v1.0.2  
With the release of v1.1.1, which was heavily refactored, the latest of the old versions was named v1.0.2.  
  
### 2023.09.15 v1.0.1  
Added \#define ESP32_STDALONE 0 to config.h. Setting it to 1 enables a communication test with the ESP32 alone.
In that case, servo values are not read; instead, a +-30 degree sine curve is continuously written as the servo value of L0. 
  
# Troubleshooting    
  
## No data from the BNO055!  
**Cause: pull-up resistors are needed**  
If I2C communication with the BNO_055 does not work, pulling up with resistors of about 10kΩ as in the photo may improve the I2C communication quality.  
<img width="400" alt="pullup" src="./docs/images/pullup.jpg">  
  
## None of the L line servos respond! (ESP32-WROVER-E)
Even on an ESP32DevKitC, if the module is an ESP32-WROVER-E, PIN 16 and 17 are used internally and are not available to the user.  
This can be fixed by modifying the ESP32DevKitC and the board and changing the code as follows. (2025.08.23)  

##### WROVER fix STEP 1  
The pins need to be swapped.  
First, pull out or cut PIN16 and PIN17 of the ESP32DevKitC (WROVER version).  
The pins come out more easily when heated with a soldering iron.  
Rest the leg of the pin on the corner of something hard, thick and flat, and push the board down firmly while keeping the soldering iron on it; the pin should come out from the top of the board.  
Work very carefully.    

<img width=400 alt="lite_pinassign" src="./docs/images/GettingStarted_16.png">  

##### WROVER fix STEP 2  
Connect PIN13 and PIN14 to the places on the board for PIN16 and PIN17, respectively.
Wire them on the back of the board, referring to the figure.  

<img width=400 alt="lite_pinassign" src="./docs/images/GettingStarted_17.png">  


##### WROVER fix STEP 3  
Change the pin assignment in the code.  
Change the pin assignment part of the "platformio.ini" file as follows.  
```
build_flags =
	-D CORE_DEBUG_LEVEL=ARDUHAL_LOG_LEVEL_NONE
	-D TX1=27
	-D RX1=32
#	-D TX2=17
#	-D RX2=16
	-D TX2=14
	-D RX2=13
```

##### WROVER fix STEP 4  
Mount the ESP32DevKitC on the board and write the code.  
After a restart, communication should work correctly if the servos are connected.  
  
## Other information    
The code naming rules follow LLVM, and they are described in comments in the "Meridian_LITE_for_ESP32/.clang-format" file.    
Flowcharts are also published in Docs; use them when modifying the code.      
For details of the system, such as the library functions and variable tables, see the following site.  
[https://ninagawa123.github.io/Meridian_info/](https://ninagawa123.github.io/Meridian_info/) (Japanese)  

<details>
<summary>File structure</summary>
  Meridian_LITE_for_ESP32<br>
│<br>
├── lib<br>
│   ├── IcsClass_V210  // Library for KONDO servos<br>
│   ├── wiimote        // Library for the Wii Remote<br>
│   └── gs2d           // Servo library planned for future support<br>
│<br>
├── src<br>
│   ├── config.h       // Main Meridian config settings<br>
│   ├── keys.h         // WiFi SSID and password<br>
│   ├── main.cpp       // Main program<br>
│   ├── main.h         // Header file of the main program<br>
│   │<br>
│   ├── mrd_eeprom.h   // EEPROM<br>
│   ├── mrd_move.h     // Motion settings<br>
│   ├── mrd_disp.h     // Messages<br>
│   ├── mrd_bt_pad.h   // Remote controller pad<br>
│   ├── mrd_sd.h       // SD memory<br>
│   ├── mrd_servo.h    // Servo processing (dispatch to each protocol layer)<br>
│   ├── mrd_wifi.h     // WiFi<br>
│   ├── mrd_wire0.h    // I2C<br>
│   ├── mrd_util.h     // Small functions<br>
│   └── mrd_module     // Module directory<br>
│       ├── mv_firstIK.h    // Simple IK (not defined)<br>
│       ├── mv_motionplay.h // Motion playback (not defined)<br>
│       ├── sv_base.h       // Base of servo communication (half-duplex UART, send/receive, stepper, common parts)<br>
│       ├── sv_dxl2.h       // Dynamixel control (not defined)<br>
│       ├── sv_ftbrx.h      // Futaba servo control (not defined)<br>
│       ├── sv_ftc.h        // Feetech servo control (not defined)<br>
│       └── sv_ics.h        // KONDO servo control  <br>
│<br>
├── .clang-format  // Code format settings for VSCODE<br>
└── platformio.ini<br>
</details>

<details>
<summary>Flowchart</summary>
<img width="600" alt="Meridian_Lite_flowchart" src="./docs/images/Meridian_Lite_flowchart_v1.4.0.png">
</details>


<br><hr>  

# Old version instructions (to be revised)
The following is the previous Getting started. For the new steps, see "Getting Started" at the top.

# Getting started 1 (old version, to be revised)
  
First, check operation with a minimal setup that uses only the ESP32DevKitC.  
  
## Prerequisite knowledge  
To check the operation of Meridian_LITE,  
- experience with electronics projects using Arduino (blinking an LED is enough)  
- experience running Python code (no coding knowledge needed)  
  
and other very basic prerequisite knowledge are needed.  
If there is anything you do not understand, please take this opportunity to learn from introductory books or videos.  
Everything else is explained here as fully as possible.  
    
## What you need for the operation test
- [ESP32-DevKitC](https://www.espressif.com/en/products/devkits/esp32-devkitc/overview) (microcontroller board, (use [a genuine Espressif product](https://www.espressif.com/en/products/devkits/esp32-devkitc/overview). From v1.4.0, ESP32-WROVER-E is supported in addition to ESP32-WROOM-32.)  
- A PC with WiFi (Windows, Mac or Ubuntu)  
- A WiFi access point (supporting 2.4GHz)  
- A USB cable (to connect the ESP32devkitC and the PC)  
- [PlatformIO](https://platformio.org/), an application for development and writing to the board  
- A Python environment  

<img width=500 alt="lite_pinassign" src="./docs/images/GettingStarted_15.png">  

  
## Installing PlatformIO  
Install PlatformIO for your environment.  
Reference URLs:  
https://qiita.com/JotaroS/items/1930f156aab953194c9a (Japanese)  
https://platformio.org/  
  
## Installing the ESP32-DevKitC development environment
Start PlatformIO and search for "ESP32" in the search box of "Platforms".  
  
<img width="300" alt="GettingStarted_1" src="./docs/images/GettingStarted_1.png">
  
"Espressif 32" is found; install version "7.1.3".      
## Download the files  
<img width="400" alt="GettingStarted_Download" src="./docs/images/GettingStarted_Download.png">
From "Code" at the top right of this site, choose ZIP format or similar, download it, and extract it to a suitable location.   
(Of course, git clone etc. also works.)  

## Open the workspace  
From the VSCode File menu, select "Open Workspace from File...", and open "Meridian_LITE_for_ESP32" → "Meridian_LITE_for_ESP32.code-workspace" in the Meridian_LITE (Meridian_LITE-main) folder prepared above.  
The required libraries are installed automatically in VSCode when the file is opened.  



Tips : In Restricted Mode (a notice and a link appear at the top of the VSCode window), remove the restriction from the "Manage" link, and PlatformIO will be installed.  
    
### Editing keys.h  
In keys.h, for the part  

```
#define AP_SSID "xxxxxx"             // アクセスポイントのAP_SSID  
#define AP_PASS "xxxxxx"             // アクセスポイントのパスワード  
#define SEND_IP "192.168.1.xx"       // 送り先のPCのIPアドレス（PCのIPアドレスを調べておく）  
```
  
set the **SSID** and **password** of the **2.4GHz access point** of the WiFi to connect to.  
(*The ESP32-DevKitC does not support 5GHz.)  
Also set the **IP address of the PC to communicate with**.  
<details>
<summary>How to find the PC's IP address</summary>
Windows : open a terminal and run the ipconfig command<br>
Ubuntu : run the ip a command in a terminal<br>
Mac : from the WiFi icon at the top right of the screen, "Network" preferences...<br>
You can check it there.  
</details>

<details>
<summary>Improving communication speed</summary>
Connecting the PC to the 2.4GHz band instead of the 5GHz band may also improve the quality of Meridian communication.<br>
This is because it removes the short time the WiFi router needs to convert between 5GHz and 2.4GHz.  
</details>

### Editing config.h  
For the standalone ESP32-DevKitC test, change the config.h settings as follows.  
  
```config.h:around line 102
...
// 各種ハードウェアのマウント有無
#define MOUNT_SD      0      // SDカードリーダーの有無 (0:なし, 1:あり)
#define MOUNT_IMUAHRS NO_IMU // IMU/AHRSの搭載 NO_IMU, MPU6050_IMU, MPU9250_IMU, BNO055_AHRS, LSM6DSV16X_IMU
#define MOUNT_PAD     PC     // ジョイパッドの搭載 PC, KRR5FH, WIIMOTE (MERIMOTE, BLUERETRO はLITE未対応. PCからの値をそのまま使う)

// 動作モード
#define MODE_ESP32_STANDALONE 1 // ESP32をボードに挿さず動作確認（0:NO, 1:YES）
#define MODE_UDP_RECEIVE      1 // PCからのデータ受信（0:OFF, 1:ON, 通常は1）
#define MODE_UDP_SEND         1 // PCへのデータ送信（0:OFF, 1:ON, 通常は1）
...
```
  
## Checking the build and uploading (writing) to the ESP32-DevKitC  

### Checking the build
Press the **check mark button** at the bottom left of the VSCode window to build.  
If "====== [SUCCESS] Took x.xx seconds" is shown, the build succeeded.  
  
<img width="600" alt="GettingStarted_9" src="./docs/images/GettingStarted_9.png">
  
### Uploading to the ESP32-DevKitC
Connect the PC and the ESP32-DevKitC with a USB cable, and press the **arrow button** next to the check mark to upload the code to the ESP32.  
  
<details>
<summary>If uploading to the ESP32 does not work</summary>
Even if uploading fails, it may succeed after a few tries, so please try again.<br>
On older ESP32DevKitC boards, pressing the EN button when uploading starts may help. <br>
Also, putting a 10uF ceramic capacitor between EN and GND of the ESP32DevKitC may allow writing without pressing the EN button.<br>
</details>
  
### Checking the IP address of the ESP32-DevKitC  
Open the serial monitor with the **plug icon button** at the bottom left of the VSCode window, or in the "Terminal" tab.  
Press the **EN button** on the ESP32-DevKitC; the ESP32 restarts and shows a message like the following.  
  
```
...
WiFi connecting to => ********
WiFi successfully connected.
PC's IP address target => 192.168.**.**
ESP32's IP address => 192.168.xx.xx

-) Meridian -LITE- system on ESP32 now flows. (-
```
Write down the number of **ESP32's IP address** here.  
(If you missed it, reset the ESP32 and it is shown again.)  
  
## Setting config.h with the HTML file  
  
You can also configure various settings by opening "meridian_config_editor.html" in the Chrome browser.  
  
<img width="600" alt="GettingStarted_Download" src="./docs/images/GettingStarted_html1.png">  
1. Press the "Load Config" button at the top of the page, and open Meridian_LITE (etc.) > Meridian_LITE_for_ESP32 > config.h in the file selection.<br>  
2. Select "ESP32_TEST" or another preset in "Preset:" at the top of the page. This is a test mode in which the servos do not move and dummy signals are sent.  <br>  
3. Enter the current PC's IP address in "keys.h Settings". (The My IP button shows how to find the IP in a terminal.)<br>  
4. Set any other items as needed.<br>  
5. Press the "Save Config" button at the top of the page to overwrite config.h.<br>  
6. Go back to VS CODE and upload to the ESP32-DevKitC.<br>  

## Installing and starting Meridian console
### Installing Meridian console  
Start [Meridian console](https://github.com/Ninagawa123/Meridian_console), one of the Meridian communication programs for the PC.    
For how to download and install it, follow the URL below.  
https://github.com/Ninagawa123/Meridian_console  

You need the **ESP32's IP address** you wrote down earlier.  

### Starting Meridian console  
Start Meridian console; when the ESP32DevKitC is powered on, communication starts automatically.  
When communication succeeds, Meridian console starts moving.  
Communication is successful when **PCframe** and **BOARDframe** at the bottom of the window count up and **99~100Hz** is shown.
If Preset:ESP32_TEST is selected, sine-curve values are sent as dummy values for servo ID 0 of the Left line.  
  
<img width="600" alt="GettingStarted_Download" src="./docs/images/GettingStarted_12.png">

<details>
<summary>If communication does not work</summary>
- Restart the ESP32DevKitC while Meridian console is running.<br>
- Check the send and receive IP addresses, especially the third number.<br>
- Check that the WiFi router supports 2.4GHz and that you are connected to the 2.4GHz SSID.<br>
- Check the contents of config.h.<br>
- On Windows, you may need to change the firewall settings.<br>
</details>
  
<br><hr>  

# Getting started 2 (old version, to be revised)
This section explains the setup using the example of mounting the Meridian Board on Kondo Kagaku's small biped robot kit **KHR-3HV**.  
  
## What you need for the KHR-3HV Meridian operation test
- The items for the operation test described above
- A [KHR-3HV](https://kondo-robot.com/product-category/robot/khrseries) (Japanese) robot
- A power supply (the battery included with the KHR, a regulated power supply, etc.)
- Meridian Board - LITE -
  
## About Meridian Board - LITE -  
<img width="400" alt="lite_pinassign" src="./docs/images/Meridian_LITE_Board.png">  
  
"Meridian board -LITE-" is a board with two half-duplex communication circuits for servo control and basic I/O pins such as SPI and I2C. An ESP32DevKitC is mounted on it, and servos and sensors are connected to it.  
  
### How to make or get the board
- [The schematic is published](docs/Meridian_Board_LITE_schema.pdf), so you can make the board yourself.  
- Finished boards are also distributed. [https://1985b.booth.pm/](https://1985b.booth.pm/)
- [The TWIN version is here](https://github.com/Ninagawa123/Meridian_TWIN); it is faster and has more I/O ports.
    
## Docking the Board and the ESP32DevKitC  

<img width="400" alt="GettingStarted_Download" src="./docs/images/GettingStarted_13.png">

Mount the ESP32DevkitC so that its USB connector faces the Meridian -LITE- logo, as in the figure above.  
To connect the board to the PC, use the USB of the ESP32DevkitC as it is.    
  
## Pin assignment    
<img width="800" alt="lite_pinassign" src="./docs/Meridian_Board_LITE_pinassign_20250407.png">
The pin assignment is as shown above. <br>
IO corresponds to the pin numbers of the ESP32DevkitC.<br>  
If you do not use SPI or the SD card, you can give the assigned pins other roles, for example by combining them with GND.<br>   
Pins marked F are not connected. You can give them any function by soldering a wire from them to any point on the back, referring to the ESP32DevkitC datasheet etc.<br>  
<br>  
In particular, inserting a servo connector reversed or shifted puts a load on the half-duplex circuit and destroys the IC on the board instantly. Be very careful when connecting.<br>  
    
## Mounting on the KHR-3HV and extending functions  
<img width="400" alt="Mount_KHR37" src="./docs/images/Meridian_LITE_Mount_KHR3.png">

As in the figure above, the board can be fixed in the backpack of the KHR-3HV without modifying the robot.<br>  
Putting a spacer of about 1~2mm between the backpack and the board avoids interference with the bottom of the board.<br>  
Connect the servo connectors, referring to the pin assignment figure.<br>  
Connect them so that the servo signal wire (the tab of the connector) faces inward.<br>  
The power cable is not needed for the first test. (The board runs on 5V via USB.)<br>  
  
<details>
<summary>About extending peripherals</summary>
<b>SD card:</b><br>
The SD card holder [AE-MICRO-SD-DIP] sold by Akizuki Denshi can be connected directly to the SPI terminals. In that case, attach a female pin header to the SD card holder.<br>
<b>9-axis sensor:</b><br>
The standard setup is the BNO055 [AE-BNO055-BO] sold by Akizuki, connected to I2C.<br>
<b>Remote controller:</b><br>
The KRR-5FH remote controller receiver can also be built in. It can be fixed simply using only the lower-left screw hole.<br>
The lid can still be closed, just barely.<br>
The Wii Remote is also supported and can be used right away by setting #define MOUNT_PAD WIIMOTE in config.h.<br>
</details>
  
## Changing the settings and uploading to the ESP32-DevKitC   

### Editing config.h  
Update the contents of config.h as appropriate for your KHR-3HV.  
Preset:KHR-3HV in meridian_config_editor.html has basic values for the 22-axis version.  
  
Comments in the code describe the settings.  
The main changes are as follows.  
  
```  
...
// 各種ハードウェアのマウント有無
#define MOUNT_SD      0      // SDカードリーダーの有無 (0:なし, 1:あり)
#define MOUNT_IMUAHRS NO_IMU // IMU/AHRSの搭載 NO_IMU, MPU6050_IMU, MPU9250_IMU, BNO055_AHRS, LSM6DSV16X_IMU
#define MOUNT_PAD     KRR5FH // ジョイパッドの搭載 PC, KRR5FH, WIIMOTE (MERIMOTE, BLUERETRO はLITE未対応. PCからの値をそのまま使う)

// 動作モード
#define MODE_ESP32_STANDALONE 0 // ESP32をボードに挿さず動作確認（0:NO, 1:YES）
#define MRD_BOARD_SERVO_IF    1 // ボードのサーボUART回路（0:3ステートバッファ版, 1:SN74LXC1T45版）
#define MODE_UDP_RECEIVE      1 // PCからのデータ受信（0:OFF, 1:ON, 通常は1）
#define MODE_UDP_SEND         1 // PCへのデータ送信（0:OFF, 1:ON, 通常は1）
...

// 各サーボ系統の最大サーボマウント数
#define IXL_MAX 15 // L系統の最大サーボ数. 標準は15.
#define IXR_MAX 15 // R系統の最大サーボ数. 標準は15.

// L系統のサーボのマウントの設定
int IXL_MT[IXL_MAX] = {... // サーボを設定している箇所に43, それ以外は0を設定.

// R系統のサーボのマウントの設定
int IXR_MT[IXR_MAX] = {... // サーボを設定している箇所に43, それ以外は0を設定.  
...

```

### Board version and communication settings (v1.4.0)
- `MRD_BOARD_SERVO_IF`: set it to match the circuit of your board. `1` (default) is the SN74LXC1T45 version (R line TX=14 / RX=13; the TX output is turned off while receiving), and `0` is the old 3-state buffer version (R line TX=17 / RX=16). Whether there is a transmit echo is detected automatically at startup in both cases. `0` uses GPIO16/17, so it causes a build error with env `esp32wrover` (with PSRAM).
- `PIN_RESET_LAN`: by default the W5500 reset is not wired (`-1`). If you wire it, set a free GPIO (14 overlaps with the R line TX of the SN74LXC1T45 version).
- `UDP_FAILSAFE_MS`: disabled with `0` (default). With 1 or more, when no valid frame arrives from the PC for that time (ms), the commands of all servos are set to 0 (torque off), and they return to normal when frames arrive again.
- Over WiFi, the board accepts only packets coming from `WIFI_SEND_IP`. Frames stored in the receive buffer are not discarded; they are read one per frame in the order they arrived (duplicate or late old frames are identified by sequence number and not used). If WiFi cannot connect at startup, the board keeps running and tries to reconnect every few seconds (the error LED is on while disconnected).
- When frame processing does not finish within `FRAME_DURATION`, the board sets error bit 11 in its reply and turns on the error LED, and makes up the delay in the next frame (`MONITOR_FRAME_DELAY 1` shows the delay on the serial monitor).
- The EEPROM has 16 pages (`EEPROM_SIZE 2880`). From the EEPROM panel of the console you can read a page (10200+p), write a page (10300+p) and restart the board (10400). **With `EEPROM_SET 1`, P0 to P2 are rewritten with the config.h values at every startup (the default is `EEPROM_SET 0`. To keep using saved values after startup, use `EEPROM_SET 0`, `EEPROM_LOAD 1`).** For details, see section 0 ("Firmware implementation in LITE 1.4.0") of [docs/EEPROM_LAYOUT.md](docs/EEPROM_LAYOUT.md) (Japanese).

### Uploading to the ESP32-DevKitC
Connect the PC and the board with USB, and upload the contents to the microcontroller.  
The board is powered via USB, and the startup status is shown as messages on the serial monitor.  
The board side is now ready.  

## Starting Meridian console  
Start Meridian console in the same way as before.  
  
### Checking communication  
When communication starts, it is successful if **PCframe** and **BOARDframe** at the bottom of the window count up and **99~100Hz** is shown.  
     
<img width="600" alt="Meridian_console_py" src="./docs/images/GettingStarted_14.png">  
  
Servos are connected this time, but in the initial state all servos have torque off.  
When you move the robot's joints by hand, the current angles are reflected in the Meridian console sliders.  
  
<details>
<summary>If something behaves strangely</summary>
<b>The communication rate does not reach 100Hz : </b><br>
- Check that the WiFi router is nearby.<br>
- With too many servos, the communication rate may not reach 100Hz. Check the servo wires and power supply.<br>
- On the KHR-3HV, even one servo that does not respond greatly lowers the communication rate.<br>
- 100Hz may also not be reached if the servo communication speed is slow or too many servos are connected.<br>
- Also try setting the servo mounts to one servo on each side.<br>
- The rate also drops when a Wii Remote is connected. This is by design.<br>
<br>
<b>Servo values fluctuate wildly : </b><br>
- Communication is unstable if the servo cables are too long.<br>
<br>
<b>Only the L line or only the R line works :  </b><br>
- The half-duplex circuit may be broken.<br>
- The pin settings in PlatformIO.ini may not be applied.<br>
<br>
<b>Some servos do not respond : </b><br>
For some reason a servo may be factory reset, so that its ID is rewritten to 0 or its communication settings are changed.<br>  
Not only does that servo stop responding, but its torque may turn on by itself, or other servos may malfunction because of an ID conflict.<br>
Set the mount of that servo to 0 in config.h, restart, and find the problem.<br>
<br>
<b>Servo values cannot be read depending on the power-on order : </b><br>
If you turn on the board first and the servos later, the servo values may not be readable.<br>
In that case, turn on the servos first, or press the ESP32 reset (EN) button after turning on the servos.<br>
(Some servos do not communicate on a 5V supply, so this applies when the servos have their own power supply separate from the board.)<br>
<br>
<b>A few % communication errors occur when linked with the PC :  </b><br>
Cause 1: within the specification<br>
Serial communication with the servos in particular runs at the very limit of the ESP32's speed.<br>
Errors of less than 1%, about one frame every few seconds, may occur; this is normal operation, and the software compensates for them.<br>
Cause 2: insufficient power to the servos<br>
If the power supply to the servos is insufficient, communication with the servos becomes unstable. In that case, supply power to the servos properly.<br>
Servos may respond even with power from the USB port, but many do not.<br>
Cause 3: board overheating<br>
An overheated ESP32 can also cause malfunctions.<br>  
Attaching a heat sink to the ESP32 is a good idea, and blowing air on it with a fan is also effective.<br>
Cause 4: BT remote controller connected to the ESP32<br>
Connecting a Wii Remote to the ESP32 is supported as a bonus feature, but it causes a few % of errors. (This is currently normal behavior. Improvements from anyone are welcome!)<br>
<br>
<b>The ESP32 resets irregularly :  </b><br>
A forced reset may occur during use because of a temporary power shortage, for example. Supply enough power to the board.<br>  
If the servos are powered from the board's USB communication cable, it will be difficult to turn servo torque on.<br>
Adding a capacitor to the power source of the ESP32 on the board can also reduce resets caused by power shortage.<br>
</details>

## Adjusting the servo settings  
Note that turning on all servos will probably cause a power shortage with USB power.  
Because the initial positions of the servos are not set yet, joints may rotate in unexpected directions at startup and put a heavy load on them, so be careful.  
After adjusting the initial positions, it may be possible to turn on all servos when there is almost no load on the motors, for example with the robot hanging.  
  
ID mapping and adjustment of rotation direction and trim can be done with [Meridian_console](https://github.com/Ninagawa123/Meridian_console).  
The setup procedure is described in [the README of Meridian_console](https://github.com/Ninagawa123/Meridian_console).  
  
[![dance](https://img.youtube.com/vi/Wfc9j4Pmr3E/0.jpg)](https://www.youtube.com/watch?v=Wfc9j4Pmr3E)  
  
After the servo settings are done, connect power to the board and run the demo from Meridian console; the robot performs a smooth dance updated at 100Hz.  
    

<br><hr>  

## License

MIT License ([LICENSE](LICENSE)). Each library in `Meridian_LITE_for_ESP32/lib/` follows its own license. 
