**English** | [日本語](README_ja.md)

# Meridian_LITE v1.4.0

Meridian_LITE is part of the Meridian flow system, which turns a robot into a real-time digital twin.  
While controlling sensors and servos, it shares the robot's state with a PC or other devices at 100Hz.  
In other words, the movement of the real robot and that of a virtual robot on the PC can be fully synchronized.  
To use it, write the files in this repository to a microcontroller board with WiFi, such as an ESP32, and mount the board on the robot.  
  
<img width="100%" alt="Meridian flow system lite" src="https://raw.githubusercontent.com/Ninagawa123/Meridian_LITE/main/docs/images/Meridian_flowsystem_lite.png">

## Meridian flow system: linking hardware and software

The core of the system is [**Meridim90**](https://ninagawa123.github.io/Meridian_info/#Protocol/Meridim90/overview90/) (Japanese), a compact, general-purpose data array.
This array circulates between devices at high speed as an intermediate protocol, so that they can share state data in real time.  
The major advantage of Meridim90 is that hardware, such as command servos and sensors from different manufacturers and with different protocols, can freely coexist and work together with software, such as Mujoco, ROS and other existing development environments and simulators.  
The whole system that handles the Meridim array is called the Meridian flow system, or Meridian for short.  

[![sync](https://img.youtube.com/vi/4ymSV_Dot-U/0.jpg)](https://www.youtube.com/watch?v=4ymSV_Dot-U)

Meridian_LITE, in this repository, is the ESP32 (ESP32-DevKitC) version.  
Meridian started as an open-source project in 2021, and support for more hardware and software is still being added.

<br><hr>  

# Quick Start
This section explains the steps that take you to a first successful run.  

- Set up the development environment with the setup script  
- Configure the ESP32 and write to it from the Chrome browser  
- Check that the ESP32 and the PC can communicate  
  
The Quick Start covers everything up to this point.  
The steps are almost the same on Windows / Mac / Ubuntu. Only the parts that differ by OS are described separately.
<br><br>
  
## 0. What you need
- [ESP32-DevKitC](https://www.espressif.com/en/products/devkits/esp32-devkitc/overview) (ESP32-WROOM-32 / ESP32-WROVER-E)  
- A USB cable that supports data transfer (a charge-only cable cannot be used for writing)  
- A PC that connects to WiFi (Windows 10 / 11, macOS, Ubuntu 22.04 / 24.04)  
- A **2.4GHz** WiFi access point (the ESP32 cannot connect to 5GHz)  
- [Google Chrome](https://www.google.com/chrome/) (Edge also works on Windows). Used to write to the ESP32  
- [Visual Studio Code](https://code.visualstudio.com/) (VS Code). On Windows, the setup script can also install it  
  <br>
  <img width=400 alt="lite_pinassign" src="./docs/images/GettingStarted_15.png">  
  <br><br>
  
## 1. Download the files
Click "Code" → "Download ZIP" at the top right of this page, and extract the ZIP to a location that is easy to find.  
(Of course, `git clone` also works.)  
  
<ul>
<details>
<summary>Reference: files in the extracted folder (the "Meridian_LITE folder" below)</summary>
<ul>

```
Meridian_LITE folder
├── setup_windows.bat    // Setup for Windows
├── setup_mac.command    // Setup for Mac
├── setup_ubuntu.sh      // Setup for Ubuntu
├── meridian_config_editor.html // Settings page in the browser (Config Editor)
├── meridian_console_lite.html  // Browser console for communication with the PC
├── Meridian_LITE_for_ESP32     // ESP32 program (config.h, keys.h, etc.)
└── Others: README, README_ja, vendor, docs, LICENSE
```

</ul>
</details>
</ul>
<br>
  
## 2. Start the setup script

The script installs the related tools in one go, including PlatformIO (the tool used to build the ESP32 program and write it) and the tools and libraries for the ESP32.  
The setup dialogs are in Japanese. The steps below show the Japanese labels with their English meanings.


### ▪️ Windows

Double-click `setup_windows.bat`.

### ▪️ Mac

Run setup_mac.command in Terminal as `bash setup_mac.command`.  
(*Do not open setup_mac.command by double-clicking it.)

<ul>
<details>
<summary>Notes for Mac</summary>
<ul>

Do not double-click the script. Start it from Terminal.  
Open Terminal, type `bash ` (with a trailing space), drag and drop `setup_mac.command` into Terminal, and press Enter to run it.  

Double-clicking may show a message such as "The file “setup_mac.command” could not be executed because you do not have appropriate access privileges." or a message that the developer cannot be verified.  
If that happens, press "OK" and start the script from Terminal instead. With `bash`, it runs even without the execute permission.

</ul>
</details>
</ul>

### ▪️ Ubuntu

Run setup_ubuntu.sh in a terminal as `bash setup_ubuntu.sh`.  

<ul>
<details>
<summary>Notes for Ubuntu</summary>
<ul>

Open a terminal, type `bash ` (with a trailing space), drag and drop `setup_ubuntu.sh` into the terminal, and press Enter.

If a message says that zenity is missing, run the following command and then start the setup again.

```bash
sudo apt install zenity
```

If you added yourself to the "dialout group", log out once and log in again. This enables writing over USB.

</ul>
</details>
</ul>
<br>
  
## 3. What to do during setup (Mac, Windows and Ubuntu)

1. A list of tasks (checklist) appears. Leave the tasks that are checked from the start as they are, and run it. Tasks marked ［済］ (done) are already finished.
2. Also check "**最後に VS Code でプロジェクトを開く**" (Open the project in VS Code at the end) at the bottom of the list.
3. If a confirmation dialog appears along the way, press "実行する" (Run).  
Tasks that need administrator rights, such as the firewall, ask for a password or show the Windows confirmation screen.
4. Downloading the "ESP32 のツールとライブラリ" (ESP32 tools and libraries) takes from a few minutes to more than ten minutes. Wait while the progress bar is moving.
5. A list of results appears at the end. If everything is "✔", setup is complete.  
If there is a "✗", check the log in the same folder (`setup_windows.log` / `setup_mac.log` / `setup_ubuntu.log`) and run the script again. It is safe to run it any number of times.

<ul>
<details>
<summary>Valkey and Garnet (for advanced users)</summary>  
<ul>

To share data between applications, Meridian uses Valkey (Garnet on Windows), which keeps a database in the PC's memory.  
You can start it with "Valkey を起動する" (Start Valkey) in the checklist.  
On Windows, select "Garnet を起動する" (Start Garnet) instead of Valkey. This item is not checked at first.  

If Valkey is not installed, you need to install it first.

- **Mac**: Homebrew (`brew install valkey`)
- **Ubuntu 24.04 or later**: apt (`sudo apt install valkey-server valkey-tools`)
- **Windows**: winget (`winget install Microsoft.Garnet.DN8`)  
Windows uses [Garnet](https://github.com/microsoft/garnet), which is equivalent to Valkey. Selecting "Garnet を入れて起動する（winget）" (Install and start Garnet) in the checklist both installs and starts it.

All of them use port 6379.
Valkey / Garnet stops when the PC restarts. In that case, you can start it again from the Console described later.

</ul>
</details>
</ul>
<br>
  
## 4. Turn off Restricted Mode in VS Code (important)  

At the end of the script, VS Code opens the `Meridian_LITE_for_ESP32` folder.  
  
VS Code opens a folder in "**Restricted Mode**" the first time.  
**PlatformIO does not run in Restricted Mode**, so you need to turn it off here.  

<ul>
<details>
<summary>How to turn off Restricted Mode</summary>  
<ul>

Turn it off in one of the following ways.

**A. When a confirmation screen appears (the first time you open the folder)**  
When "Do you trust the authors of the files in this folder?" appears,  
→ press "**Yes, I trust the authors**".  
(If you pressed "No, I don't trust the authors", go to B.)

**B. When the folder is already open in Restricted Mode**  
You are in Restricted Mode if you see either of the following.
- A banner at the top of the window that says "Restricted Mode is intended for safe code browsing…"
- "**Restricted Mode**" at the bottom left of the window (the left end of the status bar)

1. Press "**Manage**" in the banner, or "**Restricted Mode**" at the bottom left.
2. The "Workspace Trust" tab opens.
3. Press the "**Trust**" button.  
   (If you cannot find the banner or the button: press `Ctrl+Shift+P` (`Cmd+Shift+P` on Mac), type "Workspaces: Manage Workspace Trust" and select it. The same tab opens.)
  
When Restricted Mode is off, the banner and the "Restricted Mode" indicator at the bottom left disappear.  

**Wait for PlatformIO to get ready**  
1. Wait until the **ant-face icon** (PlatformIO) appears on the left edge of the window. The first time, PlatformIO may take several minutes to get ready (progress is shown at the bottom right).
2. Press the ant icon and wait until `esp32dev` appears under "PROJECT TASKS".

</ul>
</details>
</ul>
  
Once Restricted Mode is off, go on to opening the Config Editor.  
<br><br>
  
## 5. Open the Meridian Config Editor and write to the ESP32
First, check communication between the ESP32 and the PC with **the ESP32-DevKitC alone** (not inserted in the board).

1. Connect the ESP32-DevKitC to the PC with a USB cable.  
2. Open meridian_config_editor.html in Chrome. The program that helps with the build (helper) starts at the same time.  
   <br>
   <img width="60%" alt="Meridian Config Editor" src="./docs/images/GettingStarted_140_1.png">
   <br><br>
3. Press "**Load Config**" at the top of the page and select `Meridian_LITE_for_ESP32` → `src` → `config.h`.  
   If the browser asks for permission to read and write the file, allow it.  
   `keys.h` is loaded as well (if there is no `keys.h`, press "New keys.h" to create it).  
4. Select **`ESP32_TEST`** in "**Preset:**" at the top of the page.
5. Enter the WiFi settings in "**keys.h Settings**".
   - `WIFI_AP_SSID`: the name (SSID) of the 2.4GHz access point
   - `WIFI_AP_PASS`: the password of the access point
   - `WIFI_SEND_IP`: the IP address of this PC. Press the "**My IP**" button to show the command for finding it.  
   Run the command in a terminal (Windows: `ipconfig | findstr IPv4`, Mac: `ipconfig getifaddr en0`, Ubuntu: `hostname -I`) and enter the `192.168.…` address it shows.
6. Press "**Save Config**" at the top right of the page. `config.h` is overwritten. If you are asked "Save keys.h?", press "**Save keys.h**".
7. Check that the pull-down menu to the left of **Flash & Monitor** at the bottom of the page matches your ESP32 type.  
(`ESP32_DevKitC(WROOM-32E)` for ESP32-WROOM-32, `ESP32_DevKitC(WROVER-E)` for ESP32-WROVER-E)
8. Press "**Build & Write**".  
When the build finishes, a port selection screen appears. Select the ESP32 port and press "Connect".  
   (Example port names: `COM3` etc. on Windows, `cu.usbserial-…` / `cu.SLAB_USBtoUART` on Mac, `ttyUSB0` on Ubuntu)  
   The first build takes several minutes. Wait until writing is finished.
9. Press "**Read**" in "**ESP32 IP (Serial)**". The ESP32 restarts, and its IP address (for example `192.168.1.12`) is read from the startup output and shown.

<ul>
<details>
<summary>If writing does not work</summary>

- Try pressing "Build & Write" again.
- On older ESP32-DevKitC boards, writing may work if you hold down the ESP32's **BOOT** button (IO0) when writing starts.
- If no port appears, check the USB cable (it must support data transfer) and the USB serial driver (CP210x / CH340).
- On Ubuntu, check that you logged in again after joining the dialout group.

</details>
</ul>
<br>
  
## 6. Check communication with the browser console
1. Press "**Open Console**" at the top of the Config Editor page.  
   `meridian_console_lite.html` opens in another tab, with the IP read in step 5-9 already entered in "**Board IP**".  
   (If it is not entered, type in the IP from step 5-9. Leave `Network:` at `WIFI(DHCP)`.)
     
   <img width="800" alt="Meridian Console Lite" src="./docs/images/GettingStarted_140_2.png">
   <br><br>
2. Press "**Connect**".
3. Communication is working when the status display on the right shows "**Receiving**", the numbers of `FRAME PC: … BOARD: …` in Message keep increasing, and the rate is **around `100Hz`**.
4. With `ESP32_TEST`, **the ESP32 returns sine-curve values for L line No. 0 (L0), so the L0 slider in Axis Monitor moves left and right**.  
If you can see the slider swinging, data from the microcontroller is reaching the PC.  


<ul>
<details>
<summary>If communication does not work</summary>

- If "Connect" says that the helper does not start, run `Open Console` (`esp32dev` → `Custom`) once in VS Code.
- Check that `WIFI_SEND_IP` in `keys.h` matches the IP of this PC (the PC's IP can change). After correcting it, do Save Config → Build & Write again.
- Check that the PC and the ESP32 are connected to the same access point (the same network). The ESP32 can connect only to 2.4GHz.
- The firewall may be blocking incoming data. Run the firewall task of the setup script.
- Try restarting the ESP32 by pressing its **EN** button.

</details>
</ul>
<br>
  
## 7. Quick Start complete
Well done!
The first operation check is now complete.  
  
**Welcome to the world of Meridian!**  
  
Meridian and the PC are now connected wirelessly, and the basic preparation for controlling a robot is done.  
  
<br>
<br>

---

# Connecting one command servo

Connect one command servo to the ESP32 and try controlling it from the PC.  
<br>
  
## What you need

- The items used in the Quick Start  
- A USB hub (to protect the PC's USB port electrically)  
- One TTL command servo (KONDO KRS series, FUTABA RS303/304, Feetech STS3215, SCS3023, etc.)
- Meridian Board LITE (optional)
  
   <img width="300" alt="Meridian Board LITE" src="./docs/images/GettingStarted_140_3.png"><br>
   Meridian Board - LITE - v1.4.4.  Used with an ESP32 DevKitC mounted on it.  
<br>

## Setup

1. Connect the servo to the ESP32-DevKitC.  

   <details>
   <summary>If you have a Meridian Board LITE</summary>

   - Insert the ESP32-DevKitC into the Meridian Board, and connect the servo to the L line of the board.  
   <img width="300" alt="L line connectors of the Meridian Board LITE" src="./docs/images/GettingStarted_140_5.png">

   </details>

   <details>
   <summary>If you do not have a Meridian Board LITE</summary>
   <ul>

   Connect the servo wires directly to the ESP32 pins.  

   | ESP32 DevKitC | Command servo |
   | --- | --- |
   | Pin 27 | Signal |
   | 5V | VCC |
   | GND | GND |

   </ul>
   </details>
  
2. Connect the ESP32-DevKitC to the PC **through the USB hub**.  
3. Open meridian_config_editor.html in Chrome.  
4. Press "**Load Config**" at the top of the page and select `Meridian_LITE_for_ESP32` → `src` → `config.h`.  
   If the browser asks for permission to read and write the file, allow it.  
   `keys.h` is loaded as well (if there is no `keys.h`, press "New keys.h" to create it).  
5. Select **`BOARD_TEST(One Servo)`** in "**Preset:**" at the top of the page.  
6. Select the board type with "**MRD_BOARD_SERVO_IF**" in **Operation Mode**. If you are not using the board, leave it as it is.  
7. Enter the WiFi settings in "**keys.h Settings**" (the same as in the Quick Start).  
8. Set the command servo type with "**MOUNT_SERVO_TYPE_L**" in "**L-Line**" in the middle of the page.  
9. Next, select the command servo type with "**MOUNT(MT)**" of **Index[00]** in "**Servo Arrays(MT/ID/CW/TRIM)**".  
10. Press "**Save Config**" at the top right of the page to save the settings.  
11. Check that the pull-down menu to the left of **Flash & Monitor** at the bottom of the page matches your ESP32 type.  
(`ESP32_DevKitC(WROOM-32E)` for ESP32-WROOM-32, `ESP32_DevKitC(WROVER-E)` for ESP32-WROVER-E)
12. Press "**Build & Write**" and wait until writing finishes successfully.  
13. Press "**Open Console**" at the top right of the page to open **Meridian Console Lite**.  
14. Press "**Connect**" at the top of Meridian Console Lite and check that the connection is established.  
15. Check Power and Enable in "**Command**" in the middle of Meridian Console Lite.  
16. Move the L0 slider in Axis Monitor, and the servo moves.  
17. Uncheck Power, and press "**Disconnect**" at the top of the page to end communication.  
  
<br><br>

---
  
# Mounting on the KHR-3HV  
  
Mount the Meridian Board LITE on the KHR-3HV and try controlling the servos from the PC.  
<br>
  
## What you need  
- Meridian Board LITE
- KHR-3HV (the robot itself)
- A USB hub (to protect the PC's USB port electrically)  
  <br>
  <img width="200" alt="KHR-3HV" src="https://kondo-robot.com/kpc/wp-content/uploads/KHR-3-V3_1-01.jpg"><br>
  KONDO KAGAKU KHR-3HV  


<br>


## First setup and startup

1. Mount the Meridian Board LITE on the KHR-3HV, and connect the servos to the board.  

   <details>
   <summary>Mounting example and pin assignment</summary>
   <ul>

   <br>
   <img width="300" alt="Meridian Board LITE mounted on the KHR-3HV" src="./docs/images/Meridian_LITE_Mount_KHR3.png">
   <br>
   The Meridian Board LITE fits in the backpack of the KHR-3HV.  
   <br>
   <br>
   <img width="100%" alt="Pin assignment of the Meridian Board LITE" src="./docs/images/GettingStarted_140_6.png">
   Connect the pins, referring to the figure above.<br>
   Connect the servo connectors so that the signal wire (the side with the connector tab) faces the inside of the board.<br>
   Only the servos and the power supply need to be connected, but leave the power switch of the robot OFF.  
   <br>
   </ul>
   </details>
  
2. Connect the ESP32-DevKitC to the PC **through the USB hub**.  
3. Open meridian_config_editor.html in Chrome.  
4. Press "**Load Config**" at the top of the page and select `Meridian_LITE_for_ESP32` → `src` → `config.h`.  
   If the browser asks for permission to read and write the file, allow it.  
   `keys.h` is loaded as well (if there is no `keys.h`, press "New keys.h" to create it).  
5. Select **`KHR_3HV`** in "**Preset:**" at the top of the page.  
6. Select the board type with "**MRD_BOARD_SERVO_IF**" in **Operation Mode**.  
7. Enter the WiFi settings in "**keys.h Settings**" (the same as in the Quick Start).  
8. Check that **43:KOICS3()** is selected in "**L-Line**" and "**R-Line**" in the middle of the page.  
9. Next, select the command servo type with "**MOUNT(MT)**" of **Index[00]** in "**Servo Arrays(MT/ID/CW/TRIM)**".  
10. Press "**Save Config**" at the top right of the page to save the settings.  
11. Check that the pull-down menu to the left of **Flash & Monitor** at the bottom of the page matches your ESP32 type.  
(`ESP32_DevKitC(WROOM-32E)` for ESP32-WROOM-32, `ESP32_DevKitC(WROVER-E)` for ESP32-WROVER-E)
12. Press "**Build & Write**" and wait until writing finishes successfully.  
13. Press "**Open Console**" at the top right of the page to open **Meridian Console Lite**.  
14. Press "**Connect**" at the top of Meridian Console Lite and check that the connection is established.  
15. At this point the servos are limp (torque off). Move the robot's servos by hand and check that the sliders in Axis Monitor move.  
16. Unplug the USB cable that connects the ESP32-DevKitC and the PC.  
17. Turn on the power of the robot. Power is supplied to the servos and the ESP32 through the board.
18. At this point the servos are limp (torque off). Move the robot's servos by hand again and check that the sliders in Axis Monitor move.  
    If "**Disconnect**" is shown at the top of Meridian Console Lite, press "**Connect**" to reconnect.  
19. Check Power and Enable in "**Command**" in the middle of Meridian Console Lite.  
20. Check Demo in "**Command**" in the middle of Meridian Console Lite.  
    If the robot moves as if tracing a sine curve, it is working.  
    The servo angles and directions are not adjusted yet, so it does not matter if they are inconsistent.  
21. Uncheck Power, and press "**Disconnect**" at the top of the page to end communication.  
<br>
<br>

---

# Adjusting the servo settings and the sine-curve dance
You can set the rotation direction and initial position of the servos in the config and the console.  
<br>

### Coordinate system  
In Meridian, the directions of a humanoid's rotation axes basically follow the same coordinate system as ROS.  
However, this applies to the center and the left half of the body. For the right half, the Z axis (yaw) and X axis (roll) mirror the left half.  
   <img width="600" alt="Rotation directions of each axis" src="./docs/images/rotation_guide.png">

If the servos themselves are set up this way, no servo direction needs to be reversed on the Meridian side, and only the trim has to be set.  
<br>

### Settings in the Meridian Config Editor (enabling the EEPROM)

1. In EEPROM Settings, turn EEPROM_SET **off** and EEPROM_LOAD **on**, press **Save Config**, and then write to the board with **Build & Write**. <br> 
   This way, the values you set in the EEPROM from Meridian Console in the later steps stay in effect after the board restarts.  

   <details>
   <summary>How settings written in the program relate to the EEPROM</summary>
   <ul>

   <br>
   <img width="800" alt="EEPROM Settings in the Config Editor" src="./docs/images/GettingStarted_140_8.png">  

   In the end, <b>the servo settings loaded into the RAM of the ESP32 are the ones that apply</b>.<br>
   <br>
   The data loaded into the RAM is one of the following:<br>
   ① Data written from the PC to the microcontroller over USB, as code<br>
   ② Data written in the EEPROM of the microcontroller<br>
   <br>
   In EEPROM Settings of the Config Editor,<br>
   <b>EEPROM_SET</b> on: the settings in the code are written to the EEPROM when the board starts.<br>
   <b>EEPROM_LOAD</b> on: the values in the EEPROM are loaded into the RAM of the microcontroller when the board starts. <br>
   <br>
   Therefore, turn EEPROM_SET on only the first time, <br>
   and <b>from the second time on, use EEPROM_SET (off) and EEPROM_LOAD (on)</b>. The changes made to the EEPROM in the following steps then stay in effect after a restart.  <br>
   <br>
   You can make the servo settings in the Trim mode of Meridian Console and write them to the EEPROM.  <br>
   <br>
   <img width="800" alt="Servo Arrays in the Config Editor" src="./docs/images/GettingStarted_140_7.png">
   Settings made in <b>Servo Arrays(MT/ID/CW/TRIM)</b> of the Meridian Config Editor are written to the program area of the microcontroller. <br> 
   Here, you can leave every CW at 1 (CW) and every Trim at 0 (because you can set them in the EEPROM later).<br>
   <br>

   </ul>
   </details>
<br>
  
### Settings in Meridian Console LITE (trim and CW)

1. While connected, press the **Trim** button below the **Axis Monitor** panel.  
2. Press the **Enter Trim Mode** button at the top of the Trim mode window.  
3. Check that Torque at the top right of the window is ON. The robot's servos are now on.  
(Caution: if a servo is locked at an angle beyond the limit of the hardware, turn the torque off immediately.)  
4. Press **Rotation Reference** at the bottom left to show the reference figure for the rotation directions.  
5. First, make the rotation directions match. Move each slider to the right (+ side) in turn and check which way the servo rotates. Check **Rev** for any servo that rotates opposite to what you intended.  
6. When the rotation directions are correct, press the **Save to EEPROM** button to write them to the EEPROM.  
7. Leave with the Exit button.
8. Restart the robot. The ESP32 loads the EEPROM settings into the RAM.  
9. Connect the Console again and enter Trim mode.  
10. Press Enter Trim Mode. This time, set the trim (the initial position of the servos).  
11. Move the servos so that the robot takes the trim position (standing upright, in the shape of the letter I).  
Use the sliders, the - and + buttons, or the input fields + ENTER to decide the trim values.  
12. When the pose is right, press Save to EEPROM to write the settings to the EEPROM.  
13. Press the Exit button.  
14. Restart the robot, and check that it stands upright after startup.  
15. In the Console, check Power, Enable and Demo in **Command**, and the robot performs the sine-curve dance.  
    <br>
    [![dance](https://img.youtube.com/vi/Wfc9j4Pmr3E/0.jpg)](https://www.youtube.com/watch?v=Wfc9j4Pmr3E)  

In the sine-curve dance, the motion is streamed from the PC at 100Hz.  
  
If you see the robot doing its smooth dance of joy, **congratulations**.  
This may be your gateway to desktop physical AI development!  
   <br>
   <br>

---

# Adding an IMU sensor, SD card and remote controller
  
### IMU sensor

   You can connect a BNO055, MPU6050 or similar as a 9-axis (6-axis) sensor.  
   Connect a 9-axis (6-axis) sensor that runs on 3.3V to the I2C port at the top right of the board.  

### SD card

   An SD card can be connected to the SD port on the right side.  
   The pin assignment is the same as the connector layout of the **AE-MICRO-SD-DIP** from Akizuki Denshi.  

### Remote controller

   For KONDO servos, connect the **KRR-5FH** remote controller receiver to the R line of the servo lines.  

### Pin assignment of the board

   <img width="80%" alt="Pin assignment of the Meridian Board LITE" src="./docs/images/GettingStarted_140_6.png">
   <br>
   <br>

### Config settings 

   In **Hardware Mount** of the Config Editor, set the toggles and pull-down menus to match the hardware you connected.  
   <img width="691" alt="Hardware Mount in the Config Editor" src="./docs/images/GettingStarted_140_9.png">

### Board type and communication settings

Set these in the Config Editor or `config.h` as needed.  

<ul>
<details>
<summary>Description of each setting</summary>
<ul>

- `MRD_BOARD_SERVO_IF`: set it to match the circuit of your board. `1` is the SN74LXC1T45 version (R line TX=14 / RX=13), and `0` is the old 3-state buffer version (R line TX=17 / RX=16).
- `PIN_RESET_LAN`: the reset pin of the wired LAN (W5500). By default it is not wired (`-1`). If you wire it, set a free GPIO (14 overlaps with the R line TX of the SN74LXC1T45 version).
- `UDP_FAILSAFE_MS`: if no valid data arrives from the PC for this time (in milliseconds), the torque of all servos is turned off. It returns to normal when data arrives again. `0` disables this.
- `MONITOR_FRAME_DELAY`: with `1`, the delay is shown on the serial monitor when processing does not finish within `FRAME_DURATION`.
- Over WiFi, the board accepts only data coming from the PC set in `WIFI_SEND_IP`.

</ul>
</details>
</ul>

<br>
<br>  

---

# Meridian_console.py  
  
[Meridian_console.py](https://github.com/Ninagawa123/Meridian_console) is the Python version of the Meridian communication console for the PC.  
It supports ROS1 and ROS2 input and output, sending and receiving through Valkey, and LogicCartridge, a control program in its own format.  
It also works with [LegacyMotionEditor](https://github.com/Ninagawa123/LegacyMotionEditor), a motion creation tool.  
<br>
<br>  

---

# More information  

<ul>
<details>
<summary>Coding rules</summary>
<ul>  
The code naming rules follow LLVM, and they are described in comments in the "Meridian_LITE_for_ESP32/.clang-format" file.  
</ul>
</details>
</ul>



<ul>
<details>
<summary>File structure</summary>
<ul>

```text
Meridian_LITE_for_ESP32
│
├── lib
│   ├── ESP32Wiimote              // Library for the Wii Remote
│   ├── IcsClass_V210             // Library for KONDO ICS servos
│   └── gs2d                      // Servo library (support planned, currently not used)
│
├── src
│   ├── config.h                  // Main Meridian config settings
│   ├── keys.h                    // WiFi SSID, password, etc. (made automatically from the template, not in Git)
│   ├── keys.h.example            // Template of keys.h
│   ├── main.cpp                  // Main program
│   ├── main.h                    // Header file of the main program
│   │
│   ├── mrd_bt_pad.h              // Remote controller pad
│   ├── mrd_command.h             // Master commands
│   ├── mrd_disp.h                // Messages
│   ├── mrd_eeprom.h              // EEPROM
│   ├── mrd_ether.h               // Wired LAN (W5500)
│   ├── mrd_gyro.h                // Gyro feedback
│   ├── mrd_move.h                // Motion settings
│   ├── mrd_sd.h                  // SD memory
│   ├── mrd_servo.h               // Servo processing (dispatch to each protocol layer)
│   ├── mrd_util.h                // Small utility functions
│   ├── mrd_wifi.h                // WiFi
│   ├── mrd_wire0.h               // I2C
│   │
│   └── mrd_module                // Module directory
│       ├── mv_firstIK.h          // Simple IK (stub)
│       ├── mv_motionplay.h       // Motion playback (stub)
│       ├── sv_base.h             // Base of servo communication (half-duplex UART, send/receive, stepper, common parts)
│       ├── sv_dxl1.h             // DYNAMIXEL Protocol 1.0
│       ├── sv_dxl2.h             // DYNAMIXEL Protocol 2.0
│       ├── sv_ftbrx.h            // Futaba RS30x
│       ├── sv_ftc.h              // Feetech STS/SCS
│       ├── sv_hitec.h            // Hitec HSR
│       ├── sv_ics.h              // KONDO ICS
│       ├── sv_pmx.h              // KONDO PMX
│       ├── sv_pwm.h              // PWM servos (board pins / PCA9685)
│       └── sv_xbus.h             // JR PROPO XBUS
│
├── tools
│   ├── editor_helper.py          // Helper for the Config Editor / Console (build, UDP relay, etc.)
│   ├── mrd_keys.py               // Creates and checks keys.h
│   └── pio_config_tools.py       // PlatformIO tasks and pre-build checks
│
├── .vscode                       // VS Code settings
├── .clang-format                 // Code format settings
├── .clangd                       // clangd (code completion) settings
├── .gitignore                    // Files to keep out of Git
├── Meridian_LITE_for_ESP32.code-workspace // VS Code workspace
└── platformio.ini                // PlatformIO settings (board type, libraries, etc.)
```

</ul>
</details>
</ul>

<ul>
<details>
<summary>Flowchart</summary>
<ul><br>
<img width="600" alt="Meridian_Lite_flowchart" src="./docs/images/Meridian_Lite_flowchart_v1.4.0.png">
</ul>
</details>
</ul>


More detailed instructions are in preparation.  
If you are in a hurry, you can have an AI read the code and ask it how to use and configure the system.  
<br>
<br>  

---

# Troubleshooting
  
## No data from the BNO055!  
**Cause: pull-up resistors are needed**  
If I2C communication with the BNO_055 does not work well, pulling up the lines with resistors of about 10kΩ, as in the photo, may improve the I2C communication quality.  
<img width="300" alt="pullup" src="./docs/images/pullup.jpg">  
<br>

## The R line servos do not respond! (ESP32-WROVER-E)
**Cause: GPIO16 and 17 are used by the PSRAM**  
On the ESP32-WROVER-E, GPIO16 and 17 cannot be used for servos.  
- Use an SN74LXC1T45 version board and set `MRD_BOARD_SERVO_IF` in `config.h` to `1`. Select `esp32wrover` as the build type (env).
- The old 3-state buffer version board (`MRD_BOARD_SERVO_IF` set to `0`) uses GPIO16 and 17 for the R line, so it cannot be used with the WROVER-E (the build stops with an error). Use an ESP32-WROOM-32 (env `esp32dev`) with it.

<br>

---
# Version history  

### 2026.12.28 v1.4.0  
Supports editing config.h in HTML.  
Supports servos from various manufacturers.  
Also includes features from v1.2.0.  
<br>

---
# License

MIT License ([LICENSE](LICENSE)). Each library in `Meridian_LITE_for_ESP32/lib/` follows its own license.
<br>
<br>
<br>
<br>
