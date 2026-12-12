# ARIES v3.0 Betaflight Flashing & Testing Guide (Windows & Linux)

This step-by-step guide walks you through **flashing the firmware onto the ARIES v3.0 board**, **running `com_proxy.py`**, **connecting to Betaflight Configurator (`https://master.app.betaflight.com`)**, **testing motors**, **saving Betaflight logs from Settings**, and **sharing the results** on both **Windows** and **Linux**.

> **Before You Start (Safety First):**
> - **Remove all propellers** from the motors before plugging anything into your computer or powering the ESCs.
> - Only **one program** can use the USB serial port (`COMx` / `/dev/ttyUSBx`) at a time. Always finish flashing **before** starting `com_proxy.py`, and always close `com_proxy.py` (`Ctrl + C` or `:quit`) **before** re-flashing.
> - **Always flash the `.bin` file** (`betaflight_ARIESV3.bin`) — **never** `.hex` or `.elf`.

---

## Step 1: Find Your Board's Serial Port

Plug the ARIES v3.0 board into your PC with a micro-USB data cable (on the `Header J1` / USB-UART side).

### Windows (`COMx`)
1. Press the **Windows key**, type **Device Manager**, and open it.
2. Expand **Ports (COM & LPT)**.
3. Look for **Silicon Labs CP210x USB to UART Bridge (COMx)** — note the port name (for example `COM9`, `COM5`, `COM12`).

### Linux (`/dev/ttyUSBx`)
1. Open a terminal and list USB serial devices:
   ```bash
   ls /dev/ttyUSB*
   ```
   *(You can also run `dmesg | grep -i cp210x` to confirm the assigned port, usually `/dev/ttyUSB0`.)*
2. **One-time permission setup (if you get `Permission denied`):**
   ```bash
   sudo usermod -a -G dialout $USER
   ```
   *(Log out and log back in for the `dialout` group change to take effect.)*

---

## Step 2: Flash the Firmware Using the VEGA SDK Tool

Make sure you know where the **`share`** folder containing **`betaflight_ARIESV3.bin`** is saved:
- **Windows example:** `C:\Users\<username>\Desktop\share\betaflight_ARIESV3.bin`
- **Linux example:** `~/Desktop/share/betaflight_ARIESV3.bin`

### Option A: Windows (`flasher.bat` + `vega-flasher.exe`)
1. Open **File Explorer** and go to the VEGA flasher folder:
   ```text
   C:\Users\<username>\AppData\Local\Arduino15\packages\vega\tools\vegaflasher\02
   ```
   *(Replace `<username>` with your Windows user folder name. If `AppData` is hidden, paste the path into the File Explorer address bar or enable **View -> Show -> Hidden items**.)*
2. Click the File Explorer address bar, type **`cmd`**, and press **Enter** to open Command Prompt in that folder.
3. Run `flasher.bat` with your `COM` port and the path to `betaflight_ARIESV3.bin`:
   ```bat
   flasher.bat COM9 C:\Users\<username>\Desktop\share\betaflight_ARIESV3.bin
   ```
   *(Alternative drive/folder example: `flasher.bat COM5 D:\aries\share\betaflight_ARIESV3.bin`. Tip: you can type `flasher.bat COM9 `, then drag-and-drop `betaflight_ARIESV3.bin` into Command Prompt and press **Enter**.)*
4. Wait until `Uploading Completed!` appears and you return to the prompt.
   - If flashing fails or hangs at `Waiting for Reset.....`, close any serial monitor/`com_proxy.py` window, press the **RESET** button on the ARIES board (or unplug/re-plug USB), and try again.

### Option B: Linux (`xmodemflasher` / `flasher.bat`)
1. Open a terminal and go to the VEGA flasher folder:
   - **Arduino IDE VEGA BSP path:**
     ```bash
     cd ~/.arduino15/packages/vega/tools/vegaflasher/02
     ```
   - **Or from this repository:**
     ```bash
     cd lib/vega-flasher
     ```
2. Run `xmodemflasher` directly (recommended on desktop Linux, since `flasher.bat` calls `sudo ./reset` which is for GPIO-reset setups) with your `/dev/ttyUSBx` port and the path to `betaflight_ARIESV3.bin`:
   ```bash
   ./xmodemflasher /dev/ttyUSB0 ~/Desktop/share/betaflight_ARIESV3.bin
   ```
   *(Or if using `bash flasher.bat`: `bash flasher.bat /dev/ttyUSB0 ~/Desktop/share/betaflight_ARIESV3.bin`.)*
3. When you see **`Waiting for Reset.....`**, press the physical **RESET** button on the ARIES v3.0 board if the upload does not start automatically.
4. Wait until flashing finishes and returns to the shell prompt.

---

## Step 3: Install Python Dependencies (One-Time Setup)

The bridge script `com_proxy.py` needs **Python 3** and **`pyserial`**.

### Windows
```bat
python --version
pip install pyserial
```
*(If `python` is not found, install Python 3 from `https://www.python.org/downloads/` and check **"Add Python to PATH"** during setup.)*

### Linux
```bash
python3 --version
pip3 install pyserial
```
*(On Debian/Ubuntu, you can also install it via apt: `sudo apt install -y python3-serial`.)*

---

## Step 4: Run the Python Bridge Script (`com_proxy.py`)

[`com_proxy.py`](scripts/com_proxy.py) bridges the ARIES serial port to Betaflight Configurator (`ws://127.0.0.1:5761` / `tcp://127.0.0.1:5761`), validates MSPv1/MSPv2 checksums, decodes board diagnostics, and records a session log automatically in `proxy_logs/`.

### Windows
```bat
cd C:\Users\<username>\Desktop\share
python com_proxy.py COM9
```
*(If your board is on another port, e.g., `COM5`, run `python com_proxy.py COM5`. Inside the repo root, use `python scripts\com_proxy.py COM9`.)*

### Linux
```bash
cd ~/Desktop/share
python3 com_proxy.py /dev/ttyUSB0
```
*(Shortcuts like `python3 com_proxy.py usb0` also work. Inside the repo root, use `python3 scripts/com_proxy.py /dev/ttyUSB0`.)*

You should see output like:
```text
[PROXY READY] Target=COM9 @ 115200 | Log=...\proxy_logs\com9_20261209_150000\com9_proxy.log
[CONNECT URL] Betaflight Web App (Manual Mode): ws://127.0.0.1:5761
[CONNECT URL] Betaflight Desktop (Manual):      tcp://127.0.0.1:5761
[SERIAL CONNECTED] COM9 @ 115200
```
- **Leave this terminal window open** while using Betaflight Configurator.
- *(Tip: while running, you can type `:ports` to list attached serial ports, `:port COM5` or `:port /dev/ttyUSB1` to switch ports, `:stats` for packet stats, and `:quit` or `Ctrl + C` to exit.)*

---

## Step 5: Connect with Betaflight Configurator (`master.app.betaflight.com`)

1. Open **Google Chrome** or **Microsoft Edge** and go to the Betaflight Configurator `master.app`:
   ```text
   https://master.app.betaflight.com
   ```
   *(If using the **Betaflight Desktop** app, select **Manual** and enter `tcp://127.0.0.1:5761` instead.)*
2. Look at the **top-right corner** next to the **Connect** button:
   - Open the port dropdown menu and choose **Manual** (**never** `Virtual`).
   - *(If you don't see **Manual**, enable **Show all serial devices** / **Manual selection** in the port dropdown or Configurator Settings.)*
3. In the manual port box, enter the local WebSocket URL:
   ```text
   ws://127.0.0.1:5761
   ```
4. Click **Connect**.
5. After 1–2 seconds, the Betaflight dashboard should open (`Board: ARV3`), and the `com_proxy.py` terminal will show `[CLIENT CONNECTED]` and MSP packet activity.

---

## Step 6: Test Motors (Props OFF!)

> **CRITICAL SAFETY CHECK:**
> Verify **all propellers are completely removed** before powering the ESCs/battery or touching any motor slider.

1. Power the ESCs/board via your bench supply or battery (with **props OFF**).
2. In Betaflight Configurator, click the **Motors** tab on the left menu.
3. Read the warning banner and toggle ON the safety switch: **"I understand the risks, propellers are removed - Enable motor control"**.
4. Test each motor one by one:
   - Slowly slide **Motor 1** up just past idle (for example `1050`–`1150`) and confirm the motor spins smoothly, then return it to `1000` (minimum).
   - Repeat for **Motor 2**, **Motor 3**, and **Motor 4** to verify each channel's mapping and spin behavior.
   - Optionally raise the **Master** slider briefly to verify all 4 motors respond together, then return **Master** to `1000`.
5. Toggle the motor safety switch back **OFF** when finished.
6. *(Note down if any motor fails to spin, stutters, or is mapped to the wrong corner.)*

---

## Step 7: Measure Connection Time & Take Screenshots

1. **Time the connection:** Start a timer when Betaflight Configurator connects.
   - Click around tabs (**Setup**, **Ports**, **Configuration**, **Motors**, **CLI**) and leave Configurator connected for **at least 2–5 minutes** (or until it disconnects on its own).
   - Note down **how long the connection stayed active** (for example: *"Stayed connected for 5 minutes with no drops"* or *"Disconnected after 12 seconds"*).
2. **Take and save screenshots** (`Win + Shift + S` on Windows; `PrintScreen` / Screenshot tool on Linux) of:
   - The main Betaflight Configurator screen once connected, the **Motors** tab, and any error popups (such as `"Connection lost"`).

> **Note on Beeper:**
> In the current `ARIESV3` target configuration ([`target.h`](src/platform/ARIES/target/ARIESV3/target.h#L151-L215)), hardware beeper support is disabled (`#undef USE_BEEPER` and `BEEPER_PIN NONE`). Even if the Beeper section is unavailable, continue to Step 8.

---

## Step 8: Get the Betaflight Logs from Settings

Before (or right after) disconnecting:

1. In Betaflight Configurator, open **Settings** (from the left/top-right menu) -> **Logs** (or click **Show Log** to expand the Configurator log panel).
2. Click inside the log text area, press **`Ctrl + A`** to select all log lines, and press **`Ctrl + C`** to copy them.
3. Open **Notepad** (Windows) or a text editor (Linux), press **`Ctrl + V`** to paste, and save the file as **`betaflight_logs.txt`**:
   - **Windows example:** `C:\Users\<username>\Desktop\share\betaflight_logs.txt`
   - **Linux example:** `~/Desktop/share/betaflight_logs.txt`
4. Click **Disconnect** in Betaflight Configurator.

---

## Step 9: Exit `com_proxy.py` & Send Over the Files

1. Click inside the terminal running `com_proxy.py`.
2. Press **`Ctrl + C`** (or type `:quit` and press **Enter**).
3. The script will close cleanly and print the saved proxy log path, for example:
   - **Windows:** `C:\Users\<username>\Desktop\share\proxy_logs\com9_20261209_150000\com9_proxy.log`
   - **Linux:** `~/Desktop/share/proxy_logs/ttyusb0_20261209_150000/ttyusb0_proxy.log`
4. **Send all of these back to the team:**
   - **Proxy session log file** (`*_proxy.log` from `proxy_logs/...`)
   - **Betaflight Configurator log file** (`betaflight_logs.txt` from **Settings -> Logs**)
   - **Screenshots** captured during Step 7
   - **Short test note** stating:
     - **How long the Configurator connection lasted**
     - **Motor test results** (which motors spun, mapping/direction notes)
     - **LED behavior** on the ARIES board and any errors observed

---

## TL;DR Checklist

- [ ] **1. Props OFF & find port:** Remove propellers, plug in ARIES USB, find `COMx` (Windows Device Manager) or `/dev/ttyUSB0` (Linux `ls /dev/ttyUSB*`).
- [ ] **2. Flash `.bin` first:**
  - **Windows:** `flasher.bat COM9 C:\Users\<username>\Desktop\share\betaflight_ARIESV3.bin` (from `...\vegaflasher\02`)
  - **Linux:** `./xmodemflasher /dev/ttyUSB0 ~/Desktop/share/betaflight_ARIESV3.bin` (from `~/.arduino15/packages/vega/tools/vegaflasher/02` or `lib/vega-flasher/`)
- [ ] **3. Install dependency (once):** `pip install pyserial` (Windows) or `pip3 install pyserial` (Linux).
- [ ] **4. Start proxy:** `python com_proxy.py COM9` (Windows) or `python3 com_proxy.py /dev/ttyUSB0` (Linux) and leave it open.
- [ ] **5. Connect in Configurator:** Open `https://master.app.betaflight.com` -> choose **Manual** -> enter `ws://127.0.0.1:5761` -> click **Connect**.
- [ ] **6. Test motors (Props OFF):** Open **Motors** tab -> enable safety toggle -> test Motors 1–4 gently (`1050–1150`) -> return to `1000` & disable toggle.
- [ ] **7. Save Betaflight logs:** Open **Settings -> Logs** -> select & copy all text -> save as `betaflight_logs.txt`, then click **Disconnect**.
- [ ] **8. Exit proxy & share logs:** Press **`Ctrl + C`** / `:quit`, then send `proxy_logs/.../*_proxy.log`, `betaflight_logs.txt`, screenshots, and your test note.
