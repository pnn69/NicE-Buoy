# RoboLink OTA Recovery Procedure

## Current flash layout

RoboLink uses a 4 MB ESP32 with two large OTA application partitions:

```text
nvs       0x009000   24 KB
otadata   0x00F000    8 KB
phy_init  0x011000    4 KB
ota_0     0x020000 1700 KB
ota_1     0x1D0000 1700 KB
```

Normal updates alternate between:

```text
ota_0 <-> ota_1
```

The normal OTA endpoint is:

```text
http://<RoboLink-IP>/ota
```

The OLED displays the current RoboLink IP address after Wi-Fi receives a DHCP lease.

---

## 1. Normal OTA update

First build:

```powershell
idf.py build
```

Check that the build completes and that `RoboLink.bin` fits inside the `0x1A9000` application partition.

Check that RoboLink's OTA server responds:

```powershell
curl.exe http://192.168.1.166/ota
```

Example response:

```text
RoboLink OTA ready
Running partition: ota_0
Version: ...
```

Use the IP shown on the OLED if it is different.

Upload:

```powershell
curl.exe -X POST --data-binary "@build\RoboLink.bin" http://192.168.1.166/ota
```

Expected response:

```text
OTA OK - RoboLink rebooting
```

After reboot, check again:

```powershell
curl.exe http://192.168.1.166/ota
```

The running partition should have switched:

```text
ota_0 -> ota_1
```

or:

```text
ota_1 -> ota_0
```

---

## 2. OTA works but the new firmware is bad

**Do not immediately erase the ESP32.**

Connect USB serial and monitor RoboLink first:

```powershell
idf.py -p COM20 monitor
```

Use the actual COM port if it has changed.

Check:

- which OTA partition boots
- whether RoboLink reaches `app_main()`
- whether Wi-Fi starts
- whether the OTA server starts
- whether the device resets repeatedly

If the application remains sufficiently functional for `/ota` to work, simply upload a known-good `RoboLink.bin` again.

```powershell
curl.exe -X POST --data-binary "@build\RoboLink.bin" http://<RoboLink-IP>/ota
```

This is preferable to serial recovery because the currently running slot remains untouched until the new image has been written to the other slot.

---

## 3. Wi-Fi or OTA server is broken

If RoboLink boots but cannot be reached through:

```text
http://<IP>/ota
```

use USB.

Current known RoboLink USB port during development:

```text
COM20
```

First monitor:

```powershell
idf.py -p COM20 monitor
```

Exit the monitor with:

```text
Ctrl+]
```

Then rebuild the known-good source:

```powershell
idf.py build
```

And perform a complete serial flash:

```powershell
idf.py -p COM20 flash
```

Then monitor:

```powershell
idf.py -p COM20 monitor
```

This is the primary **OTA recovery path**.

---

## 4. Important: full serial flash versus app-only recovery

Because RoboLink has **no factory partition**, its bootable application lives in `ota_0` or `ota_1`.

The generated full-flash command currently includes approximately:

```text
0x1000    bootloader.bin
0x8000    partition-table.bin
0xf000    ota_data_initial.bin
0x20000   RoboLink.bin
```

Therefore:

```powershell
idf.py -p COM20 flash
```

is the safest recovery command when the device's OTA state is uncertain.

It restores the matching:

- bootloader
- partition table
- initial OTA metadata
- application image

together.

---

## 5. Do NOT erase flash as the first recovery action

Avoid starting with:

```powershell
idf.py erase-flash
```

An erase destroys more state than necessary, including NVS.

Use the following order instead:

```text
OTA failed
   |
   v
Can /ota still be reached?
   |
 YES ----> upload known-good RoboLink.bin
   |
  NO
   v
Connect USB
   |
   v
idf.py -p COM20 monitor
   |
   v
idf.py build
   |
   v
idf.py -p COM20 flash
```

Only consider a complete flash erase if a normal full serial flash cannot recover the device and there is evidence that persisted flash state itself is corrupt.

---

## 6. After serial recovery

Verify the partition table in the boot log:

```text
nvs
otadata
phy_init
ota_0
ota_1
```

Then verify normal services:

```text
WiFi: RoboLink fixed as Mesh-Lite root at level 1
WiFi: Mesh-Lite SoftAP configured: Robo_Mesh
OTA: Wi-Fi OTA server ready on port 80
UDP: Listening on UDP port 1001
LoRa: LoRa receive-only mode active
```

With `NicE_WiFi` available, also expect:

```text
WiFi: Station IP: x.x.x.x
```

The same IP should appear on the OLED.

Finally test OTA availability:

```powershell
curl.exe http://<OLED-IP>/ota
```

---

## Golden rule

Keep one **known-good Git commit** that has already been successfully flashed and tested.

Then recovery is simply:

```text
checkout known-good version
        |
idf.py build
        |
USB full flash
        |
verify boot
        |
verify /ota
        |
normal OTA development resumes
```

The RoboLink checkpoint with working Wi-Fi OTA and OLED IP display is the recovery point to return to when later development causes a failure.
