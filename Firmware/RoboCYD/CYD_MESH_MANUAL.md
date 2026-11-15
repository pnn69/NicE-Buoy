We are now working ONLY on Firmware/RoboCYD in the NicE-Buoy repository.

Do not modify RoboLink unless I explicitly request it.

BACKGROUND

RoboLink is being migrated to ESP-IDF 5.5.5 with ESP-Mesh-Lite 1.0.2 and ESP-IoT-Bridge.

The intended final Wi-Fi architecture is:

1. NicE_WiFi is an optional external/home router.
2. RoboLink is the main Mesh-Lite root/gateway.
3. The Mesh-Lite network uses Robo_Mesh.
4. If NicE_WiFi is available, RoboLink may use it as its upstream.
5. If no external router is available, RoboLink must still be able to operate as a Mesh-Lite root in no-router mode.
6. RoboCYD should join the Mesh-Lite network as a child/non-root node.
7. RoboCYD must NOT create a competing legacy Robo_WiFi AP once it has been migrated to Mesh-Lite.
8. Mesh-Lite should own Wi-Fi scanning, parent selection, connection and reconnection.
9. Do not create an independent esp_wifi_scan_start() connection manager alongside Mesh-Lite.

TARGET TOPOLOGY

With NicE_WiFi:

    NicE_WiFi
         |
         v
      RoboLink
    Mesh-Lite root
         |
      Robo_Mesh
         |
         v
      RoboCYD
    Mesh-Lite child
         |
         v
   possible further
      mesh nodes

Without an external router:

      RoboLink
    Mesh-Lite root
         |
      Robo_Mesh
         |
         v
      RoboCYD
    Mesh-Lite child
         |
         v
   possible further
      mesh nodes

RoboCYD should therefore work regardless of whether RoboLink itself has an external router.

IMPORTANT APPLICATION REQUIREMENTS

RoboCYD's existing application functionality must be preserved during the Wi-Fi migration.

Do not redesign unrelated RoboCYD functionality.

Preserve existing:
- UDP packet handling
- Robo protocol packets
- application logic
- display/UI
- hardware interfaces
- sensors
- calibration
- OTA, if already present
- any existing LoRa/network interaction that is independent of the Wi-Fi transport

The Wi-Fi/Mesh-Lite layer should be changed as independently as possible.

MESH-LITE REQUIREMENTS

Use ESP-Mesh-Lite 1.0.2 unless the RoboCYD project already pins another compatible version that we explicitly decide to change.

Mesh-Lite is based on STA + SoftAP.

RoboCYD should normally be a NON-ROOT Mesh-Lite node.

RoboCYD should:
- scan/find a valid Mesh-Lite parent
- prefer joining the existing Robo_Mesh topology
- connect to RoboLink directly when RoboLink is reachable
- otherwise be capable of joining another suitable Mesh-Lite parent
- maintain IP networking through the Mesh-Lite parent
- allow Mesh-Lite to perform reconnection/self-healing
- potentially act as an intermediate node for further children unless we explicitly configure RoboCYD as a leaf

Do not assume RoboCYD must connect directly to RoboLink.

A valid topology may be:

RoboLink -> node A -> RoboCYD

or:

RoboLink -> RoboCYD -> another node

depending on Mesh-Lite parent selection and our eventual role configuration.

NETWORKING

The existing Robo application uses IP/UDP networking.

The purpose of Mesh-Lite is to change the underlying Wi-Fi topology while preserving the application-layer packet architecture as much as possible.

Do not rewrite UDP routing merely because Mesh-Lite is introduced unless testing proves that a specific change is required.

IMPORTANT LESSONS FROM ROBOLINK DEVELOPMENT

On RoboLink we discovered:

1. Do not call esp_wifi_scan_start() directly for application scans while Mesh-Lite is managing Wi-Fi.

Mesh-Lite 1.0.2 provides:

    esp_mesh_lite_wifi_scan_start()

and its header explicitly says external scans should use the Mesh-Lite interface.

2. Mesh-Lite provides scan callbacks:

    esp_mesh_lite_scan_cb_t
    esp_mesh_lite_scan_cb_register()

3. Mesh-Lite provides:

    esp_mesh_lite_connect()
    esp_mesh_lite_disconnect()
    esp_mesh_lite_set_router_config()
    esp_mesh_lite_get_router_config()
    esp_mesh_lite_set_wifi_config()
    esp_mesh_lite_get_wifi_config()

4. On RoboLink the FreeRTOS Timer Service task stack of 2048 bytes overflowed when application and Mesh-Lite scanning were active.

Increasing:

    CONFIG_FREERTOS_TIMER_TASK_STACK_DEPTH

from:

    2048

to:

    4096

eliminated that observed Tmr Svc stack overflow.

Do not automatically change RoboCYD's value to 4096 without checking its configuration, but remember this if the same Tmr Svc overflow occurs.

5. Do not casually erase the complete NVS partition to solve Mesh-Lite connection-state problems.

Prefer solving only the relevant Mesh-Lite/Wi-Fi configuration.

WORK METHOD

Work incrementally.

First inspect RoboCYD rather than immediately rewriting it.

I want one command at a time when investigation is required.

Start by determining:

1. Is RoboCYD ESP-IDF, Arduino, PlatformIO or another framework right now?
2. Which ESP32 target does RoboCYD use?
3. Where is its current Wi-Fi initialization?
4. Does it currently implement STA, AP or APSTA?
5. Where is Robo_WiFi currently created or joined?
6. Where does UDP start?
7. What existing OTA mechanism does RoboCYD use?
8. What CMake/component dependency structure does RoboCYD have?
9. Can ESP-Mesh-Lite 1.0.2 be integrated without changing unrelated application code?

Do NOT begin by replacing an entire source file.

First show me exactly what file/command we need to inspect.

Once the architecture is understood, migrate RoboCYD incrementally:

Phase 1:
Build RoboCYD unchanged and establish a known-good baseline.

Phase 2:
Add ESP-Mesh-Lite dependencies and make sure the project still builds.

Phase 3:
Replace the legacy Wi-Fi interface ownership with ESP-IoT-Bridge/Mesh-Lite-compatible network interfaces.

Phase 4:
Initialize Mesh-Lite while preserving application networking.

Phase 5:
Make RoboCYD a non-root child node and join Robo_Mesh.

Phase 6:
Test RoboCYD joining RoboLink when there is NO external Wi-Fi router.

Phase 7:
Test RoboCYD joining RoboLink when RoboLink itself has NicE_WiFi upstream.

Phase 8:
Verify UDP/application traffic in both directions.

Phase 9:
Verify reboot and self-healing behavior.

Phase 10:
Only after everything works, remove obsolete Robo_WiFi AP/legacy Wi-Fi code and create a Git checkpoint.

IMPORTANT

Do not confuse RoboCYD with RoboLink.

RoboLink is the root/gateway project.
RoboCYD is the child node we are migrating in this session.

Start by giving me ONE command to inspect RoboCYD's current Wi-Fi implementation.