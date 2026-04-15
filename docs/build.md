# Build Workflow

This repo now contains two real PlatformIO firmware projects:

- `firmware/main_controller`
- `firmware/bt_module`

The repo root is no longer a PlatformIO project.

## Recommended VSCode workflow
Open [HIFI_Controller.code-workspace](/C:/Dev/HIFI_Controller/HIFI_Controller.code-workspace:1) in VSCode.

That workspace opens the repo root for top-level files like `CHANGELOG.md`, plus both firmware projects as first-class PlatformIO folders. It keeps the PlatformIO GUI build and upload buttons available without needing terminal commands.

## Using the PlatformIO GUI buttons
- When you are editing files under `firmware/main_controller`, the PlatformIO status-bar actions target the ESP32-S3 controller project.
- When you are editing files under `firmware/bt_module`, the PlatformIO status-bar actions target the Bluetooth-side ESP32 project.
- If the active project is not obvious, use PlatformIO's `Project Tasks` panel and pick the task under the project you want.

## Direct project locations
### Main controller
- project root: `firmware/main_controller/`
- build entry: `firmware/main_controller/platformio.ini`
- application sources: `firmware/main_controller/main/`

### Bluetooth module
- project root: `firmware/bt_module/`
- build entry: `firmware/bt_module/platformio.ini`
- application sources: `firmware/bt_module/main/`
- partition table: `firmware/bt_module/partitions.csv` currently allocates one large factory app slot across the remaining 8 MB flash after NVS and PHY data

## Shared code
- `shared/bt_protocol/` is an ESP-IDF component shared by both firmware projects
- it is not a standalone PlatformIO project

## CLI fallback
If needed, the firmware projects can still be built directly from their own folders:

- `cd firmware/main_controller && platformio run`
- `cd firmware/bt_module && platformio run`
