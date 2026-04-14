# Build Workflow

This repo now contains two PlatformIO firmware projects plus a repo-root compatibility wrapper for the main controller.

## Main controller from repo root
This keeps the pre-restructure workflow working.

- run `platformio run` from the repo root
- the repo-root `platformio.ini` forwards the build to the main-controller firmware layout
- the repo-root `main/` folder is only a thin wrapper component so PlatformIO still recognizes the project when launched from `HIFI_Controller/`

## Main controller from its own firmware folder
Use this when working directly on the controller firmware.

- project root: `firmware/main_controller/`
- build entry: `firmware/main_controller/platformio.ini`
- application sources: `firmware/main_controller/main/`

## Bluetooth module from its own firmware folder
Use this when working directly on the second ESP board.

- project root: `firmware/bt_module/`
- build entry: `firmware/bt_module/platformio.ini`
- application sources: `firmware/bt_module/main/`

## Shared code
- `shared/bt_protocol/` is an ESP-IDF component shared by both firmware projects
- it is not a standalone PlatformIO project

## Current caveats
- the repo-root wrapper exists for compatibility and convenience; it is not the canonical home of the controller firmware
- the canonical controller project lives under `firmware/main_controller/`
- the Bluetooth-module project is still a scaffold and currently uses placeholder board configuration until the final sidecar board definition is chosen
