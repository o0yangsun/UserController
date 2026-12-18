# STM32H723 Leader Controller

Firmware for the operator-side STM32H723 board in the H723 leader–follower system.

[中文历史技术手册](README.zh-CN.md) · [System integration](https://github.com/o0yangsun/lerobot_h723/tree/review/latest-protocol) · [Deployment guide](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/deployment.md) · [Safety review](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/safety.md) · [Firmware license inventory](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/firmware-third-party-audit.md)

> **Review candidate, not a hardware-certified release.** CI builds the complete STM32 project in Debug and Release and runs host-side receive-path regressions. These checks do not prove physical USB timing, servo-bus behavior, torque safety or emergency-stop performance.

## Role in the system

This repository contains the leader-controller firmware. It samples the operator arm and provides two independent communication paths:

1. **Legacy operator-to-vehicle path:** six STS3215 joint measurements are packaged for the vehicle over USART10 / HC-12 using the existing \`0x0302\` protocol.
2. **PC USB CDC path:** a separate virtual COM interface provides feedback and controlled PC commands.

The PC protocol currently has six driven joint channels plus a sensor-only seventh gripper feedback channel.

| Message ID | Direction | Purpose |
|---|---|---|
| \`0x60\` | Leader → PC | Feedback |
| \`0x61\` | PC → Leader | Joint target |
| \`0x62\` | PC → Leader | Enable request |
| \`0x63\` | PC → Leader | Explicit current-position HOLD request |
| \`0x64\` | PC → Leader | Buzzer request |

The vehicle-side command and motor execution are implemented in [Engineering_Robot_H723_](https://github.com/o0yangsun/Engineering_Robot_H723_/tree/review/pc-command-watchdog).

## Hardware and software

- MCU: STM32H723VGT6, Cortex-M7.
- RTOS: FreeRTOS / CMSIS-RTOS2.
- Actuation and sensing: six Feetech STS3215 driven joint channels; a seventh sensor-only gripper feedback channel in the current PC protocol.
- Firmware language: C11 / C++17.
- Build system: CMake and Ninja.
- Cross compiler: \`arm-none-eabi-gcc\`.

## Build without flashing

The CI-observed build environment is Ubuntu 24.04, ARM GCC 13.2.1, CMake 4.0.3 and Ninja 1.11.1.4.

\`\`\`bash
sudo apt-get update
sudo apt-get install -y --no-install-recommends gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
python -m pip install cmake==4.0.3 ninja==1.11.1.4

git clone -b review/wire-regression https://github.com/o0yangsun/UserController.git
cd UserController

cmake -S . -B build-debug -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build-debug --parallel 2

cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-release --parallel 2
\`\`\`

Expected output: \`STM32H7232_UserController.elf\`. This procedure only builds firmware; it does not connect to a debugger or flash a board.

## Review-branch communication behavior

- DTR transitions are treated as USB receive-session boundaries. The receive queue and partial-frame parser state are cleared; the last accepted target is retained.
- The existing 200 ms stale-target gate suppresses subsequent PC goal writes after the target becomes stale.
- A stale-target timeout is **not** an immediate position hold. The servo may continue toward its last internally accepted goal.
- Explicit \`0x63 HOLD\` is a separate operation that reads the current servo positions and requests writes to those positions. DTR does not synthesize this command.
- The existing wire protocol has no session ID/sequence field; DTR is not end-to-end message identity.

These semantics are intentionally documented rather than changed by the README work.

## Validation evidence

The review work includes host tests for the production receive callback, queue and parser path, all 34 non-empty split positions of a \`0x61\` frame, target retention across DTR, and the distinction between the 200 ms stale gate and explicit HOLD.

- [Leader Host regression](https://github.com/o0yangsun/UserController/actions/runs/50295953557)
- [Leader Debug/Release cross-build](https://github.com/o0yangsun/UserController/actions/runs/50295953575)
- [Latest pinned three-repository integration](https://github.com/o0yangsun/lerobot_h723/actions/runs/50305135532)
- [Detailed evidence and limitations](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/three-repo-regression.md)

Host tests use stubs for HAL time and STS3215 I/O. They do not establish real servo-bus writes or physical holding.

## Licensing

This repository has no top-level \`LICENSE\` file at the reviewed revision. It contains vendor SDK and third-party components with their own notices and terms. Do not apply the Python repository's Apache-2.0 license to this firmware tree. Preserve all component notices and consult the [license inventory](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/firmware-third-party-audit.md).

## Historical engineering notes

The former detailed Chinese README is preserved in [README.zh-CN.md](README.zh-CN.md). Its hardware records are historical evidence tied to their recorded firmware revisions, not certification of this review candidate.
