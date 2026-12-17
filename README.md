# RLDrone

This project seeks to create an autonomous drone from low-cost COTS components and a PLA+ 3D-printed frame. Phase 1 is a stable hover on a Pixhawk 1 flight controller running PX4. Later phases will add an onboard Raspberry Pi 4B flight computer running a reinforcement learning policy, along with custom flight software written in Rust.

## Why Pixhawk + PX4

From a systems standpoint, the fastest path to a working prototype is to use proven technology wherever it's available. Getting the system to fly comes first. A Pixhawk running PX4 is a well-tested, widely used flight stack, so it removes most of the unknowns between the hardware and a first hover.

The first build used an ESP-WROOM-32 running an ArduPilot port, because the ESP32 was the low-cost option. Once a Pixhawk and its peripherals were available at no cost, the trade-off flipped: the same budget now buys a proven autopilot, and the custom firmware and RL work can build on a vehicle that already flies.

## Components

- Flight controller: 3DR Pixhawk 1, running PX4
- Flight computer: Raspberry Pi 4B
- Electronic speed controller (ESC): RadioLink 70A 4in1 ESC (AM32, 2-6S, PWM input)
- GPS + compass: NEO-7M GPS with I2C magnetometer
- Brushless DC motors: HAWK'S WORK 2212, 920 kV
- Battery: Zee 4S LiPO Battery, 1500 mAh 14.8 V
- Propellers: Readytosky 1045 FPV Props
- Regulators: SoloGood 2PCs RC 5V 5A Step Down UBEC Module
- Ground station: QGroundControl

## License
MIT. Feel free to use my work!
