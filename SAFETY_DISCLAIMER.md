# Safety Disclaimer

This repository contains software for warehouse robotics. It is an engineering prototype. It is not certified, safety-rated, or validated for operation near people or property.

## What this software is not

- It is not a safety controller.
- It is not a certified protective function.
- It does not implement emergency stop, protective stop, or safety-rated monitoring.
- Simulation, mock hardware, and software-in-the-loop tests are not physical validation.

## Physical hardware

The drive layer can talk to a real CAN bus (SocketCAN / CiA 402). Running it on physical motors can cause injury or damage. Because of that:

- The daemon refuses a `socketcan:` bus unless `--allow-unvalidated-physical-bus` is passed.
- The TCP endpoint of the drive daemon has no authentication. Do not expose it to an untrusted network.
- ROS must not command the independent safety domain. Protective functions, emergency-stop circuits, scanner safety outputs, STO, brakes, and battery management must be implemented and validated independently.
- Docking and payload pick/drop nodes are non-functional stubs that fail closed.

## Your responsibility

If you run this code on physical hardware, you take full responsibility for safety. You must perform a documented risk assessment, use suitable safety-rated hardware, validate physically, and obtain any required conformity assessment under the regulations of your jurisdiction.

Do not use this repository alone to operate a robot around people or property. The software is provided "AS IS" without warranty, as stated in the Apache License 2.0 (see LICENSE).
