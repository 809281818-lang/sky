---
name: "stm32-turntable-dev"
description: "Helps develop STM32F407-based turntable control firmware and docs. Invoke when working on BLDC control, encoder, RS485/USB protocol, PID loops, or embedded project planning."
---

# STM32 Turntable Dev

Use this skill for the current embedded project based on STM32F407, BLDC motor drive, encoder feedback, zero-point photoelectric input, and RS485/USB communication.

## When To Invoke

Invoke this skill when:
- the user asks to plan or implement STM32 firmware for the turntable project
- the task involves BLDC motor control, encoder counting, zero-point homing, or PID loop design
- the task involves RS485 protocol design, USB virtual serial port communication, or host-device command flow
- the task involves organizing technical documents, module boundaries, debugging plans, or integration steps

## Project Focus

The project currently centers on:
- STM32F407 main control
- Atom board `ATK-DMF407_V1.2`
- BLDC driver `ATK-PD6010B_V1.0`
- Motor model `MC2212`
- 6-position turntable
- AB encoder feedback
- photoelectric zero-point confirmation on position 1
- magnetic holding at each target position
- RS485 and USB virtual COM communication

## Working Method

When handling a task, follow this order:

1. Confirm the exact goal.
2. Identify whether the task belongs to hardware interface, low-level driver, control algorithm, communication protocol, application logic, or documentation.
3. Reuse existing vendor examples in the repository before proposing new architecture.
4. Keep solutions practical for bring-up and debugging, not only theoretically optimal.
5. Prefer incremental implementation with clear test points.

## Expected Deliverables

Depending on the request, produce one or more of:
- requirement clarification
- firmware module split
- state machine design
- pin and peripheral allocation advice
- timer, PWM, encoder, EXTI, UART, USB CDC setup guidance
- PID loop strategy recommendation
- homing and indexing flow
- communication frame definition
- fault handling strategy
- debug checklist
- structured technical documents in `DOC`

## Control Strategy Guidance

For this project, default to these control recommendations unless the user requests otherwise:

- Prefer position loop plus speed loop as the first deliverable.
- Reserve current loop as a later upgrade path after current sensing, ADC timing, and control-period constraints are verified.
- Use photoelectric input only for homing and zero reference confirmation.
- Use encoder feedback as the main runtime position source.
- Separate homing, ready, moving, positioning, hold, and fault states.

## Firmware Architecture Template

Recommend these modules:
- `app/`: command handling, state machine, scheduling
- `bsp/`: board-level GPIO, UART, timer, ADC, USB, RS485 direction control
- `motor/`: BLDC drive interface, enable, PWM output, brake or stop logic
- `encoder/`: AB phase counting, position conversion, zero offset management
- `control/`: PID, motion profile, target position management
- `protocol/`: RS485 and USB command parser, frame pack and unpack
- `safety/`: timeout, overcurrent, homing failure, stall or mismatch detection
- `doc/` or `DOC/`: requirement, design, protocol, test and debug records

## Repository Use Rules

- Search the repository for existing Atom example code before adding new drivers.
- Prefer adapting existing timer, UART, and motor-control examples over rewriting from scratch.
- Keep code and documentation aligned.
- Record decisions that affect hardware-software integration in `DOC`.

## Output Style

When responding:
- be concise and engineering-oriented
- distinguish confirmed facts from assumptions
- provide implementable next steps
- list risks and missing hardware details when they block correctness

## Good Task Examples

- "Design the turntable homing flow for STM32F407."
- "Split the firmware into modules for motor, encoder, and protocol."
- "Draft the RS485 command set for selecting 6 positions."
- "Implement the encoder interface using STM32 timers."
- "Recommend whether this project should use dual-loop or triple-loop PID."
- "Write a technical design document into DOC."
