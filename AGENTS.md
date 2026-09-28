# MUPPET AGENTS

## Mission
This repository contains the firmware and supporting software for the MUPPET robot platform. Keep the shared code portable across the three core robot families: Robomagellan, the build challenges scooter, and the Gonzo robot. Gonzo is the replacement for the PopCan Challenge robot and should be treated as an ODrive-based platform while old stepper-based logic remains transitional.

## Working rules
- Keep the shared core portable and avoid robot-specific assumptions in common code.
- Prefer profile-based or capability-based behavior when robot requirements differ.
- Treat Node1 as the safety and mission coordinator.
- Treat Node2, Node3, Node4, Node5, and the optional Node 6 HMI as role-specific participants in the network.
- Prefer ODrive abstractions for motion logic so the fleet standardizes on ODrive across robots.
- Keep stepper-specific code isolated and clearly transitional unless the task explicitly targets a legacy robot.
- Preserve safety, watchdog, stall, and fault handling during motor-controller migration.
- Respect the current MUPPET CAN ID map and existing message semantics.
- Prefer additive, backward-compatible CAN payload and protocol changes.
- Before adding messages or changing payloads, check all relevant send/receive sites and robot-specific assumptions.
- Treat Node 6 as an optional HMI layer that may replace the current UI node.
- The Waveshare RP2350 Touch LCD samples in this workspace are a relevant reference implementation for the optional HMI path.
- Keep safety-critical and mission logic out of the HMI layer; the HMI should present state and request actions, not replace core autonomy logic.

## Preferred agent selection
Use the specialized MUPPET agents in this workspace for tasks involving firmware maintenance, cross-robot compatibility, ODrive migration, CAN protocol reviews, or Node 6 HMI design.

## Relevant agents
- `muppet-nodes-maintainer`: general node firmware and mission maintenance
- `muppet-core-compatibility`: shared core compatibility across robot families
- `odrive-migration`: stepper-to-ODrive migration and motion abstraction work
- `node6-hmi`: optional Node 6 RP2350 Touch HMI design and integration
- `can-protocol-governor`: CAN message design and protocol governance

## Safety and compatibility expectations
- Favor minimal, targeted edits over broad refactors.
- Do not invent CAN IDs, payloads, or robot behavior without checking the active definitions and call sites.
- When a change affects more than one robot or more than one node, check the compatibility impact before finalizing it.
- Document migration, compatibility, and safety implications whenever a feature adds behavior or changes the architecture.
