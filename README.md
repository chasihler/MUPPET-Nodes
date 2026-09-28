# MUPPET project

This repository contains the firmware and supporting software for the MUPPET robot platform.

## Robot families
- Robomagellan
- build challenges scooter
- Gonzo (replacement for the PopCan Challenge robot, treated as the ODrive-based platform)

## Design goals
- Keep the shared core portable across multiple robot personalities.
- Prefer profile-based or capability-based behavior when the platform differs.
- Standardize the motion stack on ODrive as the fleet moves away from older stepper-based implementations.
- Keep legacy stepper code isolated and clearly transitional unless a task specifically targets that platform.
- Preserve Node1 safety and mission behavior while adding features or migrating hardware.

## Node model
- Node1: safety and mission coordinator
- Node2, Node3, Node4, Node5: role-specific node participants
- Node6: optional HMI layer based on the Waveshare RP2350 Touch LCD, intended to replace the current UI node when desired

## CAN and protocol expectations
- Respect the current MUPPET CAN ID map and node message semantics.
- Prefer additive, backward-compatible protocol changes.
- Check all send/receive sites and robot-specific assumptions before adding or changing messages.

## Agent selection guidance
Use the specialized MUPPET agents in this workspace for work involving:
- firmware maintenance
- cross-robot compatibility
- ODrive migration
- CAN protocol review
- Node 6 HMI design

Recommended agents:
- `muppet-nodes-maintainer`
- `muppet-core-compatibility`
- `odrive-migration`
- `node6-hmi`
- `can-protocol-governor`

## Safety and compatibility expectations
- Favor minimal, targeted edits over broad refactors.
- Do not invent CAN IDs, payloads, or robot behavior without checking the active definitions and call sites.
- When a change affects more than one robot or more than one node, check the compatibility impact before finalizing it.
- Document migration, compatibility, and safety implications whenever a feature adds behavior or changes the shared architecture.
