# MUPPET project instructions

## Mission
This workspace contains the firmware and supporting code for the MUPPET robot platform. Keep the core code compatible across the three primary robot families: Robomagellan, the build challenges scooter, and the Gonzo robot. The Gonzo robot is the replacement for the PopCan Challenge robot and should be treated as an ODrive-based platform while the older stepper-based platform is considered transitional.

## Robot architecture
- The shared core should remain portable and should not assume a single robot personality.
- Node1 remains the safety and mission coordinator.
- Node2, Node3, Node4, Node5, and any optional Node 6 HMI are role-specific participants in the MUPPET network.
- New features should prefer profile-based or capability-based behavior when a design differs by robot.

## Motion and controller strategy
- Prefer an ODrive abstraction whenever adding or updating drive logic so the fleet standardizes on ODrive across robots.
- Keep stepper-specific code isolated and clearly transitional unless the task explicitly targets a legacy robot.
- Preserve safety, watchdog, stall and fault handling while migrating from steppers to ODrive.

## CAN and protocol conventions
- Respect the current MUPPET CAN ID map and existing node message semantics.
- Prefer additive, backward-compatible changes to CAN payloads and node-to-node contracts.
- Before adding a new message or changing a payload, check all relevant send/receive sites and robot-specific assumptions.

## HMI and Node 6
- Treat Node 6 as an optional HMI layer that may replace the current UI node.
- The RP2350 Touch LCD samples in this workspace are a relevant reference implementation for the optional HMI path.
- Do not place safety-critical or mission logic into the HMI layer; the HMI should present and request state, not replace core autonomy logic.

## Working rules
- Favor minimal, targeted edits over broad refactors.
- Do not invent CAN IDs, message payloads, or robot behavior without confirming the active definitions and call sites.
- When a change affects more than one robot or more than one node, check the compatibility impact before finalizing it.
- Document safety, migration, and compatibility implications whenever a feature adds behavior or changes the shared architecture.

## Preferred agent selection
When a task is about firmware maintenance, robot compatibility, ODrive migration, protocol changes, or Node 6 HMI work, prefer the specialized MUPPET agents in this workspace rather than using the default agent.
