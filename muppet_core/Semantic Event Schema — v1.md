Semantic Event Schema — v1.0 (Frozen)
Project: MUPPET (Mobile Unified Platform for Precision Exploration & Tasks)
Scope: Mission-level semantic event logging & upload
Audience: Roboticists, researchers, LLM / analytics systems
Status: ✅ Frozen (Phase-1)
1. Purpose
This schema defines a semantic event model for mobile robots operating without continuous connectivity.
It captures:
What the robot intended
What actually happened
Why missions succeeded or failed
It explicitly does not capture raw telemetry, sensor streams, or high-rate logs.
2. Design Principles
Events over telemetry
Robot-authored truth
Intent vs reality is first-class
Offline-first
Small, bounded payloads
Schema-stable, extensible
3. Upload Envelope (Batch)
Robots upload events in batches.
{
  "schema_version": "1.0",
  "robot": {
    "robot_id": "muppet-scooter-01",
    "robot_class": "MUPPET",
    "robot_variant": "Scooter",
    "node_id": "node1",
    "firmware": "1.1d"
  },
  "session": {
    "session_id": "2025-01-12T19-42-03Z",
    "boot_id": 17,
    "start_time_utc": "2025-01-12T19:42:03Z"
  },
  "events": [ ... ]
}

Notes
session_id = single robot run
boot_id increments on power cycle
Events are append-only
4. Canonical Event Object
Every semantic event follows this structure:

{
  "t_ms": 123456,
  "type": "MISSION_STEP_END",
  "severity": "INFO",
  "context": { ... },
  "data": { ... }
}


Field Definitions
Field	Description
t_ms	Milliseconds since boot
type	Semantic event type (enum)
severity	INFO / WARN / ERROR / FAULT
context	Execution context
data	Event-specific payload
5. Context Block (Required)
The context block allows events to be joined and reasoned about without duplication.

"context": {
  "mission_id": "SBC1",
  "mission_index": 3,
  "step_index": 4,
  "action": "ACT_DRIVE_DIST",
  "robot_mode": "AUTO"
}

Context must be included for all mission-related events.
6. Event Types (v1.0)
Mission Lifecycle
Type	Meaning
MISSION_STEP_START	Mission step began
MISSION_STEP_END	Mission step completed or failed
MISSION_SUMMARY	Mission finished (success or abort)
MISSION_FAULT	Mission terminated due to fault
Behavior / Intent
Type	Meaning
INTENT_DELTA	Intended motion diverged from actual
7. CAN → Semantic Mapping (Frozen)
These CAN IDs are authoritative for v1.0.

#define CAN_MISSION_STEP_START   0x360
#define CAN_MISSION_STEP_END     0x361
#define CAN_MISSION_SUMMARY      0x362
#define CAN_MISSION_FAULT        0x363
#define CAN_INTENT_DELTA_EVENT   0x370

Mapping Table
CAN ID	Semantic Event
0x360	MISSION_STEP_START
0x361	MISSION_STEP_END
0x362	MISSION_SUMMARY
0x363	MISSION_FAULT
0x370	INTENT_DELTA
8. Event Payload Definitions
MISSION_STEP_START

{
  "data": {
    "collision_mode": "COLLISION_SOFT_STOP",
    "timeout_ms": 0
  }
}

MISSION_STEP_END

{
  "data": {
    "reason": "COMPLETED",
    "elapsed_ms": 642
  }
}

reason enum examples:
COMPLETED
TIMEOUT
COLLISION
STALL
FAULT
USER_ABORT
MISSION_SUMMARY

{
  "data": {
    "abort_reason": "ABORT_COLLISION",
    "last_step_index": 4
  }
}

MISSION_FAULT

{
  "data": {
    "fault_reason": "ABORT_CAN_FAULT"
  }
}

INTENT_DELTA (Key Differentiator)

{
  "data": {
    "delta_type": "INTENT_BLOCKED",
    "duration_ms": 412
  }
}

delta_type enum:
INTENT_BLOCKED
INTENT_CLAMPED
INTENT_REVERSED
INTENT_ABORTED
This event captures behavioral deviation, not sensor data.
9. Severity Levels
Severity	Meaning
INFO	Normal operation
WARN	Degraded behavior
ERROR	Mission-impacting
FAULT	Safety / abort condition
10. Constraints & Abuse Prevention

Constraint	Limit
Max batch size	500 events
Max payload size	256 KB
Max string length	64 chars
Notes field	≤ 500 chars
URLs	❌ Not allowed
11. What This Schema Is Not
❌ Sensor telemetry
❌ LiDAR / IMU dumps
❌ ROS bag replacement
❌ Real-time control channel
Those belong in ROS logs or raw data archives, not here.

12. Intended Use Cases
Mission failure analysis
Behavioral clustering
Robot comparison across configurations
Dataset creation for LLMs
Competition post-run diagnostics
13. Versioning Policy
v1.0 is frozen
New fields must be additive
No breaking changes without schema bump

Recommended Execution Order (Concrete)
Phase 2.0 – Week 1
Define OpenAPI spec (static YAML)
Implement FastAPI ingester
Implement schema validation
Implement robot registration
Add SQLite/Postgres backend
Write rejection tests
Next Logical Step (When You’re Ready)
Freeze this spec (tag v1.0)
Implement FastAPI server
Implement HMAC verification
Write a robot-side uploader
Capture your first Scooter dataset
If you want, next I can:
Generate the FastAPI app.py
Generate SQL schema
Generate robot uploader pseudocode
Generate example payloads from real CAN frames
This is a very solid foundation.
