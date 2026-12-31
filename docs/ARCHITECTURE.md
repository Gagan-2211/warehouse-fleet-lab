# Architecture and engineering design

This simulated civilian system models eight autonomous mobile robots in one procedural warehouse. Each robot has a distinct identity and one of four lane-following laws; the Hub owns the versioned task ledger and traffic infrastructure reservations. The agents estimate the travel, work, waiting and energy cost locally, then bid if eligible. They can request helpers or hand over remaining work, but only a verified ownership transition alters a task.

## Data flow

- `market.py` contains the agent/Hub decision classes shared by the lightweight point model and ROS2 integration. `traffic.py` maintains route intervals, gate reservations and blocking decisions. `routes.py` builds deterministic lane-graph paths from the layout.
- `agent.py` and `hub.py` connect the shared model to ROS messages. `localization_receiver.py` independently receives local map/odom TF edges and fails closed on stale or malformed data. It does not substitute simulator truth.
- `fleet_control` contains C++ lane controllers and native Gazebo plugins. Pure Pursuit, Stanley, LQR and MPC share the same path/limits and the same motion driver.
- `wdl_perception` estimates markerless tote pose from calibrated depth observations; `wdl_docking` is the action supervisor. The simulated carrier robot uses finite/contact-based fork, support and load retention mechanisms. No pose teleport or hidden carrier weld is relied upon.
- The motor command lease and stop-isolation logic are local fail-safe mechanisms. A faulted robot's footprint only contracts when a matched independent still-pose receipt certifies it within its old authorization; otherwise the conservative reservation remains.
- `score.py` reads simulator truth and contact measurements only on the verification side. `audit.py` checks event/ledger protocol. `metrics.py` reports tracking and an energy proxy. `dashboard.py` presents actual event-stream decisions.
- `quiesce_navigation.py` verifies actual lifecycle transitions after sealed mission scoring and physics pause. Idempotent read requests can be recovered within the unchanged whole-shutdown budget; mutations are not retried. Clean process exit is independently checked.

## What was deliberately *not* modeled

Real electrical battery behavior, industrial hardware interfaces, safety-rated braking/certified collision avoidance, human co-working, real cameras and real-world localization noise interpretation were not validated on physical robots. Simulated repairs, work durations and energy are abstractions. A contact-physics pass applies to the tested Gazebo world, not a production safety guarantee.
