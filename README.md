# Warehouse Fleet Lab

**Multi-robot warehouse autonomy, fault recovery and load-handling validation in ROS 2 Humble + Gazebo Classic.**

A civilian 8-robot simulated warehouse, developed from a 40 × 28 m procedural world to an integrated fleet with controller-aware task auctions, traffic reservations, simulated battery management, camera-assisted docking, contact-based carrier handling and fault recovery. The project is an engineering and simulation portfolio, not a physical robot deployment.

![Live task-auction dashboard from a completed native Gazebo simulation](docs/images/live_auctions.png)

*Actual browser capture during the native `integration_day`, seed 1 run: R04 wins at 3.32 cost points against eligible R03 at 3.56; lower-cost R06 is correctly excluded because it cannot leave its bay. This is live simulated fleet data, not a Gazebo window recording.*

## What it demonstrates

- **Autonomous fleet:** asynchronous tasks, versioned ownership, eligible-robot bidding, task handover, shared hazards, charging/energy accounting and traffic grants.
- **Motion control:** Pure Pursuit, Stanley, LQR and MPC share the same driver, path geometry and motion constraints; C++ ROS 2 controller packages.
- **Perception and local safety:** depth-tote pose estimation, docking action/supervisor, independent local TF reception, command lease expiration, safe isolation after an agent dies.
- **Mobile load handling:** one simulated carrier-handling robot with finite, physically modeled fork, support and retention contacts; rated-load refusal and independent station/ledger verification.
- **Verification:** point-model and native-physics tests kept separate, seeded matched comparison, independently recorded simulator truth used only by the referee, negative tests and preserved failed attempts.

![Generated warehouse floor plan](world/docs/floor_plan.png)

## Verified simulation evidence

| Stage | Result | Motion goals | Scope |
|---|---:|---:|---|
| Phase 7 docking / fleet | 21/21 agreed core native cases | 184/184 | Gazebo simulation; historical per-revision evidence |
| Phase 8 payload / regression | 35/35 native accepted | 284/284 | 34 declared + one true shifted-docking supplemental |
| Phase 9 integrations | 9/9 original declared missions | 200/200 | Includes separately verified moving-agent-death commissioning |
| Phase 9 point benchmark | 240/240 | not measured | Point robots, 30 matched seeds per workload |
| Phase 9 native benchmark | 24/24 valid scored runs, 12/12 exact pairs | 565/565 | Actual Gazebo dynamics, 3 matched seeds per workload |
| Clean interruption | PASS | — | Ctrl-C ~40 s after READY, clean shutdown in 1.68 s |

The accepted native results have zero scored robot contacts and zero travel below the configured battery reserve. These figures are *motion goals*, not numbers of individual warehouse jobs. The historical stages are not independent real-world trials and must not be added together as such.

See [validation and failure history](docs/VALIDATION.md), the [actual paired benchmark table](docs/benchmark_table.md), [machine-readable summary](docs/benchmark_summary.json) and [source provenance](docs/validated_source_provenance.json). Four workloads were compared: light, congested, mixed and freight. **No universal cost-auction superiority claim:** the native study has only three pairs per workload (below its five-pair minimum); the point-model time/distance/energy-proxy confidence intervals include zero. Battery, energy, repair and service are modeled abstractions.

The numerical Phase 8/9 validation is complete. The **D3 actual native Gazebo demonstration video is now recorded, reviewed and published**: [watch/download the full 1440p MP4](https://github.com/Gagan-2211/warehouse-fleet-lab/releases/download/v1.0.0-simulation-demo/Warehouse_Fleet_Phase9_Actual_Demo_1440p.mp4) ([release and asset details](https://github.com/Gagan-2211/warehouse-fleet-lab/releases/tag/v1.0.0-simulation-demo)). The separate recorded run completed **11/11 tasks, 26/26 motion goals and 2/2 simulated contact-based payload deliveries**, with zero scored contacts, zero travel below the configured battery reserve, all eight robots returning home and 21/21 processes shutting down cleanly. The 527.3-second simulated mission is presented in an 8m 39.75s, 2560 × 1440, 24 fps video using continuous 2.4× compressed wall-time playback. This is actual native simulator footage, not physical hardware or a log-derived animation. The original D3 specified simulator-picture checklist has not been separately verified; the two included dashboard screenshots are actual browser captures. No hardware testing, real collision certification or measured electrical-energy savings are claimed. Earlier failed/corrected results and full original audit archives remain privately preserved; selected non-private summary evidence is included here.

## Architecture

```mermaid
flowchart LR
  T[Scenario / task arrivals] --> H["Fleet Hub<br/>auction + ownership + traffic"]
  H <-->|bids, grants, versions, status| A[8 autonomous agents]
  A <-->|hazards / cooperative requests| A
  A --> C["Local controllers<br/>Pure Pursuit / Stanley / LQR / MPC"]
  A --> D["Docking supervisor<br/>Depth-tote pose / TF"]
  A --> P["Payload handling<br/>rails + finite contact"]
  C --> G[Gazebo Classic physics]
  D --> G
  P --> G
  G -->|LiDAR / odometry / depth / load state| A
  G -->|independent truth stream| R[Referee + scorer]
  H --> E[Event log / live dashboard]
  R --> V[Audit + result / benchmark]
```

The Hub coordinates ownership and infrastructure reservations; it does not send motor commands. Robot-side controllers and leases enforce local motion. The scorer/referee is separate from the decision logic. More detail: [architecture and key modules](docs/ARCHITECTURE.md).

## Run locally

### Lightweight public checks (no ROS / simulator)

This public source export excludes private historical reference fixtures and raw logs. Its bounded test entrypoint is separate from the original full 17-group historical validation.

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements-public-offline.txt
bash scripts/test_public_offline.sh
```

See [actual public-source smoke results](docs/PUBLIC_SMOKE_RESULTS.md). The public checks do **not** retest native physics, ROS message timing or real hardware.

### Native Gazebo simulation (optional; explicit local execution)

The validated native environment was Ubuntu 22.04.5, ROS 2 Humble, Gazebo Classic 11.10.2, Nav2, Eigen3 and OpenCV, with a compatible graphics driver. This is not a Gazebo Sim/Fortress migration. Use the existing compatible installation and a separate authorized, adequately cooled machine; review all prerequisites in [setup](docs/SETUP.md). The repository has no automatic simulation launch or active CI workflow.

```bash
# From the repository root, with the compatible ROS 2 desktop environment:
bash scripts/build.sh
# One example scenario, one simulator:
scripts/launch.sh --headless --scenario load_store --seed 1 --name public/load_store_1
# Optional dashboard during an explicitly started integration run:
scripts/launch.sh --scenario integration_day --seed 1 --dashboard --name public/integration_day_1
```

The optional dashboard is local to the simulation computer (`http://127.0.0.1:8090`). Use a unique new results name for every run. Results, builds, caches and recordings stay untracked. The native suite plan can be inspected without running it:

```bash
scripts/native_run.sh p9_all --list
scripts/native_run.sh bench --list
```

## Repository guide

| Path | Purpose |
|---|---|
| `src/fleet_control` | ROS 2 C++ controllers, drive lease, towing and payload plugins |
| `src/wdl_*` | Reused project docking, perception and interfaces |
| `scripts/market.py`, `traffic.py`, `sim.py` | Shared agent/Hub rules, reservations and point-model execution |
| `scripts/agent.py`, `hub.py`, `localization_receiver.py` | ROS-native integration |
| `scripts/audit.py`, `score.py`, `metrics.py`, `benchmark.py` | Independent verification and comparison |
| `world/config/layout.yaml`, `world/scripts` | Procedural geometry, maps and asset generators |
| `config/`, `launch/` | Fleet/controller/scenario definitions and ROS launch |
| `docs/` | Sanitized validation evidence, architecture, setup, provenance and screenshots |

This is a portable public source snapshot, not the prebuilt private test workspace. Generated route caches and older raw evidence are deliberately omitted; rebuild from source instead of loading an arbitrary pickle. Native results are historical verified runs on the stated source revisions, not a fresh native retest of this public packaging.

## Attribution and license scope

The five ROS packages declare Apache-2.0 in their package manifests; the matching license text is included in `LICENSES/Apache-2.0.txt`. A repository-wide license for all other project material has not been separately established. See [third-party and asset provenance](docs/THIRD_PARTY_NOTICES.md). The simulated mobile base is informed by PAL PMB-2 published parameters; it is not PAL Robotics' driver stack, a vendor model, or a claim of affiliation.
