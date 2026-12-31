# Validation record (historical simulation evidence)

The original Phase 8/9 numerical gate closed after authenticating the per-case evidence and actual source revisions. This public export includes selective, non-private summaries rather than publishing raw archive bundles, private historical journals or machine file paths.

## Original native and modeled outcomes

- Phase 8: **35/35** accepted native cases, 284/284 motion goals, zero contacts; 34 declared cases plus a true shifted-tote supplemental check. Contact-based simulated carrier handling, fault injection, safe refusal, cancellation, requeue, recovery and regression were exercised.
- Phase 9: **9/9** original declared integration missions, 200/200 goals, zero contacts. One independent additional commissioning case was required to exercise moving-agent isolation; it is not substituted for the original seed. Ctrl-C stop took 1.68 s after a real READY/40-second stimulus.
- Phase 9 point benchmark: 240/240, 30 matched pairs in each of four workloads. Point robots have no simulated contact dynamics, body clearance or tracking error.
- Phase 9 Gazebo benchmark: 24/24 valid original scored workload/seed/policy runs, 12 matched pairs and 565/565 goals, zero contacts and no below-reserve movement. Both policies of each pair used identical scenario data except policy, identical generated simulated world apart from run paths, equal 1 ms physics step/solver and equal wall pacing within each pair. The first two light pairs used 444 Hz update rate; later pairs used 666 Hz. Wall pacing is an execution parameter, not a change to the simulated scenario.

See [machine-readable validation summary](validation_summary.json) and the [benchmark table](benchmark_table.md). Energy is a calculated proxy. With three native pairs per workload the sample is too small for a superiority conclusion; the point model 95% resampling intervals for time, distance and energy proxy include zero. Different seeds are task streams inside the same modeled hall, not different physical facilities.

## Difficult failures and genuine corrections

| Observed evidence | Correction and retest |
|---|---|
| Phase 8 fork/load handling exposed insufficient physical retention and mobile base support. | Explicit contact geometry, finite load-bearing supports, travel interlock, measured force and overload refusal; isolated rig controls before native commissioning. |
| Loaded agent death: original native stop took 6.92 simulated seconds after last heartbeat. | Local final command lease and motor takeover; affected valid native retry proved approximately 0.62 s stop with load retained. Original failure preserved. |
| Original integration day seed 3 mission passed, but one composed navigation process missed the strict shutdown deadline. | Verified lifecycle finalization before shutdown; same seed replay and cleanup passed. |
| Original integration faults seed 1 had an unintended extra battery reserve-stop. | Cooperative battery-yield negotiation conditioned on real hazard, energy margin and route feasibility; exact scenario replay passed. |
| Wrong-books integration stopped when local TF became unavailable. | Independent receiver/executor and source-age checks, no truth fallback or stale-threshold relaxation; unchanged scenario passed. |
| Original declared agent-death integration passed reassignment, but moving-death and footprint contraction were unexercised. | Original extended failure retained. A separately declared supplemental native run proved actual moving stop and a matched certified reservation contraction; no retiming of the original scenario. |
| Nearest benchmark light seed 1201 had a lost lifecycle state response after mission PASS. | Idempotent read-only retries within the existing 8 s whole lifecycle budget; mutations remain single attempt, strict cleanup unchanged. Exact seed replay passed. |

These are selected examples from preserved original negative and accepted evidence. Not all earlier runs were rerun under later corrective runtime versions; evidence was retained with the actual per-run source revisions and targeted regressions. The final public source is a metadata-sanitized export of the final runtime. It is not a new native retest.

## Live dashboard

![Live browser overview from integration_day seed 1](images/live_hub.png)

![Detailed actual auction during integration_day seed 1](images/live_auctions.png)

Actual browser screenshots during a validated native simulation; a real simulated carrier event was observed on R01 (KLT-2, 4.97 kg at simulated 84.96 s). The dashboard explains winner, eligible alternative, exclusions, load location and log-derived decisions. It is not a screenshot of a physical warehouse.

## Recorded demonstration and validation limitations

The D3 real-run Gazebo-window demonstration video is now recorded, reviewed and published: [1440p MP4](https://github.com/Gagan-2211/warehouse-fleet-lab/releases/download/v1.0.0-simulation-demo/Warehouse_Fleet_Phase9_Actual_Demo_1440p.mp4) ([GitHub release](https://github.com/Gagan-2211/warehouse-fleet-lab/releases/tag/v1.0.0-simulation-demo)). The recorded native simulation completed 11/11 tasks, 26/26 motion goals and 2/2 simulated contact-based payload deliveries with zero scored contacts and zero travel below reserve; all eight robots returned home and 21/21 processes exited cleanly. The mission took 527.3 simulated seconds. The reviewed 8m 39.75s video is 2560 × 1440 at 24 fps, using continuous 2.4× compressed wall-time playback; the release asset is 29,525,123 bytes with SHA-256 `d66dfac15e25fe583b64b558933bd6896f344d8a4e2556702f444cfcc23fad4b`. This is a separate actual demo run and does not change the original numerical acceptance ledger or aggregate. The original specified simulator-picture checklist remains separately unverified; the browser captures above satisfy live dashboard evidence. No physical robot, industrial contact/safety certification, physical battery-energy measurement, generalized facility performance or commercial readiness claim. No automated hosted CI was activated.
