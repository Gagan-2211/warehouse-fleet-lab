# Public source smoke test results

Actual cloud run after assembling the sanitized public source, using Python 3.12.16 and the project-pinned NumPy 1.26.4, OpenCV 4.11.0, SciPy 1.17.0, PyYAML 6.0.3. Review scope: no ROS, Gazebo, native compilation or hardware. Route pickle cache absent; routes derived from included source.

Initial environment lacked OpenCV, so seven import-dependent checks were blocked; no code fault was inferred. The exact already-pinned NumPy/OpenCV packages were installed into disposable cloud scratch only, then all nine bounded checks below passed. The first two independent checks had also passed before dependency provisioning.

| Check | Actual exit / result | Wall seconds |
|---|---|---:|
| battery_load | 0 / PASS | 8 |
| hub_messages | 0 / PASS | 2 |
| audit_selftest | 0 / PASS | 1 |
| score_selftest | 0 / PASS | 6 |
| metrics_selftest | 0 / PASS | 1 |
| fork_geometry | 0 / PASS | 0 |
| payload_rules | 0 / PASS | 2 |
| benchmark_selftest | 0 / PASS | 2 |
| board | 0 / PASS | 1 |

The score self-test intentionally prints several negative cases, including a rejected missing-log fixture; exit 0 means these controls were correctly rejected. The geometry check printed 25 of 25; it is a calculated geometry check, not a physical contact test. The payload rules test explicitly does not cover friction or tipping. Benchmark self-test verifies honest missing, failed, unmatched and adverse comparison reporting.

Source syntax was also checked for all public Python and shell files. The original source manifest identifies exact retained module hashes; metadata-only sanitation and the separate smoke entrypoint are documented. No native Gazebo run was performed.

The exact advertised entrypoint `bash scripts/test_public_offline.sh` was subsequently executed on the public candidate and returned 0, with all nine PASS again. Python AST 63 files and Bash syntax 10 files passed; list-only native plan produced exactly 9 integration and 24 benchmark cases without launching ROS/Gazebo.
