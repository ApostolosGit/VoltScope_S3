# VoltScope S3 V1.6 RC6 — verification candidate

Based on the RC5 synthetic/CSV replay firmware supplied in this conversation. The dormant ADC implementation and its HTTP/serial control routes are removed. No physical acquisition. PQE09LE/PQZ09LE and CSV calibration profiles are retained. The V15 partition CSV is copied unchanged.

## Compile target
Arduino-ESP32 3.3.5, ESP32S3 Dev Module, 16 MiB flash, OPI PSRAM (assumed compile target; actual module not confirmed). The custom factory application partition is 3 MiB. Full build status is determined by the Actions log, not by this README.

## Device-only diagnostics
Only on an isolated USB-powered development board, with no external electrical measurement circuit. Existing production calibration and archive files are not changed by the probe.
- `hw nvs write`: write a separate 16-byte probe to namespace vs_rc6test, read back and report token.
- `hw nvs read`: verify the same token after a normal device restart; only matching tokens with PASS establish persistence.
- `hw psram`: eight allocations of 64 KiB, deterministic byte pattern write/read, release, heap integrity and free-space delta. This is a bounded sample, not a full PSRAM test or proof of leak-free operation.
- `mem baseline` / `mem check`: existing idle memory snapshots.
- `replaycal status`: existing actual calibration profile status; verify revision and coefficients across a normal restart without changing the profile.

Actual NVS/PSRAM hardware tests remain PENDING until physical-device logs are collected. No actual device is connected to the hosted CI runner. This candidate is not a production release. The previous version on main is untouched. No upload or deployment is automated.
