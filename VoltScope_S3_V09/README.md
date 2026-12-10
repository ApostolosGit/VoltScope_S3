# VoltScope S3 V0.9 — System Validation

Offline two-channel analyzer for synthetic or previously recorded USB CSV data only. No ADC or mains acquisition. Based on V0.8. The 30/30/300 settings, PSRAM history, async LittleFS writer, CRC32, PQZ08LE compression, RTC/NTP and web analyzer are preserved.

## Changes
- Isolated self-test: serial command `v` while idle checks CRC, codec, ring and 100000 synthetic frames without modifying the current session or writing Flash. The reported elapsed_us is CPU test time including allocation and yields, not acquisition latency.
- Host regression: 50 independent synthetic groups using a simulated sink and 5 s history/recovery, repeated anomaly merge, queue overflow, storage admission/write failures, CSV rejection, settings bounds, compression and CRC. No implication that 50 archives fit on device.
- From this folder, run `python tests/run_validation.py` with Python 3 and g++ C++17. Temporary fixtures are created in a temporary directory. See tests/test_results.txt.

## Device test
USB only, no sensors. Back up files. Open VoltScope_S3_V09.ino; ESP32S3 Dev Module, Flash 16 MB, OPI PSRAM for N16R8, USB CDC On Boot Enabled, 115200 baud. Existing partitions/NVS preserved if not erased. Check p/f/j/k, then v while idle. Expected pass=1 allocated=1 crc=1 codec=1 ring=1 normal=1 frames=100000. Confirm web AP, settings, synthetic demo, CRC_OK / PACKED_COMPLETE, CSV export and diagnostics. Do not format existing archives. Hardware tests remain pending. See the V1.0 release candidate checklist before calling the firmware stable.
