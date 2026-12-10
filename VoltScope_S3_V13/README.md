# VoltScope S3 V1.3-rc1 — RMS hysteresis / analysis

For USB-only synthetic or prerecorded CSV analysis. No ADC, mains acquisition, or safety monitoring. V1.2 PIN/Wi-Fi/clock behavior, file manager, compression, CRC and partition table retained.

## RMS state model
Fixed analytical profile for this revision, not electrical protection or a standards-compliance claim. Entry thresholds remain those of V1.2; recovery margins are newly selected defaults, not user-specified or calibrated.
- RMS_LOSS enters below 23 V, remains below 25 V, leaves at >=25 V (possibly to SAG).
- SAG enters below 150 V unless LOSS takes priority, remains below 155 V, leaves at >=155 V (or enters LOSS on a further drop).
- SWELL enters above 270 V, remains above 265 V, leaves at <=265 V (or switches to SAG/LOSS on a large drop).
- Separate state for each channel. Direct transitions supported. No additional debounce or minimum duration. GAP detector unchanged.
- 20 ms RMS window, 10 ms update; timestamps refer to the exclusive right edge of the analysis window, not the physical onset. GAP timestamps follow the sample grid and qualifying duration. No assumed fixed latency correction. OPEN is a lower-bound duration.

## Archive and UI
Same PQE07LE/PQZ08LE binary layouts. Header bit 4 (16) marks this hysteresis profile in newly generated async archives; CRC covers it. Existing readers inspected (V1.0 browser and Python archive_decode.py) mask known bits and accept extra flags, but do not report the new profile. V1.3 UI shows the profile when marked; unmarked archives are not reclassified. Partial archives can have unverified metadata. Old archives unchanged.
Table now shows start, end/last, duration/minimum, extreme RMS, and timestamp basis; GAP has no extreme RMS. CSV schema unchanged. Serial v self-test includes hysteresis result.

## Validation
Host C++17 compiled the exact classifier body (FNV-1a 1569183500) with assertions for entry/exit boundaries, direct transitions, 1000 alternating input values for each state and recovery. No complete Arduino build or full DSP integration test here. Embedded JS syntax and six generated fixture tests passed (marked/unmarked CRC, legacy, partial, corruption, wrapper). V1.2 device checks remain pending. See tests. Reproduce using python tests/run_classifier.py and node tests/parser_test.js. Arduino compile, end-to-end replay, physical flash tests and long-duration behavior remain pending.

## Install / acceptance
Use VoltScope_S3_V13.ino and partitions.csv in same folder; back up archives before uploading, do not erase all flash. USB-only. Verify, then run v and check pass=1 hysteresis=1. Open a prior archive and a new disposable synthetic demo; check CRC_OK / PACKED_COMPLETE and profile marker on new archive only. Compare synthetic or prerecorded signals around thresholds. No change to 32-bit sample indices or importer frame_limit; extended offline format deferred to V1.4.
