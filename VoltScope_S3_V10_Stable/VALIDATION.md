# V1.0 release validation — offline synthetic / CSV workflow

## Evidence supplied by user
- Arduino-ESP32 core 3.3.12: successful compile, upload and boot reported after LOW macro collision fix and inclusion of partitions.csv.
- History: 300000 frame pairs, 1200000 bytes.
- Isolated self-test: pass=1 allocated=1 crc=1 codec=1 ring=1 normal=1 frames=100000 elapsed_us=139331 (CPU only, includes yields).
- LittleFS mounted after deliberate initialization; initial free=13557760 bytes.
- First synthetic group: groups=1 committed=1 errors=0 missed=0 overflows=0 rearms=1 reason=1; e0001.pqe=845986 bytes.
- Browser screenshot: COMPLETE, CRC_OK, PACKED_COMPLETE, 300000/300000 pre pairs, 5 event records, browser clock source; stored 0.846 MB, expanded 1.888 MB.
- Two-group synthetic test: groups=2 committed=2 errors=0 missed=0 overflows=0 pending=0 highwater=21 history_skipped=58 rearms=2 reason=1; e0002.pqe=687453 bytes, e0003.pqe=687629 bytes; free=11325440 bytes.
- Diagnostics: uptimeSec=3821 heapFree=153704 heapMin=148436 psramFree=7163092 writerTimeouts=0 rejectedRows=0 bootPartials=0 partials=0 writerErrors=0 missed=0 overflows=0. resetCode=11, label UNKNOWN_OR_OTHER.

## Additional checks confirmed by user
The user marked all four final checklist items complete and confirmed them: CRC_OK for e0002/e0003, three archives preserved after reboot, extended USB-only operation, and comparison of diagnostics before/after. No separate raw logs or exact extended test duration supplied for these four checks; these are user confirmations, not independent measurements.

## Limitations
Nonzero history_skipped records are expected while the snapshot is held; not a guarantee of uninterrupted history. Queue high-water reached 21. No exhaustive proof against leaks, abrupt power-loss durability, real-time acquisition, NTP, or all settings persistence paths. Host regression evidence remains in V10 tests/test_results.txt. No additional Arduino compile of the stable-labelled source performed here; version labels only changed from the tested RC1. No ADC or electrical installation validation. Stable designation is scoped to the tested offline workflow.
