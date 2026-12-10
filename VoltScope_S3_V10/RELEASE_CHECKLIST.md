# V1.0 release acceptance — USB only

Host checks: PASS (see tests/test_results.txt). All items below require actual evidence from the ESP32-S3. Record board model, Arduino core version, build output and observed results. Do not connect sensors or mains for these software tests.

- [ ] Arduino compile succeeds and flash/RAM build report is retained.
- [ ] USB upload and boot succeed; p confirms configured history; f confirms mounted LittleFS; j displays reset reason and memory.
- [ ] v passes repeatedly (100000 synthetic frames); no unexpected resets; record elapsed_us and memory before/after.
- [ ] Local Wi-Fi AP and web interface work; 30/30/300 defaults on fresh configuration.
- [ ] Changes to settings persist after normal USB restart; prior files remain readable.
- [ ] Browser clock sync, optional NTP, and correct UTC metadata; sample timestamps unchanged.
- [ ] Synthetic demo writes one archive with COMPLETE, PACKED_COMPLETE and CRC_OK; CSV export matches expected synthetic data.
- [ ] Repeated synthetic event groups and rearming with sufficient storage; no unexplained missed/overflows/errors; inspect historySkipped separately.
- [ ] Read older PQE files; malformed and truncated copies on PC are recognized, never silently reported as verified.
- [ ] Extended USB-only idle and replay tests show no unexpected resets or persistent unexplained heap loss.
- [ ] Record actual LittleFS free space and write durations; do not infer real-time performance from CPU self-test.

Release status: RC1 until device checks are documented. Even passing these tests validates only the offline analysis application, not an ADC, electrical installation, metrology or electrical protection.
