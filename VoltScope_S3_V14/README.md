# VoltScope S3 V1.4 — Offline 64-bit CSV archive

Desktop extension for existing synthetic/prerecorded CSV files, using Python 3.9+ standard library only. The V1.3 firmware remains unchanged; no ADC, continuous logger, device I/O, firmware counter change or live acquisition is included. V1.3's existing 32-bit importer limit still applies. Existing PQE/PQZ event archives are unchanged and use the V1.0/V1.3 readers; PQ64CSV1 is a separate raw CSV container, not a replacement event archive. The existing decoder can export waveform.csv with an extra relative_trigger_us column: use only the three required columns for this tool.

## Usage (PowerShell)

```powershell
python archive64.py pack recording.csv recording.pq64
python archive64.py verify recording.pq64
python archive64.py unpack recording.pq64 restored.csv
python -m unittest discover -s tests -v
```

Input header: time_us,ch1_V,ch2_V. Timestamps are unsigned integer microseconds, strictly increasing and aligned to the original 100 us grid. By default origin is the first timestamp; use --origin-us with a known original origin for a slice of a longer record. Missing rows are counted, not filled. Values must be exactly representable at 0.1 V and within signed int16 range; no silent rounding. CSV text formatting may normalize, numeric data is preserved. Origin is not assumed to be UTC. Use existing files only.

## Format PQ64CSV1
Little endian:
- 24-byte header: magic 8 bytes, origin_us uint64, step_us uint64 (100).
- 12-byte record: global frame index uint64, two signed int16 decivolt values.
- 20-byte footer: PQ64END1 magic, uint64 row count, uint32 CRC32 of all preceding bytes including footer magic/count.
- time_us = origin_us + index*step_us; overflow rejected. The effective representable span is limited by the uint64 microsecond timestamp, not just the index (about 584,554 years at origin zero). Metadata stores large integers as decimal strings for JSON precision.
- No compression. 44 + 12*N bytes, processing streams records without loading the complete file into memory. Gaps are preserved and reported. CRC is not authentication.

No existing output is overwritten. On handled conversion errors, incomplete output is removed; abrupt interruption can leave an invalid file, which verify rejects. No firmware or browser support for .pq64; export to CSV on PC when needed. No automated migration of event archives.

## Validation
Six Python unittest cases executed locally: crossing 2^32, above 2^53 microsecond accuracy, uint64 max, invalid rows, corruption/truncation, no overwrite. Tests use short fixtures with large indices, not billions of rows. No throughput benchmark, multiday file test, Arduino build or device test. V1.3 remains RC1.
