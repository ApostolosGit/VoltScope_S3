# VoltScope S3 V1.0 Stable — Offline Analyzer

Release for USB-powered synthetic data and previously recorded CSV analysis only. No ADC, mains acquisition, metrology certification or electrical protection.

## Installation
Open VoltScope_S3_V10_Stable.ino with partitions.csv in the same folder (VoltScope_S3_V10_Stable). Arduino-ESP32 3.3.12 was used in the reported device tests. ESP32S3 Dev Module, 16 MB Flash, OPI PSRAM for N16R8, Serial Monitor 115200 / Newline. Back up files and preserve the existing partition table. Keep erase-all disabled when retaining archives. Verify the sketch before any USB-only upload.

## Release scope
Based on the successfully compiled and tested single-file RC1 (commit 1f79b0652ce28699902b922ca4beceee4ac00598). Only the visible version labels have changed in the new sketch; no algorithm, filesystem, threshold, archive format or partition change. The stable-labelled sketch has not itself been recompiled or uploaded. The previous working sketch remains available.

Defaults: 30 s history, 30 s recovery, 300 s demo. Synthetic data grid 100 us; RMS update 10 ms; lossless PQZ08LE with inner CRC32. Keep partitions.csv: 3 MiB application, 12.9375 MiB nominal LittleFS. Tools and host tests remain in ../VoltScope_S3_V10/.

See VALIDATION.md for direct serial/screenshot evidence, user-confirmed checks, and remaining limitations. Stable applies to the tested offline workflow, not continuous acquisition or hardware safety. The firmware retains the existing reset labels, including UNKNOWN_OR_OTHER for unmapped reset codes.
