# VoltScope S3 V1.0-rc1 — Release Candidate
Η πρώτη υποψήφια έκδοση V1.0 του λογισμικού offline ανάλυσης δύο καναλιών. Όχι πιστοποιημένο stable firmware: απαιτείται επιβεβαίωση στην πραγματική πλακέτα. Ο κώδικας ανάλυσης, αποθήκευσης και επικοινωνίας είναι ίδιος με V0.9· αλλάζει η σήμανση έκδοσης και η τεκμηρίωση αποδοχής. Μόνο συνθετικά ή ήδη καταγεγραμμένα δεδομένα CSV. Δεν περιλαμβάνει ADC ή συνδεσμολογία δικτύου.

## Features
30/30/300 defaults, configurable history and post, 10k sample pairs/s in source data, RMS every 10 ms, PSRAM ring, automatic rearm, async LittleFS writer, CRC32, lossless PQZ08LE, offline AP/web plots, clock sync browser/NTP, reset diagnostics, USB CSV import/export and isolated self-test v. The 300 s setting is demo duration, not a limit on imported events. Existing archive decoder supports PQE04LE, PQE07LE and PQZ08LE. No auto-delete or format. Clock metadata is processing time, not original event date.

## Installation and verification (USB only)
Back up existing archives. Open VoltScope_S3_V10.ino, all headers in same folder. ESP32S3 Dev Module, Flash 16 MB, OPI PSRAM for N16R8, USB CDC On Boot Enabled if native USB, 115200 baud and Newline. Same partition table as earlier versions. Keep erase-all disabled if archives are needed. Do not format existing archives.
Serial p/f/j/k: memory, filesystem, diagnostics, clock. Run v in idle: pass=1 allocated=1 crc=1 codec=1 ring=1 normal=1 frames=100000. This is a CPU-only synthetic test, not an acquisition test. Connect to local AP using password/URL shown in Serial Monitor. Confirm settings, browser clock, optionally NTP. Run synthetic demo from UI with sufficient free Flash; inspect CRC_OK / PACKED_COMPLETE / COMPLETE and export with tools/archive_decode.py. Use separate output directories for each export.

## Release gate (record actual results)
See RELEASE_CHECKLIST.md. Host suite can be rerun from this folder:
```sh
python tests/run_validation.py
```
Requires Python 3 and C++17 g++. Tests are isolated from device. Actual host results in tests/test_results.txt. The RC version uses same tested portable core as V0.9, with firmware/UI version labels changed; JS syntax checked separately. No Arduino build, hardware upload, real Flash timing, HTTP or power-loss durability verified in this environment. No watchdog configuration added. Do not describe this as stable for real-time acquisition or electrical safety.

Known limits: compressed file expansion limit 32 MiB; conservative storage admission; preview event limit and diagnostic counts documented in earlier versions. Snapshot hold can omit data from subsequent ring history; overflow or failed writes remain explicit. No guarantee of continuous real-time recording. No external battery-backed RTC. System clock needs new synchronization after boot. All older folders are preserved.
