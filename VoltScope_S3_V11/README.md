# VoltScope S3 V1.1-rc1 — File Management & Automatic Browser Clock

Single-file revision of V1.0 Stable, for USB-only synthetic and previously recorded CSV analysis. No ADC or mains acquisition. Original analysis core, 30/30/300 settings, PQE/PQZ format, CRC32, PSRAM, LittleFS and partition table unchanged.

## New features
- File Manager: separate finalized .pqe and interrupted .part groups, exact names and sizes, open/download and individual Delete.
- Actual used/total/free LittleFS space (only when idle), automatic list refresh when a session completes or committed count changes.
- Delete requires explicit browser confirmation, POST header, AP-only access, idle writer/session, strict filename, expected size and an actual successful LittleFS.remove. A stale size mismatch is rejected. This is not a cryptographic file identity check; use a freshly refreshed list.
- Retention policy is manual only. No automatically removed archives, no automatic formatting, no automatic .part cleanup. IDs are reusable, not chronological. A keep-latest-N policy is intentionally deferred until chronological metadata and retention semantics are reliable.
- Browser clock automatically sets unknown UTC after opening the Web UI, with throttled retry on failure; does not overwrite valid time or override requested NTP. NTP still starts automatically after explicitly providing Wi-Fi credentials. Network credentials are not persisted. AP password protection unchanged.
- Auto-sync needs a page load and a valid client clock; association to the AP alone provides no UTC.

## Install / USB-only check
Put VoltScope_S3_V11.ino and partitions.csv in the folder VoltScope_S3_V11. Existing partition table and NVS settings remain unchanged. Back up files before upload; keep erase-all disabled. ESP32S3 Dev Module, 16 MB Flash, OPI PSRAM, Arduino-ESP32 3.3.12 used for previous release; 115200 baud / Newline. Verify first. Run v in idle, confirm f. Open Web UI and check automatic browser clock on an unsynchronized boot. Create a synthetic demo archive, check CRC_OK / PACKED_COMPLETE. Download a disposable synthetic test archive, cancel deletion once (file remains), then confirm deletion of that test copy and refresh; verify other archives remain and free space is updated. Never delete valuable records for testing.

## Validation
Browser JavaScript syntax and ten mocked checks executed on host using the exact embedded functions; see tests/browser_test.js (Node.js reproduction) and tests/test_results.txt. Server guards inspected statically. Arduino compile, HTTP integration, physical LittleFS deletion, clock behavior after reboot, NTP and hardware checks remain pending. Release candidate until verified on the device. Long-input timestamp format, RMS hysteresis, AP password changes and automatic retention not implemented in this revision.
