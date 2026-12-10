# VoltScope S3 V1.5-rc1 — Storage Reliability & Retention

Single-file firmware based on V1.3-rc1 for USB-only synthetic or prerecorded CSV analysis. No ADC, mains acquisition or real-time logging. V1.4 remains a separate desktop tool. Core analysis, PQE/PQZ format, hysteresis, PIN, clock and partition table unchanged.

## File Manager
Open/download/delete individual .pqe or .part files from the local Web Interface; deletion requires explicit confirmation, valid PIN, idle session, valid filename and matching file size. Download valuable files before deletion. Flash space is refreshed after deletion. No automatic deletion or formatting. Partials remain separate and may be inspected with the existing parser, which can reject truncated or damaged input; no automatic repair/promotion or new boot CRC scan.

## Retention quota
Default 0 = no file-count limit. Optional 1–9999 completed-name .pqe files. Save the limit in NVS via Web Interface. At the limit the next archive is refused; existing files remain untouched. Lowering the quota below current count does not remove anything. The count excludes .part; their bytes still consume space. This counts finalized filenames, not verified CRCs, and is not a keep-latest-N or chronological deletion policy.

## Storage status
Web demo preflight and writer admission check minimum available space. Default conservative minimum 1,677,542 bytes for full 30-second history and minimum recovery; not an allocation or a guarantee the whole group fits. Actual writer uses available history count. Writer refusal, open/write/rename failure and not-finalized outcomes have separate status codes. Last status and denial count are RAM-only. Existing errors/missed counters remain separate. Existing destination is never intentionally overwritten at rename. Mid-write failure can leave a .part; CRC verification remains the reader's responsibility.

## Install / acceptance
Use VoltScope_S3_V15.ino and partitions.csv in same folder. Back up files; do not erase all flash. USB only. Verify in Arduino IDE before upload. Run v, f, j. Open the local test Web UI using the configured PIN. Use only disposable synthetic archives for deletion tests. Set quota to current .pqe count (at least one); verify a new Web demo is refused, existing files remain, then delete a disposable archive, check free space and retry. Set quota 0 to remove count limit. Reboot to verify quota persistence and old files. Test .part inspection only on a disposable file or previously saved partial. No intentional power interruption required. Full Arduino compilation and device tests are pending.

## Validation
Host C++17 compiled pure storage policy copied exactly from sketch (994 characters; UTF-16 FNV-1a 40620103) and passed assertions. Embedded JS syntax and four mocked quota handler scenarios passed; eight integration guards inspected statically. No physical flash tests, actual NVS writes, real HTTP checks or full firmware compile performed here. No claim of power-failure durability.
