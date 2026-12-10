# VoltScope S3 V1.2-rc1 — PIN and automatic clock management

USB-powered synthetic and previously recorded CSV analysis only. V1.1 analysis, file manager, PQE/PQZ, CRC and partition table retained.

## Local access
Join the open VoltScope-S3 AP, visit http://192.168.4.1 and enter the requested fixed Web PIN 12134. No WPA password, user accounts or stored PIN in browser. Reload requires PIN again. Every API (including read/download) is checked on the server; only the landing page is public. HTTP and open Wi-Fi are unencrypted. This fixed public PIN is a convenience gate, not real protection. Use only in a controlled test environment without sensitive files.

## Automatic clock
Opening and unlocking the web UI automatically sets unknown UTC from the client when no SNTP attempt is active. Known UTC is not overwritten by auto-sync. NTP starts when the explicitly configured trusted STA connects. The STA reconnects within that boot; no Wi-Fi credentials are persisted. If no NTP callback arrives within 30 seconds, SNTP pauses for 60 seconds before retry, permitting browser fallback. On loss of Wi-Fi, stop SNTP and start again after reconnect. The source and last successful sync are retained as holdover; connected Wi-Fi alone does not mean NTP success. NTP synchronization may correct the browser clock. Source timestamps in input files are unchanged.

For optional NTP, provide authorized network credentials through the USB Serial Monitor only (idle, newline):
- wifi ssid NETWORK_NAME
- wifi pass NETWORK_PASSWORD
- wifi open (only for an authorized open network, instead of wifi pass)
- wifi stop
Credentials are RAM-only. Do not send passwords in the public issue tracker, chat or open AP. No HTTP Wi-Fi credential provisioning. The serial monitor may display locally typed credentials. No automatic joining unknown networks. If no credentials are supplied after boot, browser sync still works without Internet.

## Installation and validation
Use VoltScope_S3_V12.ino with partitions.csv in the same folder. Back up archived files; keep erase-all disabled. Verify in Arduino IDE before USB-only upload. Test v and f, invalid/correct PIN, authenticated file opening/download, V1.1 file manager, automatic browser UTC after reboot, NTP with authorized Wi-Fi, offline fallback and recovery. No ADC or electrical acquisition.

V1.2 is a release candidate. Host-side JavaScript syntax, ten mocked behavior tests and eight static integration checks passed; no Arduino build, actual HTTP/STA/SNTP or device test performed here. The NTP timing logic has only been inspected statically. V1.1 is not independently hardware-validated by this change. Retention remains manual; 64-bit time indices and hysteresis deferred.
