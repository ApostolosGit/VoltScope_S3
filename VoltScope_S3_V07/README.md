# VoltScope S3 V0.7 — Reliability & Diagnostics

Ανεξάρτητη έκδοση της V0.6 για συνθετικά ή ήδη καταγεγραμμένα δικάναλα δεδομένα (USB CSV). Δεν περιλαμβάνει ADC ή συνδεσμολογία τάσης δικτύου. Διατηρούνται οι ρυθμίσεις 30/30/300, PSRAM, LittleFS, async writer, web analyzer και RTC/NTP της V0.6.

## Ακεραιότητα αρχείων
- Νέα αρχεία PQE07LE, bit 3 των flags = CRC. Η διάταξη header 40 bytes και records 16 bytes μένει ίδια. Ο writer υπολογίζει CRC-32/ISO-HDLC στα bytes του header, προϊστορίας, records και στα πρώτα 12 bytes του REC_END. Το τελευταίο uint32 του footer περιέχει το CRC σε little endian, χωρίς επιπλέον bytes.
- Η ασύγχρονη ουρά και ο writer απαιτούν footer στο τέλος για επιτυχή ολοκλήρωση. Αστοχίες εγγραφής, απουσία footer ή μη έγκυρη σειρά δεν παράγουν επιτυχές commit του αρχείου. Το CRC υπολογίζεται στα bytes που υποβάλλονται για εγγραφή· δεν γίνεται readback verification πριν το rename.
- Ο browser και ο νέος Python decoder ελέγχουν CRC κατά την ανάγνωση. CRC_OK σημαίνει συμφωνία checksum, όχι εγγύηση ορθότητας μετρήσεων, απουσίας χαμένων δειγμάτων, αυθεντικότητας ή power-loss durability. Το CRC δεν είναι κρυπτογραφική υπογραφή.
- Παλιά PQE04LE ανοίγουν με LEGACY_NO_CRC. Χρησιμοποίησε τα εργαλεία V0.7 για PQE07LE· οι παλαιότεροι decoders δεν υποστηρίζουν το νέο magic. Η αλλαγή είναι σκόπιμη ώστε το CRC να μη θεωρείται παλιός μετρητής dropped_event_records.
- Χωρίς πλήρες footer: CRC_UNVERIFIED_PARTIAL (τα διαθέσιμα bytes μπορούν να αναλυθούν με επιφύλαξη). Σε CRC mismatch ή μη έγκυρη δομή, ο browser απορρίπτει την προβολή και ο Python decoder απορρίπτει πριν δημιουργήσει CSV αν ο έλεγχος ακεραιότητας αποτύχει. Το .part παραμένει μη οριστικοποιημένο ακόμη και αν έχει έγκυρο CRC. Το COMPLETE/INPUT_END/ABORTED είναι ανεξάρτητο από το CRC.

## Διαγνωστικά και ανάκτηση
- Serial `j`, Web Interface ενότητα Diagnostics και GET /api/diagnostics.
- Αιτία τελευταίου reset (power on, software, panic, watchdog, brownout κ.λπ.), uptime, διαθέσιμη/ελάχιστη εσωτερική RAM, διαθέσιμη PSRAM.
- Εκκρεμή blocks και high-water ουράς, timeout writer, απορριφθείσες γραμμές USB CSV, δείγματα που δεν μπήκαν στην κυκλική προϊστορία κατά το πάγωμα snapshot, rearms, σφάλματα writer, missed groups, overflows και dropped serial preview records.
- Καταμέτρηση .part κατά το boot και σε αδρανή κατάσταση. -1 = μη διαθέσιμο (π.χ. LittleFS μη mounted ή ενεργή εγγραφή). Αρχεία .part διατηρούνται, μπορούν να ληφθούν και να ελεγχθούν στον browser. Δεν υπάρχει αυτόματη διαγραφή, επιδιόρθωση ή προαγωγή σε .pqe. Δεν γίνεται αυτόματο format ή αυτόματη επανεκκίνηση.
- Οι μετρητές rejectedRows, writerTimeouts, writerErrors και queue high-water αφορούν το τρέχον boot· οι historySkipped, rearms, missed, overflows και previewDropped αφορούν τη συνεδρία. Δεν αποτελούν μόνιμο log μεταξύ επανεκκινήσεων.
- Αναγνώριση αιτίας watchdog reset μέσω ESP-IDF. Δεν προστέθηκε νέος custom watchdog ή μηχανισμός εξαναγκασμένης επανεκκίνησης· απαιτείται έλεγχος πραγματικής χρονικής συμπεριφοράς για να επιλεγούν ασφαλή όρια. Οι υπάρχοντες watchdog του core δεν επαναρυθμίζονται.

## Δοκιμή USB μόνο
Άνοιξε VoltScope_S3_V07.ino. Arduino ESP32S3 Dev Module, Flash 16 MB, OPI PSRAM για N16R8, USB CDC On Boot Enabled, 115200 baud. Ίδια partition table και NVS με V0.6. Κράτησε αντίγραφα αρχείων πριν από upload. Χρησιμοποίησε το τοπικό AP VoltScope-S3 και το URL/password από Serial Monitor. Εντολές V0.6 παραμένουν· νέα j. Στο Web Interface δες Diagnostics, εκτέλεσε συνθετικό demo, άνοιξε το νέο PQE και περίμενε ένδειξη CRC_OK αν ολοκληρώθηκε χωρίς σφάλμα. Για έλεγχο από PC χρησιμοποίησε tools/archive_decode.py ή tools/download_archive.py αυτής της έκδοσης. Η επανεκκίνηση δεν επαναφέρει εισαγωγή CSV που διακόπηκε.

## Επαληθεύσεις host
Εκτέλεση από τον φάκελο VoltScope_S3_V07:
```sh
g++ -std=c++17 -O2 -pthread -I. tests/reliability_test.cpp -o /tmp/voltscope07test
/tmp/voltscope07test
python tests/decoder_crc_test.py fixture.pqe
node tests/browser_crc_test.js
```
Το test C++ δημιουργεί συνθετικό fixture.pqe στον τρέχοντα φάκελο. Αποτελέσματα: tests/test_results.txt. Ελέγχθηκαν οι ακριβείς blobs CRC/writer/decoder. Δεν έγινε Arduino compile, upload, δοκιμή Wi-Fi/HTTP, πραγματικής Flash, brownout/power-loss ή latency watchdog. Η V0.7 δεν εγγυάται real-time λειτουργία, αδιάλειπτη λήψη ή αποκατάσταση μη εγγεγραμμένων δεδομένων. Η V0.6 παραμένει ανεξάρτητη.
