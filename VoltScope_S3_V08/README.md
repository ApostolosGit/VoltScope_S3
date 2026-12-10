# VoltScope S3 V0.8 — Storage Optimization
Ανεξάρτητη έκδοση της V0.7, για συνθετικά ή εισαγόμενα δεδομένα USB CSV, χωρίς ADC ή μέτρηση δικτύου. Οι ρυθμίσεις 30/30/300, PSRAM, LittleFS, CRC32, RTC/NTP και Diagnostics παραμένουν.

## Συμπίεση
Το PackedSink παρεμβάλλεται ανάμεσα στον AsyncWriter και στο FlashSink. Το αρχικό PQE07LE αποθηκεύεται bit-for-bit σε ανεξάρτητα blocks έως 2048 bytes με LZ matches/literals, ή raw αν δεν κερδίζεται χώρος. Δεν μειώνεται ο ρυθμός δειγμάτων ή RMS, ούτε η ανάλυση των ήδη αποθηκευόμενων δειγμάτων. Το CRC32 της V0.7 επαληθεύεται μετά την αποσυμπίεση. Η PSRAM προϊστορίας παραμένει ασυμπίεστη.
Εξωτερική μορφή: 8 bytes PQZ08LE\0, επανάληψη LE16 raw length + LE16 compressed length (0 = raw) + payload. Τερματισμός 0,0 μόνο κατά το επιτυχές κλείσιμο. Token 0..127 = literal μήκους token+1, 128..255 = match μήκους (token&127)+3 και LE16 backward distance. Το αρχείο διατηρεί κατάληξη .pqe ή .part. Δεν υπάρχει state ανάμεσα στα blocks. Η V0.8 ανοίγει και PQE04LE/PQE07LE· οι προηγούμενοι decoders δεν ανοίγουν το PQZ08LE.
Ο browser δείχνει stored / expanded MB, CRC και wrapper state. Ο Python decoder εξάγει τα ίδια CSV και πρόσθετα metadata. PACKED_PARTIAL σημαίνει λείπει πλήρης τερματισμός, ακόμη κι αν το εσωτερικό CRC επαληθεύεται. Ελλιπές τελευταίο block παραλείπεται, εσφαλμένη δομή/match απορρίπτεται. Δεν υπάρχει αυτόματη επιδιόρθωση/διαγραφή. Όριο expanded 32 MiB ανά ομάδα, ώστε να περιορίζεται η μνήμη αποκωδικοποίησης· υπέρβαση καταλήγει σε αποτυχημένη εγγραφή .part. Όριο αρχείου εισόδου decoder 16 MiB.

## Δοκιμές χωρητικότητας
Host C++17: 30 s προϊστορία, 30 s post, 300 s συνθετική διακοπή. Ιδανικό σήμα 1.888.184 -> 845.984 bytes (55,20% μικρότερο), ανεξάρτητος συνθετικός θόρυβος ±1 virtual V ανά κανάλι 1.888.184 -> 1.499.493 bytes (20,59% μικρότερο). Σε κάθε περίπτωση το αποσυμπιεσμένο αρχείο ήταν ακριβώς ίδιο με το ασυμπίεστο. Ονομαστικό LittleFS 13.565.952 bytes: 16 / 9 θεωρητικά αρχεία, αντί 7. Δεν είναι εγγύηση. Ο έλεγχος έναρξης παραμένει συντηρητικός (ασυμπίεστο ελάχιστο + 256 KiB του παλιού writer + επιπλέον wrapper overhead), ώστε να μη βασίζεται σε άγνωστη συμπιεσιμότητα. Πριν από overhead LittleFS, με ίδια μεγέθη και πλήρη προϊστορία, αυτό περιορίζει τις παραπάνω περιπτώσεις σε περίπου 15 / 8. Το web storage calculator παραμένει ασυμπίεστη εκτίμηση, δεν προβλέπει ratio. Ασυμπίεστα blocks επιβαρύνονται με 4 bytes header ανά block. 
## Έλεγχοι
Από τον φάκελο VoltScope_S3_V08:
```sh
g++ -std=c++17 -O2 -pthread -I. tests/compression_test.cpp -o /tmp/vs08test
/tmp/vs08test
python tools/archive_decode.py ideal.pqe --out decoded_ideal
python tools/archive_decode.py noisy.pqe --out decoded_noisy
```
Το test παράγει ideal/noisy .pqe και αντίστοιχα raw .pqe για σύγκριση. Βλ. tests/test_results.txt. Οι δοκιμές έγιναν στον υπολογιστή και όχι σε ESP32. Ο writer stack αυξήθηκε από 6144 σε 12288 bytes ως προληπτική επιλογή λόγω των τοπικών buffers του codec, χωρίς μέτρηση stack high-water στη φυσική πλακέτα.
## Εγκατάσταση
Άνοιξε VoltScope_S3_V08.ino με όλα τα headers στον ίδιο φάκελο. Ίδιες ρυθμίσεις Arduino IDE / partitions / NVS με V0.7. Δοκιμή USB μόνο, χωρίς αισθητήρες. Κράτησε backup πριν από upload. Web AP όπως V0.7. Εκτέλεσε συνθετικό demo, άνοιξε αρχείο και έλεγξε CRC_OK + PACKED_COMPLETE. Τα εργαλεία V0.8 διαβάζουν τα παλιά αρχεία. Δεν έγινε Arduino compile, πραγματικό upload, timing/stack/Flash/power-loss test. Η συμπίεση αυξάνει υπολογιστικό φόρτο και δεν εγγυάται real-time λειτουργία. Δεν υπάρχει πραγματική μέτρηση μέσω ADC.
