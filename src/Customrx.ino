/*
 * ============================================================================
 * MODUL PROTOKOL: CUSTOM RX UNIVERSAL HYBRID (FHSS 4-CH + AUTO-ACK TELEMETRI)
 * ============================================================================
 * Ditujukan Untuk : Receiver (RX) Custom Universal Hybrid buatan sendiri
 *                   (Pesawat Normal/Elevon, Diferensial 2 Motor, Mobil RC Propo)
 * Target Remote   : Microzone MC6C (1 Profil Universal + CH5 3-Pos + CH6 2-Pos)
 * Frekuensi       : SWEETSPOT ANTI-WIFI (Bind Ch 98 / 2498MHz | FHSS 4-Ch: 84-99)
 *
 * ============================================================================
 * PANDUAN SINGKAT KENDALI DI MICROZONE MC6C (MODE CUSTOM RX)
 * ============================================================================
 * 1. MASUK KE PROTOKOL CUSTOM RX:
 *    - Tahan kedua stik MENJAUH (Stik Kiri ke KIRI + Stik Kanan ke KANAN) saat ON.
 *    - Pemakaian berikutnya cukup nyalakan remote normal (otomatis dari EEPROM).
 *
 * 2. BINDING RX BARU (10 Detik di Channel 98, Alamat "BIND0"):
 *    - Naikkan KEDUA saklar CH.5 = ATAS (2000) dan CH.6 = ATAS (2000) sebelum ON.
 *    - Setelah selesai, turunkan CH.5 & CH.6 ke BAWAH (1000) sebelum dipakai.
 *    - Semua RX Custom cukup di-bind 1x seumur hidup ke remote MC6C ini.
 *
 * 3. SAKLAR CH.5 (3-Posisi: Arming & Tipe Motor + Jeda Anti-Salah-Lewat 250ms):
 *    - BAWAH  (1000) : DISARM instan (Motor terkunci aman, LED Merah D13 nyala).
 *                      Tipe motor terakhir tetap dipertahankan agar Brushed diam
 *                      total (0V) dan ESC Brushless tetap tenang (1000us).
 *    - TENGAH (1500) : ARM -> Mode MOSFET Brushed (motorType = 1, LED Hijau D6).
 *    - ATAS   (2000) : ARM -> Mode ESC Brushless  (motorType = 0, LED Hijau D6).
 *    *Keamanan & Keawetan EEPROM:
 *     - Arming ditolak jika gas belum 0!
 *     - Jeda penstabil 250ms mencegah lintasan sesaat di posisi Tengah saat
 *       menggeser cepat Atas <-> Bawah mengubah tipe motor.
 *     - Saat gas masih 0 (di darat), menggeser Tengah <-> Atas langsung berpindah
 *       MOSFET <-> ESC setelah diam 250ms. Saat gas naik (terbang), terkunci aman!
 *     - Memakai EEPROM.update() -> 0 siklus tulis saat Arm/Disarm berulang!
 *
 * 4. SAKLAR CH.6 (2-Posisi Taktil: Ganti Mode Berurutan 1 -> 2 -> 3 -> 1):
 *    - Hanya berfungsi saat DISARM (CH.5 di Bawah).
 *    - Geser CH.6 dari BAWAH (1000) ke ATAS (2000) -> Mode maju 1 langkah &
 *      tersimpan di EEPROM. Wajib turunkan dulu ke BAWAH untuk pindah lagi.
 *    - Urutan Mode TX (Otomatis diterjemahkan ke auxFlag RX):
 *      * Mode 1 (1x Bip + 1x Kedip Hijau) : Pesawat Normal -> kirim auxFlag = 1
 *        (Rudder, Elevator, Aileron murni -> bisa langsung pakai MIX+ELEVON MC6C!)
 *      * Mode 2 (2x Bip + 2x Kedip Hijau) : Diferensial 2 Motor -> kirim auxFlag = 2
 *        (Pastikan saklar MIX di bodi MC6C posisi NOR)
 *      * Mode 3 (3x Bip + 3x Kedip Hijau) : Mobil RC Propo -> kirim auxFlag = 4
 *        (Pastikan saklar MIX di bodi MC6C posisi NOR)
 *
 * ============================================================================
 * KOMPATIBILITAS RADIO & ALOKASI EEPROM
 * ============================================================================
 * - Radio Match     : 1 Mbps, CRC 16-bit (0x0E), Auto-ACK (0x3F), Retries 1000us x 3
 *                     (0x33), Dynamic Payload + ACK Payload Telemetri 2 Byte (0x06),
 *                     4-bit rolling counter anti-duplikat di bit 4-7 auxFlag.
 * - Rumus FHSS 4-Ch : 84 + ((seed + (i * 4)) % 16), interval kirim 30 ms (33 Hz).
 * - Alokasi EEPROM  : Terpisah dari Byte 0-4 milik Multiprotocol:
 *                     Byte 20    = Segel validasi (0xAC)
 *                     Byte 21    = Bibit channel operasional (20..94)
 *                     Byte 22-26 = 5 Byte alamat pipa rahasia (customPipe)
 *                     Byte 27    = Urutan mode terakhir (1, 2, atau 3)
 *                     Byte 28    = Tipe motor terakhir (1=MOSFET, 0=ESC)
 * ============================================================================
 */

// ============================================================================
// 1. KONSTANTA & STRUKTUR PAKET RADIO (7 BYTE - IDENTIK DENGAN RX & V930)
// ============================================================================
#define CUSTOM_BIND_CH       98       // Channel Binding Sweetspot Anti-WiFi (2498 MHz)
#define CUSTOM_TX_INTERVAL   30000UL  // Interval kirim 30.000 us = 30 ms (33 Hz)
#define CUSTOM_FHSS_LEN      4        // Jumlah saluran lompatan frekuensi FHSS
#define CH5_MOTOR_SETTLE_MS  250UL    // Jeda konfirmasi 250ms anti-lewat-tengah pada CH.5

// Alamat EEPROM khusus CustomRX (tidak bentrok dengan Byte 0-4 Multiprotocol)
#define EE_CUSTOM_MAGIC      20       // Alamat segel validasi (0xAC = sudah terisi)
#define EE_CUSTOM_CH         21       // Alamat bibit channel (20..94)
#define EE_CUSTOM_PIPE       22       // Alamat 5 byte pipa (byte 22, 23, 24, 25, 26)
#define EE_CUSTOM_MODE       27       // Alamat penyimpan mode terakhir (1, 2, atau 3)
#define EE_CUSTOM_MOTOR      28       // Alamat penyimpan tipe motor terakhir (1=MOSFET, 0=ESC)

// Alamat pintu darurat binding (5 byte, sama persis dengan "BIND0" di RX)
static const uint8_t CUSTOM_BIND_ADDR[5] = {'B', 'I', 'N', 'D', '0'};

// Struktur paket Binding (Total: 7 Byte)
struct CustomBindPayload {
    uint8_t pipeAddr[5]; // 5 huruf kapital acak sebagai alamat unik RX
    uint8_t opChannel;   // 1 angka bibit channel (20..94)
    uint8_t checkSum;    // Verifikasi XOR: opChannel ^ pipeAddr[0] ^ pipeAddr[4]
};

// Struktur paket Kendali Utama (Total: 7 Byte - WAJIB urut & identik dengan RX)
struct CustomControlData {
    uint8_t throttle;  // Gas (0 s/d 255)
    int8_t  rudder;    // Rudder (-127 s/d +127)
    int8_t  elevator;  // Elevator (-127 s/d +127)
    int8_t  aileron;   // Aileron (-127 s/d +127)
    uint8_t isArmed;   // 0 = Disarm (Kunci Motor), 1 = Armed (Hidup)
    uint8_t auxFlag;   // Bit 0-3: Mode RX (1, 2, 4) | Bit 4-7: 4-bit counter anti-duplikat
    uint8_t motorType; // Penggerak: 0=ESC Brushless, 1=MOSFET Brushed
};

// Struktur paket Telemetri Balasan dari RX via ACK Payload (Total: 2 Byte)
struct CustomTelemetryData {
    uint8_t batteryStatus;  // 0 = Normal, 1 = Baterai 1S RX Lemah (<= 3.55V)
    uint8_t failsafeActive; // 0 = Terkendali, 1 = RX dalam mode failsafe
};

// ============================================================================
// 2. VARIABEL INTERNAL PROTOKOL CUSTOM RX
// ============================================================================
static CustomControlData   customTxData;            // Paket kendali yang dikirim ke RX
static CustomTelemetryData customRxTelem;           // Paket telemetri balasan dari RX

static uint8_t customPipe[5];                       // 5 byte alamat operasional aktif
static uint8_t customSeedChannel = 76;              // Bibit channel operasional (20..94)
static uint8_t customFhssChannels[CUSTOM_FHSS_LEN]; // Daftar 4 channel lompatan FHSS (84-99)
static uint8_t customHopIndex = 0;                  // Indeks lompatan aktif (0..3)

static bool          customIsArmed         = false; // Status keamanan motor
static bool          customMustDisarmFirst = true;  // Kunci pengaman saat booting/pasca-bind
static bool          customCh6WasHigh      = true;  // Pengunci saklar taktil CH.6 (anti-loncat)
static uint8_t       customModeIndex       = 1;     // Urutan mode TX: 1, 2, atau 3
static uint8_t       customActiveMotorType = 1;     // Tipe motor aktif: 1=MOSFET (Tengah), 0=ESC (Atas)
static uint8_t       customPendingMotor    = 255;   // Penampung transisi CH.5 (255 = tidak ada)
static unsigned long customMotorTimer      = 0;     // Pewaktu jeda 250ms penstabil CH.5
static unsigned long customLastAckTime     = 0;     // Waktu terakhir menerima ACK dari RX
static unsigned long customLastAlarmTime   = 0;     // Pewaktu alarm baterai 1S RX lemah
static unsigned long customLastDebugPrint  = 0;     // Pewaktu cetak log Serial debugging

// Variabel Mesin Buzzer & Kedip LED Non-Blocking (Mendukung 1x, 2x, 3x bip + kedip)
static uint8_t       customBeepRemaining = 0;     // Sisa jumlah bunyi bip yang harus dimainkan
static bool          customBeepIsOn      = false; // Status sedang berbunyi (true) atau jeda diam (false)
static bool          customBeepFlashGrn  = false; // true = ikut kedipkan LED Hijau (saat ganti mode)
static unsigned long customBeepTimer     = 0;     // Stopwatch durasi bip / jeda
static unsigned int  customBeepOnMs      = 100;   // Durasi menyala tiap bip (ms)
static unsigned int  customBeepOffMs     = 100;   // Durasi jeda antar bip (ms)

// ============================================================================
// 3. FUNGSI PEMBANTU: PEMETAAN MODE & AUDIO-VISUAL NON-BLOCKING
// ============================================================================
// Menerjemahkan urutan mode TX (1, 2, 3) ke nilai auxFlag RX (1, 2, 4)
static uint8_t customGetRxAuxFlag(uint8_t modeIdx) {
    if (modeIdx == 3) return 4; // Urutan 3 di Microzone -> Mode 4 (Mobil RC) di RX
    if (modeIdx == 2) return 2; // Urutan 2 di Microzone -> Mode 2 (Diferensial) di RX
    return 1;                   // Urutan 1 di Microzone -> Mode 1 (Pesawat Normal / Elevon) di RX
}

// Memicu pola N kali bip secara non-blocking (aman, tidak menghambat FHSS 30ms)
static void customBeepN(uint8_t count, unsigned int onMs, unsigned int offMs, bool flashGreen) {
    if (count == 0) return;
    customBeepRemaining = count;
    customBeepOnMs      = onMs;
    customBeepOffMs     = offMs;
    customBeepFlashGrn  = flashGreen;
    customBeepIsOn      = true;
    customBeepTimer     = millis();
    nyalakanBuzzer(true);
}

// Memproses Buzzer, LED Merah (D13), dan LED Hijau (D6) setiap putaran loop
static void customHandleAudioVisual() {
    unsigned long now = millis();

    if (customBeepRemaining > 0) {
        if (customBeepIsOn) {
            if (now - customBeepTimer >= customBeepOnMs) {
                nyalakanBuzzer(false);
                customBeepIsOn = false;
                customBeepRemaining--;
                customBeepTimer = now;
            }
        } else {
            if (now - customBeepTimer >= customBeepOffMs) {
                nyalakanBuzzer(true);
                customBeepIsOn  = true;
                customBeepTimer = now;
            }
        }
    } else {
        customBeepIsOn     = false;
        customBeepFlashGrn = false;
    }

    // Kendali Visual LED Merah (D13) & LED Hijau (D6):
    if (customIsArmed) {
        // ARMED: Hijau nyala solid; saat buzzer bunyi, Merah berkedip bergantian
        digitalWrite(PIN_LED_HIJAU, customBeepIsOn ? LOW : HIGH);
        digitalWrite(PIN_LED_MERAH, customBeepIsOn ? HIGH : LOW);
    } else {
        // DISARMED:
        if (customBeepFlashGrn) {
            // Saat ganti mode via CH.6: Kedipkan LED Hijau persis sesuai jumlah bip (1x / 2x / 3x)
            digitalWrite(PIN_LED_HIJAU, customBeepIsOn ? HIGH : LOW);
            digitalWrite(PIN_LED_MERAH, customBeepIsOn ? LOW : HIGH);
        } else {
            // Normal Disarm: Merah nyala solid, kedip sejenak jika ada bip peringatan
            digitalWrite(PIN_LED_HIJAU, LOW);
            digitalWrite(PIN_LED_MERAH, customBeepIsOn ? LOW : HIGH);
        }
    }
}

// ============================================================================
// 4. FUNGSI FHSS, EEPROM, DAN KONFIGURASI REGISTER NRF24L01
// ============================================================================
// Meracik 4 saluran lompatan FHSS Sweetspot Anti-WiFi (Ch 84-99, 100% identik dengan RX & V930)
static void customGenerateFHSS(uint8_t seed) {
    for (uint8_t i = 0; i < CUSTOM_FHSS_LEN; i++) {
        customFhssChannels[i] = 84 + ((seed + (i * 4)) % 16);
    }
    customHopIndex = 0;
}

// Memuat atau membuat baru alamat pipa, channel, mode, dan tipe motor dari EEPROM (Byte 20-28)
static void customLoadEEPROM() {
    if (EEPROM.read(EE_CUSTOM_MAGIC) != 0xAC) {
        Serial.println(F("[CUSTOM-EEPROM] Slot baru! Membuat alamat pipa & channel acak..."));
        customSeedChannel = random(20, 95);
        for (uint8_t i = 0; i < 5; i++) {
            customPipe[i] = 'A' + random(0, 26); // 5 huruf kapital acak A-Z
        }
        customModeIndex       = 1; // Default Mode 1 (Pesawat Normal / Elevon)
        customActiveMotorType = 1; // Default MOSFET Brushed (aman 0V saat awal)

        EEPROM.update(EE_CUSTOM_MAGIC, 0xAC);
        EEPROM.update(EE_CUSTOM_CH, customSeedChannel);
        for (uint8_t i = 0; i < 5; i++) {
            EEPROM.update(EE_CUSTOM_PIPE + i, customPipe[i]);
        }
        EEPROM.update(EE_CUSTOM_MODE, customModeIndex);
        EEPROM.update(EE_CUSTOM_MOTOR, customActiveMotorType);
    } else {
        customSeedChannel = EEPROM.read(EE_CUSTOM_CH);
        if (customSeedChannel < 20 || customSeedChannel > 94) customSeedChannel = 76;
        for (uint8_t i = 0; i < 5; i++) {
            customPipe[i] = EEPROM.read(EE_CUSTOM_PIPE + i);
        }
        customModeIndex = EEPROM.read(EE_CUSTOM_MODE);
        if (customModeIndex < 1 || customModeIndex > 3) {
            customModeIndex = 1;
            EEPROM.update(EE_CUSTOM_MODE, customModeIndex);
        }
        customActiveMotorType = EEPROM.read(EE_CUSTOM_MOTOR);
        if (customActiveMotorType > 1) {
            customActiveMotorType = 1; // Default aman ke MOSFET jika byte masih 0xFF
            EEPROM.update(EE_CUSTOM_MOTOR, customActiveMotorType);
        }
    }

    customGenerateFHSS(customSeedChannel);

    Serial.print(F("[CUSTOM-EEPROM] Pipe: "));
    for (uint8_t i = 0; i < 5; i++) Serial.print((char)customPipe[i]);
    Serial.print(F(" | Seed Ch: ")); Serial.print(customSeedChannel);
    Serial.print(F(" | FHSS(84-99): "));
    for (uint8_t i = 0; i < CUSTOM_FHSS_LEN; i++) {
        Serial.print(customFhssChannels[i]); Serial.print(' ');
    }
    Serial.print(F("| Mode: ")); Serial.print(customModeIndex);
    Serial.print(F("(RX:")); Serial.print(customGetRxAuxFlag(customModeIndex));
    Serial.print(F(") | Motor: "));
    Serial.println(customActiveMotorType == 1 ? F("MOSFET BRUSHED") : F("ESC BRUSHLESS"));
}

// Menyetel seluruh register NRF24L01 agar 100% seragam dengan TX V930 dan RX
static void customConfigureRadio(const uint8_t* addr5, uint8_t channel) {
    CE_off; // Masuk Standby-I sebelum mengubah konfigurasi register

    // CONFIG (0x00) = 0x0E -> EN_CRC (bit 3) | CRCO 16-bit (bit 2) | PWR_UP (bit 1) | PRIM_RX=0 (TX)
    NRF24L01_WriteReg(NRF24L01_00_CONFIG, 0x0E);
    NRF24L01_WriteReg(NRF24L01_01_EN_AA, 0x3F);      // Auto-ACK aktif di semua pipe
    NRF24L01_WriteReg(NRF24L01_02_EN_RXADDR, 0x03);  // Pipe 0 & Pipe 1 aktif
    NRF24L01_WriteReg(NRF24L01_03_SETUP_AW, 0x03);   // Lebar alamat 5 byte
    NRF24L01_WriteReg(NRF24L01_04_SETUP_RETR, 0x33); // Retry: 1000us x 3 kali (selaras V930 & RX)
    NRF24L01_WriteReg(NRF24L01_05_RF_CH, channel);   // Setel saluran frekuensi
    NRF24L01_SetBitrate(NRF24L01_BR_1M);             // Kecepatan transfer 1 Mbps
    NRF24L01_SetPower(RF_POWER);                     // Daya pancar penuh MC6C (80mW)
    NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);     // Bersihkan flag RX_DR, TX_DS, MAX_RT

    // Aktifkan Dynamic Payload & ACK Payload secara aman (tidak men-toggle jika sudah terbuka)
    NRF24L01_WriteReg(NRF24L01_1D_FEATURE, 0x06);
    if (NRF24L01_ReadReg(NRF24L01_1D_FEATURE) != 0x06) {
        NRF24L01_Activate(0x73);
        NRF24L01_WriteReg(NRF24L01_1D_FEATURE, 0x06);
    }
    NRF24L01_WriteReg(NRF24L01_1C_DYNPD, 0x3F);      // Dynamic Payload aktif di semua pipe

    // Wajib setel RX_ADDR_P0 == TX_ADDR agar paket balasan Auto-ACK & Telemetri diterima
    NRF24L01_WriteRegisterMulti(NRF24L01_0A_RX_ADDR_P0, addr5, 5);
    NRF24L01_WriteRegisterMulti(NRF24L01_10_TX_ADDR, addr5, 5);

    NRF24L01_FlushTx();
    NRF24L01_FlushRx();
    delay(5); // Tunggu osilator PLL stabil
}

// Mengirim 1 paket secara blocking singkat (~1-4 ms) dan menyedot ACK Payload jika ada
static bool customRadioWrite(uint8_t* payload, uint8_t len) {
    // Jangan panggil FlushTx di sini agar PID hardware terus berjalan normal saat link sehat
    NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);

    NRF24L01_WritePayload(payload, len);
    CE_on; // Mulai pancaran

    unsigned long startUs = micros();
    uint8_t status = 0;
    while (micros() - startUs < 6000UL) {
        status = NRF24L01_ReadReg(NRF24L01_07_STATUS);
        if (status & (_BV(NRF24L01_07_TX_DS) | _BV(NRF24L01_07_MAX_RT))) {
            break;
        }
    }
    CE_off; // Kembali ke Standby-I agar aman saat pindah channel FHSS

    bool ackSukses = (status & _BV(NRF24L01_07_TX_DS)) != 0;

    if (ackSukses) {
        // Cek apakah RX menitipkan paket Telemetri (flag RX_DR bit 6 = 0x40)
        if (status & _BV(NRF24L01_07_RX_DR)) {
            NRF24L01_ReadPayload((uint8_t*)&customRxTelem, sizeof(CustomTelemetryData));
            NRF24L01_FlushRx();
        }
        NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);
        return true;
    } else {
        // Kosongkan paket gagal dari FIFO agar TX tidak macet (aman utk jarak jauh berkat 4-bit counter di auxFlag)
        NRF24L01_FlushTx();
        NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);
        return false;
    }
}

// ============================================================================
// 5. FUNGSI PEMBACA SAKLAR MICROZONE (CH.5 3-POS & CH.6 2-POS) & STIK
// ============================================================================
// Pembaca CH.5 (3-Posisi): 0 = BAWAH (< 1300), 1 = TENGAH (1300..1700), 2 = ATAS (> 1700)
static uint8_t bacaSaklar3Pos(uint16_t nilaiPpm, bool dibalik) {
    uint8_t pos = 1;
    if (nilaiPpm < PPM_MIN_COMMAND)      pos = 0;
    else if (nilaiPpm > PPM_MAX_COMMAND) pos = 2;
    if (dibalik) pos = 2 - pos;
    return pos;
}

// Pembaca CH.6 (2-Posisi dengan histeresis): cek apakah posisi ON (ATAS) atau OFF (BAWAH)
static bool isCh6On(uint16_t nilaiPpm) {
    return CH6_REVERSE ? (nilaiPpm < PPM_MIN_COMMAND) : (nilaiPpm > PPM_MAX_COMMAND);
}

static bool isCh6Off(uint16_t nilaiPpm) {
    return CH6_REVERSE ? (nilaiPpm > PPM_MAX_COMMAND) : (nilaiPpm < PPM_MIN_COMMAND);
}

// Konversi PPM stik (1000..2000) menjadi -127..+127 dengan deadzone tengah 30 us
static int8_t mapPpmAxis(uint16_t val) {
    val = constrain(val, PPM_MIN, PPM_MAX);
    if (val >= 1485 && val <= 1515) return 0; // Deadzone tengah anti-getar
    if (val < 1485) return (int8_t)map(val, PPM_MIN, 1485, -127, 0);
    return (int8_t)map(val, 1515, PPM_MAX, 0, 127);
}

// ============================================================================
// 6. PROSES BINDING 10 DETIK AGRESIF 40 PAKET/DETIK (CH 98, ALAMAT "BIND0")
// ============================================================================
static void customExecuteBinding() {
    Serial.println(F("[CUSTOM-BIND] Saklar CH5+CH6 ATAS terdeteksi! Mulai Binding 10 Detik (Ch 98)..."));
    customConfigureRadio(CUSTOM_BIND_ADDR, CUSTOM_BIND_CH);
    cekRegisterNRF24("Mode Binding CustomRX (Ch 98)");

    CustomBindPayload bp;
    memcpy(bp.pipeAddr, customPipe, 5);
    bp.opChannel = customSeedChannel;
    bp.checkSum  = customSeedChannel ^ bp.pipeAddr[0] ^ bp.pipeAddr[4];

    unsigned long bindStart     = millis();
    unsigned long lastBindTx    = 0;
    unsigned long lastDiscoTime = 0;
    bool discoState = true;

    nyalakanBuzzer(true);
    digitalWrite(PIN_LED_MERAH, HIGH);
    digitalWrite(PIN_LED_HIJAU, LOW);

    while (millis() - bindStart < 10000UL) {
        unsigned long now = millis();

        // Tembakkan paket binding setiap 25ms (~40 paket/detik) tanpa terhambat delay LED/buzzer
        if (now - lastBindTx >= 25UL) {
            lastBindTx = now;
            customRadioWrite((uint8_t*)&bp, sizeof(CustomBindPayload));
        }

        // Efek disko silang Merah-Hijau + Buzzer (40ms nyala / 80ms mati)
        unsigned long discoInterval = discoState ? 40UL : 80UL;
        if (now - lastDiscoTime >= discoInterval) {
            lastDiscoTime = now;
            discoState = !discoState;
            nyalakanBuzzer(discoState);
            digitalWrite(PIN_LED_MERAH, discoState ? HIGH : LOW);
            digitalWrite(PIN_LED_HIJAU, discoState ? LOW : HIGH);
        }
    }

    nyalakanBuzzer(false);
    digitalWrite(PIN_LED_HIJAU, LOW);
    digitalWrite(PIN_LED_MERAH, HIGH);
    beepBlocking(500);
    Serial.println(F("[CUSTOM-BIND] Selesai 10 detik! Kembali ke FHSS Operasional (Ch 84-99)."));
    Serial.println(F("[SAFETY] Turunkan saklar CH.5 ke BAWAH untuk membuka kunci Arming."));
}

// ============================================================================
// 7. INISIALISASI PROTOKOL CUSTOM RX (DIPANGGIL DARI init_protocol())
// ============================================================================
void CustomRX_init() {
    // 1. Muat alamat pipa, 4 saluran FHSS (84-99), mode, dan tipe motor terakhir dari EEPROM
    customLoadEEPROM();

    // 2. Pastikan status awal selalu DISARMED dan terkunci
    customIsArmed                = false;
    customMustDisarmFirst        = true;
    customPendingMotor           = 255;
    customRxTelem.batteryStatus  = 0;
    customRxTelem.failsafeActive = 1;

    // 3. Perbarui bacaan saklar CH.5 dan CH.6 saat booting
    update_ppm();
    uint8_t posCH5 = bacaSaklar3Pos(ppm[AUX1], CH5_REVERSE);
    bool    ch6On  = isCh6On(ppm[AUX2]);

    // Kunci CH.6 jika saat booting sudah di posisi ATAS (mencegah mode loncat sendiri)
    customCh6WasHigh = ch6On;

    // 4. Cek Pemicu Binding: HANYA aktif jika CH.5 == ATAS (2) DAN CH.6 == ON/ATAS
    if (posCH5 == 2 && ch6On) {
        customExecuteBinding();
        customCh6WasHigh = true; // Wajib turunkan CH.6 dulu sebelum bisa ganti mode
    } else {
        if (posCH5 == 0) {
            customMustDisarmFirst = false; // CH.5 sudah di bawah -> kunci arming terbuka
        } else {
            Serial.println(F("[SAFETY] Saklar CH.5 belum di BAWAH! Turunkan CH.5 dulu sebelum Arm."));
            beepBlocking(100); delay(80); beepBlocking(100);
        }
    }

    // 5. Konfigurasi radio ke alamat operasional & channel FHSS pertama (indeks 0)
    customHopIndex = 0;
    customConfigureRadio(customPipe, customFhssChannels[customHopIndex]);
    cekRegisterNRF24("Operasional FHSS CustomRX (84-99)");

    // 6. Penanda Awal Mode Aktif (1x, 2x, atau 3x Bip + Kedip LED Hijau)
    delay(250);
    for (uint8_t i = 0; i < customModeIndex; i++) {
        digitalWrite(PIN_LED_MERAH, LOW);
        digitalWrite(PIN_LED_HIJAU, HIGH);
        beepBlocking(110);
        digitalWrite(PIN_LED_HIJAU, LOW);
        digitalWrite(PIN_LED_MERAH, HIGH);
        delay(130);
    }

    customLastAckTime = millis();
    Serial.print(F("[CUSTOM-TX] Siap! Kondisi: DISARMED | Mode: "));
    Serial.print(customModeIndex);
    Serial.print(F("(RX:")); Serial.print(customGetRxAuxFlag(customModeIndex));
    Serial.print(F(") | Motor: "));
    Serial.println(customActiveMotorType == 1 ? F("MOSFET BRUSHED") : F("ESC BRUSHLESS"));
}

// ============================================================================
// 8. LOOP UTAMA PROTOKOL CUSTOM RX (DIPANGGIL TIAP 30ms OLEH loop())
// ============================================================================
uint32_t process_CustomRX() {
    uint32_t nextTimeout = micros() + CUSTOM_TX_INTERVAL; // Jadwal kirim 30ms berikutnya
    unsigned long now    = millis();

    // 1. Jalankan pemroses Buzzer & LED Merah/Hijau di latar belakang
    customHandleAudioVisual();

    // 2. Baca posisi saklar bahu Microzone (CH.5 & CH.6) dan nilai stik PPM
    uint8_t posCH5 = bacaSaklar3Pos(ppm[AUX1], CH5_REVERSE);
    bool    ch6On  = isCh6On(ppm[AUX2]);
    bool    ch6Off = isCh6Off(ppm[AUX2]);

    // Hitung gas murni (0..255) dengan deadband bawah <= 1030 us = 0
    uint8_t thrVal = 0;
    if (ppm[THROTTLE] > 1030) {
        thrVal = (uint8_t)constrain(map(ppm[THROTTLE], 1030, PPM_MAX, 0, 255), 0, 255);
    }

    // 3. LOGIKA SAKLAR CH.5 (0=DISARM, 1=MOSFET, 2=ESC + Jeda 250ms anti-lewat-tengah)
    if (posCH5 == 0) {
        customPendingMotor = 255;

        if (customIsArmed) {
            customIsArmed = false;
            customBeepN(1, 200, 80, false);
            Serial.print(F("[MOTOR] DISARMED (Tetap di "));
            Serial.print(customActiveMotorType == 1 ? F("MOSFET BRUSHED") : F("ESC BRUSHLESS"));
            Serial.println(F(")"));
        }
        customMustDisarmFirst = false;
    } else {
        uint8_t targetMotorType = (posCH5 == 1) ? 1 : 0;

        if (!customIsArmed && !customMustDisarmFirst) {
            // Syarat mutlak sebelum boleh ARMED: Stik gas WAJIB di nol!
            if (thrVal > 10) {
                customBeepN(2, 90, 80, false);
                customMustDisarmFirst = true;
                customPendingMotor    = 255;
                Serial.println(F("[WARNING] Arming DITOLAK! Turunkan stik gas ke nol & reset CH.5!"));
            } else {
                if (customPendingMotor != targetMotorType) {
                    customPendingMotor = targetMotorType;
                    customMotorTimer   = now;
                } else if (now - customMotorTimer >= CH5_MOTOR_SETTLE_MS) {
                    customActiveMotorType = targetMotorType;
                    EEPROM.update(EE_CUSTOM_MOTOR, customActiveMotorType);
                    customIsArmed      = true;
                    customPendingMotor = 255;
                    customBeepN(1, 400, 80, false);
                    Serial.print(F("[MOTOR] ARMED! Tipe Motor: "));
                    Serial.println(customActiveMotorType == 1 ? F("MOSFET BRUSHED") : F("ESC BRUSHLESS"));
                }
            }
        }
        else if (customIsArmed && thrVal <= 10) {
            // Sudah ARMED & gas masih 0 (di darat): izinkan pindah MOSFET <-> ESC setelah 250ms
            if (targetMotorType != customActiveMotorType) {
                if (customPendingMotor != targetMotorType) {
                    customPendingMotor = targetMotorType;
                    customMotorTimer   = now;
                } else if (now - customMotorTimer >= CH5_MOTOR_SETTLE_MS) {
                    customActiveMotorType = targetMotorType;
                    EEPROM.update(EE_CUSTOM_MOTOR, customActiveMotorType);
                    customPendingMotor = 255;
                    if (customActiveMotorType == 1) customBeepN(2, 90, 80, false);
                    else                            customBeepN(1, 130, 80, false);
                    Serial.print(F("[MOTOR] Pindah Tipe Motor (Gas Nol): "));
                    Serial.println(customActiveMotorType == 1 ? F("MOSFET BRUSHED") : F("ESC BRUSHLESS"));
                }
            } else {
                customPendingMotor = 255;
            }
        } else {
            // Saat gas sudah naik (> 10 / sedang terbang), kunci tipe motor demi keselamatan
            customPendingMotor = 255;
        }
    }

    // 4. LOGIKA SAKLAR CH.6 (2-POSISI TAKTIL): PINDAH MODE BERURUTAN 1 -> 2 -> 3 -> 1
    if (!customIsArmed) {
        if (ch6On && !customCh6WasHigh) {
            customCh6WasHigh = true;

            customModeIndex = (customModeIndex % 3) + 1;
            EEPROM.update(EE_CUSTOM_MODE, customModeIndex);

            customBeepN(customModeIndex, 100, 100, true);

            Serial.print(F("[MODE] Pindah ke Mode "));
            Serial.print(customModeIndex);
            if (customModeIndex == 1)      Serial.println(F(" (Pesawat Normal/Elevon -> auxFlag: 1)"));
            else if (customModeIndex == 2) Serial.println(F(" (Diferensial 2 Motor  -> auxFlag: 2)"));
            else                           Serial.println(F(" (Mobil RC Propo       -> auxFlag: 4)"));
        } else if (ch6Off) {
            customCh6WasHigh = false;
        }
    } else {
        if (ch6On)       customCh6WasHigh = true;
        else if (ch6Off) customCh6WasHigh = false;
    }

    // 5. SUSUN PAKET 7 BYTE ControlData (AETR Murni + 4-Bit Counter Anti-Duplikat)
    static uint8_t customPktSeq = 0;
    customPktSeq = (customPktSeq + 1) & 0x0F;
    uint8_t rxModeFlag = customGetRxAuxFlag(customModeIndex);

    customTxData.throttle  = (customIsArmed || rxModeFlag == 4) ? thrVal : 0; // Izinkan AUX2 saat Disarm di Mode Mobil
    customTxData.rudder    = mapPpmAxis(ppm[RUDDER]);
    customTxData.elevator  = mapPpmAxis(ppm[ELEVATOR]);
    customTxData.aileron   = mapPpmAxis(ppm[AILERON]);
    customTxData.isArmed   = customIsArmed ? 1 : 0;
    customTxData.auxFlag   = (customPktSeq << 4) | (rxModeFlag & 0x0F); // Bit 4-7: anti-duplikat, Bit 0-3: Mode
    customTxData.motorType = customActiveMotorType;

    // 6. TEMBAKKAN PAKET KE UDARA & TANGKAP TELEMETRI BALASAN
    if (customRadioWrite((uint8_t*)&customTxData, sizeof(CustomControlData))) {
        customLastAckTime = now;
    }

    // 7. LOMPAT KE CHANNEL FHSS BERIKUTNYA (0 -> 1 -> 2 -> 3 -> 0)
    customHopIndex = (customHopIndex + 1) % CUSTOM_FHSS_LEN;
    NRF24L01_WriteReg(NRF24L01_05_RF_CH, customFhssChannels[customHopIndex]);

    // 8. EVALUASI STATUS KONEKSI & ALARM BATERAI 1S RX LEMAH
    bool isRxConnected = (now - customLastAckTime < 1000UL);
    if (!isRxConnected) {
        customRxTelem.batteryStatus = 0;
    } else if (customIsArmed && customRxTelem.batteryStatus == 1) {
        if (now - customLastAlarmTime >= 2500UL) {
            customBeepN(1, 500, 100, false);
            customLastAlarmTime = now;
            Serial.println(F("[ALARM] BATERAI 1S RX LEMAH (<= 3.55V)! SEGERA MENDARAT!"));
        }
    }

    // 9. LOG SERIAL DEBUGGING BERKALA (Tiap 500ms)
    if (now - customLastDebugPrint >= 500UL) {
        customLastDebugPrint = now;
        Serial.print(F("[TX] Link:"));  Serial.print(isRxConnected ? F("OK") : F("NO"));
        Serial.print(F(" | Arm:"));    Serial.print(customTxData.isArmed);
        Serial.print(F(" | M:"));      Serial.print(customModeIndex);
        Serial.print(F("(RX:"));       Serial.print(rxModeFlag);
        Serial.print(F(") | Mot:"));   Serial.print(customTxData.motorType == 1 ? F("MOS") : F("ESC"));
        Serial.print(F(" | T:"));      Serial.print(customTxData.throttle);
        Serial.print(F(" R:"));        Serial.print(customTxData.rudder);
        Serial.print(F(" E:"));        Serial.print(customTxData.elevator);
        Serial.print(F(" A:"));        Serial.print(customTxData.aileron);
        Serial.print(F(" | BatRX:"));  Serial.println(customRxTelem.batteryStatus);
    }

    return nextTimeout;
}