#include "system.hpp"
#include "obc_log.hpp"
#include "boot_guard.hpp"
#include <core_pins.h>
#include <usb_seremu.h>
#include <usb_serial.h>

// ===========================================================================
// Intervalle (in Millisekunden)
// ===========================================================================
// Datenraten und Baudrate: include/data_rates.hpp

// Zusaetzliche Serial4-Puffer. Der Core puffert nur 40 Byte Senden und 64 Byte
// Empfang. Ein 50-ms-Takt schickt aber 80 Byte (IMU + 2x Motor), jede volle
// Sekunde nochmals 60 - mit 40 Byte blockierte write() dann den Loop fuer
// 10-20 ms. Bei ~55 % Auslastung der 38400 Baud faengt der grosse Puffer jeden
// Burst ab: write() kehrt sofort zurueck, die Frames bleiben unveraendert.
static uint8_t serial4_tx_extra[512];
static uint8_t serial4_rx_extra[256];

// Serial1-Puffer fuer den Roboterarm. Empfang: Eine SD-Schreiboperation haelt
// den Loop bis zu 250 ms an - bei 115200 Baud sind das bis zu ~2,9 KB, die die
// RCU in der Zeit schicken koennte. 1 KB reicht fuer die ~3 KB/s, die sie
// realistisch sendet (RCU-IMU mit 104 Hz plus Gelenke). Senden: Die
// Flug-Trajektorie schickt alle 100 ms je Gelenk SET_VELOCITY + MOVE_ABS
// (28 Byte), bei 8 Gelenken 224 Byte auf einmal - plus Reserve fuer einen
// SD-Haenger, in dem der Puffer nicht leerlaeuft.
static uint8_t serial1_rx_extra[1024];
static uint8_t serial1_tx_extra[512];
// Eine Zielrunde fuer ALLE Gelenke muss auf einmal passen, sonst faehrt der
// Arm nie (ArmFlightPlayer sendet alle Gelenke oder keins). 36 = RELEASE (8)
// + SET_VELOCITY (16) + MOVE_ABS (12) je Gelenk beim Start.
static_assert(sizeof(serial1_tx_extra) >= ARM_MAX_JOINTS * 36,
              "Serial1-TX-Puffer zu klein fuer eine Zielrunde aller Gelenke");

// RCU-IMU (ICD 3.3.2.7): +-4 g auf int16 -> 8192 Counts pro g.
static constexpr float RCU_IMU_COUNTS_PER_G = 8192.0f;
static constexpr float STANDARD_G = 9.80665f;

// 1 Grad in Mikroradiant (pi / 180 * 1e6) - die RCU rechnet in urad.
static constexpr float URAD_PER_DEG = 17453.2925f;

// Arm-UART-Diagnose: so viele verworfene Kandidaten pro Sekunde gehen mit
// Rohbytes in ARM_RAW.csv, und alle ARM_LINK_REPORT_MS eine Zusammenfassung ins Log.
static constexpr uint8_t  ARM_BAD_TO_SD_PER_S = 20;
static constexpr uint32_t ARM_LINK_REPORT_MS  = 10000;

System::System() {
    // Konstruktor
}

System::~System() {
    delete imu_;
    delete downlink_;
    delete motor_;
    delete motor2_;
    delete force1_;
    delete force2_;
    delete uplink_;
    delete rexus_;
    delete arm_;
}

bool System::init(bool after_watchdog_reset) {
    startup_time = millis();
    after_watchdog_reset_ = after_watchdog_reset;
    using bootguard::Scope;
    using bootguard::disabled;

    // Ab hier geht jede Meldung auch auf die SD-Karte (LOG.txt). Der SdLogger
    // sammelt schon vor begin() im RAM - so fehlen auch die Boot-Meldungen nicht.
    Log.setSink([](void* ctx, const char* line, size_t len) {
        static_cast<SdLogger*>(ctx)->pushLogLine(line, len);
    }, &sd_);

    printWelcomeBanner();
    // Build-Stempel: Ein Teensy laesst sich nicht auslesen - nur so ist im
    // Log erkennbar, welche Firmware tatsaechlich geflasht ist.
    Log.printf("INFO  [System]: Firmware-Build %s %s\n", __DATE__, __TIME__);

    // -----------------------------------------------------------------------
    // Nichtfluechtiger Speicher - zuerst, damit Boot-Nummer und letzter
    // Zustand feststehen, bevor irgendetwas anderes startet.
    // -----------------------------------------------------------------------
    {
        Scope guard(Stage::INIT_PERSIST);
        persist_.begin();
    }
    bootguard::watchdogFeed();
    Log.printf("INFO  [System]: Boot Nr. %lu%s.\n",
                  static_cast<unsigned long>(persist_.bootCount()),
                  after_watchdog_reset ? " (nach Watchdog-Reset)" : "");
    logBootGuard();

    // -----------------------------------------------------------------------
    // IMU (BMI088 ueber SPI) - fuer Telemetrie-Downlink
    // Fehler hier sind NICHT fatal: das System laeuft ohne Telemetrie weiter.
    // -----------------------------------------------------------------------
    Log.println("INFO  [System]: Initialisiere IMU (BMI088)...");
    imu_ = new IMUHAL(PIN_CS_ACCEL, PIN_CS_GYRO, 0 /* SPI0 */);
    if (disabled(GUARD_OFF_IMU)) {
        Log.println("WARN  [System]: IMU fuer diesen Start AUS (Boot-Guard).");
    } else {
        Scope guard(Stage::INIT_IMU);
        imu_ready_ = imu_->init();
    }
    bootguard::watchdogFeed();
    if (imu_ready_) {
        Log.println("INFO  [System]: IMU bereit.");
    } else {
        Log.println("WARN  [System]: IMU konnte nicht initialisiert werden - Telemetrie ohne IMU.");
    }

    // -----------------------------------------------------------------------
    // Telemetrie-Downlink (Serial4, Pin 16 RX = updownlink+ / 17 TX = updownlink-)
    // -----------------------------------------------------------------------
    Log.printf("INFO  [System]: Initialisiere Telemetrie-Downlink (Serial4, Pin %u/%u)...\n",
                  PIN_UPDOWNLINK_PLUS, PIN_UPDOWNLINK_MINUS);
    bootguard::stage(Stage::INIT_DOWNLINK);
    downlink_ = new TelemetryDownlink(Serial4);
    downlink_ready_ = downlink_->init(rates::DOWNLINK_BAUDRATE);
    Serial4.addMemoryForWrite(serial4_tx_extra, sizeof(serial4_tx_extra));
    Serial4.addMemoryForRead(serial4_rx_extra, sizeof(serial4_rx_extra));   // Uplink

    bootguard::stage(Stage::NONE);

    // Bordspeicher (SD-Karte). Fehlt die Karte, laeuft alles andere
    // unveraendert weiter. Hier wird sie nur eingebunden - aufgezeichnet wird
    // erst ab Flugbeginn (startSdSession), Ordner und Dateien legt der Loop an.
    sd_.begin(persist_.bootCount(), disabled(GUARD_OFF_SD));
    bootguard::watchdogFeed();
    if (downlink_ready_) {
        Log.printf("INFO  [System]: Downlink bereit (%lu Baud).\n",
                      static_cast<unsigned long>(rates::DOWNLINK_BAUDRATE));
    } else {
        Log.println("WARN  [System]: Downlink konnte nicht initialisiert werden.");
    }

    // -----------------------------------------------------------------------
    // Motor 1 (DRV8871, ungeregelt + Quadratur-Encoder als Sensor)
    // Fehler hier sind NICHT fatal: das System laeuft ohne Motor weiter.
    // -----------------------------------------------------------------------
    bootguard::stage(Stage::INIT_MOTOR);
    Log.println("INFO  [System]: Initialisiere Motor 1 (DRV8871 + Encoder, sanfte Anfahrt)...");
    MotorHAL::logDriveProfile();
    motor_ = new MotorHAL(PIN_M1_A, PIN_M1_B, 1, /*soft_approach=*/true);
    motor_ready_ = motor_->init();
    if (motor_ready_) {
        motor_->initEncoder(PIN_M1_ENC_A, PIN_M1_ENC_B);
        Log.printf("INFO  [System]: Motor 1 bereit (Treiber Pin %u/%u, Encoder Pin %u/%u).\n",
                      PIN_M1_A, PIN_M1_B, PIN_M1_ENC_A, PIN_M1_ENC_B);
    } else {
        Log.println("WARN  [System]: Motor 1 konnte nicht initialisiert werden.");
    }

    // -----------------------------------------------------------------------
    // Motor 2 (baugleich zu Motor 1, eigene PWM-/Encoder-Pins)
    // Fehler hier sind ebenfalls NICHT fatal.
    // -----------------------------------------------------------------------
    Log.println("INFO  [System]: Initialisiere Motor 2 (DRV8871 + Encoder, sanfte Anfahrt)...");
    motor2_ = new MotorHAL(PIN_M2_A, PIN_M2_B, 2, /*soft_approach=*/true);
    motor2_ready_ = motor2_->init();
    if (motor2_ready_) {
        motor2_->initEncoder(PIN_M2_ENC_A, PIN_M2_ENC_B);
        Log.printf("INFO  [System]: Motor 2 bereit (Treiber Pin %u/%u, Encoder Pin %u/%u).\n",
                      PIN_M2_A, PIN_M2_B, PIN_M2_ENC_A, PIN_M2_ENC_B);
    } else {
        Log.println("WARN  [System]: Motor 2 konnte nicht initialisiert werden.");
    }

    // -----------------------------------------------------------------------
    // Kraftsensoren (je eine HX711-Gruppe an gemeinsamem Takt)
    //   Sensor 1: 3 Zellen X/Y/Z
    //   Sensor 2: 4 Zellen A/B/C/D (Eigenbau, Verrechnung erst am Boden)
    //
    // Der Nullabgleich startet in init() und laeuft NICHT blockierend im Loop
    // mit (siehe handleForceSensor) - die Zellen muessen dabei UNBELASTET sein.
    // Schlaegt er fehl, laeuft der Sensor ohne Tara weiter und meldet das per
    // DL_FORCE_TARED an die Bodenstation.
    // -----------------------------------------------------------------------
    bootguard::watchdogFeed();
    force1_ = new ForceHAL(PIN_FORCE1_DOUT, 3, PIN_FORCE1_SCK, FORCE1_TELE_DIV);
    force2_ = new ForceHAL(PIN_FORCE2_DOUT, 4, PIN_FORCE2_SCK, FORCE2_TELE_DIV);
    if (disabled(GUARD_OFF_FORCE)) {
        Log.println("WARN  [System]: Kraftsensoren fuer diesen Start AUS (Boot-Guard).");
    } else {
        Scope guard(Stage::INIT_FORCE);
        Log.println("INFO  [System]: Initialisiere Kraftsensor 1 (3x HX711, X/Y/Z)...");
        force1_ready_ = force1_->init();
        Log.println("INFO  [System]: Kraftsensor 1 - Nullabgleich laeuft im Hintergrund.");

        Log.println("INFO  [System]: Initialisiere Kraftsensor 2 (4x HX711, A/B/C/D)...");
        force2_ready_ = force2_->init();
        Log.println("INFO  [System]: Kraftsensor 2 - Nullabgleich laeuft im Hintergrund.");
    }
    bootguard::watchdogFeed();

    // -----------------------------------------------------------------------
    // Uplink-Telecommand-Empfang (teilt sich Serial4 mit dem Downlink, Pin 16 RX)
    // -----------------------------------------------------------------------
    uplink_ = new UplinkReceiver(Serial4);

    // -----------------------------------------------------------------------
    // Roboterarm (RCU an Serial1, Pin 0 RX / 1 TX). init() oeffnet nur die
    // UART - ob die RCU antwortet, steht in SYS/ARM_LINK. Kein Gelenk wird
    // hier freigegeben: Nach dem Einschalten stehen die Module in INHIBITED
    // (ICD 3.2), freigeben geht nur per ARM_RELEASE in TEST.
    // -----------------------------------------------------------------------
    Log.printf("INFO  [System]: Initialisiere Roboterarm-UART (Serial1, Pin %u/%u, %lu Baud)...\n",
                  PIN_ARM_RX, PIN_ARM_TX, static_cast<unsigned long>(rates::ARM_BAUDRATE));
    arm_ = new ArmLink(Serial1);
    {
        // Der Arm wird vom Boot-Guard nie abgeschaltet (siehe boot_guard.hpp).
        Scope guard(Stage::INIT_ARM);
        arm_ready_ = arm_->init(rates::ARM_BAUDRATE);
        Serial1.addMemoryForRead(serial1_rx_extra, sizeof(serial1_rx_extra));
        Serial1.addMemoryForWrite(serial1_tx_extra, sizeof(serial1_tx_extra));
    }
    // Jedes gueltige Frame von/zur RCU auf die SD-Karte (ARM_RAW.csv + Auswertung).
    // Verworfene Empfangs-Kandidaten nur bis ARM_BAD_TO_SD_PER_S pro Sekunde
    // (Diagnose) - bei falscher Baudrate waeren es sonst hunderte.
    arm_->setTap([](void* ctx, ArmTapKind kind, const uint8_t* frame, uint8_t len) {
        static uint32_t window_ms = 0;
        static uint8_t  bad_in_window = 0;
        if (kind == ArmTapKind::RX_BAD_CRC || kind == ArmTapKind::RX_BAD_ID) {
            const uint32_t now = millis();
            if (now - window_ms >= 1000) { window_ms = now; bad_in_window = 0; }
            if (bad_in_window >= ARM_BAD_TO_SD_PER_S) return;
            bad_in_window++;
        }
        static_cast<SdLogger*>(ctx)->pushArm(static_cast<uint8_t>(kind), frame, len);
    }, &sd_);

    // -----------------------------------------------------------------------
    // Kameras (4x RunCam an Serial5, Pin 20 TX / 21 RX, Mux-Wahl 19/22).
    // init() oeffnet nur die UART; ob die Kameras antworten, zeigt SYS/CAMERA.
    // -----------------------------------------------------------------------
    Log.printf("INFO  [System]: Initialisiere Kamera-UART (Serial5, Pin %u/%u, Mux %u/%u)...\n",
                  PIN_CAM_TX, PIN_CAM_RX, PIN_CAM_SEL_A, PIN_CAM_SEL_B);
    cam_ = new CameraHAL(Serial5, PIN_CAM_SEL_A, PIN_CAM_SEL_B);
    if (disabled(GUARD_OFF_CAM)) {
        Log.println("WARN  [System]: Kameras fuer diesen Start AUS (Boot-Guard).");
    } else {
        Scope guard(Stage::INIT_CAM);
        cam_ready_ = cam_->init(rates::CAM_BAUDRATE);
    }
    bootguard::watchdogFeed();
    bootguard::stage(Stage::INIT_STATE);

    // Flug-Trajektorie (im Flash eingebaut) pruefen und Flug-Schalter laden.
    // Das Ergebnis geht mit SYS/ARM_FLIGHT an den Boden (TABLE_OK, CRC-Byte).
    arm_flight_.verifyTable();
    arm_flight_enabled_ = persist_.loadArmFlightEnable();
    Log.printf("INFO  [System]: Flug-Schalter Roboterarm: %s.\n",
                  arm_flight_enabled_ ? "AN (Trajektorie startet in ROBOT_ARM sofort)"
                                      : "aus (Trajektorie startet erst bei gemessener Schwerelosigkeit)");

    // -----------------------------------------------------------------------
    // REXUS-Signale (L0 / SOE / SODS). Sie loesen in diesem Ausbau KEINE
    // Zustandswechsel aus - die Rohpegel gehen nur mit dem SYS/STATE-Frame an
    // die Bodenstation, damit die Verkabelung am Aufbau geprueft werden kann.
    // -----------------------------------------------------------------------
    Log.printf("INFO  [System]: Initialisiere REXUS-Signale (L0 %u / SOE %u / SODS %u)...\n",
                  PIN_L0_T, PIN_SOE_I, PIN_SODS_I);
    bootguard::stage(Stage::INIT_REXUS);
    rexus_ = new REXUSHAL(PIN_L0_T, PIN_SOE_I, PIN_SODS_I);
    rexus_ready_ = rexus_->init();

    // -----------------------------------------------------------------------
    // Zustand des letzten Laufs wiederherstellen (siehe stateAfterReboot).
    // Im Flug geht es mit der gesicherten Zeit weiter: letzter Checkpoint plus
    // die Zeit seit diesem Reset (millis() laeuft ab dem Reset). Die Dauer
    // eines Stromausfalls selbst ist nicht messbar - der Ablauf ist danach um
    // hoechstens ~1 s plus diese Dauer verspaetet.
    // -----------------------------------------------------------------------
    uint8_t stored = 0;
    const bool stored_valid = persist_.loadState(stored);
    const MissionState start = StateMachine::stateAfterReboot(stored, stored_valid);
    const bool timed = StateMachine::isTimed(start);

    flight_flags_      = persist_.loadFlightFlags();
    hdrm_blind_        = persist_.loadHdrmBlind();
    last_checkpoint_s_ = timed ? persist_.loadCheckpoint() : 0;

    const uint32_t now = millis();
    const uint32_t elapsed = timed ? last_checkpoint_s_ * 1000UL + now : 0;
    state_machine_.init(start, now, elapsed);
    last_state_ = start;
    sd_.setState(static_cast<uint8_t>(start));
    boot_stored_valid_ = stored_valid;
    boot_stored_       = stored;
    boot_start_        = start;
    boot_elapsed_ms_   = elapsed;
    // LO-Zeitpunkt fuer das Ende der SD-Aufzeichnung (LO + 500 s). Gesichert
    // jede Sekunde; fehlt der Wert, wird geschaetzt - eher zu frueh als zu spaet.
    // Die Dauer des Ausfalls selbst ist (wie beim Checkpoint) nicht messbar.
    if (!StateMachine::isGround(start) && start != MissionState::ARMED) {
        uint16_t lo_age = 0;
        uint32_t since_lo_ms;
        if (persist_.loadLoAge(lo_age)) {
            since_lo_ms   = lo_age * 1000UL;
            lo_age_saved_ = lo_age;
        } else if (start == MissionState::ASCENT) {
            since_lo_ms = elapsed;
        } else if (start == MissionState::DESCENT) {
            since_lo_ms = timeline::ASCENT_MAX_MS + timeline::DESCENT_AT_MS;
        } else {
            since_lo_ms = elapsed + timeline::ASCENT_MAX_MS;
        }
        lo_known_       = true;
        lo_ms_          = now - since_lo_ms;
        sd_flight_done_ = since_lo_ms >= timeline::SD_STOP_AFTER_LO_MS;

        // Stromausfall im Flug: Uhr verloren, und ab LO stellt sie kein Uplink
        // mehr. Dann Uhrzeit bei LO + Zeit seit LO (Ausfalldauer fehlt).
        const uint32_t lo_unix = persist_.loadLoUnix();
        if (rtc_get() < TIME_MIN_VALID && lo_unix >= TIME_MIN_VALID) {
            const uint32_t t = lo_unix + since_lo_ms / 1000;
            rtc_set(t);
            time_from_lo_ = true;
            char clock[24];
            SdLogger::formatClock(t, clock, sizeof(clock));
            Log.printf("INFO  [System]: Uhr nach Neustart im Flug aus der Uhrzeit bei LO gestellt: %s.\n",
                       clock);
        }
    }
    // Neustart im Flug: sofort weiter aufzeichnen (neuer Ordner, neue Boot-Nr.).
    // Noch vor dem ersten service() - so sind auch die Boot-Meldungen drauf.
    // Nach LO + 500 s nicht mehr: die Aufzeichnung ist abgeschlossen.
    if (sd_flight_done_) {
        sd_.stopSession(true);
        Log.println("INFO  [System]: SD-Aufzeichnung dieses Flugs bereits abgeschlossen (LO + 500 s) - "
                    "kein neuer Ordner.");
    } else if (!StateMachine::isGround(start)) {
        startSdSession("Neustart im Flug");
    }
    persist_.saveState(static_cast<uint8_t>(start));   // z.B. TEST -> PRE_LAUNCH festhalten
    if (start == MissionState::DESCENT) planDescent(now);   // Motoren wieder blockieren

    if (!StateMachine::isGround(start)) cameraSafetyStart("Neustart im Flug");
    logStateEvent(start, 0, now);   // Startzustand als erstes Ereignis auf die SD-Karte

    Log.printf("INFO  [System]: Zustandsmaschine gestartet in %s (gespeichert: %s, "
                  "Flugzeit %lu ms, HDRM-Flags 0x%02X).\n",
                  StateMachine::toString(start),
                  stored_valid ? StateMachine::toString(static_cast<MissionState>(stored))
                               : "nichts",
                  static_cast<unsigned long>(elapsed), flight_flags_);

    // -----------------------------------------------------------------------
    // Zusammenfassung. Der OBC startet auch dann, wenn einzelne Subsysteme
    // fehlen - system_healthy meldet den Zustand nur an die Bodenstation.
    // -----------------------------------------------------------------------
    system_healthy = imu_ready_ && downlink_ready_ && motor_ready_ && motor2_ready_ &&
                     force1_ready_ && force2_ready_ && rexus_ready_;

    if (system_healthy) {
        Log.println("INFO  [System]: System erfolgreich initialisiert.\n");
    } else {
        Log.printf("WARN  [System]: System DEGRADIERT gestartet - IMU:%s Downlink:%s "
                      "Motor1:%s Motor2:%s Kraft1:%s Kraft2:%s REXUS:%s\n\n",
                      imu_ready_      ? "OK" : "FEHLT",
                      downlink_ready_ ? "OK" : "FEHLT",
                      motor_ready_    ? "OK" : "FEHLT",
                      motor2_ready_   ? "OK" : "FEHLT",
                      force1_ready_   ? "OK" : "FEHLT",
                      force2_ready_   ? "OK" : "FEHLT",
                      rexus_ready_    ? "OK" : "FEHLT");
    }
    bootguard::stage(Stage::NONE);
    return true;
}

void System::logBootGuard() {
    if (!bootguard::afterWatchdogReset()) return;
    Log.printf("WARN  [System]: Watchdog-Reset! Haenger in %s, %u Reset(s) in Folge.\n",
               bootguard::stageName(bootguard::culprit()), bootguard::resetsInRow());
    if (bootguard::minimalMode()) {
        Log.printf("WARN  [System]: MINIMALMODUS (>= %u Resets in Folge): SD-Karte, Kameras und "
                   "Kraftsensoren bleiben aus.\n", bootguard::MINIMAL_MODE_RESETS);
    }
    if (bootguard::disabledMask()) {
        Log.printf("WARN  [System]: Fuer diesen Start aus:%s%s%s%s%s\n",
                   bootguard::disabled(GUARD_OFF_SD)    ? " SD-Karte" : "",
                   bootguard::disabled(GUARD_OFF_IMU)   ? " IMU" : "",
                   bootguard::disabled(GUARD_OFF_FORCE) ? " Kraftsensoren" : "",
                   bootguard::disabled(GUARD_OFF_CAM)   ? " Kameras" : "",
                   bootguard::disabled(GUARD_OFF_ARM)   ? " Arm-UART" : "");
    }
}

void System::startSdSession(const char* trigger) {
    sd_.startSession();
    // Uhr unplausibel und noch keine Uhrzeit vom Uplink: Ordner kurz
    // zurueckhalten - der Server schickt sie gleich nach einem Neustart.
    if (rtc_get() < TIME_MIN_VALID && !time_from_uplink_ && !time_from_lo_) {
        sd_.holdFolder(true);
        sd_wait_since_ms_ = millis();
        sd_info_pending_  = trigger;
        Log.printf("INFO  [System]: SD-Aufzeichnung ab %s - Uhr unplausibel, warte bis %lu s auf "
                   "die Uhrzeit vom Uplink (Daten im RAM).\n", trigger,
                   static_cast<unsigned long>(timeline::SD_CLOCK_WAIT_MS / 1000));
        return;
    }
    writeSdInfo(trigger);
    char clock[24];
    SdLogger::formatClock(rtc_get(), clock, sizeof(clock));
    Log.printf("INFO  [System]: SD-Aufzeichnung ab %s, Uhrzeit %s (%s).\n", trigger, clock,
               time_from_uplink_ ? "per Uplink gestellt" : "Teensy-Uhr, kein Uplink-Zeitsignal");
}

void System::updateSdClockWait(uint32_t now_ms) {
    if (!sd_.folderHeld()) return;
    const bool timeout = now_ms - sd_wait_since_ms_ >= timeline::SD_CLOCK_WAIT_MS;
    if (!time_from_uplink_ && !timeout && sd_.recording()) return;
    sd_.holdFolder(false);
    if (!sd_.recording() || !sd_info_pending_) {   // inzwischen beendet
        sd_info_pending_ = nullptr;
        return;
    }
    char clock[24];
    SdLogger::formatClock(rtc_get(), clock, sizeof(clock));
    Log.printf("INFO  [System]: SD-Ordner wird angelegt, Uhrzeit %s (%s, nach %lu ms).\n", clock,
               time_from_uplink_ ? "per Uplink gestellt" : "KEINE Uplink-Zeit - Teensy-Uhr",
               static_cast<unsigned long>(now_ms - sd_wait_since_ms_));
    writeSdInfo(sd_info_pending_);
    sd_.infof("Ordner %lu ms nach Beginn angelegt (Warten auf die Uhrzeit)",
              static_cast<unsigned long>(now_ms - sd_wait_since_ms_));
    sd_info_pending_ = nullptr;
}

void System::writeSdInfo(const char* trigger) {
    const uint32_t t = rtc_get();
    char clock[24];
    SdLogger::formatClock(t, clock, sizeof(clock));
    sd_.infof("MAGGIE OBC - Start Nr. %lu", static_cast<unsigned long>(persist_.bootCount()));
    sd_.infof("Firmware-Build: %s %s", __DATE__, __TIME__);
    sd_.infof("Aufzeichnung ab: %s (Zustand %s, %lu s nach dem Boot)", trigger,
              StateMachine::toString(state_machine_.getState()),
              static_cast<unsigned long>((millis() - startup_time) / 1000));
    sd_.infof("Uhrzeit bei Beginn: %s (Unix %lu)", clock, static_cast<unsigned long>(t));
    if (time_from_uplink_) {
        sd_.infof("Quelle der Uhrzeit: Uplink (Bodenstation, Ortszeit), zuletzt bestaetigt vor %lu s",
                  static_cast<unsigned long>((millis() - time_sync_ms_) / 1000));
    } else if (time_from_lo_) {
        sd_.infof("Quelle der Uhrzeit: Uhrzeit bei LO (EEPROM) + Flugzeit - Neustart im Flug, "
                  "die Dauer des Stromausfalls fehlt (Uhr etwas zu frueh)");
    } else {
        sd_.infof("Quelle der Uhrzeit: Teensy-Uhr - seit diesem Start kein Zeitsignal per Uplink "
                  "(ohne Knopfzelle nach einem Stromausfall evtl. falsch)");
    }
    sd_.infof("Reset-Grund: %s", after_watchdog_reset_ ? "WATCHDOG" : "Einschalten / Flashen / Reset-Taste");
    if (after_watchdog_reset_) {
        sd_.infof("Haenger in: %s, Watchdog-Resets in Folge: %u%s",
                  bootguard::stageName(bootguard::culprit()), bootguard::resetsInRow(),
                  bootguard::minimalMode() ? " -> MINIMALMODUS" : "");
    }
    sd_.infof("Fuer diesen Start abgeschaltet (Boot-Guard): 0x%02X", bootguard::disabledMask());
    sd_.infof("Startzustand nach dem Boot: %s (gespeichert: %s), Flugzeit %lu ms, HDRM-Flags 0x%02X",
              StateMachine::toString(boot_start_),
              boot_stored_valid_ ? StateMachine::toString(static_cast<MissionState>(boot_stored_)) : "nichts",
              static_cast<unsigned long>(boot_elapsed_ms_), flight_flags_);
    sd_.infof("Subsysteme: IMU %s, Downlink %s, Motor1 %s, Motor2 %s, Kraft1 %s, Kraft2 %s, "
              "REXUS %s, Arm-UART %s, Kameras %s",
              imu_ready_ ? "OK" : "FEHLT", downlink_ready_ ? "OK" : "FEHLT",
              motor_ready_ ? "OK" : "FEHLT", motor2_ready_ ? "OK" : "FEHLT",
              force1_ready_ ? "OK" : "FEHLT", force2_ready_ ? "OK" : "FEHLT",
              rexus_ready_ ? "OK" : "FEHLT", arm_ready_ ? "OK" : "FEHLT",
              cam_ready_ ? "OK" : "FEHLT");
    sd_.infof("Spalten und Einheiten: /MAGGIE/LIESMICH.TXT");
}

void System::run() {
    using bootguard::stage;
    const uint32_t loop_start_us = micros();
    const uint32_t now = millis();

    // Eingehende Telecommands verarbeiten (jeden Loop, geringe Latenz)
    stage(Stage::LOOP_UPLINK);
    handleUplink(now);

    // Telemetrie der Arm-RCU einlesen (jeden Loop, damit der UART-Puffer
    // auch nach einer langen SD-Schreiboperation nicht ueberlaeuft)
    stage(Stage::LOOP_ARM);
    if (arm_) arm_->poll();

    // Kameras: Auftraege und reihum Abfrage, blockiert nie.
    stage(Stage::LOOP_CAM);
    if (cam_ && cam_ready_) cam_->update(now);

    // RCU-IMU in die Schwerelosigkeits-Erkennung (Freigabe der Flug-Trajektorie).
    stage(Stage::LOOP_STATE);
    if (arm_ && arm_ready_) {
        const ArmRcuImu& r = arm_->rcuImu();
        if (r.updated_ms != rcu_imu_seen_ms_) {
            rcu_imu_seen_ms_ = r.updated_ms;
            ug_rcu_.feed(r.acc[0] / RCU_IMU_COUNTS_PER_G, r.acc[1] / RCU_IMU_COUNTS_PER_G,
                         r.acc[2] / RCU_IMU_COUNTS_PER_G, now);
        }
    }

    // Zustand fortschreiben (Telecommands, REXUS-Signale, Flugzeit) und die
    // Aktionen des Flugablaufs ausfuehren
    handleStateMachine(now);
    stage(Stage::LOOP_FLIGHT);
    handleFlight(now);

    // Trajektorien-Test an einem Gelenk. Laeuft nur in TEST: Beim Verlassen
    // beendet stopArm() ihn; die Abfrage hier ist die zweite Sicherung.
    if (arm_traj_.active()) {
        if (!state_machine_.actuatorsUnlocked()) {
            arm_traj_.cancel("Zustand nicht mehr TEST");
            stopArm();
        } else if (arm_ && arm_ready_) {
            arm_traj_.update(*arm_, now);
        }
    }
    // Phasenwechsel und Abbruch sofort melden (sonst 1 Hz mit SYS).
    if (arm_traj_.takeChanged()) sendArmTrajStatus();
    if (arm_flight_.takeChanged()) sendArmFlightStatus(now);

    // Fahrt am Ziel abschalten, Bremsimpuls beenden
    stage(Stage::LOOP_MOTOR);
    if (motor_)  motor_->update();
    if (motor2_) motor2_->update();

    // Laufzeitbegrenzung des Motors prüfen
    handleMotorTimeout(now);

    // Kraftsensor jeden Loop pollen und im Takt der Wandlung senden
    stage(Stage::LOOP_FORCE);
    handleForce();

    // Telemetrie periodisch (Raten: data_rates.hpp). Die SD-Karte bekommt
    // jeden Messwert, der Downlink nur, was die UART schafft.
    stage(Stage::LOOP_IMU);
    if (now - last_telemetry_ms_ >= rates::IMU_INTERVAL_MS) {
        last_telemetry_ms_ = now;
        handleTelemetry(now);
    }
    stage(Stage::LOOP_TELEMETRY);
    if (now - last_sd_motor_ms_ >= rates::SD_MOTOR_INTERVAL_MS) {
        last_sd_motor_ms_ = now;
        logMotorToSd(motor_,  motor_ready_,  1);
        logMotorToSd(motor2_, motor2_ready_, 2);
    }
    if (now - last_motor_telemetry_ms_ >= rates::DL_MOTOR_INTERVAL_MS) {
        last_motor_telemetry_ms_ = now;
        // Reihenfolge jedes Mal tauschen: Der Downlink ist ueberbucht (siehe
        // data_rates.hpp), und das ZWEITE Frame eines Paars findet die
        // Warteschlange fast immer voll vor. Mit fester Reihenfolge kam Motor 2
        // so nur mit ~1 Frame alle 4 s an (Motor 1: ~4/s) - die GUI sah den
        // Zustand "laeuft" nicht und schickte neue PWM-Sollwerte nicht ab.
        motor2_telemetry_first_ = !motor2_telemetry_first_;
        if (motor2_telemetry_first_) {
            handleMotorTelemetry(motor2_, motor2_ready_, DownlinkMotorMsg::STATE2);
            handleMotorTelemetry(motor_,  motor_ready_,  DownlinkMotorMsg::STATE);
        } else {
            handleMotorTelemetry(motor_,  motor_ready_,  DownlinkMotorMsg::STATE);
            handleMotorTelemetry(motor2_, motor2_ready_, DownlinkMotorMsg::STATE2);
        }
    }

    // Stufe 1: Status (Zustand, HDRM, Arm/Kameras/Sensoren) mit 2 Hz,
    // Diagnose-Frames und SD-Ueberblick mit 1 Hz.
    if (now - last_status_ms_ >= rates::STATUS_INTERVAL_MS) {
        last_status_ms_ = now;
        sendStatusFrame(now);
    }
    if (now - last_diag_ms_ >= rates::SYS_INTERVAL_MS / DIAG_SLOTS) {
        last_diag_ms_ = now;
        sendDiagFrame(now);
    }
    // SYS.csv / CAMERA.csv und Loop-Statistik (1 Hz)
    if (now - last_sys_telemetry_ms_ >= rates::SYS_INTERVAL_MS) {
        last_sys_telemetry_ms_ = now;
        handleSystemTelemetry(now);
    }

    // Roboterarm (eigene, niedrige Raten - siehe data_rates.hpp)
    handleArmTelemetry(now);

    // Flugzeit sichern, dann Bordspeicher: beides nie bei laufendem Motor.
    stage(Stage::LOOP_CHECKPOINT);
    updateCheckpoint(now);
    updateSdFlightEnd(now);
    updateSdClockWait(now);
    sd_.service(now, !motorsRunning());   // setzt selbst LOOP_SD / LOOP_SD_FORMAT

    stage(Stage::NONE);
    bootguard::loopTick(now);

    // Loop-Dauer: Maximum pro SYS-Periode fuer SYS.csv und SYS/BOOT.
    const uint32_t dt = micros() - loop_start_us;
    if (dt > loop_max_us_) loop_max_us_ = dt;
    loop_count_++;
}

bool System::motorsRunning() const {
    return (motor_ && motor_->isOn()) || (motor2_ && motor2_->isOn());
}

void System::handleTelemetry(uint32_t now_ms) {
    if (!imu_ready_ || !imu_) return;

    IMUReading reading;
    if (!imu_->read(reading)) return;

    // SD-Karte: jeder Messwert, unabhaengig vom Downlink.
    SdImu rec;
    rec.acc[0] = reading.raw_accel_x; rec.acc[1] = reading.raw_accel_y; rec.acc[2] = reading.raw_accel_z;
    rec.gyro[0] = reading.raw_gyro_x; rec.gyro[1] = reading.raw_gyro_y; rec.gyro[2] = reading.raw_gyro_z;
    rec.temp  = reading.raw_temp;
    rec.valid = reading.valid ? 1 : 0;
    sd_.pushImu(rec);

    // Auch ohne Downlink: Die IMU gibt die Flug-Trajektorie frei.
    if (reading.valid) {
        ug_obc_.feed(reading.accel_x / STANDARD_G, reading.accel_y / STANDARD_G,
                     reading.accel_z / STANDARD_G, now_ms);
    }
    // Downlink: Stufe 3, ausgeduennt (rates::DL_IMU_INTERVAL_MS).
    if (!downlink_ready_ || !downlink_) return;
    if (now_ms - last_dl_imu_ms_ < rates::DL_IMU_INTERVAL_MS) return;
    last_dl_imu_ms_ = now_ms;

    uint8_t status1 = 0;
    if (system_healthy) status1 |= DL_STATUS1_SYSTEM_HEALTHY;
    if (reading.valid)  status1 |= DL_STATUS1_IMU_VALID;

    downlink_->sendImu(reading, status1, 0);
}

uint8_t System::motorStateBits(MotorHAL* motor) {
    // ENCODER_OK unterscheidet am Boden "Motor dreht nicht" von "Encoder ist
    // gar nicht angehaengt" - beides sieht in den Counts gleich aus.
    uint8_t state = 0;
    if (motor->isOn())        state |= DL_MOTOR_STATE_ON;
    if (motor->hasEncoder())  state |= DL_MOTOR_STATE_ENCODER_OK;
    if (motor->isTurning())   state |= DL_MOTOR_STATE_TURNING;
    if (motor->turnFailed())  state |= DL_MOTOR_STATE_TURN_FAILED;
    return state;
}

void System::logMotorToSd(MotorHAL* motor, bool ready, uint8_t number) {
    if (!ready || !motor) return;
    SdMotor rec;
    rec.motor    = number;
    rec.state    = motorStateBits(motor);
    rec.pwm      = motor->getSpeed();
    rec.position = static_cast<int32_t>(motor->getPosition());
    sd_.pushMotor(rec);
}

void System::handleMotorTelemetry(MotorHAL* motor, bool ready, DownlinkMotorMsg msg) {
    if (!downlink_ready_ || !ready || !motor || !downlink_) return;

    const int32_t position = static_cast<int32_t>(motor->getPosition());
    const int16_t speed    = motor->getSpeed();

    const uint8_t state = motorStateBits(motor);

    uint8_t status1 = 0;
    if (system_healthy) status1 |= DL_STATUS1_SYSTEM_HEALTHY;

    downlink_->sendMotor(msg, position, speed, state, status1, 0);
}

void System::logForceSensor(ForceHAL* hal, const char* label,
                            const uint8_t* pins, uint8_t count, uint8_t sck) {
    if (!hal) return;

    if (!hal->tared()) {
        Log.printf("WARN  [System]: %s antwortet nicht - kein Nullabgleich. "
                      "Verkabelung der Datenpins und der Taktleitung %u pruefen.\n",
                      label, sck);
        return;
    }

    // Die Nullpunkte gehoeren ins Protokoll: Sie sind der Bezug jeder spaeteren
    // Messung, und ein voellig abweichender Wert zwischen zwei Starts ist der
    // erste Hinweis auf eine belastete Zelle beim Booten.
    Log.printf("INFO  [System]: %s bereit (Takt %u), Nullpunkte:", label, sck);
    for (uint8_t i = 0; i < count; i++) {
        Log.printf(" Pin%u=%ld", pins[i], static_cast<long>(hal->offset(i)));
    }
    Log.println();
}

void System::handleForce() {
    handleForceSensor(force1_, force1_ready_, DownlinkForceMsg::TARGET1, force1_state_,
                      "Kraftsensor 1", PIN_FORCE1_DOUT, PIN_FORCE1_SCK);
    handleForceSensor(force2_, force2_ready_, DownlinkForceMsg::TARGET2, force2_state_,
                      "Kraftsensor 2", PIN_FORCE2_DOUT, PIN_FORCE2_SCK);
}

void System::handleForceSensor(ForceHAL* hal, bool ready, DownlinkForceMsg msg,
                               ForceChannelState& state, const char* label,
                               const uint8_t* pins, uint8_t sck) {
    if (!ready || !hal) return;

    // read() kehrt ohne neue Wandlung sofort zurueck - der Aufruf jeden Loop
    // kostet also nur ein digitalRead() je Kanal. Kommt ein Wert, geht er
    // direkt raus: Der Downlink laeuft damit im Takt des Sensors (10 Hz) statt
    // in einem festen Intervall, das gegen die Wandlung schwebt und Werte
    // doppelt oder gar nicht sendet.
    const bool fresh = hal->read(state.last);
    const uint32_t now = millis();

    // Ein im Hintergrund laufender Nullabgleich (Boot oder Telecommand) endet
    // innerhalb von read(); das Ergebnis hier genau einmal protokollieren.
    bool tare_ok = false;
    if (hal->takeTareResult(tare_ok)) {
        logForceSensor(hal, label, pins, hal->channels(), sck);
    }

    if (!fresh) {
        // Kein neuer Messwert. Solange der Sensor normal wandelt, ist das der
        // Regelfall zwischen zwei Samples - nichts zu tun.
        if (!hal->stalled()) return;

        // Sensor haengt (oder hat noch nie geantwortet). Trotzdem senden, mit
        // gesetztem STALE-Flag: Bliebe der Downlink hier still, saehe das am
        // Boden aus wie "Sensor okay, Kraft konstant" - waehrend das
        // Subsystembit im SYS-Frame weiter OK meldet. Ein Frame mit STALE sagt
        // dagegen genau, was los ist.
        //
        // Gedrosselt auf FORCE_STALE_TX_INTERVAL_MS: Ohne diese Bremse ginge
        // bei stehendem Wandler in JEDEM Loop ein Frame raus - das waere der
        // sicherste Weg, den 38400-Baud-Downlink dichtzumachen.
        if (now - state.last_tx_ms < FORCE_STALE_TX_INTERVAL_MS) return;
    }

    state.last_tx_ms = now;

    // SD-Karte: jede Wandlung mit vollen 24-Bit-Counts (Downlink: int16).
    SdForce rec{};
    rec.sensor = msg == DownlinkForceMsg::TARGET2 ? 2 : 1;
    rec.count  = state.last.count > 4 ? 4 : state.last.count;
    rec.flags  = (hal->tared() ? SD_FORCE_TARED : 0) | (hal->stalled() ? SD_FORCE_STALE : 0) |
                 (fresh ? SD_FORCE_FRESH : 0);
    for (uint8_t i = 0; i < rec.count; i++) {
        rec.counts[i] = state.last.counts[i];
        rec.raw[i]    = state.last.raw[i];
    }
    sd_.pushForce(rec);

    // Downlink: Stufe 3, frische Werte ausgeduennt (rates::DL_FORCE_INTERVAL_MS).
    // STALE-Frames (Sensor haengt) gehen immer - sie kommen ohnehin nur 1x/s.
    if (!downlink_ready_ || !downlink_) return;
    if (fresh && now - state.last_dl_ms < rates::DL_FORCE_INTERVAL_MS) return;
    state.last_dl_ms = now;

    uint8_t status1 = 0;
    if (system_healthy) status1 |= DL_STATUS1_SYSTEM_HEALTHY;

    downlink_->sendForce(msg, state.last, hal->stalled(), hal->tared(), status1);
}

void System::tareForceSensor(ForceHAL* hal, bool ready, const char* label) {
    if (!ready || !hal) {
        Log.printf("WARN  [System]: FORCE_TARE fuer %s - Sensor nicht da, ignoriert.\n",
                      label);
        return;
    }

    Log.printf("INFO  [System]: TC FORCE_TARE - %s wird im Hintergrund genullt "
                  "(Zellen muessen unbelastet sein)\n", label);
    // Kehrt sofort zurueck - der Abgleich laeuft ueber die naechsten Loops, das
    // Ergebnis wird in handleForceSensor() protokolliert.
    if (!hal->startTare()) {
        Log.printf("WARN  [System]: FORCE_TARE fuer %s nicht gestartet.\n", label);
    }
}

uint8_t System::subsystemBits() const {
    uint8_t bits = 0;
    if (imu_ready_)      bits |= DL_SUBSYS_IMU;
    if (motor_ready_)    bits |= DL_SUBSYS_MOTOR;
    if (downlink_ready_) bits |= DL_SUBSYS_DOWNLINK;
    if (force1_ready_)   bits |= DL_SUBSYS_FORCE1;
    if (force2_ready_)   bits |= DL_SUBSYS_FORCE2;
    if (motor2_ready_)   bits |= DL_SUBSYS_MOTOR2;
    return bits;
}

void System::handleSystemTelemetry(uint32_t now_ms) {
    const uint8_t rexus_bits = (rexus_ready_ && rexus_) ? rexus_->rawBits() : 0;

    // Loop-Statistik dieser Periode (Maximum und Durchlaeufe pro Sekunde).
    const uint32_t period_ms = now_ms - loop_stats_since_ms_;
    const uint32_t loop_max_us = loop_max_us_;
    const uint32_t loops_per_s = period_ms ? static_cast<uint32_t>(
        static_cast<uint64_t>(loop_count_) * 1000 / period_ms) : loop_count_;
    loop_max_us_ = 0;
    loop_count_ = 0;
    loop_stats_since_ms_ = now_ms;

    logSystemToSd(now_ms, rexus_bits, loop_max_us, loops_per_s);
    reportArmLink(now_ms);

    last_loop_max_us_ = loop_max_us;
}

void System::reportArmLink(uint32_t now_ms) {
    if (!arm_ || !arm_ready_ || now_ms - last_arm_report_ms_ < ARM_LINK_REPORT_MS) return;
    last_arm_report_ms_ = now_ms;
    const uint32_t ok  = arm_->framesOkTotal() - arm_report_ok_;
    const uint32_t crc = arm_->crcErrors() - arm_report_crc_;
    const uint32_t id  = arm_->unknownIds() - arm_report_id_;
    arm_report_ok_  = arm_->framesOkTotal();
    arm_report_crc_ = arm_->crcErrors();
    arm_report_id_  = arm_->unknownIds();
    if (ok == 0 && crc == 0 && id == 0) return;   // RCU stumm - zeigt SYS/ARM_LINK
    Log.printf("%s [Arm]: letzte %lu s: %lu Frames ok, %lu CRC-Fehler, %lu unbekannte ID "
               "(Rohbytes: ARM_RAW.csv)\n", (crc + id > ok / 10) ? "WARN " : "INFO ",
               static_cast<unsigned long>(ARM_LINK_REPORT_MS / 1000), static_cast<unsigned long>(ok),
               static_cast<unsigned long>(crc), static_cast<unsigned long>(id));
}

void System::sendDiagFrame(uint32_t now_ms) {
    // Diagnose-Frames (Stufe 1) reihum statt alle auf einmal: Ein 1-s-Schub
    // von ~200 Byte wuerde die Stufe 3 (Sensordaten) jedes Mal fuer ~50 ms
    // aussperren. So geht alle DIAG_SLOT_MS hoechstens ein Paar raus, und jedes
    // Frame trotzdem genau 1x pro Sekunde. SYS/STATE kommt eigens mit 2 Hz
    // aus sendStatusFrame().
    if (!downlink_ready_ || !downlink_) return;
    const uint8_t slot = diag_slot_;
    diag_slot_ = static_cast<uint8_t>((diag_slot_ + 1) % DIAG_SLOTS);

    switch (slot) {
        case 0:
            // Uplink-Empfangsstatistik: zeigt am Boden, ob ein Telecommand die
            // UART ueberhaupt erreicht.
            if (uplink_) {
                downlink_->sendUplinkStats(uplink_->rxBytes(), uplink_->framesOk(),
                                           uplink_->framesBad(), uplink_->lastOpcode());
                downlink_->sendUplinkRaw(uplink_->burstBytes(), uplink_->burstLen());
            }
            return;
        case 1:
            // Arm-Link-Statistik: zeigt am Boden, ob die RCU ueberhaupt antwortet.
            if (arm_ && arm_ready_) downlink_->sendArmLink(*arm_, now_ms);
            return;
        case 2: sendArmTrajStatus(); return;
        case 3: sendArmFlightStatus(now_ms); return;
        case 4: sendCameraStatus(now_ms); return;
        case 5:
            // Bordspeicher: Ob die Karte schreibt, muss der Boden sehen.
            downlink_->sendSd(static_cast<uint8_t>(sd_.status()), static_cast<uint8_t>(sd_.failReason()),
                              sd_.writtenKb(), sd_.dropped(), sd_.fillPercent());
            return;
        case 6:
            // Start-Diagnose: Watchdog-Resets, abgeschaltete Subsysteme.
            downlink_->sendBoot(static_cast<uint16_t>(persist_.bootCount()), bootguard::resetsInRow(),
                                static_cast<uint8_t>(bootguard::culprit()), bootguard::disabledMask(),
                                bootguard::minimalMode(), last_loop_max_us_,
                                bootguard::afterWatchdogReset());
            return;
        default:
            return;   // freier Slot
    }
}

void System::sendStatusFrame(uint32_t now_ms) {
    // Stufe 1 - STATUS: alles, was am Boden "laeuft es?" beantwortet, in EINEM
    // Frame mit 2 Hz und sofort bei jedem Zustandswechsel.
    if (!downlink_ready_ || !downlink_) return;

    uint8_t status1 = 0;
    if (system_healthy) status1 |= DL_STATUS1_SYSTEM_HEALTHY;

    uint8_t live = 0;
    if (arm_ && arm_ready_ && arm_->linkAlive(now_ms))  live |= DL_LIVE_ARM_LINK;
    // SD "ok" = Karte geprueft und bereit oder schreibt. Am Boden steht sie
    // auf READY (aufgezeichnet wird erst ab SODS) - das ist kein Fehler.
    if (sd_.status() == SdLogStatus::ACTIVE || sd_.status() == SdLogStatus::READY ||
        sd_.status() == SdLogStatus::SETUP  || sd_.status() == SdLogStatus::DONE)
        live |= DL_LIVE_SD;
    if (arm_flight_enabled_)                           live |= DL_LIVE_FLIGHT_SW;
    if (bootguard::minimalMode())                      live |= DL_LIVE_MINIMAL;
    if (cam_ && cam_ready_) {
        for (uint8_t c = 0; c < CAM_COUNT; ++c) {
            if (cam_->alive(c, now_ms)) live |= static_cast<uint8_t>(1u << (DL_LIVE_CAM_SHIFT + c));
        }
    }

    uint8_t flight = 0;
    if (flight_flags_ & FLIGHT_HDRM_OPENED) flight |= DL_FLIGHT_HDRM_OPENING;
    if (hdrmsOpenDone())                    flight |= DL_FLIGHT_HDRM_OPEN;
    if (flight_flags_ & FLIGHT_HDRM_CLOSED) flight |= DL_FLIGHT_HDRM_CLOSING;
    if (flight_flags_ & FLIGHT_ARM_STARTED) flight |= DL_FLIGHT_ARM_STARTED;
    if (flight_flags_ & FLIGHT_ARM_DONE)    flight |= DL_FLIGHT_ARM_DONE;
    if (arm_flight_.active())               flight |= DL_FLIGHT_ARM_MOVING;
    if (hdrm_blind_)                        flight |= DL_FLIGHT_HDRM_BLIND;

    const uint8_t rexus_bits = (rexus_ready_ && rexus_) ? rexus_->rawBits() : 0;
    downlink_->sendSystem(static_cast<uint8_t>(state_machine_.getState()), subsystemBits(),
                          now_ms - startup_time, status1, live, rexus_bits, flight);
}

void System::logSystemToSd(uint32_t now_ms, uint8_t rexus_bits, uint32_t loop_max_us,
                           uint32_t loops_per_s) {
    SdSys r{};
    r.rtc       = rtc_get();
    r.subsys    = subsystemBits();
    r.healthy   = system_healthy ? 1 : 0;
    r.rexus_raw = rexus_bits;
    if (uplink_) {
        r.uplink_rx      = uplink_->rxBytes();
        r.uplink_ok      = uplink_->framesOk();
        r.uplink_bad     = uplink_->framesBad();
        r.uplink_last_op = uplink_->lastOpcode();
    }
    if (arm_ && arm_ready_) {
        r.arm_ok          = arm_->framesOkTotal();
        r.arm_crc_errors  = arm_->crcErrors();
        r.arm_unknown_ids = arm_->unknownIds();
        r.arm_alive      = arm_->linkAlive(now_ms) ? 1 : 0;
        r.arm_freefall   = arm_->freefallCount();
        r.arm_last_msg   = arm_->lastMsg();
        r.arm_last_node  = arm_->lastNode();
        r.arm_tx_dropped = arm_->txDropped();
    }
    r.traj_phase    = static_cast<uint8_t>(arm_traj_.phase());
    r.flight_phase  = static_cast<uint8_t>(arm_flight_.phase());
    r.flight_flags  = armFlightFlags(now_ms);
    r.flight_switch = arm_flight_enabled_ ? 1 : 0;
    if (cam_ && cam_ready_) {
        for (uint8_t c = 0; c < CAM_COUNT; ++c) {
            if (cam_->alive(c, now_ms)) r.cams_alive++;
            const CameraStatus& cs = cam_->status(c);
            SdCam rec;
            rec.cam           = static_cast<uint8_t>(c + 1);
            rec.flags         = cameraFlags(c, now_ms);
            const uint32_t a  = cs.answered_ever ? (now_ms - cs.last_answer_ms) / 1000 : 255;
            rec.age_s         = a > 255 ? 255 : static_cast<uint8_t>(a);
            rec.protocol      = cs.protocol;
            rec.features      = cs.features;
            rec.probes_failed = cs.probes_failed;
            sd_.pushCam(rec);
        }
    }
    if (downlink_) {
        r.dl_dropped_status = downlink_->uartDropped(DownlinkPrio::STATUS);
        r.dl_dropped_motion = downlink_->uartDropped(DownlinkPrio::MOTION);
        r.dl_dropped_bulk   = downlink_->uartDropped(DownlinkPrio::BULK);
    }
    r.loop_max_us = loop_max_us;
    r.loops       = loops_per_s;
    sd_.pushSys(r);
}

uint8_t System::cameraFlags(uint8_t c, uint32_t now_ms) const {
    const CameraStatus& s = cam_->status(c);
    uint8_t f = 0;
    if (cam_->alive(c, now_ms))                    f |= DL_CAM_ALIVE;
    if (s.answered_ever)                           f |= DL_CAM_ANSWERED;
    if (s.features & CAM_FEATURE_START_RECORDING)  f |= DL_CAM_FEAT_START;
    if (s.features & CAM_FEATURE_STOP_RECORDING)   f |= DL_CAM_FEAT_STOP;
    if (s.last_cmd == CamAction::START)            f |= DL_CAM_SENT_START;
    if (s.last_cmd == CamAction::STOP)             f |= DL_CAM_SENT_STOP;
    if (s.rx_any)                                  f |= DL_CAM_RX_ANY;
    if (s.rx_garbage)                              f |= DL_CAM_RX_GARBAGE;
    return f;
}

void System::sendCameraStatus(uint32_t now_ms) {
    if (!downlink_ready_ || !downlink_ || !cam_ || !cam_ready_) return;
    uint8_t flags[CAM_COUNT];
    uint8_t age[CAM_COUNT];
    for (uint8_t c = 0; c < CAM_COUNT; ++c) {
        const CameraStatus& s = cam_->status(c);
        flags[c] = cameraFlags(c, now_ms);
        const uint32_t a = s.answered_ever ? (now_ms - s.last_answer_ms) / 1000 : 255;
        age[c] = a > 255 ? 255 : static_cast<uint8_t>(a);
    }
    downlink_->sendCamera(flags, age);

    // Geraeteinfo reihum: eine Kamera pro Sekunde (Downlink ist knapp).
    const uint8_t c = cam_info_next_;
    cam_info_next_ = (cam_info_next_ + 1) % CAM_COUNT;
    const CameraStatus& s = cam_->status(c);
    downlink_->sendCameraInfo(c + 1, s.protocol, s.features, s.probes_failed);
}

void System::cameraSafetyStart(const char* why) {
    if (!CAM_SAFETY_START || !cam_ || !cam_ready_) return;
    Log.printf("INFO  [System]: Kameras: START_RECORDING an alle (%s).\n", why);
    cam_->requestAll(CamAction::START);
}

void System::sendArmTrajStatus() {
    if (!downlink_ready_ || !downlink_ || !arm_ || !arm_ready_) return;
    downlink_->sendArmTraj(static_cast<uint8_t>(arm_traj_.phase()),
                           static_cast<uint8_t>(arm_traj_.result()),
                           arm_traj_.resultNode(), arm_traj_.step(),
                           arm_traj_.maxErrDeg(), arm_traj_.runs());
}

// ---------------------------------------------------------------------------
// Roboterarm
// ---------------------------------------------------------------------------

void System::handleArmTelemetry(uint32_t now_ms) {
    if (!downlink_ready_ || !downlink_ || !arm_ || !arm_ready_) return;

    // Nur Gelenke mit NEUEM Wert senden: Antwortet die RCU nicht, faellt die
    // Kurve am Boden ab, statt mit dem letzten Wert scheinbar weiterzulaufen.
    // Reihum ein Gelenk alle ARM_JOINT_INTERVAL_MS / ARM_MAX_JOINTS - jedes
    // also mit 5 Hz, aber nie alle auf einmal (ein Schub von 8 Frames sperrte
    // die Stufe 3 jedes Mal aus, siehe tools/downlink_sim).
    if (now_ms - last_arm_joint_ms_ >= rates::ARM_JOINT_INTERVAL_MS / ARM_MAX_JOINTS) {
        last_arm_joint_ms_ = now_ms;
        const uint8_t node = arm_joint_next_;
        arm_joint_next_ = static_cast<uint8_t>(arm_joint_next_ % ARM_MAX_JOINTS + 1);
        ArmJoint* j = arm_->joint(node);
        if (j->state_new) {
            j->state_new = false;
            downlink_->sendArmJoint(node, *j);
        }
    }

    if (now_ms - last_arm_imu_ms_ >= rates::ARM_IMU_INTERVAL_MS) {
        last_arm_imu_ms_ = now_ms;
        ArmRcuImu& imu = arm_->rcuImu();
        if (imu.fresh) {
            imu.fresh = false;
            downlink_->sendArmRcuImu(imu);
        }
    }

    // Spannung + Temperatur: ein Frame nach dem anderen (Gelenk 1 Spannung,
    // Gelenk 1 Temperatur, Gelenk 2 ...), jedes 1x pro ARM_POWER_INTERVAL_MS -
    // als Schub (bis 16 Frames) liefe die Stufe-3-Warteschlange sofort ueber.
    if (now_ms - last_arm_power_ms_ >= rates::ARM_POWER_INTERVAL_MS / (2 * ARM_MAX_JOINTS)) {
        last_arm_power_ms_ = now_ms;
        const uint8_t step = arm_power_step_;
        arm_power_step_ = static_cast<uint8_t>((arm_power_step_ + 1) % (2 * ARM_MAX_JOINTS));
        const uint8_t node = static_cast<uint8_t>(step / 2 + 1);
        ArmJoint* j = arm_->joint(node);
        if ((step & 1) == 0 && j->voltage_new) {
            j->voltage_new = false;
            downlink_->sendArmVoltage(node, *j);
        } else if ((step & 1) == 1 && j->temp_new) {
            j->temp_new = false;
            downlink_->sendArmTemp(node, *j);
        }
    }
}

void System::stopArm() {
    arm_traj_.cancel("Arm gestoppt (TEST verlassen / Rueckkehr nach PRE_LAUNCH)");
    arm_flight_.cancel("Arm gestoppt (Rueckkehr an den Boden / Flugbeginn)");
    if (!arm_ || !arm_ready_) return;
    arm_->stopAll();
    arm_->inhibitAll();
}

/// Gelenk aus dem ARG eines Arm-Kommandos (High-Byte). 0 = alle.
static uint8_t armNode(const UplinkCommand& cmd) {
    return static_cast<uint8_t>(static_cast<uint16_t>(cmd.arg) >> 8);
}

/// Wert aus dem ARG eines Arm-Kommandos (Low-Byte).
static uint8_t armValue(const UplinkCommand& cmd) {
    return static_cast<uint8_t>(cmd.arg & 0xFF);
}

bool System::handleArmCommand(const UplinkCommand& cmd) {
    const UplinkOpcode op = static_cast<UplinkOpcode>(cmd.opcode);
    if (op != UplinkOpcode::ARM_RELEASE && op != UplinkOpcode::ARM_JOG &&
        op != UplinkOpcode::ARM_SET_VELOCITY && op != UplinkOpcode::ARM_TRAJ_TEST) {
        return false;
    }
    if (!arm_ || !arm_ready_) {
        Log.println("WARN  [System]: Arm-Telecommand ignoriert - Arm-UART nicht bereit.");
        return true;
    }
    // Waehrend der Trajektorie keine weiteren Fahrbefehle - sie wuerden das
    // Ziel des Players ueberschreiben. Abbrechen geht mit ARM_STOP/ARM_INHIBIT.
    if (arm_traj_.active()) {
        Log.printf("WARN  [System]: Arm-Telecommand 0x%02X ignoriert - Trajektorie laeuft "
                      "(abbrechen: ARM_STOP).\n", cmd.opcode);
        return true;
    }

    // Freigeben und Fahren nur fuer EIN bestimmtes Gelenk, nie "alle".
    const uint8_t node = armNode(cmd);
    if (node < 1 || node > ARM_MAX_JOINTS) {
        Log.printf("WARN  [System]: Arm-Telecommand 0x%02X mit ungueltigem Gelenk %u "
                      "(1..%u) - ignoriert.\n", cmd.opcode, node, ARM_MAX_JOINTS);
        return true;
    }

    switch (op) {
        case UplinkOpcode::ARM_RELEASE:
            Log.printf("INFO  [System]: TC ARM_RELEASE Gelenk %u\n", node);
            arm_->sendCommand(node, ArmMsg::RELEASE);
            return true;

        case UplinkOpcode::ARM_JOG: {
            const int8_t deg = static_cast<int8_t>(armValue(cmd));
            if (deg == 0 || deg > ARM_JOG_MAX_DEG || deg < -ARM_JOG_MAX_DEG) {
                Log.printf("WARN  [System]: ARM_JOG Gelenk %u mit %d Grad ausserhalb "
                              "+-1..%d - ignoriert.\n", node, deg, ARM_JOG_MAX_DEG);
                return true;
            }
            const int32_t urad = static_cast<int32_t>(lroundf(deg * URAD_PER_DEG));
            // Das Modul nimmt einen Fahrbefehl nur direkt nach RELEASE an -
            // deshalb geht vor JEDEM Jog ein RELEASE an dasselbe Gelenk. Beide
            // Frames liegen direkt hintereinander im TX-Puffer, die RCU bekommt
            // sie also immer in dieser Reihenfolge. Passt RELEASE nicht mehr in
            // den Puffer, unterbleibt auch der Jog (sonst faehrt er ins Leere).
            // Lockert keine Sperre: ARM_JOG kommt hier nur in TEST an.
            Log.printf("INFO  [System]: TC ARM_JOG Gelenk %u um %d Grad (%ld urad), "
                          "vorher RELEASE\n", node, deg, static_cast<long>(urad));
            if (!arm_->sendCommand(node, ArmMsg::RELEASE)) {
                Log.printf("WARN  [System]: ARM_JOG Gelenk %u - RELEASE passte nicht in "
                              "den TX-Puffer, Jog nicht gesendet.\n", node);
                return true;
            }
            arm_->sendMoveRel(node, urad);
            return true;
        }

        case UplinkOpcode::ARM_SET_VELOCITY: {
            const uint8_t deg_s = armValue(cmd);
            if (deg_s == 0) {
                Log.printf("WARN  [System]: ARM_SET_VELOCITY Gelenk %u mit 0 Grad/s - ignoriert.\n",
                              node);
                return true;
            }
            // sendSetVelocity rechnet in urad/s und urad/s^2 um.
            // Vorgabe Team: hoechstens 6 Grad/s und 2 Grad/s^2 (RCU-Standard) -
            // dieselben Grenzen wie der Trajektorientest.
            if (deg_s > ARM_JOG_MAX_VEL_DEG_S) {
                Log.printf("WARN  [System]: ARM_SET_VELOCITY Gelenk %u mit %u Grad/s ueber %u - ignoriert.\n",
                              node, deg_s, ARM_JOG_MAX_VEL_DEG_S);
                return true;
            }
            const uint8_t accel = deg_s < ARM_JOG_MAX_ACCEL_DEG_S2 ? deg_s : ARM_JOG_MAX_ACCEL_DEG_S2;
            Log.printf("INFO  [System]: TC ARM_SET_VELOCITY Gelenk %u auf %u Grad/s, %u Grad/s^2\n",
                          node, deg_s, accel);
            arm_->sendSetVelocity(node, deg_s, accel);
            return true;
        }

        case UplinkOpcode::ARM_TRAJ_TEST: {
            // High-Byte = Gelenk fuer Spalte 1, Low-Byte = Gelenk fuer Spalte 2
            // (0 = nur ein Gelenk). Node 0 = "alle" ist oben schon abgewiesen.
            // Hoechstens zwei Gelenke - Freigabe des Teams, CLAUDE.md Regel 2.
            const uint8_t node2 = armValue(cmd);
            if (node2 > ARM_MAX_JOINTS) {
                Log.printf("WARN  [System]: ARM_TRAJ_TEST mit ungueltigem 2. Gelenk %u - ignoriert.\n",
                              node2);
                return true;
            }
            const uint8_t nodes[2] = { node, node2 };
            const uint8_t count = node2 ? 2 : 1;
            Log.printf("INFO  [System]: TC ARM_TRAJ_TEST Gelenk %u%s", node, node2 ? " + " : "\n");
            if (node2) Log.printf("%u\n", node2);
            arm_traj_.start(*arm_, nodes, count, millis());
            return true;
        }

        default:
            return false;
    }
}

// ---------------------------------------------------------------------------
// Zustandsmaschine
// ---------------------------------------------------------------------------

void System::handleStateMachine(uint32_t now_ms) {
    // Entprellen; die Rohpegel gehen ausserdem mit SYS/STATE nach unten.
    if (rexus_ready_ && rexus_) rexus_->update(now_ms);

    // 1. Wechsel aus Telecommands (handleUplink) ZUERST uebernehmen. Sonst
    //    saehe update() unten z.B. nach STATE_RESET ein noch anliegendes SODS,
    //    bevor onStateChanged() es als "erst nach Abfallen wieder gueltig"
    //    markiert hat - und schaltete im selben Loop zurueck nach ARMED.
    commitStateChange(now_ms);

    const uint8_t asserted = currentSignalBits();

    // Ein Signal, das bei der Rueckkehr nach PRE_LAUNCH noch anlag (z.B. nach
    // der Landung), zaehlt erst wieder, nachdem es abgefallen ist - sonst
    // startete STATE_RESET sofort den naechsten Flug. Abgefallene Bits werden
    // geloescht; gespeichert nur bei stehenden Motoren (Flash, siehe oben).
    const uint8_t ignore = flight_flags_ & FLIGHT_IGNORE_MASK;
    const uint8_t still  = ignore & asserted;
    if (still != ignore && !motorsRunning()) {
        flight_flags_ = (flight_flags_ & ~FLIGHT_IGNORE_MASK) | still;
        persist_.saveFlightFlags(flight_flags_);
    }
    const uint8_t effective = asserted & ~(flight_flags_ & FLIGHT_IGNORE_MASK);

    StateMachineInputs in;
    in.sods = effective & FLIGHT_IGNORE_SODS;
    in.lo   = effective & FLIGHT_IGNORE_LO;
    in.soe  = effective & FLIGHT_IGNORE_SOE;
    in.hdrms_open_done = hdrmsOpenDone();

    state_machine_.update(now_ms, in);

    // 2. Wechsel aus update() (Signale, Zeit) uebernehmen.
    commitStateChange(now_ms);

    // Nur ein Signal hat sich geaendert (ohne Zustandswechsel): trotzdem melden.
    if (asserted != last_event_signals_) reportChange(last_state_, now_ms);
}

void System::commitStateChange(uint32_t now_ms) {
    const MissionState current  = state_machine_.getState();
    const MissionState previous = last_state_;
    if (current == previous) return;

    sd_.setState(static_cast<uint8_t>(current));

    // SD-Aufzeichnung nur im Experiment: ab Flugbeginn (SODS, ohne SODS LO,
    // ohne beides SOE) bis zur Rueckkehr nach PRE_LAUNCH. Vor onStateChanged,
    // damit dessen Meldungen schon in der neuen Aufzeichnung stehen.
    if (StateMachine::isGround(previous) && !StateMachine::isGround(current)) {
        startSdSession(current == MissionState::ARMED  ? "SODS" :
                       current == MissionState::ASCENT ? "LO (ohne SODS)" : "SOE (ohne SODS/LO)");
    }

    onStateChanged(previous, current, now_ms);
    last_state_ = current;
    reportChange(previous, now_ms);

    // Erst nach dem Ereignis "-> PRE_LAUNCH" schliessen - es gehoert noch dazu.
    if (current == MissionState::PRE_LAUNCH && !StateMachine::isGround(previous)) {
        sd_.stopSession();
    }
}

void System::reportChange(MissionState previous, uint32_t now_ms) {
    // Ereignis-Frame auf die SD-Karte (ms-genau) und SOFORT ein SYS-Frame in
    // den Downlink - nicht erst zum naechsten 1-s-Takt. So sieht der Boden
    // z.B. LO so schnell wie moeglich.
    logStateEvent(previous, last_event_signals_, now_ms);
    last_status_ms_ = now_ms;
    sendStatusFrame(now_ms);
}

void System::logStateEvent(MissionState previous, uint8_t prev_signals, uint32_t now_ms) {
    const uint8_t signals = currentSignalBits();
    last_event_signals_ = signals;
    (void)now_ms;   // Zeitstempel setzt der SdLogger
    sd_.pushStateEvent(static_cast<uint8_t>(state_machine_.getState()),
                       static_cast<uint8_t>(previous),
                       eventSignals(signals), eventSignals(prev_signals));
}

uint8_t System::eventSignals(uint8_t flight_bits) {
    // FLIGHT_IGNORE_*-Bits -> Bitlage der REXUS-Rohbits (Bit 0 LO, 1 SOE, 2 SODS).
    uint8_t out = 0;
    if (flight_bits & FLIGHT_IGNORE_LO)   out |= DL_REXUS_L0;
    if (flight_bits & FLIGHT_IGNORE_SOE)  out |= DL_REXUS_SOE;
    if (flight_bits & FLIGHT_IGNORE_SODS) out |= DL_REXUS_SODS;
    return out;
}

void System::onStateChanged(MissionState previous, MissionState current, uint32_t now_ms) {
    // Flug beginnt = Wechsel vom Boden in einen Flugzustand. Das ist meist
    // ARMED, aber direkt ASCENT/EXPERIMENT, wenn SODS bzw. LO gefehlt hat.
    const bool flight_begins = StateMachine::isGround(previous) &&
                               !StateMachine::isGround(current);

    // 1. Motoren - ZUERST, damit die Flash-Schreibzugriffe unten keinen
    //    laufenden Motor treffen (sie sperren die Encoder-Interrupts).
    //    Laufende HDRM-Ablaeufe enden (z.B. STATE_RESET mitten im Ablauf).
    //    Stopp bei: TEST verlassen, Flugbeginn und jeder Rueckkehr nach
    //    PRE_LAUNCH - off() loest dabei auch die Sperre aus DESCENT, die
    //    Motoren laufen danach frei aus. Innerhalb des Flugs (EXPERIMENT ->
    //    ROBOT_ARM -> DESCENT) laufen die HDRM-Ablaeufe weiter.
    if (previous == MissionState::TEST || current == MissionState::PRE_LAUNCH ||
        flight_begins) {
        cancelHdrms();
        if (motor_  && motor_ready_)  motor_->off();
        if (motor2_ && motor2_ready_) motor2_->off();
        stopArm();
        Log.printf("INFO  [System]: Aktoren gestoppt (Zustand %s).\n",
                      StateMachine::toString(current));
    }

    // 2. Flugdaten - VOR dem Zustand speichern. Faellt der Strom dazwischen,
    //    startet der OBC im alten Zustand mit passenden Daten statt im neuen
    //    mit falschen.
    if (flight_begins) {
        flight_flags_ = 0;                       // neuer Flug: keine HDRM-Fahrt bisher
        persist_.saveFlightFlags(flight_flags_);
        hdrm_blind_ = 0;
        persist_.saveHdrmBlind(0);
    }
    if (current == MissionState::PRE_LAUNCH) {
        // Zurueck am Boden. Was jetzt noch anliegt, muss erst abfallen, bevor
        // es wieder einen Flug startet (siehe handleStateMachine).
        flight_flags_ = currentSignalBits();
        persist_.saveFlightFlags(flight_flags_);
        hdrm_blind_ = 0;
        persist_.saveHdrmBlind(0);
    }
    if (flight_begins || current == MissionState::PRE_LAUNCH ||
        current == MissionState::ASCENT || current == MissionState::EXPERIMENT) {
        last_checkpoint_s_ = 0;                  // neuer Zeitbezug (LO bzw. t0)
        persist_.saveCheckpoint(0);
    }
    // LO-Zeitpunkt fuer das Ende der SD-Aufzeichnung. Ohne LO-Signal (direkt
    // SOE) gilt t0 - ASCENT_MAX_MS: die Dateien schliessen eher frueher.
    if (flight_begins || current == MissionState::PRE_LAUNCH) {
        lo_known_       = false;
        sd_flight_done_ = false;
        lo_age_saved_   = 0xFFFF;
        persist_.clearLoAge();
        persist_.saveLoUnix(0);
    }
    if (current == MissionState::ASCENT ||
        (current == MissionState::EXPERIMENT && !lo_known_)) {
        lo_ms_    = current == MissionState::ASCENT ? now_ms : now_ms - timeline::ASCENT_MAX_MS;
        lo_known_ = true;
        // Uhrzeit bei LO - nur wenn die Uhr stimmen kann (Uplink bis LO).
        const uint32_t rtc = static_cast<uint32_t>(rtc_get());
        const uint32_t back_s = (now_ms - lo_ms_) / 1000;
        persist_.saveLoUnix(rtc >= TIME_MIN_VALID ? rtc - back_s : 0);
    }
    // Kameras: Sicherheits-Start (sie nehmen eigentlich selbst auf). Nie Stopp.
    if (current == MissionState::ARMED || current == MissionState::ASCENT ||
        current == MissionState::EXPERIMENT) {
        cameraSafetyStart(StateMachine::toString(current));
    }
    if (current == MissionState::DESCENT) {
        if (arm_flight_.active()) {
            Log.printf("WARN  [System]: DESCENT, aber die Flug-Trajektorie laeuft noch (Schritt %u) - "
                          "sie faehrt weiter bis in die Verstaupose, die HDRMs schliessen trotzdem.\n",
                          arm_flight_.step());
        }
        planDescent(now_ms);
    }
    // Flug-Schalter aus bei TEST und bei jeder Rueckkehr nach PRE_LAUNCH
    // (STATE_RESET, TEST_EXIT). Er wird als letzter Schritt vor dem Flug
    // gesetzt; nach jedem Bodendurchlauf muss er bewusst neu eingeschaltet
    // werden - sonst bliebe er beim Umbauen des Arms (mehr Gelenke) an.
    // Ein Neustart schaltet ihn NICHT aus (Stromzyklen auf der Rampe).
    if ((current == MissionState::TEST || current == MissionState::PRE_LAUNCH) &&
        arm_flight_enabled_) {
        setArmFlightEnable(false);
    }

    // 3. Zustand selbst
    persist_.saveState(static_cast<uint8_t>(current));
}

// ---------------------------------------------------------------------------
// Flugablauf
// ---------------------------------------------------------------------------

void System::handleFlight(uint32_t now_ms) {
    const MissionState state = state_machine_.getState();
    const uint32_t t = state_machine_.elapsed(now_ms);

    // HDRMs oeffnen. Der Start wird VOR der ersten Fahrt im EEPROM vermerkt
    // (die Motoren stehen dann noch). Danach versucht updateHdrm() es so oft,
    // bis der Encoder das Ziel meldet - mit Wackeln im Getriebespiel nach
    // jedem Fehlversuch. Erst wenn beide nachweislich offen sind
    // (FLIGHT_HDRM_OPEN_OK), geht es nach ROBOT_ARM.
    // Nach einem Neustart MITTEN im Oeffnen ist die Lage unbekannt (Encoder
    // zaehlt ab 0) - dann wird ab der aktuellen Position weiter geoeffnet und
    // nach HDRM_BLIND_MAX_ATTEMPTS als offen gewertet (siehe unten).
    if (state == MissionState::EXPERIMENT && t >= timeline::HDRM_OPEN_AT_MS &&
        !(flight_flags_ & FLIGHT_HDRM_OPENED) && !motorsRunning()) {
        flight_flags_ |= FLIGHT_HDRM_OPENED;
        persist_.saveFlightFlags(flight_flags_);
        Log.printf("INFO  [System]: t0+%lu ms - HDRMs oeffnen.\n",
                      static_cast<unsigned long>(t));
        startHdrms(now_ms, /*open=*/true);
    }

    // Neustart MITTEN im Oeffnen: Lage unbekannt - trotzdem weiter oeffnen
    // (Nutzer: "Hauptsache es geht auf und der Arm startet").
    if ((state == MissionState::EXPERIMENT || state == MissionState::ROBOT_ARM) &&
        (flight_flags_ & FLIGHT_HDRM_OPENED) && !(flight_flags_ & FLIGHT_HDRM_OPEN_OK) &&
        hdrm_[0].phase == HdrmCtl::Phase::IDLE && hdrm_[1].phase == HdrmCtl::Phase::IDLE &&
        !motorsRunning()) {
        Log.println("WARN  [System]: Neustart mitten im HDRM-Oeffnen - oeffne erneut ab der aktuellen Position.");
        startHdrms(now_ms, /*open=*/true, /*blind=*/true);
    }

    // HDRM-Ablaeufe: Versuch, Pruefung, Wackeln, Wiederholung.
    updateHdrm(0, now_ms);
    updateHdrm(1, now_ms);

    // Beide nachweislich offen: im EEPROM vermerken (Motoren stehen) - nach
    // einem Neustart weiss der OBC dann, dass der Arm fahren darf.
    if (!(flight_flags_ & FLIGHT_HDRM_OPEN_OK) && hdrm_[0].open && hdrm_[1].open &&
        hdrm_[0].phase == HdrmCtl::Phase::DONE && hdrm_[1].phase == HdrmCtl::Phase::DONE &&
        !motorsRunning()) {
        flight_flags_ |= FLIGHT_HDRM_OPEN_OK;
        persist_.saveFlightFlags(flight_flags_);
        persist_.saveHdrmBlind(hdrm_blind_);
        if (hdrm_blind_) {
            Log.printf("WARN  [System]: HDRM-Maske 0x%02X nur auf Zeit geoeffnet (kein Encoder) - "
                       "Arm-Trajektorie bricht ab, wenn der Arm %lu ms nicht vorankommt.\n",
                       hdrm_blind_, static_cast<unsigned long>(ARM_BLIND_STUCK_MS));
        }
        Log.println("INFO  [System]: Beide HDRMs offen (Encoder am Ziel) - Arm darf fahren.");
        sd_.eventf("HDRM_OFFEN", "beide HDRMs offen, Versuche %u / %u",
                   hdrm_[0].attempts, hdrm_[1].attempts);
    }

    if (state == MissionState::ROBOT_ARM || state == MissionState::DESCENT) armFlightStep(now_ms, state);

    // DESCENT: jeden Motor blockieren, sobald sein HDRM zu ist (oder es
    // nach einem Neustart nichts mehr zu tun gibt).
    if (state == MissionState::DESCENT) {
        MotorHAL* const motors[2] = { motor_, motor2_ };
        const bool ready[2]       = { motor_ready_, motor2_ready_ };
        for (uint8_t i = 0; i < 2; i++) {
            MotorHAL* m = motors[i];
            const HdrmCtl::Phase ph = hdrm_[i].phase;
            const bool finished = ph == HdrmCtl::Phase::IDLE ||
                                  (ph == HdrmCtl::Phase::DONE && !hdrm_[i].open);
            if (!ready[i] || !m || !finished || m->isBusy() || m->isLocked()) continue;
            m->lock();
            Log.printf("INFO  [System]: HDRM%u blockiert (alle Motor-Pins HIGH).\n", i + 1);
        }
    }
}

void System::startHdrms(uint32_t now_ms, bool open, bool blind) {
    MotorHAL* const motors[2] = { motor_, motor2_ };
    const bool ready[2]       = { motor_ready_, motor2_ready_ };
    const long delta = static_cast<long>(open ? timeline::HDRM_OPEN_DEG : timeline::HDRM_CLOSE_DEG) *
                       MotorHAL::COUNTS_PER_REV / 360;
    for (uint8_t i = 0; i < 2; i++) {
        HdrmCtl& h = hdrm_[i];
        h.open     = open;
        h.blind    = blind;
        h.attempts = 0;
        h.no_move  = 0;
        // HDRM 2 um HDRM_STAGGER_MS versetzt (Anlaufstrom).
        h.next_ms  = now_ms + (i ? timeline::HDRM_STAGGER_MS : 0);
        if (!ready[i] || !motors[i]) {
            // Ohne Motor gibt es nichts zu tun - darf den Arm aber nicht blockieren.
            h.phase = HdrmCtl::Phase::DONE;
            if (open) hdrm_blind_ |= static_cast<uint8_t>(1u << i);
            Log.printf("WARN  [System]: HDRM%u ohne Motor - gilt als %s, damit der Arm nicht blockiert.\n",
                       i + 1, open ? "offen" : "zu");
            continue;
        }
        if (!motors[i]->hasEncoder()) {
            h.phase = HdrmCtl::Phase::OPEN_LOOP;   // Start in updateHdrm()
            h.next_ms = 0;
            continue;
        }
        const long pos = motors[i]->getPosition();
        h.ref_pos = pos;
        if (open) {
            if (!blind) {
                hdrm_closed_pos_[i]   = pos;
                hdrm_closed_known_[i] = true;
            }
            h.target = pos + delta;
        } else {
            // Ziel "zu" = Position vor dem Oeffnen. Nach einem Neustart ist sie
            // unbekannt (Encoder zaehlt ab 0) - dann relativ wie bisher.
            h.target = hdrm_closed_known_[i] ? hdrm_closed_pos_[i] : pos + delta;
        }
        h.phase = HdrmCtl::Phase::WAIT;
    }
}

void System::cancelHdrms() {
    for (HdrmCtl& h : hdrm_) h.phase = HdrmCtl::Phase::IDLE;
}

void System::updateHdrm(uint8_t i, uint32_t now_ms) {
    HdrmCtl& h = hdrm_[i];
    MotorHAL* m = i ? motor2_ : motor_;
    if (!m || h.phase == HdrmCtl::Phase::IDLE || h.phase == HdrmCtl::Phase::DONE) return;
    uint32_t& on_since = i ? motor2_on_since_ms_ : motor_on_since_ms_;
    const char* what = h.open ? "oeffnen" : "schliessen";
    // Drehrichtung "oeffnen" (HDRM_OPEN_DEG < 0 = negative Counts).
    const long open_dir = timeline::HDRM_OPEN_DEG < 0 ? -1 : 1;
    const long dir      = h.open ? open_dir : -open_dir;

    auto finish = [&](const char* how) {
        h.phase = HdrmCtl::Phase::DONE;
        Log.printf("INFO  [System]: HDRM%u %s (%s, %u Versuch(e), Position %ld).\n",
                   i + 1, h.open ? "offen" : "zu", how, h.attempts, m->getPosition());
        sd_.eventf(h.open ? "HDRM_AUF" : "HDRM_ZU", "HDRM%u %s, %u Versuch(e), Position %ld, Ziel %ld",
                   i + 1, how, h.attempts, m->getPosition(), h.target);
    };

    switch (h.phase) {
        case HdrmCtl::Phase::WAIT:
            if (static_cast<int32_t>(now_ms - h.next_ms) < 0) return;
            h.attempts++;
            h.try_pos = m->getPosition();
            Log.printf("INFO  [System]: HDRM%u %s - Versuch %u (Position %ld, Ziel %ld%s).\n",
                       i + 1, what, h.attempts, h.try_pos, h.target, h.blind ? ", Lage unbekannt" : "");
            on_since = now_ms;
            m->moveTo(h.target);
            h.phase = HdrmCtl::Phase::MOVING;
            return;

        case HdrmCtl::Phase::MOVING: {
            if (m->isBusy()) return;
            const long pos = m->getPosition();
            // OFFEN: mindestens HDRM_OPEN_MIN_DEG in Oeffnungsrichtung gedreht
            // (weiter ist auch gut). ZU: nah genug an der Ausgangslage.
            bool done;
            if (h.open) {
                const long opened = open_dir * (pos - h.ref_pos);
                done = opened >= static_cast<long>(timeline::HDRM_OPEN_MIN_DEG) * MotorHAL::COUNTS_PER_REV / 360;
            } else if (h.blind || !hdrm_closed_known_[i]) {
                const long closed = -open_dir * (pos - h.ref_pos);
                done = closed >= static_cast<long>(-timeline::HDRM_OPEN_DEG - timeline::HDRM_CLOSE_TOL_DEG) *
                                 MotorHAL::COUNTS_PER_REV / 360;
            } else {
                done = labs(pos - h.target) <=
                       static_cast<long>(timeline::HDRM_CLOSE_TOL_DEG) * MotorHAL::COUNTS_PER_REV / 360;
            }
            if (done) { finish("Encoder am Ziel"); return; }

            // Lage unbekannt (Neustart mitten im Ablauf): Es kann schon fast
            // offen gewesen sein - nach HDRM_BLIND_MAX_ATTEMPTS gilt es als
            // offen, damit der Arm startet (Nutzer, 19.11.2026).
            if (h.blind && h.attempts >= HDRM_BLIND_MAX_ATTEMPTS) {
                Log.printf("WARN  [System]: HDRM%u nach Neustart %u Versuche - gilt als %s.\n",
                           i + 1, h.attempts, h.open ? "offen" : "zu");
                finish("angenommen nach Neustart");
                return;
            }

            // Encoder hat sich gar nicht bewegt? Mehrmals in Folge = Encoder
            // tot (oder Mechanik fest) - dann auf Zeit fahren.
            h.no_move = labs(pos - h.try_pos) < HDRM_NO_MOVE_COUNTS ? h.no_move + 1 : 0;
            if (h.no_move >= HDRM_ENCODER_DEAD_TRIES) {
                Log.printf("WARN  [System]: HDRM%u: %u Versuche ohne Encoder-Bewegung - fahre %lu ms auf Zeit.\n",
                           i + 1, h.no_move, static_cast<unsigned long>(HDRM_OPEN_LOOP_MS));
                h.phase = HdrmCtl::Phase::OPEN_LOOP;
                h.next_ms = 0;
                return;
            }

            // Nicht weit genug: im Getriebespiel wackeln, dann neuer Versuch.
            Log.printf("WARN  [System]: HDRM%u nicht %s (Position %ld, Ziel %ld) - wackeln und erneut.\n",
                       i + 1, h.open ? "offen" : "zu", pos, h.target);
            sd_.eventf("HDRM_FEHLVERSUCH", "HDRM%u %s Versuch %u, Position %ld, Ziel %ld",
                       i + 1, what, h.attempts, pos, h.target);
            on_since = now_ms;
            m->wiggle();
            h.phase = HdrmCtl::Phase::WIGGLE;
            return;
        }

        case HdrmCtl::Phase::WIGGLE: {
            if (m->isBusy()) return;
            uint32_t pause = HDRM_RETRY_PAUSE_MS * h.attempts;
            if (pause > HDRM_RETRY_PAUSE_MAX_MS) pause = HDRM_RETRY_PAUSE_MAX_MS;
            h.next_ms = now_ms + pause;
            h.phase   = HdrmCtl::Phase::WAIT;
            return;
        }

        case HdrmCtl::Phase::OPEN_LOOP:
            // Ohne (funktionierenden) Encoder: einmal mit fester PWM in die
            // richtige Richtung, HDRM_OPEN_LOOP_MS lang - dann gilt es als fertig.
            if (h.next_ms == 0) {
                h.attempts++;
                Log.printf("WARN  [System]: HDRM%u %s auf Zeit (%lu ms, ohne Encoder).\n",
                           i + 1, what, static_cast<unsigned long>(HDRM_OPEN_LOOP_MS));
                on_since = now_ms;
                m->on(static_cast<int16_t>(dir * HDRM_OPEN_LOOP_SPEED));
                h.next_ms = now_ms + HDRM_OPEN_LOOP_MS;
                if (h.next_ms == 0) h.next_ms = 1;
                return;
            }
            if (static_cast<int32_t>(now_ms - h.next_ms) < 0) return;
            m->off();
            if (h.open) hdrm_blind_ |= static_cast<uint8_t>(1u << i);   // ohne Encoder-Beweis
            finish("auf Zeit gefahren");
            return;

        default:
            return;
    }
}

void System::planDescent(uint32_t now_ms) {
    // Nur schliessen, was geoeffnet wurde - und nur einmal pro Flug. Ein
    // HDRM-Ablauf, der noch am Oeffnen ist, wird zum Schliessen umgestellt.
    // Danach blockiert handleFlight() beide Motoren.
    if (!(flight_flags_ & FLIGHT_HDRM_OPENED) || (flight_flags_ & FLIGHT_HDRM_CLOSED)) return;
    flight_flags_ |= FLIGHT_HDRM_CLOSED;
    persist_.saveFlightFlags(flight_flags_);
    Log.println("INFO  [System]: DESCENT - HDRMs schliessen.");
    if (motor_)  motor_->off();
    if (motor2_) motor2_->off();
    startHdrms(now_ms, /*open=*/false);
}

uint8_t System::currentSignalBits() const {
    if (!rexus_ready_ || !rexus_) return 0;
    uint8_t bits = 0;
    if (rexus_->readSODS()) bits |= FLIGHT_IGNORE_SODS;
    if (rexus_->readL0T())  bits |= FLIGHT_IGNORE_LO;
    if (rexus_->readSOE())  bits |= FLIGHT_IGNORE_SOE;
    return bits;
}

bool System::hdrmsOpenDone() const {
    // Nur wenn beide NACHWEISLICH offen sind - im EEPROM vermerkt (auch ueber
    // einen Neustart) oder in diesem Lauf vom HDRM-Ablauf bestaetigt.
    if (!(flight_flags_ & FLIGHT_HDRM_OPENED)) return false;
    if (flight_flags_ & FLIGHT_HDRM_OPEN_OK) return true;
    return hdrm_[0].open && hdrm_[1].open &&
           hdrm_[0].phase == HdrmCtl::Phase::DONE && hdrm_[1].phase == HdrmCtl::Phase::DONE;
}

void System::armFlightStep(uint32_t now_ms, MissionState state) {
    // Flug-Trajektorie des Roboterarms (ArmFlightPlayer, Tabelle im Flash).
    //  - Start nur in ROBOT_ARM und nur mit Freigabe: Flug-Schalter ODER
    //    gemessene Schwerelosigkeit (OBC- oder RCU-IMU). Bei einem Bodentest,
    //    der die REXUS-Signale bis ROBOT_ARM durchspielt, faehrt der Arm so
    //    nicht unter Schwerkraft los - solange der Schalter aus ist.
    //  - Gestartet wird hoechstens einmal pro Flug (FLIGHT_ARM_STARTED im
    //    EEPROM). Nach einem Neustart wird fortgesetzt, auch in DESCENT.
    //  - Probleme einzelner Gelenke brechen nicht ab (siehe ArmFlightPlayer).
    //  - Die Arm-Telemetrie (Gelenkwinkel, RCU-IMU, Link) laeuft unabhaengig
    //    davon ueber handleArmTelemetry() in Downlink und SD-Karte.
    if (!arm_ || !arm_ready_) return;
    if (flight_flags_ & FLIGHT_ARM_DONE) return;

    if (!arm_flight_.active() && !arm_flight_.done()) {
        if (flight_flags_ & FLIGHT_ARM_STARTED) {
            uint16_t saved = 0;
            const bool valid = persist_.loadArmStep(saved);
            if (!arm_flight_.resume(saved, valid, now_ms)) {
                if (!arm_flight_refused_logged_) {
                    arm_flight_refused_logged_ = true;
                    Log.println("WARN  [System]: Flug-Trajektorie kann nicht fortgesetzt werden "
                                   "(Tabelle nicht ok).");
                }
                return;
            }
        } else {
            if (state != MissionState::ROBOT_ARM) return;   // in DESCENT nie neu starten
            // Zweite Sicherung neben der Zustandsmaschine: nie mit einem HDRM,
            // das nicht nachweislich offen ist (Klappe zu = Arm faehrt dagegen).
            if (!(flight_flags_ & FLIGHT_HDRM_OPEN_OK)) return;
            if (!armFlightGateOpen(now_ms)) return;
            if (!arm_flight_.tableOk()) {
                if (!arm_flight_refused_logged_) {
                    arm_flight_refused_logged_ = true;
                    Log.println("WARN  [System]: Flug-Trajektorie freigegeben, aber keine gueltige "
                                   "Tabelle eingebaut - der Arm bleibt stehen.");
                }
                return;
            }
            if (!arm_flight_.start(*arm_, now_ms)) return;   // TX-Puffer voll: naechster Loop
            Log.printf("INFO  [System]: Flug-Trajektorie gestartet (Freigabe:%s%s%s).\n",
                          arm_flight_enabled_ ? " Flug-Schalter" : "",
                          ug_obc_.active(now_ms) ? " OBC-IMU" : "",
                          ug_rcu_.active(now_ms) ? " RCU-IMU" : "");
            flight_flags_ |= FLIGHT_ARM_STARTED;
            persist_.saveFlightFlags(flight_flags_);
            persist_.resetArmStep();
        }
    }

    arm_flight_.update(*arm_, now_ms);

    // HDRM nur "blind" offen (kein Encoder-Beweis): Haengt ein antwortendes
    // Gelenk ARM_BLIND_STUCK_MS lang hinter der Bahn, steht vermutlich die
    // Klappe im Weg - dann Trajektorie abbrechen und Arm anhalten. Bei
    // bestaetigt offenen HDRMs NIE (dort wartet/faehrt der Player wie gehabt).
    if (hdrm_blind_ && arm_flight_.active()) {
        const bool stuck = arm_flight_.holding() || arm_flight_.lagMask() != 0;
        if (!stuck) {
            arm_stuck_since_ms_ = 0;
        } else if (arm_stuck_since_ms_ == 0) {
            arm_stuck_since_ms_ = now_ms ? now_ms : 1;
        } else if (static_cast<int32_t>(now_ms - arm_stuck_since_ms_) >=
                   static_cast<int32_t>(ARM_BLIND_STUCK_MS)) {
            Log.printf("WARN  [System]: Arm kommt %lu ms nicht voran (Gelenk-Maske 0x%02X) und HDRM 0x%02X "
                       "war nur auf Zeit offen - Trajektorie ABGEBROCHEN, Arm gestoppt.\n",
                       static_cast<unsigned long>(ARM_BLIND_STUCK_MS), arm_flight_.lagMask(), hdrm_blind_);
            sd_.eventf("ARM_ABBRUCH", "Arm kommt nicht voran, HDRM 0x%02X ohne Encoder-Beweis, Schritt %u",
                       hdrm_blind_, arm_flight_.step());
            arm_flight_.cancel("Arm kommt nicht voran, HDRM nur auf Zeit offen");
            arm_->stopAll();
            arm_->inhibitAll();
            flight_flags_ |= FLIGHT_ARM_DONE;   // nicht wieder anlaufen (auch nach Neustart)
            persist_.saveFlightFlags(flight_flags_);
            arm_stuck_since_ms_ = 0;
            return;
        }
    }

    if (arm_flight_.done()) {
        flight_flags_ |= FLIGHT_ARM_DONE;
        persist_.saveFlightFlags(flight_flags_);
    }
}

bool System::armFlightGateOpen(uint32_t now_ms) const {
    return arm_flight_enabled_ || ug_obc_.active(now_ms) || ug_rcu_.active(now_ms);
}

uint8_t System::armFlightFlags(uint32_t now_ms) const {
    uint8_t f = 0;
    if (arm_flight_enabled_)               f |= DL_ARM_FLIGHT_SWITCH;
    if (ug_obc_.active(now_ms))            f |= DL_ARM_FLIGHT_UG_OBC;
    if (ug_rcu_.active(now_ms))            f |= DL_ARM_FLIGHT_UG_RCU;
    if (arm_flight_.tableOk())             f |= DL_ARM_FLIGHT_TABLE_OK;
    if (arm_flight_.resumed())             f |= DL_ARM_FLIGHT_RESUMED;
    if (arm_flight_.holding())             f |= DL_ARM_FLIGHT_HOLD;
    if (flight_flags_ & FLIGHT_ARM_STARTED) f |= DL_ARM_FLIGHT_STARTED;
    if (flight_flags_ & FLIGHT_ARM_DONE)    f |= DL_ARM_FLIGHT_DONE;
    return f;
}

void System::sendArmFlightStatus(uint32_t now_ms) {
    if (!downlink_ready_ || !downlink_) return;
    const ArmFlightTable& t = arm_flight_.table();
    downlink_->sendArmFlight(static_cast<uint8_t>(arm_flight_.phase()), armFlightFlags(now_ms),
                             arm_flight_.faultSticky(), arm_flight_.step(), arm_flight_.maxErrDeg(),
                             t.valid ? t.joints : 0, arm_flight_.faultLive(),
                             static_cast<uint8_t>(t.crc32 & 0xFF));
}

void System::setArmFlightEnable(bool enable) {
    arm_flight_enabled_ = enable;
    persist_.saveArmFlightEnable(enable);
    Log.printf("%s [System]: Flug-Schalter Roboterarm %s.\n", enable ? "WARN " : "INFO ",
                  enable ? "AN - in ROBOT_ARM faehrt der Arm sofort, auch ohne Schwerelosigkeit"
                         : "aus");
    if (downlink_ready_ && downlink_) sendArmFlightStatus(millis());
}

void System::updateCheckpoint(uint32_t now_ms) {
    if (!StateMachine::isTimed(state_machine_.getState())) return;
    if (motorsRunning()) return;   // Flash sperrt Interrupts - siehe persistent_state.hpp

    const uint32_t s = state_machine_.elapsed(now_ms) / 1000;
    const uint16_t seconds = s > 0xFFFF ? 0xFFFF : static_cast<uint16_t>(s);
    if (seconds == last_checkpoint_s_) return;
    last_checkpoint_s_ = seconds;
    persist_.saveCheckpoint(seconds);
    // Fortschritt der Flug-Trajektorie fuer ein Fortsetzen nach Neustart.
    // Hoechstens 1 s alt - resume() sucht ab hier RESUME_SEARCH_STEPS weit.
    if (arm_flight_.active()) persist_.saveArmStep(arm_flight_.step());
}

void System::updateSdFlightEnd(uint32_t now_ms) {
    if (!lo_known_ || StateMachine::isGround(state_machine_.getState())) return;
    const uint32_t since_lo = now_ms - lo_ms_;

    if (!sd_flight_done_ && since_lo >= timeline::SD_STOP_AFTER_LO_MS) {
        sd_flight_done_ = true;
        Log.printf("INFO  [System]: LO + %lu s - SD-Aufzeichnung endet, Dateien werden geschlossen "
                   "(vor dem Abschalten am Flugende).\n",
                   static_cast<unsigned long>(timeline::SD_STOP_AFTER_LO_MS / 1000));
        sd_.eventf("SD_ENDE", "LO + %lu s, Dateien werden geschlossen",
                   static_cast<unsigned long>(timeline::SD_STOP_AFTER_LO_MS / 1000));
        sd_.stopSession(true);
    }

    // Jede volle Sekunde sichern (bis 500 s - danach aendert sich nichts mehr).
    if (motorsRunning()) return;   // Flash sperrt Interrupts - siehe persistent_state.hpp
    const uint32_t cap = timeline::SD_STOP_AFTER_LO_MS / 1000;
    const uint16_t s = static_cast<uint16_t>(since_lo / 1000 > cap ? cap : since_lo / 1000);
    if (s == lo_age_saved_) return;
    lo_age_saved_ = s;
    persist_.saveLoAge(s);
}

bool System::commandAllowed(UplinkOpcode op) const {
    // STATE_RESET geht immer - reines Testwerkzeug, um aus jedem Zustand
    // zurueck nach PRE_LAUNCH zu kommen. Im Flug gibt es ohnehin keinen Uplink.
    if (op == UplinkOpcode::STATE_RESET) return true;

    switch (state_machine_.getState()) {
        // Ab LO: keinerlei Eingriff - kein Abbruch, kein Neustart, kein
        // vorzeitiges Schliessen. Das Experiment fliegt, wie es geplant ist.
        case MissionState::ASCENT:
        case MissionState::EXPERIMENT:
        case MissionState::ROBOT_ARM:
            return false;

        // Nach dem Experiment nur STATE_RESET (oben). MOTOR_OFF wuerde die
        // Motorsperre loesen und ist deshalb hier gesperrt.
        case MissionState::DESCENT:
            return false;

        // Rampe vor LO: Stopp-Kommandos ja, Motorfahrten nicht. Startabbruch
        // = STATE_RESET (oben).
        case MissionState::ARMED:
            return op == UplinkOpcode::MOTOR_OFF || op == UplinkOpcode::MOTOR2_OFF ||
                   op == UplinkOpcode::ARM_STOP || op == UplinkOpcode::ARM_INHIBIT ||
                   op == UplinkOpcode::FORCE_TARE || op == UplinkOpcode::CAMERA ||
                   op == UplinkOpcode::ARM_FLIGHT_ENABLE;   // nur ausschalten, siehe unten

        // Boden: alles; Motorfahrten prueft handleUplink() weiter auf TEST.
        case MissionState::PRE_LAUNCH:
        case MissionState::TEST:
            return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// Telecommands
// ---------------------------------------------------------------------------

void System::handleUplink(uint32_t now_ms) {
    if (!uplink_) return;

    UplinkCommand cmd;
    while (uplink_->poll(cmd)) {
        const UplinkOpcode op = static_cast<UplinkOpcode>(cmd.opcode);

        // Uhrzeit kommt periodisch vom Server - eigener Weg ohne EVENTS-Zeile
        // und ohne Warnung im Flug (siehe handleTimeSync).
        if (op == UplinkOpcode::TIME_SET_HI || op == UplinkOpcode::TIME_SET_LO) {
            handleTimeSync(cmd, now_ms);
            continue;
        }

        const bool allowed = commandAllowed(op);
        sd_.pushTelecommand(cmd.opcode, static_cast<int16_t>(cmd.arg), allowed);

        if (!allowed) {
            Log.printf("WARN  [System]: Telecommand 0x%02X abgewiesen - im Zustand %s "
                          "nicht zulaessig.\n",
                          cmd.opcode, StateMachine::toString(state_machine_.getState()));
            continue;
        }

        // System- und Sicherheitskommandos (Zustand pruefen die Funktionen selbst).
        switch (op) {
            case UplinkOpcode::TEST_ENTER:
                state_machine_.enterTest(now_ms);
                continue;
            case UplinkOpcode::TEST_EXIT:
                state_machine_.exitTest(now_ms);
                continue;
            case UplinkOpcode::STATE_RESET:
                state_machine_.resetToPreLaunch(now_ms);
                continue;

            case UplinkOpcode::ARM_FLIGHT_ENABLE: {
                // Einschalten nur in PRE_LAUNCH (letzter Schritt vor dem Flug),
                // ausschalten ueberall, wo das Kommando ankommt (Boden + ARMED).
                const bool enable = cmd.arg != 0;
                if (enable && state_machine_.getState() != MissionState::PRE_LAUNCH) {
                    Log.printf("WARN  [System]: ARM_FLIGHT_ENABLE an nur in PRE_LAUNCH - "
                                  "im Zustand %s abgewiesen.\n",
                                  StateMachine::toString(state_machine_.getState()));
                    continue;
                }
                setArmFlightEnable(enable);
                continue;
            }

            case UplinkOpcode::FORCE_TARE:
                // Nullen ist ein reiner SENSOR-Eingriff, kein Aktor - deshalb
                // ausserhalb der TEST-Sperre. Es bewegt nichts und laesst sich
                // durch ein erneutes Tarieren jederzeit korrigieren.
                //
                // ARG waehlt den Sensor: 0 = beide, 1 = Sensor 1, 2 = Sensor 2.
                // Der Abgleich startet nur und laeuft im Hintergrund weiter - der
                // Loop (Uplink, Motor-Watchdog, Telemetrie) wird nicht angehalten.
                if (cmd.arg == 0 || cmd.arg == 1) {
                    tareForceSensor(force1_, force1_ready_, "Kraftsensor 1");
                }
                if (cmd.arg == 0 || cmd.arg == 2) {
                    tareForceSensor(force2_, force2_ready_, "Kraftsensor 2");
                }
                if (cmd.arg < 0 || cmd.arg > 2) {
                    Log.printf("WARN  [System]: FORCE_TARE mit ungueltigem ARG %d "
                                  "(0=beide, 1=Sensor 1, 2=Sensor 2) - ignoriert.\n",
                                  cmd.arg);
                }
                continue;

            case UplinkOpcode::MOTOR_OFF:
                // Ausschalten ist ein SICHERHEITSkommando und deshalb in allen
                // Bodenzustaenden erlaubt, nicht nur in TEST (im Flug und in
                // DESCENT sperrt es commandAllowed()).
                Log.println("INFO  [System]: TC MOTOR_OFF");
                execMotorAction(motor_, motor_ready_, "MOTOR", MotorAction::OFF, 0, motor_on_since_ms_);
                continue;

            case UplinkOpcode::MOTOR2_OFF:
                // Gleiche Ausnahme wie MOTOR_OFF, fuer Motor 2.
                Log.println("INFO  [System]: TC MOTOR2_OFF");
                execMotorAction(motor2_, motor2_ready_, "MOTOR2", MotorAction::OFF, 0, motor2_on_since_ms_);
                continue;

            case UplinkOpcode::ARM_STOP:
            case UplinkOpcode::ARM_INHIBIT: {
                // Anhalten und Sperren sind SICHERHEITSkommandos wie MOTOR_OFF:
                // ausserhalb der TEST-Sperre. Gelenk 0 = alle.
                const bool stop = op == UplinkOpcode::ARM_STOP;
                const uint8_t node = armNode(cmd);
                Log.printf("INFO  [System]: TC %s Gelenk %u%s\n",
                              stop ? "ARM_STOP" : "ARM_INHIBIT", node, node == 0 ? " (alle)" : "");
                // Laufende Trajektorie zuerst beenden, sonst schickt der
                // Player im naechsten Takt schon wieder ein Ziel.
                if (node == 0 || arm_traj_.uses(node)) {
                    arm_traj_.cancel(stop ? "ARM_STOP" : "ARM_INHIBIT");
                }
                if (!arm_ || !arm_ready_) continue;
                if (node == 0) {
                    if (stop) arm_->stopAll(); else arm_->inhibitAll();
                } else if (node <= ARM_MAX_JOINTS) {
                    arm_->sendCommand(node, stop ? ArmMsg::STOP : ArmMsg::INHIBIT);
                }
                continue;
            }

            case UplinkOpcode::CAMERA: {
                // High-Byte = Kamera 1..4 (0 = alle), Low-Byte = CamAction.
                const uint8_t cam    = static_cast<uint8_t>((static_cast<uint16_t>(cmd.arg) >> 8) & 0xFF);
                const uint8_t action = static_cast<uint8_t>(static_cast<uint16_t>(cmd.arg) & 0xFF);
                if (cam > CAM_COUNT || action < 1 || action > 3) {
                    Log.printf("WARN  [System]: TC CAMERA mit ungueltigem ARG 0x%04X - ignoriert.\n",
                                  static_cast<uint16_t>(cmd.arg));
                    continue;
                }
                const CamAction a = static_cast<CamAction>(action);
                if (a == CamAction::STOP && !StateMachine::isGround(state_machine_.getState())) {
                    Log.println("WARN  [System]: TC CAMERA Stopp nur am Boden (PRE_LAUNCH/TEST) - abgewiesen.");
                    continue;
                }
                Log.printf("INFO  [System]: TC CAMERA %s Kamera %u%s\n",
                              a == CamAction::START ? "Start" : a == CamAction::STOP ? "Stopp" : "Abfrage",
                              cam, cam == 0 ? " (alle)" : "");
                if (!cam_ || !cam_ready_) continue;
                if (cam == 0) cam_->requestAll(a); else cam_->request(cam - 1, a);
                continue;
            }

            case UplinkOpcode::ARM_BLINK: {
                // Bewegt nichts - zur Zuordnung Node-ID <-> Gelenk am Aufbau.
                const uint8_t node = armNode(cmd);
                Log.printf("INFO  [System]: TC ARM_BLINK Gelenk %u\n", node);
                if (arm_ && arm_ready_ && node >= 1 && node <= ARM_MAX_JOINTS) {
                    arm_->sendCommand(node, ArmMsg::BLINK);
                }
                continue;
            }

            default:
                break;
        }

        // Alles Weitere greift auf Aktoren zu und ist nur im TEST-Zustand frei.
        if (!state_machine_.actuatorsUnlocked()) {
            Log.printf("WARN  [System]: Telecommand 0x%02X abgewiesen - "
                          "Zustand %s, Aktoren gesperrt (TEST_ENTER senden).\n",
                          cmd.opcode, StateMachine::toString(state_machine_.getState()));
            continue;
        }

        if (!handleMotorCommand(cmd) && !handleArmCommand(cmd)) {
            Log.printf("WARN  [System]: Unbekanntes Telecommand 0x%02X ignoriert.\n",
                          cmd.opcode);
        }
    }
}

void System::handleTimeSync(const UplinkCommand& cmd, uint32_t now_ms) {
    // Ab LO bleibt die Uhr, wie sie ist (dann gibt es auch keinen Uplink mehr).
    const MissionState state = state_machine_.getState();
    if (!StateMachine::isGround(state) && state != MissionState::ARMED) return;

    const uint16_t v = static_cast<uint16_t>(cmd.arg);
    if (static_cast<UplinkOpcode>(cmd.opcode) == UplinkOpcode::TIME_SET_HI) {
        time_hi_       = v;
        time_hi_ms_    = now_ms;
        time_hi_valid_ = true;
        return;
    }
    if (!time_hi_valid_ || now_ms - time_hi_ms_ > TIME_PAIR_MS) {
        Log.println("WARN  [System]: TIME_SET_LO ohne passendes TIME_SET_HI - ignoriert.");
        return;
    }
    time_hi_valid_ = false;

    const uint32_t t = (static_cast<uint32_t>(time_hi_) << 16) | v;
    if (t < TIME_MIN_VALID) {
        Log.printf("WARN  [System]: Uhrzeit per Uplink unplausibel (Unix %lu) - ignoriert.\n",
                   static_cast<unsigned long>(t));
        return;
    }
    const int32_t jump = static_cast<int32_t>(t - static_cast<uint32_t>(rtc_get()));
    const bool first = !time_from_uplink_;
    time_from_uplink_ = true;
    time_sync_ms_     = now_ms;

    char clock[24];
    SdLogger::formatClock(t, clock, sizeof(clock));
    if (jump > -TIME_TOLERANCE_S && jump < TIME_TOLERANCE_S) {
        if (first) Log.printf("INFO  [System]: Uhr stimmt mit dem Uplink ueberein (%s).\n", clock);
        return;
    }
    rtc_set(t);
    Log.printf("INFO  [System]: Uhr per Uplink gestellt: %s (Sprung %+ld s).\n", clock,
               static_cast<long>(jump));
    if (sd_.recording()) {
        sd_.eventf("UHRZEIT", "per Uplink gestellt auf %s, Sprung %+ld s", clock, static_cast<long>(jump));
    }
}

bool System::execMotorAction(MotorHAL* motor, bool ready, const char* label,
                             MotorAction action, int16_t arg, uint32_t& on_since_ms) {
    if (!ready || !motor) {
        Log.printf("WARN  [System]: %s-Telecommand ohne initialisierten Motor - ignoriert.\n", label);
        return true;   // bekanntes Kommando, nur keine Hardware
    }

    switch (action) {
        case MotorAction::ON:
            Log.printf("INFO  [System]: TC %s_ON (speed=%d)\n", label, arg);
            motor->on(arg);
            on_since_ms = millis();
            return true;
        case MotorAction::TURN:
            Log.printf("INFO  [System]: TC %s_TURN (%d Grad relativ)\n", label, arg);
            if (!motor->hasEncoder()) {
                Log.printf("WARN  [System]: %s_TURN ohne Encoder - ignoriert.\n", label);
                return true;
            }
            motor->turnBy(arg);
            // Der Watchdog gilt auch hier: Bleibt der Encoder stehen (Mechanik
            // fest, Kanal ab), erreicht update() sein Ziel nie.
            on_since_ms = millis();
            return true;
        case MotorAction::GOTO:
            Log.printf("INFO  [System]: TC %s_GOTO (%d Grad absolut)\n", label, arg);
            if (!motor->hasEncoder()) {
                Log.printf("WARN  [System]: %s_GOTO ohne Encoder - ignoriert.\n", label);
                return true;
            }
            motor->goTo(arg);
            on_since_ms = millis();
            return true;
        case MotorAction::OFF:
            Log.printf("INFO  [System]: TC %s_OFF\n", label);
            motor->off();
            return true;
        case MotorAction::ZERO:
            Log.printf("INFO  [System]: TC %s_ZERO - Encoder-Zaehler auf 0\n", label);
            motor->zeroPosition();
            return true;
    }
    return false;
}

bool System::handleMotorCommand(const UplinkCommand& cmd) {
    switch (static_cast<UplinkOpcode>(cmd.opcode)) {
        case UplinkOpcode::MOTOR_ON:
            return execMotorAction(motor_, motor_ready_, "MOTOR", MotorAction::ON, cmd.arg, motor_on_since_ms_);
        case UplinkOpcode::MOTOR_TURN:
            return execMotorAction(motor_, motor_ready_, "MOTOR", MotorAction::TURN, cmd.arg, motor_on_since_ms_);
        case UplinkOpcode::MOTOR_GOTO:
            return execMotorAction(motor_, motor_ready_, "MOTOR", MotorAction::GOTO, cmd.arg, motor_on_since_ms_);
        case UplinkOpcode::MOTOR_OFF:
            return execMotorAction(motor_, motor_ready_, "MOTOR", MotorAction::OFF, cmd.arg, motor_on_since_ms_);
        case UplinkOpcode::MOTOR_ZERO:
            return execMotorAction(motor_, motor_ready_, "MOTOR", MotorAction::ZERO, cmd.arg, motor_on_since_ms_);

        case UplinkOpcode::MOTOR2_ON:
            return execMotorAction(motor2_, motor2_ready_, "MOTOR2", MotorAction::ON, cmd.arg, motor2_on_since_ms_);
        case UplinkOpcode::MOTOR2_TURN:
            return execMotorAction(motor2_, motor2_ready_, "MOTOR2", MotorAction::TURN, cmd.arg, motor2_on_since_ms_);
        case UplinkOpcode::MOTOR2_GOTO:
            return execMotorAction(motor2_, motor2_ready_, "MOTOR2", MotorAction::GOTO, cmd.arg, motor2_on_since_ms_);
        case UplinkOpcode::MOTOR2_OFF:
            return execMotorAction(motor2_, motor2_ready_, "MOTOR2", MotorAction::OFF, cmd.arg, motor2_on_since_ms_);
        case UplinkOpcode::MOTOR2_ZERO:
            return execMotorAction(motor2_, motor2_ready_, "MOTOR2", MotorAction::ZERO, cmd.arg, motor2_on_since_ms_);
        default:
            return false;
    }
}

void System::checkMotorTimeout(MotorHAL* motor, bool ready, const char* label,
                               uint32_t on_since_ms, uint32_t now_ms) {
    if (!ready || !motor || !motor->isOn()) return;

    // VORZEICHENBEHAFTET vergleichen: now_ms ist der Zeitpunkt vom Loop-Anfang,
    // on_since_ms setzt execMotorAction() mit millis() SPAETER im selben Loop.
    // Dauerte der Loop bis dahin >= 1 ms (EEPROM-Schreiben der Flugflags,
    // Log-Ausgabe), war now_ms - on_since_ms "negativ" = ~4 Mrd. als uint32_t
    // - und jede gerade gestartete Fahrt wurde sofort wieder gestoppt
    // (Bodentest 19.11.2026: HDRM 2 oeffnete nie, keins schloss).
    if (static_cast<int32_t>(now_ms - on_since_ms) >= static_cast<int32_t>(MOTOR_ON_TIMEOUT_MS)) {
        Log.printf("WARN  [System]: %s-Laufzeit ueber %lu ms - "
                      "automatisch gestoppt. Erneut %s_ON senden.\n",
                      label, static_cast<unsigned long>(MOTOR_ON_TIMEOUT_MS), label);
        motor->off();
    }
}

void System::handleMotorTimeout(uint32_t now_ms) {
    // Ohne Positionsregelung endet eine Motorfahrt nicht mehr von selbst - der
    // Motor dreht, bis MOTOR_OFF kommt. Wenn ausgerechnet die Uplink-Strecke
    // der Prueflig ist, ist das am Tisch ein Risiko. Der Watchdog ist die
    // Rueckfallebene; MOTOR_ON_TIMEOUT_MS = 0 schaltet ihn ab.
    if (MOTOR_ON_TIMEOUT_MS == 0) return;

    checkMotorTimeout(motor_,  motor_ready_,  "MOTOR",  motor_on_since_ms_,  now_ms);
    checkMotorTimeout(motor2_, motor2_ready_, "MOTOR2", motor2_on_since_ms_, now_ms);
}

void System::printWelcomeBanner() {
    Log.println("\n");
    Log.println("╔═════════════════════════════════════════════════╗");
    Log.println("║             MAGGIE On-Board Computer            ║");
    Log.println("║     REXUS Program - Rocket Experiment System    ║");
    Log.println("║                     v 1.0                       ║");
    Log.println("╚═════════════════════════════════════════════════╝");
    Log.println("");
    Log.println("Built by MAGGIE Team on Teensy 4.1");
    Log.println("Copyright 2026 - All Rights Reserved");
    Log.println("");
}
