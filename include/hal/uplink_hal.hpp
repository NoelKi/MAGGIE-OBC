#pragma once

#include <cstdint>
#include <cstddef>
#include <Arduino.h>

/**
 * @file uplink_hal.hpp
 * @brief MAGGIE Uplink Telecommand (UART, Empfang)
 *
 * Empfängt Telecommands über die RX-Hälfte des Downlink-UART
 * (Teensy 4.1: Serial4, Pin 16 RX). Der Server verpackt das Kommando als
 * SDC-Nutzlast in ein RXSM-Telecommand; das RXSM (Test-/Service-Modul) reicht
 * NUR die Nutzbytes über die UART an den OBC weiter. Der OBC muss das
 * 24-Byte-RXSM-Format daher nicht kennen - er parst nur das kompakte 6-Byte-
 * Command-Frame:
 *
 *  Idx | Feld    | Bytes | Beschreibung
 *  ----+---------+-------+---------------------------------------------
 *   0  | START   |  1    | UL_START (0x7E)
 *   1  | OPCODE  |  1    | UplinkOpcode
 *  2-3 | ARG     |  2    | int16 big-endian (MOTOR_ON: Speed -255..+255,
 *      |         |       | MOTOR_TURN: Drehwinkel in Grad)
 *   4  | CRC     |  1    | CRC-8 (poly 0x07) über Bytes 1..3
 *   5  | END     |  1    | UL_END (0x7F)
 *
 * Frame-Größe 6 Bytes -> passt in die max. 15 SDC-Nutzbytes.
 * CRC-8-Polynom identisch zum Downlink (telemetry_hal.cpp).
 */

static constexpr uint8_t UL_START = 0x7E;
static constexpr uint8_t UL_END   = 0x7F;
static constexpr uint8_t UPLINK_FRAME_SIZE = 6;

/**
 * @brief Telecommand-Opcodes.
 *
 * Die Werte gehen über die Leitung und sind FEST - beim Erweitern nur neue
 * Werte vergeben. Gegenstücke: MAGGIE_SERVER/app/routes/command.py.
 *
 * 0x0x = Motor/HDRM (nur im TEST-Zustand ausgeführt, siehe StateMachine)
 * 0x1x = System/Zustandsmaschine
 * 0x2x = Sensoren
 * 0x3x = Roboterarm (an die RCU weitergereicht, siehe arm_hal.hpp)
 *
 * ARG der Arm-Kommandos: High-Byte = Gelenk (Node-ID 1..ARM_MAX_JOINTS),
 * Low-Byte = Wert (siehe je Opcode). Gelenk 0 heisst "alle" und ist nur bei
 * STOP und INHIBIT erlaubt - also nur in die sichere Richtung.
 */
enum class UplinkOpcode : uint8_t {
    MOTOR_OFF       = 0x00,   ///< Motor ausschalten
    MOTOR_ON        = 0x01,   ///< Motor drehen; ARG = Speed -255..+255 (0 = Default)

    // 0x02..0x04 stillgelegt: MOTOR_HALF_TURN / HALF_TURN_FWD / HALF_TURN_REV.
    // Die Positionsregelung ist entfallen, der Encoder ist nur noch Sensor.
    // Werte NICHT neu vergeben - aeltere Server-/Simulatorstaende senden sie
    // moeglicherweise noch.

    MOTOR_ZERO      = 0x05,   ///< Encoder-Zaehler auf 0 setzen (stoppt den Motor)
    MOTOR_TURN      = 0x06,   ///< Drehung um ARG Grad RELATIV, stoppt am Ziel
    MOTOR_GOTO      = 0x07,   ///< Fahrt auf ARG Grad ABSOLUT (bezogen auf die Encoder-Null)

    // Motor 2 - baugleich zu Motor 1, eigene Opcodes statt eines Motor-Index
    // im ARG: ARG traegt bei ON/TURN/GOTO bereits Speed/Winkel, fuer eine
    // zusaetzliche Motorauswahl ist im 6-Byte-Frame kein Platz mehr.
    MOTOR2_OFF      = 0x08,   ///< Motor 2 ausschalten
    MOTOR2_ON       = 0x09,   ///< Motor 2 drehen; ARG = Speed -255..+255 (0 = Default)
    MOTOR2_ZERO     = 0x0A,   ///< Motor 2 Encoder-Zaehler auf 0 setzen (stoppt den Motor)
    MOTOR2_TURN     = 0x0B,   ///< Motor 2 Drehung um ARG Grad RELATIV, stoppt am Ziel
    MOTOR2_GOTO     = 0x0C,   ///< Motor 2 Fahrt auf ARG Grad ABSOLUT (bezogen auf die Encoder-Null)

    TEST_ENTER      = 0x10,   ///< Bodentest-Modus betreten (nur aus PRE_LAUNCH)
    TEST_EXIT       = 0x11,   ///< Bodentest-Modus verlassen -> PRE_LAUNCH
    STATE_RESET     = 0x12,   ///< zurueck nach PRE_LAUNCH, aus jedem Zustand (Testwerkzeug)
    /// Flug-Schalter des Roboterarms. ARG 1 = an (nur in PRE_LAUNCH), 0 = aus
    /// (in allen Bodenzustaenden und ARMED). An = die Flug-Trajektorie startet
    /// in ROBOT_ARM sofort, aus = erst, wenn die IMU Schwerelosigkeit misst.
    /// TEST_ENTER schaltet ihn automatisch aus. Gespeichert im EEPROM.
    ARM_FLIGHT_ENABLE = 0x13,
    /// Uhr des OBC stellen. ARG = obere (HI) bzw. untere (LO) 16 Bit der
    /// Uhrzeit in s seit 1970 (Ortszeit der Bodenstation, wie beim Flashen).
    /// Der Server sendet beide von selbst in EINEM RXSM-Telecommand (alle
    /// TIME_SYNC_S, siehe command.py), HI zuerst; LO stellt die Uhr, wenn HI
    /// hoechstens 2 s vorher kam. PRE_LAUNCH, TEST, ARMED - ab LO ignoriert.
    /// Kommt nicht in EVENTS.csv (zu haeufig), nur ein Neustellen (UHRZEIT).
    TIME_SET_HI = 0x14,
    TIME_SET_LO = 0x15,
    // 0x1F = frueher ABORT (entfernt, STATE_RESET macht dasselbe) - nicht neu vergeben.

    /// Kraftsensor nullen (Zellen muessen frei sein).
    /// ARG: 0 = beide, 1 = Kraftsensor 1, 2 = Kraftsensor 2.
    FORCE_TARE      = 0x20,

    /// Gelenk sofort anhalten (ICD STOP). Sicherheitskommando wie MOTOR_OFF:
    /// in allen Bodenzustaenden und in ARMED. Gelenk 0 = alle.
    ARM_STOP         = 0x30,
    /// Gelenk sperren (ICD INHIBIT, Fahrbefehle werden ignoriert).
    /// Erlaubt wie ARM_STOP. Gelenk 0 = alle.
    ARM_INHIBIT      = 0x31,
    /// Gelenk freigeben (ICD RELEASE) - Voraussetzung fuer ARM_JOG. Nur TEST.
    ARM_RELEASE      = 0x32,
    /// Gelenk relativ drehen (ICD STEPPER_MOVE_REL). Low-Byte = int8 Grad,
    /// begrenzt auf +-ARM_JOG_MAX_DEG (system.hpp). Nur TEST.
    ARM_JOG          = 0x33,
    /// Geschwindigkeit setzen (ICD STEPPER_SET_VELOCITY). Low-Byte = uint8
    /// Grad/s (1..255), Beschleunigung = derselbe Wert pro s. Nur TEST.
    ARM_SET_VELOCITY = 0x34,
    /// LED des Gelenks blinken lassen (ICD BLINK) - zur Zuordnung Node-ID zu
    /// Gelenk. Bewegt nichts, deshalb in allen Bodenzustaenden.
    ARM_BLINK        = 0x35,
    /// Trajektorientest an 1-2 Gelenken: spielt arm_test_trajectory.hpp
    /// relativ zum aktuellen Winkel ab (+-30 Grad, Ende = Start), siehe
    /// ArmTrajPlayer. High-Byte = Gelenk fuer Spalte 1, Low-Byte = Gelenk
    /// fuer Spalte 2 (0 = nur eines). Nur TEST.
    /// Abbruch: ARM_STOP / ARM_INHIBIT, TEST verlassen.
    ARM_TRAJ_TEST    = 0x36,

    /// Kamera (RunCam, camera_hal.hpp). High-Byte = Kamera 1..4 (0 = alle),
    /// Low-Byte = CamAction: 1 START_RECORDING, 2 STOP_RECORDING, 3 Abfrage.
    /// Bewegt nichts. PRE_LAUNCH/TEST: alles, ARMED: nur Start und Abfrage
    /// (auf der Rampe nie eine Aufnahme stoppen).
    CAMERA           = 0x40,
};

struct UplinkCommand {
    uint8_t opcode = 0;
    int16_t arg    = 0;
    bool    valid  = false;
};

class UplinkReceiver {
public:
    /**
     * @brief Constructor
     * @param serial Hardware serial port des Uplinks (gemeinsam mit dem
     *               Downlink, z.B. Serial4). serial.begin() wird NICHT
     *               aufgerufen - der Downlink hat den Port bereits geöffnet.
     */
    explicit UplinkReceiver(HardwareSerial& serial);

    /**
     * @brief UART pollen und ein evtl. vollständiges Kommando liefern.
     * @param cmd wird gefüllt, wenn ein gültiges Frame empfangen wurde
     * @return true, wenn ein gültiges Kommando in cmd steht
     */
    bool poll(UplinkCommand& cmd);

    // -----------------------------------------------------------------------
    // Empfangsstatistik - geht per SYS/UPLINK in den Downlink.
    // Einzige Moeglichkeit, am Boden zu unterscheiden, ob ein Telecommand gar
    // nicht ankommt (rxBytes bleibt stehen) oder nur nicht geparst wird
    // (rxBytes steigt, framesOk nicht).
    // -----------------------------------------------------------------------
    uint32_t rxBytes()   const { return rx_bytes_; }    ///< Bytes auf der RX-Leitung
    uint16_t framesOk()  const { return frames_ok_; }   ///< gueltige Command-Frames
    uint16_t framesBad() const { return frames_bad_; }  ///< verworfene Kandidaten
    uint8_t  lastOpcode() const { return last_opcode_; }///< zuletzt akzeptierter Opcode

    /// Pause, ab der die naechsten Bytes als neuer Burst gelten.
    static constexpr uint32_t BURST_GAP_MS = 50;

    /**
     * @brief Erste Bytes des zuletzt empfangenen Bursts.
     *
     * Zeigt die KOPFbytes des Pakets so, wie sie wirklich an der UART
     * ankamen - erwartet waere EB 90 A5 <mcnt> <dest/len> 7E <opcode> 00.
     */
    const uint8_t* burstBytes() const { return burst_; }
    uint8_t        burstLen()   const { return burst_len_; }

private:
    HardwareSerial& serial_;
    uint8_t buf_[UPLINK_FRAME_SIZE];
    uint8_t len_ = 0;

    static constexpr uint8_t BURST_CAPTURE = 8;
    uint8_t  burst_[BURST_CAPTURE] = {};
    uint8_t  burst_len_    = 0;
    uint32_t last_byte_ms_ = 0;

    uint32_t rx_bytes_    = 0;
    uint16_t frames_ok_   = 0;
    uint16_t frames_bad_  = 0;
    uint8_t  last_opcode_ = 0xFF;

    /// Nach einem ungültigen Frame-Kandidaten auf den nächsten Startmarker
    /// im bereits gelesenen Puffer aufsetzen (siehe uplink_hal.cpp).
    void resync();

    /// CRC-8, polynomial 0x07, init 0x00 (identisch zum Downlink)
    static uint8_t crc8(const uint8_t* data, size_t len);
};
