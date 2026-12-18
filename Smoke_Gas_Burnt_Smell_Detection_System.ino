/*
  Sensors:
    MQ2   -> A0  (Smoke)
    MQ5   -> A1  (Gas leakage)
    ZP101 -> D12 (HIGH = burnt smell detected)

  Display:
    20x4 I2C LCD -> A4 SDA, A5 SCL

  GSM:
    SIM800L via SoftwareSerial
    SIM800L TX -> D2  (Arduino RX)
    SIM800L RX <- D3  (Arduino TX)

  Keypad:
    4x4 matrix keypad -> D4-D11

  Alarm:
    KY-006 passive buzzer -> D13

  DFPlayer Mini:
    DFPlayer TX -> D0 / Arduino RX
    DFPlayer RX <- D1 / Arduino TX
    Uses Arduino hardware Serial.

  IMPORTANT:
    Disconnect DFPlayer from D0/D1 before uploading firmware.
    Reconnect after upload.
    Do not use Serial.print() debugging because Serial is dedicated to DFPlayer.

  Keypad:
    0-9 = enter GSM number
    *   = save GSM number
    #   = cancel/exit GSM number entry
    A   = enter/change GSM number
    B   = calibrate MQ2
    C   = calibrate MQ5
    D   = silence buzzer for current alarm event

  SD Card MP3 Files:
    /MP3/0001.mp3 = Smoke warning
    /MP3/0002.mp3 = Gas leakage warning
    /MP3/0003.mp3 = Burnt smell warning
*/

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Keypad.h>
#include <SoftwareSerial.h>
#include <EEPROM.h>
#include <DFRobotDFPlayerMini.h>

// ============================================================
// PIN ASSIGNMENTS
// ============================================================

const uint8_t MQ2_PIN = A0;
const uint8_t MQ5_PIN = A1;

const uint8_t GSM_RX_PIN = 2;  // Arduino RX <- SIM800L TX
const uint8_t GSM_TX_PIN = 3;  // Arduino TX -> SIM800L RX

const uint8_t ZP101_PIN = 12;
const uint8_t BUZZER_PIN = 13;

// ============================================================
// LCD
// ============================================================


LiquidCrystal_I2C lcd(0x27, 20, 4);

// ============================================================
// KEYPAD
// ============================================================

const byte ROWS = 4;
const byte COLS = 4;

char keys[ROWS][COLS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};

// D4-D7 = rows, D8-D11 = columns.
byte rowPins[ROWS] = {4, 5, 6, 7};
byte colPins[COLS] = {8, 9, 10, 11};

Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

// ============================================================
// SERIAL DEVICES
// ============================================================

SoftwareSerial gsmSerial(GSM_RX_PIN, GSM_TX_PIN);
DFRobotDFPlayerMini dfPlayer;

// ============================================================
// CONFIGURATION
// ============================================================

const unsigned long MQ_WARMUP_MS = 10UL * 60UL * 1000UL; // 10 minutes
const unsigned long BUZZER_DURATION_MS = 10UL * 1000UL;  // 10 seconds
const unsigned long CALL_DELAY_MS = 60UL * 1000UL;       // 1 minute after SMS
const unsigned long ZP101_CONFIRM_MS = 750UL;

const unsigned long LCD_REFRESH_MS = 500UL;
const unsigned long SENSOR_SAMPLE_MS = 250UL;
const unsigned long GSM_RESPONSE_TIMEOUT_MS = 5000UL;
const unsigned long CALL_SETUP_TIMEOUT_MS = 45000UL;
const unsigned long CALL_RETRY_DELAY_MS = 30000UL;   // 30 s between unanswered call retries
const uint8_t SMS_SEND_RETRIES = 3;                  // up to 3 SMS attempts
const unsigned long SMS_RETRY_DELAY_MS = 3000UL;     // 3 s between SMS attempts
const unsigned long GSM_RECOVERY_INTERVAL_MS = 30000UL; // retry modem recovery every 30 s
const unsigned long CLCC_CHECK_INTERVAL_MS = 1000UL;    // verify call state every 1 s
const unsigned long CLCC_RESPONSE_TIMEOUT_MS = 1500UL;  // AT+CLCC response window

// Warning recording durations with a small end margin.
const unsigned long MP3_SMOKE_DURATION_MS = 6500UL;  // 0001.mp3 ~6 s
const unsigned long MP3_GAS_DURATION_MS   = 7500UL;  // 0002.mp3 ~7 s
const unsigned long MP3_BURNT_DURATION_MS = 7500UL;  // 0003.mp3 ~7 s

// KY-006 / HW-508 passive buzzer settings.
const unsigned int BUZZER_LOW_FREQUENCY_HZ = 2000;
const unsigned int BUZZER_HIGH_FREQUENCY_HZ = 4000;
const unsigned long BUZZER_TONE_INTERVAL_MS = 500UL;

// Calibration
const uint16_t CALIBRATION_SAMPLES = 100;
const unsigned long CALIBRATION_SAMPLE_INTERVAL_MS = 50UL;

// MQ2/MQ5 stability and alarm sensitivity settings.
const float MQ2_THRESHOLD_PERCENT = 0.50f;
const float MQ5_THRESHOLD_PERCENT = 0.50f;

const int MQ2_MIN_MARGIN = 80;
const int MQ5_MIN_MARGIN = 80;

const int MQ2_HYSTERESIS = 20;
const int MQ5_HYSTERESIS = 20;

const unsigned long MQ_CONFIRM_MS = 5000UL;      // 5 s persistence
const unsigned long MQ_CAL_LOCKOUT_MS = 15000UL; // 15 s after calibration

// EEPROM
const uint32_t EEPROM_MAGIC = 0x4A495431UL; 
const uint32_t EEPROM_MAGIC_V2 = 0x4A495432UL; 

struct StoredSettings {
  uint32_t magic;
  char phoneNumber[20];
  uint16_t mq2Baseline;
  uint16_t mq5Baseline;
  uint16_t checksum;
};

// Keep the old record layout for automatic migration.
struct StoredSettingsV2 {
  uint32_t magic;
  char phoneNumber[20];
  uint16_t mq2Baseline;
  uint16_t mq5Baseline;
  uint16_t checksum;
  char phoneNumber2[20];
  uint16_t checksum2;
};
StoredSettingsV2 settings;

// ============================================================
// SYSTEM STATES
// ============================================================

enum AlarmState {
  ALARM_IDLE,
  ALARM_BUZZER,
  ALARM_SMS,
  ALARM_WAIT_CALL,
  ALARM_CALLING,
  ALARM_IN_CALL,
  ALARM_COMPLETE
};

enum ClccResult {
  CLCC_UNKNOWN,
  CLCC_ACTIVE,
  CLCC_DIALING,
  CLCC_ALERTING,
  CLCC_ENDED
};

AlarmState alarmState = ALARM_IDLE;

bool phoneEntryMode = false;
uint8_t phoneEntrySlot = 0; // 0 = first number, 1 = second number
uint8_t callSlot = 0;       // next/current call destination
char phoneBuffer[18];
uint8_t phoneBufferIndex = 0;

bool warmupComplete = false;
unsigned long warmupStartMillis = 0;

int mq2Raw = 0;
int mq5Raw = 0;

bool smokeDetected = false;
bool gasDetected = false;
bool burntDetected = false;

bool mq2AboveThreshold = false;
bool mq5AboveThreshold = false;
unsigned long mq2AboveSince = 0;
unsigned long mq5AboveSince = 0;
unsigned long mq2CalibrationLockoutUntil = 0;
unsigned long mq5CalibrationLockoutUntil = 0;

bool zp101RawHigh = false;
unsigned long zp101HighSince = 0;

bool alarmSilenced = false;
bool buzzerRunning = false;
unsigned long buzzerStartMillis = 0;
unsigned long buzzerToneChangeMillis = 0;
bool buzzerHighTone = false;

unsigned long alarmEventStartMillis = 0;
unsigned long smsSentMillis = 0;

unsigned long lastSensorSampleMillis = 0;
unsigned long lastLcdRefreshMillis = 0;

bool gsmReady = false;
bool gsmCallActive = false;
bool gsmCallAnswered = false;

unsigned long callStartMillis = 0;
unsigned long nextCallAttemptMillis = 0;
unsigned long lastGsmRecoveryAttemptMillis = 0;
unsigned long lastClccCheckMillis = 0;

// DFPlayer cycling
uint8_t playbackTrack = 0;
unsigned long playbackTrackStarted = 0;

// ============================================================
// EEPROM HELPERS
// ============================================================

// V1 checksum and layout are retained for migration.
uint16_t checksumBytes(const uint8_t *data, size_t length) {
  uint16_t sum = 0;
  for (size_t i = 0; i < length; ++i) sum = (uint16_t)(sum + data[i]);
  return sum;
}

// Accept Nigerian mobile numbers in local or international format.
// Keypad entry is numeric-only; +234 may also exist in migrated EEPROM data.
bool formatNigeriaPhone(const char *source, char *output, size_t outputSize) {
  if (!source || outputSize < 15) return false;
  size_t len = strnlen(source, 20);
  const char *national = nullptr;
  if (len == 11 && source[0] == '0') national = source + 1;
  else if (len == 13 && strncmp(source, "234", 3) == 0) national = source + 3;
  else if (len == 14 && strncmp(source, "+234", 4) == 0) national = source + 4;
  else return false;
  // Nigerian mobile national significant number is ten digits, starting 7, 8 or 9.
  if (national[0] != '7' && national[0] != '8' && national[0] != '9') return false;
  for (uint8_t i = 0; i < 10; ++i) {
    if (national[i] < '0' || national[i] > '9') return false;
  }
  if (national[10] != '\0') return false;
  output[0] = '+';
  memcpy(output + 1, "234", 3);
  memcpy(output + 4, national, 10);
  output[14] = '\0';
  return true;
}

bool validPhone(const char *number, size_t capacity) {
  (void)capacity;
  char normalized[15];
  return formatNigeriaPhone(number, normalized, sizeof(normalized));
}

bool hasPhone(uint8_t slot) {
  return slot == 0 ? validPhone(settings.phoneNumber, sizeof(settings.phoneNumber))
                   : validPhone(settings.phoneNumber2, sizeof(settings.phoneNumber2));
}

bool hasSavedPhoneNumber() { return hasPhone(0) || hasPhone(1); }

const char *phoneForSlot(uint8_t slot) {
  return slot == 0 ? settings.phoneNumber : settings.phoneNumber2;
}

void saveSettings() {
  settings.magic = EEPROM_MAGIC_V2;
  settings.phoneNumber[sizeof(settings.phoneNumber)-1] = '\0';
  settings.phoneNumber2[sizeof(settings.phoneNumber2)-1] = '\0';
  settings.checksum = 0;
  settings.checksum2 = 0;
  // A single checksum over all fields except the final checksum2.
  settings.checksum2 = checksumBytes((const uint8_t *)&settings,
                                    sizeof(settings) - sizeof(settings.checksum2));
  EEPROM.put(0, settings);
}

bool loadSettings() {
  uint32_t magic;
  EEPROM.get(0, magic);
  if (magic == EEPROM_MAGIC_V2) {
    EEPROM.get(0, settings);
    uint16_t saved = settings.checksum2;
    settings.checksum2 = 0;
    uint16_t expected = checksumBytes((const uint8_t *)&settings,
                                       sizeof(settings) - sizeof(settings.checksum2));
    settings.checksum2 = saved;
    if (saved == expected) return true;
    return false;
  }
  if (magic == EEPROM_MAGIC) {
    StoredSettings old;
    EEPROM.get(0, old);
    uint16_t saved = old.checksum;
    old.checksum = 0;
    if (saved != checksumBytes((const uint8_t *)&old,
                               sizeof(old) - sizeof(old.checksum))) return false;
    memset(&settings, 0, sizeof(settings));
    memcpy(settings.phoneNumber, old.phoneNumber, sizeof(old.phoneNumber));
    settings.phoneNumber[sizeof(settings.phoneNumber)-1] = '\0';
    settings.mq2Baseline = old.mq2Baseline;
    settings.mq5Baseline = old.mq5Baseline;
    saveSettings();
    return true;
  }
  return false;
}

// ============================================================
// LCD HELPERS
// ============================================================

void clearLine(uint8_t row) {
  lcd.setCursor(0, row);
  lcd.print(F("                    "));
}


void showTemporaryMessage(const __FlashStringHelper *line1,
                          const __FlashStringHelper *line2 = nullptr,
                          const __FlashStringHelper *line3 = nullptr,
                          const __FlashStringHelper *line4 = nullptr,
                          unsigned long durationMs = 1500UL) {
  lcd.clear();

  if (line1 != nullptr) {
    lcd.setCursor(0, 0);
    lcd.print(line1);
  }
  if (line2 != nullptr) {
    lcd.setCursor(0, 1);
    lcd.print(line2);
  }
  if (line3 != nullptr) {
    lcd.setCursor(0, 2);
    lcd.print(line3);
  }
  if (line4 != nullptr) {
    lcd.setCursor(0, 3);
    lcd.print(line4);
  }

  // Short temporary screen only. This is deliberately small and is not
  // used for alarm timing or sensor warm-up.
  unsigned long started = millis();
  while (millis() - started < durationMs) {
    while (gsmSerial.available()) {
      gsmSerial.read();
    }
  }
}

void showPhoneEntryScreen() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(phoneEntrySlot == 0 ? F("Enter GSM number 1") : F("Enter GSM number 2"));

  lcd.setCursor(0, 1);
  lcd.print(phoneBuffer);

  lcd.setCursor(0, 2);
  lcd.print(F("*=SAVE   #=EXIT"));

  lcd.setCursor(0, 3);
  lcd.print(F("0-9 digits only"));
}

void updateWarmupDisplay() {
  unsigned long elapsed = millis() - warmupStartMillis;
  unsigned long remaining = (elapsed >= MQ_WARMUP_MS) ? 0 : MQ_WARMUP_MS - elapsed;

  unsigned long totalSeconds = remaining / 1000UL;
  uint8_t minutes = totalSeconds / 60UL;
  uint8_t seconds = totalSeconds % 60UL;

  lcd.setCursor(0, 0);
  lcd.print(F(" Sensor Warm-up     "));

  lcd.setCursor(0, 1);
  lcd.print(F(" MQ2/MQ5 Heating    "));

  lcd.setCursor(0, 2);
  lcd.print(F(" Time Left: "));
  if (minutes < 10) lcd.print('0');
  lcd.print(minutes);
  lcd.print(':');
  if (seconds < 10) lcd.print('0');
  lcd.print(seconds);
  lcd.print(F("    "));

  lcd.setCursor(0, 3);
  if (burntDetected) {
    lcd.print(F(" Burnt: DETECTED    "));
  } else {
    lcd.print(F(" Alarm: WARMING UP  "));
  }
}

const __FlashStringHelper* alarmStatusText() {
  if (alarmSilenced && alarmState != ALARM_IDLE) {
    return F("SILENCED");
  }

  switch (alarmState) {
    case ALARM_IDLE:      return F("READY");
    case ALARM_BUZZER:    return F("BUZZER");
    case ALARM_SMS:       return F("SMS");
    case ALARM_WAIT_CALL: return F("CALL WAIT");
    case ALARM_CALLING:   return F("CALLING");
    case ALARM_IN_CALL:   return F("IN CALL");
    case ALARM_COMPLETE:  return F("MONITORING");
    default:              return F("READY");
  }
}

void updateNormalDisplay() {
  // Clear and rewrite each LCD row independently.
  // This prevents characters from overflowing past column 19
  // and wrapping into another HD44780 display-memory row.

  clearLine(0);
  lcd.setCursor(0, 0);
  lcd.print(F("Smoke : "));
  lcd.print(smokeDetected ? F("DETECTED") : F("NORMAL"));

  clearLine(1);
  lcd.setCursor(0, 1);
  lcd.print(F("Gas   : "));
  lcd.print(gasDetected ? F("DETECTED") : F("NORMAL"));

  clearLine(2);
  lcd.setCursor(0, 2);
  lcd.print(F("Burnt : "));
  lcd.print(burntDetected ? F("DETECTED") : F("NORMAL"));

  clearLine(3);
  lcd.setCursor(0, 3);
  lcd.print(F("Alarm : "));
  lcd.print(alarmStatusText());
}

// Forward declaration used by call-answer handling.
void startNextWarningTrack();

// ============================================================
// GSM HELPERS
// ============================================================

void flushGsmInput() {
  while (gsmSerial.available()) {
    gsmSerial.read();
  }
}

bool waitForGsmText(const __FlashStringHelper *expected,
                    unsigned long timeoutMs) {
  char response[72];
  uint8_t index = 0;
  response[0] = '\0';

  unsigned long started = millis();

  while (millis() - started < timeoutMs) {
    while (gsmSerial.available()) {
      char c = gsmSerial.read();

      if (index < sizeof(response) - 1) {
        response[index++] = c;
        response[index] = '\0';
      }

      if (strstr_P(response, reinterpret_cast<PGM_P>(expected)) != nullptr) {
        return true;
      }

      // Keep the newest part if buffer fills.
      if (index >= sizeof(response) - 1) {
        memmove(response, response + 24, sizeof(response) - 25);
        index = sizeof(response) - 25;
        response[index] = '\0';
      }
    }
  }

  return false;
}

bool sendGsmCommand(const __FlashStringHelper *command,
                    const __FlashStringHelper *expected,
                    unsigned long timeoutMs) {
  flushGsmInput();
  gsmSerial.println(command);
  return waitForGsmText(expected, timeoutMs);
}

bool sendGsmCommand(const __FlashStringHelper *command,
                    unsigned long timeoutMs = GSM_RESPONSE_TIMEOUT_MS) {
  return sendGsmCommand(command, F("OK"), timeoutMs);
}

bool initializeGsm() {
  gsmSerial.begin(9600);
  delay(1200);

  bool modemOk = false;
  for (uint8_t i = 0; i < 5; i++) {
    if (sendGsmCommand(F("AT"), F("OK"), 2000UL)) {
      modemOk = true;
      break;
    }
    delay(500);
  }

  if (!modemOk) {
    gsmReady = false;
    return false;
  }

  // SIM must be present and unlocked before SMS/call operation.
  if (!sendGsmCommand(F("AT+CPIN?"), F("READY"), 3000UL)) {
    gsmReady = false;
    return false;
  }

  sendGsmCommand(F("ATE0"));
  sendGsmCommand(F("AT+CMEE=2"));
  sendGsmCommand(F("AT+CMGF=1"));
  sendGsmCommand(F("AT+CSCS=\"GSM\""));
  sendGsmCommand(F("AT+CLIP=1"));
  sendGsmCommand(F("AT+COLP=1"));

  gsmReady = true;
  return true;
}

bool ensureGsmReady() {
  // Fast health check first. If it fails, perform full re-initialization.
  if (gsmReady && sendGsmCommand(F("AT"), F("OK"), 2000UL)) {
    return true;
  }

  gsmReady = false;
  return initializeGsm();
}

bool isGsmRegistered() {
  flushGsmInput();
  gsmSerial.println(F("AT+CREG?"));

  char response[64];
  uint8_t index = 0;
  response[0] = '\0';
  unsigned long started = millis();

  while (millis() - started < 3000UL) {
    while (gsmSerial.available()) {
      char c = gsmSerial.read();

      if (index < sizeof(response) - 1) {
        response[index++] = c;
        response[index] = '\0';
      }

      // Accept any valid CREG reporting mode as long as <stat> is:
      // 1 = registered on home network
      // 5 = registered while roaming
      char *creg = strstr_P(response, PSTR("+CREG:"));
      if (creg != nullptr) {
        char *comma = strchr(creg, ',');
        if (comma != nullptr) {
          int registrationStatus = atoi(comma + 1);
          if (registrationStatus == 1 || registrationStatus == 5) {
            return true;
          }
        }
      }

      if (index >= sizeof(response) - 1) {
        memmove(response, response + 20, sizeof(response) - 21);
        index = sizeof(response) - 21;
        response[index] = '\0';
      }
    }
  }

  return false;
}

// Prepare SIM800L for SMS using the proven text-mode command sequence.
bool prepareGsmForSms() {
  if (!ensureGsmReady()) return false;
  if (!isGsmRegistered()) return false;

  if (!sendGsmCommand(F("AT+CMGF=1"), F("OK"), 5000UL)) {
    return false;
  }
  delay(1000);  // Allow modem to settle after text-mode selection.

  if (!sendGsmCommand(F("AT+CSCS=\"GSM\""), F("OK"), 5000UL)) {
    return false;
  }
  delay(500);
  return true;
}

// Submit one alert SMS to primary number (or secondary if primary is absent).
bool sendAlarmSmsOnce() {
  if (!hasSavedPhoneNumber()) return false;
  if (!prepareGsmForSms()) return false;

  flushGsmInput();
  gsmSerial.print(F("AT+CMGS=\""));
  char smsDestination[15];
  if (!formatNigeriaPhone(phoneForSlot(hasPhone(0) ? 0 : 1),
                          smsDestination, sizeof(smsDestination))) return false;
  gsmSerial.print(smsDestination);
  gsmSerial.print(F("\"\r"));

  // Do not transmit the message body until the modem requests it.
  if (!waitForGsmText(F(">"), 15000UL)) return false;
  delay(300);

  gsmSerial.println(F("EMERGENCY ALERT"));
  gsmSerial.println();
  gsmSerial.print(F("Smoke: "));
  gsmSerial.println(smokeDetected ? F("DETECTED") : F("NORMAL"));
  gsmSerial.print(F("Gas Leakage: "));
  gsmSerial.println(gasDetected ? F("DETECTED") : F("NORMAL"));
  gsmSerial.print(F("Burnt Smell: "));
  gsmSerial.println(burntDetected ? F("DETECTED") : F("NORMAL"));
  gsmSerial.println();
  gsmSerial.print(F("Please check the monitored area immediately."));

  delay(300);
  gsmSerial.write((uint8_t)26);  // Ctrl+Z: submit SMS (no extra CR/LF).

  // +CMGS indicates modem accepted the SMS for submission, not delivery.
  return waitForGsmText(F("+CMGS:"), 60000UL);
}

bool sendAlarmSms() {
  for (uint8_t attempt = 0; attempt < SMS_SEND_RETRIES; attempt++) {
    if (!anyHazardActive()) return false;

    if (sendAlarmSmsOnce()) {
      showTemporaryMessage(F("SMS SENT"),
                           F("Alert delivered"),
                           F("to saved number"),
                           nullptr,
                           1800);
      return true;
    }

    delay(SMS_RETRY_DELAY_MS);
  }

  showTemporaryMessage(F("SMS FAILED"),
                       F("Call alert will"),
                       F("continue normally"),
                       nullptr,
                       1800);

  return false;
}

void hangUpCall() {
  gsmSerial.println(F("ATH"));
  delay(100);
  gsmCallActive = false;
  gsmCallAnswered = false;
}

void markCallAnswered() {
  if (gsmCallAnswered) return;

  gsmCallAnswered = true;
  gsmCallActive = true;
  alarmState = ALARM_IN_CALL;

  // Reset playback state and start the warning immediately.
  playbackTrack = 0;
  playbackTrackStarted = 0;
  startNextWarningTrack();
}

void handleCallEnded(bool wasAnswered) {
  gsmCallActive = false;
  gsmCallAnswered = false;
  dfPlayer.stop();
  playbackTrack = 0;

  if (wasAnswered) {
    // Once the recipient answered this continuous alarm event,
    // do not repeatedly call again after they hang up.
    alarmState = ALARM_COMPLETE;
  } else if (anyHazardActive()) {
    if (hasPhone(1 - callSlot)) callSlot = 1 - callSlot;
    nextCallAttemptMillis = millis() + CALL_RETRY_DELAY_MS;
    alarmState = ALARM_WAIT_CALL;
  } else {
    resetAlarmEvent();
  }
}

ClccResult queryClccState() {
  gsmSerial.println(F("AT+CLCC"));

  char response[80];
  uint8_t index = 0;
  response[0] = '\0';

  bool sawOk = false;
  unsigned long started = millis();

  while (millis() - started < CLCC_RESPONSE_TIMEOUT_MS) {
    while (gsmSerial.available()) {
      char c = gsmSerial.read();

      if (index < sizeof(response) - 1) {
        response[index++] = c;
        response[index] = '\0';
      }

      if (strstr_P(response, PSTR("NO CARRIER")) ||
          strstr_P(response, PSTR("BUSY")) ||
          strstr_P(response, PSTR("NO ANSWER"))) {
        return CLCC_ENDED;
      }

      // These unsolicited responses can arrive while AT+CLCC is being
      // processed. Treat them as an answered call instead of discarding them.
      if (strstr_P(response, PSTR("+COLP:")) ||
          strstr_P(response, PSTR("CONNECT"))) {
        return CLCC_ACTIVE;
      }

      if (strstr_P(response, PSTR("\r\nOK\r\n")) ||
          strstr_P(response, PSTR("\nOK\r"))) {
        sawOk = true;
      }

      char *clcc = strstr_P(response, PSTR("+CLCC:"));
      if (clcc != nullptr) {
        // Format: +CLCC: <idx>,<dir>,<stat>,<mode>,<mpty>,...
        char *comma1 = strchr(clcc, ',');
        if (comma1 != nullptr) {
          char *comma2 = strchr(comma1 + 1, ',');
          if (comma2 != nullptr) {
            int callStatus = atoi(comma2 + 1);

            // SIM800L +CLCC <stat>:
            // 0 = active, 1 = held, 2 = dialing, 3 = alerting.
            if (callStatus == 0 || callStatus == 1) return CLCC_ACTIVE;
            if (callStatus == 2) return CLCC_DIALING;
            if (callStatus == 3) return CLCC_ALERTING;
          }
        }
      }

      if (index >= sizeof(response) - 1) {
        memmove(response, response + 24, sizeof(response) - 25);
        index = sizeof(response) - 25;
        response[index] = '\0';
      }
    }
  }

  // An OK response with no +CLCC entry means there is no current call.
  if (sawOk && millis() - callStartMillis >= 5000UL) {
    return CLCC_ENDED;
  }

  return CLCC_UNKNOWN;
}

void verifyCallWithClcc() {
  if (!gsmCallActive) return;
  if (millis() - lastClccCheckMillis < CLCC_CHECK_INTERVAL_MS) return;

  lastClccCheckMillis = millis();
  bool wasAnswered = gsmCallAnswered;
  ClccResult result = queryClccState();

  if (result == CLCC_ACTIVE) {
    markCallAnswered();
  } else if (result == CLCC_ENDED) {
    handleCallEnded(wasAnswered);
  }
}

bool placeCall() {
  if (!hasSavedPhoneNumber()) return false;
  if (!hasPhone(callSlot)) callSlot = 1 - callSlot;
  if (!hasPhone(callSlot)) return false;
  if (!ensureGsmReady()) return false;
  if (!isGsmRegistered()) return false;

  flushGsmInput();
  gsmSerial.print(F("ATD"));
  char callDestination[15];
  if (!formatNigeriaPhone(phoneForSlot(callSlot),
                          callDestination, sizeof(callDestination))) return false;
  gsmSerial.print(callDestination);
  gsmSerial.println(F(";"));

  callStartMillis = millis();
  lastClccCheckMillis = millis();
  gsmCallActive = true;
  gsmCallAnswered = false;
  nextCallAttemptMillis = 0;
  return true;
}

void processGsmCallResponses() {
  static char lineBuffer[48];
  static uint8_t lineIndex = 0;

  while (gsmSerial.available()) {
    char c = gsmSerial.read();

    if (c == '\r' || c == '\n') {
      if (lineIndex > 0) {
        lineBuffer[lineIndex] = '\0';

        if (strstr_P(lineBuffer, PSTR("NO CARRIER")) ||
            strstr_P(lineBuffer, PSTR("BUSY")) ||
            strstr_P(lineBuffer, PSTR("NO ANSWER"))) {
          bool wasAnswered = gsmCallAnswered;
          handleCallEnded(wasAnswered);
          lineIndex = 0;
          continue;
        }

        // Keep these unsolicited responses as fast answer indicators,
        // while AT+CLCC provides the primary call-state verification.
        if (strstr_P(lineBuffer, PSTR("+COLP:")) ||
            strstr_P(lineBuffer, PSTR("CONNECT"))) {
          markCallAnswered();
        }

        lineIndex = 0;
      }
    } else {
      if (lineIndex < sizeof(lineBuffer) - 1) {
        lineBuffer[lineIndex++] = c;
      }
    }
  }
}

// ============================================================
// DFPLAYER HELPERS
// ============================================================

bool initializeDfPlayer() {
  Serial.begin(9600);
  delay(500);

  if (!dfPlayer.begin(Serial, true, true)) {
    return false;
  }

  dfPlayer.volume(25); // 0-30
  delay(200);
  return true;
}

uint8_t nextApplicableTrack(uint8_t afterTrack) {
  // Fixed priority/cycle:
  // 1 = Smoke
  // 2 = Gas
  // 3 = Burnt smell

  for (uint8_t step = 1; step <= 3; step++) {
    uint8_t candidate = ((afterTrack + step - 1) % 3) + 1;

    if (candidate == 1 && smokeDetected) return 1;
    if (candidate == 2 && gasDetected) return 2;
    if (candidate == 3 && burntDetected) return 3;
  }

  return 0;
}

void startNextWarningTrack() {
  uint8_t nextTrack = nextApplicableTrack(playbackTrack);

  if (nextTrack == 0) {
    dfPlayer.stop();
    playbackTrack = 0;
    return;
  }

  playbackTrack = nextTrack;
  dfPlayer.playMp3Folder(playbackTrack);
  playbackTrackStarted = millis();
}

void handleWarningPlayback() {
  if (alarmState != ALARM_IN_CALL || !gsmCallActive || !gsmCallAnswered) {
    return;
  }

  if (!anyHazardActive()) {
    dfPlayer.stop();
    playbackTrack = 0;
    return;
  }

  if (playbackTrack == 0) {
    startNextWarningTrack();
    return;
  }

  // Re-check current hazards before each next track.
  unsigned long currentTrackDuration = MP3_GAS_DURATION_MS;

  if (playbackTrack == 1) {
    currentTrackDuration = MP3_SMOKE_DURATION_MS;
  } else if (playbackTrack == 2) {
    currentTrackDuration = MP3_GAS_DURATION_MS;
  } else if (playbackTrack == 3) {
    currentTrackDuration = MP3_BURNT_DURATION_MS;
  }

  if (millis() - playbackTrackStarted >= currentTrackDuration) {
    startNextWarningTrack();
  }
}

// ============================================================
// SENSOR FUNCTIONS
// ============================================================

int readAveragedAnalog(uint8_t pin, uint8_t samples = 8) {
  long total = 0;

  for (uint8_t i = 0; i < samples; i++) {
    total += analogRead(pin);
  }

  return total / samples;
}

int mq2OnThreshold() {
  int dynamicMargin = (int)(settings.mq2Baseline * MQ2_THRESHOLD_PERCENT);
  if (dynamicMargin < MQ2_MIN_MARGIN) dynamicMargin = MQ2_MIN_MARGIN;
  return settings.mq2Baseline + dynamicMargin;
}

int mq2OffThreshold() {
  int threshold = mq2OnThreshold() - MQ2_HYSTERESIS;
  if (threshold < (int)settings.mq2Baseline) threshold = settings.mq2Baseline;
  return threshold;
}

int mq5OnThreshold() {
  int dynamicMargin = (int)(settings.mq5Baseline * MQ5_THRESHOLD_PERCENT);
  if (dynamicMargin < MQ5_MIN_MARGIN) dynamicMargin = MQ5_MIN_MARGIN;
  return settings.mq5Baseline + dynamicMargin;
}

int mq5OffThreshold() {
  int threshold = mq5OnThreshold() - MQ5_HYSTERESIS;
  if (threshold < (int)settings.mq5Baseline) threshold = settings.mq5Baseline;
  return threshold;
}

void updateMq2Detection() {
  if ((long)(millis() - mq2CalibrationLockoutUntil) < 0) {
    smokeDetected = false;
    mq2AboveThreshold = false;
    mq2AboveSince = 0;
    return;
  }

  if (!smokeDetected) {
    if (mq2Raw >= mq2OnThreshold()) {
      if (!mq2AboveThreshold) {
        mq2AboveThreshold = true;
        mq2AboveSince = millis();
      }
      if (millis() - mq2AboveSince >= MQ_CONFIRM_MS) {
        smokeDetected = true;
        mq2AboveThreshold = false;
        mq2AboveSince = 0;
      }
    } else {
      mq2AboveThreshold = false;
      mq2AboveSince = 0;
    }
  } else if (mq2Raw <= mq2OffThreshold()) {
    smokeDetected = false;
    mq2AboveThreshold = false;
    mq2AboveSince = 0;
  }
}

void updateMq5Detection() {
  if ((long)(millis() - mq5CalibrationLockoutUntil) < 0) {
    gasDetected = false;
    mq5AboveThreshold = false;
    mq5AboveSince = 0;
    return;
  }

  if (!gasDetected) {
    if (mq5Raw >= mq5OnThreshold()) {
      if (!mq5AboveThreshold) {
        mq5AboveThreshold = true;
        mq5AboveSince = millis();
      }
      if (millis() - mq5AboveSince >= MQ_CONFIRM_MS) {
        gasDetected = true;
        mq5AboveThreshold = false;
        mq5AboveSince = 0;
      }
    } else {
      mq5AboveThreshold = false;
      mq5AboveSince = 0;
    }
  } else if (mq5Raw <= mq5OffThreshold()) {
    gasDetected = false;
    mq5AboveThreshold = false;
    mq5AboveSince = 0;
  }
}

void updateZp101State() {
  bool rawHigh = (digitalRead(ZP101_PIN) == HIGH);

  if (rawHigh) {
    if (!zp101RawHigh) {
      zp101RawHigh = true;
      zp101HighSince = millis();
    }

    if (millis() - zp101HighSince >= ZP101_CONFIRM_MS) {
      burntDetected = true;
    }
  } else {
    zp101RawHigh = false;
    zp101HighSince = 0;
    burntDetected = false;
  }
}

void updateSensors() {
  if (millis() - lastSensorSampleMillis < SENSOR_SAMPLE_MS) {
    return;
  }

  lastSensorSampleMillis = millis();

  // ZP101 is monitored even during MQ warm-up.
  updateZp101State();

  if (!warmupComplete) {
    smokeDetected = false;
    gasDetected = false;
    mq2AboveThreshold = false;
    mq5AboveThreshold = false;
    mq2AboveSince = 0;
    mq5AboveSince = 0;
    return;
  }

  mq2Raw = readAveragedAnalog(MQ2_PIN);
  mq5Raw = readAveragedAnalog(MQ5_PIN);

  updateMq2Detection();
  updateMq5Detection();
}

bool anyHazardActive() {
  return smokeDetected || gasDetected || burntDetected;
}

// ============================================================
// CALIBRATION
// ============================================================

uint16_t calibrateAnalogSensor(uint8_t analogPin, const __FlashStringHelper *sensorName) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(sensorName);
  lcd.print(F(" CALIBRATION"));

  lcd.setCursor(0, 1);
  lcd.print(F("Keep air clean"));

  lcd.setCursor(0, 2);
  lcd.print(F("Sampling..."));

  unsigned long total = 0;

  for (uint16_t i = 0; i < CALIBRATION_SAMPLES; i++) {
    total += analogRead(analogPin);

    lcd.setCursor(0, 3);
    lcd.print(F("Sample "));
    lcd.print(i + 1);
    lcd.print('/');
    lcd.print(CALIBRATION_SAMPLES);
    lcd.print(F("   "));

    delay(CALIBRATION_SAMPLE_INTERVAL_MS);
  }

  uint16_t baseline = total / CALIBRATION_SAMPLES;

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(sensorName);
  lcd.print(F(" CALIBRATED"));

  lcd.setCursor(0, 1);
  lcd.print(F("Baseline: "));
  lcd.print(baseline);

  lcd.setCursor(0, 2);
  lcd.print(F("Saved to EEPROM"));

  delay(1800);

  return baseline;
}

void calibrateMq2() {
  if (!warmupComplete) {
    showTemporaryMessage(F("MQ2 NOT READY"),
                         F("Wait for warm-up"),
                         F("to finish first."),
                         nullptr,
                         1800);
    return;
  }

  settings.mq2Baseline = calibrateAnalogSensor(MQ2_PIN, F("MQ2"));
  saveSettings();

  smokeDetected = false;
  mq2AboveThreshold = false;
  mq2AboveSince = 0;
  mq2CalibrationLockoutUntil = millis() + MQ_CAL_LOCKOUT_MS;

  showTemporaryMessage(F("MQ2 STABILIZING"),
                       F("Alarm disabled"),
                       F("for 15 seconds"),
                       nullptr,
                       1500);
}

void calibrateMq5() {
  if (!warmupComplete) {
    showTemporaryMessage(F("MQ5 NOT READY"),
                         F("Wait for warm-up"),
                         F("to finish first."),
                         nullptr,
                         1800);
    return;
  }

  settings.mq5Baseline = calibrateAnalogSensor(MQ5_PIN, F("MQ5"));
  saveSettings();

  gasDetected = false;
  mq5AboveThreshold = false;
  mq5AboveSince = 0;
  mq5CalibrationLockoutUntil = millis() + MQ_CAL_LOCKOUT_MS;

  showTemporaryMessage(F("MQ5 STABILIZING"),
                       F("Alarm disabled"),
                       F("for 15 seconds"),
                       nullptr,
                       1500);
}

// ============================================================
// PHONE NUMBER ENTRY
// ============================================================

void enterPhoneNumberMode(uint8_t slot = 0) {
  phoneEntrySlot = slot;
  phoneEntryMode = true;
  phoneBufferIndex = 0;
  memset(phoneBuffer, 0, sizeof(phoneBuffer));
  showPhoneEntryScreen();
}

void savePhoneNumber() {
  char normalized[15];
  if (!formatNigeriaPhone(phoneBuffer, normalized, sizeof(normalized))) {
    showTemporaryMessage(F("INVALID NUMBER"),
                         F("Use 080... or"),
                         F("23480... format"),
                         nullptr,
                         1600);
    showPhoneEntryScreen();
    return;
  }

  char *destination = phoneEntrySlot == 0 ? settings.phoneNumber : settings.phoneNumber2;
  memset(destination, 0, 20);
  // Save normalized +234 format permanently in EEPROM.
  strncpy(destination, normalized, 19);
  saveSettings();

  phoneEntryMode = false;

  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("GSM NUMBER SAVED"));
  lcd.setCursor(0, 1); lcd.print(phoneForSlot(phoneEntrySlot));
  lcd.setCursor(0, 2); lcd.print(F("Stored in EEPROM"));

  unsigned long messageStarted = millis();
  while (millis() - messageStarted < 1800UL) {
    while (gsmSerial.available()) {
      gsmSerial.read();
    }
  }
}

void handlePhoneEntryKey(char key) {
  if (key >= '0' && key <= '9') {
    if (phoneBufferIndex < sizeof(phoneBuffer) - 1) {
      phoneBuffer[phoneBufferIndex++] = key;
      phoneBuffer[phoneBufferIndex] = '\0';
      showPhoneEntryScreen();
    }
    return;
  }

  if (key == '*') {
    savePhoneNumber();
    return;
  }

  if (key == '#') {
    phoneEntryMode = false;
    showTemporaryMessage(F("ENTRY CANCELLED"), nullptr, nullptr, nullptr, 800);
    return;
  }
}

// ============================================================
// KEYPAD HANDLING
// ============================================================

void handleKeypad() {
  char key = keypad.getKey();

  if (!key) {
    return;
  }

  if (phoneEntryMode) {
    handlePhoneEntryKey(key);
    return;
  }

  switch (key) {
    case 'A':
      if (alarmState == ALARM_IDLE && !anyHazardActive()) enterPhoneNumberMode(0);
      break;

    case 'D':
      // D retains buzzer silence during an alarm; otherwise edit number 2.
      if (alarmState == ALARM_IDLE && !anyHazardActive()) enterPhoneNumberMode(1);
      else {
        alarmSilenced = true;
        buzzerRunning = false;
        noTone(BUZZER_PIN);
        showTemporaryMessage(F("ALARM SILENCED"), F("Monitoring active"), nullptr, nullptr, 1000);
      }
      break;

    case 'B':
      if (alarmState == ALARM_IDLE && !anyHazardActive()) calibrateMq2();
      break;

    case 'C':
      if (alarmState == ALARM_IDLE && !anyHazardActive()) calibrateMq5();
      break;

    default:
      break;
  }
}

// ============================================================
// ALARM CONTROL
// ============================================================

void startAlarmEvent() {
  // Local hazard alarm must run even if EEPROM contains no valid number.
  callSlot = hasPhone(0) ? 0 : 1;
  alarmState = ALARM_BUZZER;
  alarmEventStartMillis = millis();
  alarmSilenced = false;

  buzzerRunning = true;
  buzzerStartMillis = millis();
  buzzerHighTone = false;
  buzzerToneChangeMillis = millis();
  tone(BUZZER_PIN, BUZZER_LOW_FREQUENCY_HZ);
}

void resetAlarmEvent() {
  noTone(BUZZER_PIN);
  buzzerRunning = false;

  if (gsmCallActive) {
    hangUpCall();
  }

  dfPlayer.stop();
  playbackTrack = 0;

  alarmState = ALARM_IDLE;
  alarmSilenced = false;
  gsmCallActive = false;
  gsmCallAnswered = false;
  nextCallAttemptMillis = 0;
}

void handleAlarmStateMachine() {
  // Start a new event only from idle.
  if (alarmState == ALARM_IDLE) {
    if (anyHazardActive()) {
      startAlarmEvent();
    }
    return;
  }

  // Once every hazard clears, fully reset the event.
  if (!anyHazardActive()) {
    resetAlarmEvent();
    return;
  }

  switch (alarmState) {
    case ALARM_BUZZER:
      if (alarmSilenced) {
        noTone(BUZZER_PIN);
        buzzerRunning = false;
      } else if (buzzerRunning) {
        // Alternate between 2 kHz and 4 kHz every 500 ms without blocking.
        if (millis() - buzzerToneChangeMillis >= BUZZER_TONE_INTERVAL_MS) {
          buzzerToneChangeMillis = millis();
          buzzerHighTone = !buzzerHighTone;
          tone(BUZZER_PIN,
               buzzerHighTone ? BUZZER_HIGH_FREQUENCY_HZ
                              : BUZZER_LOW_FREQUENCY_HZ);
        }

        if (millis() - buzzerStartMillis >= BUZZER_DURATION_MS) {
          noTone(BUZZER_PIN);
          buzzerRunning = false;
        }
      }

      if (millis() - alarmEventStartMillis >= BUZZER_DURATION_MS) {
        alarmState = ALARM_SMS;
      }
      break;

    case ALARM_SMS:
      noTone(BUZZER_PIN);
      buzzerRunning = false;

      if (hasSavedPhoneNumber()) sendAlarmSms();
      smsSentMillis = millis();
      nextCallAttemptMillis = 0;
      alarmState = hasSavedPhoneNumber() ? ALARM_WAIT_CALL : ALARM_COMPLETE;
      break;

    case ALARM_WAIT_CALL:
      if (!anyHazardActive()) {
        resetAlarmEvent();
        break;
      }

      if (nextCallAttemptMillis == 0) {
        if (millis() - smsSentMillis >= CALL_DELAY_MS) {
          if (placeCall()) {
            alarmState = ALARM_CALLING;
          } else {
            if (hasPhone(1 - callSlot)) callSlot = 1 - callSlot;
            nextCallAttemptMillis = millis() + CALL_RETRY_DELAY_MS;
          }
        }
      } else if ((long)(millis() - nextCallAttemptMillis) >= 0) {
        if (placeCall()) {
          alarmState = ALARM_CALLING;
        } else {
          if (hasPhone(1 - callSlot)) callSlot = 1 - callSlot;
          nextCallAttemptMillis = millis() + CALL_RETRY_DELAY_MS;
        }
      }
      break;

    case ALARM_CALLING:
      processGsmCallResponses();
      verifyCallWithClcc();

      // Fallback: if modem never reports answer, stop after timeout.
      if (gsmCallActive &&
          !gsmCallAnswered &&
          millis() - callStartMillis >= CALL_SETUP_TIMEOUT_MS) {
        hangUpCall();
        if (anyHazardActive()) {
          if (hasPhone(1 - callSlot)) callSlot = 1 - callSlot;
          nextCallAttemptMillis = millis() + CALL_RETRY_DELAY_MS;
          alarmState = ALARM_WAIT_CALL;
        } else {
          resetAlarmEvent();
        }
      }
      break;

    case ALARM_IN_CALL:
      processGsmCallResponses();
      verifyCallWithClcc();
      handleWarningPlayback();
      break;

    case ALARM_COMPLETE:
      // Continue monitoring until all hazards clear.
      // No repeated SMS/call storm for the same continuous event.
      break;

    default:
      break;
  }
}


void serviceGsmRecovery() {
  // Do not issue maintenance AT commands while a call is active.
  if (gsmCallActive || gsmReady) return;

  if (millis() - lastGsmRecoveryAttemptMillis < GSM_RECOVERY_INTERVAL_MS) {
    return;
  }

  lastGsmRecoveryAttemptMillis = millis();

  if (initializeGsm()) {
    showTemporaryMessage(F("GSM READY"),
                         F("Modem recovered"),
                         F("SMS/Call enabled"),
                         nullptr,
                         1000);
  }
}


// ============================================================
// SETUP
// ============================================================

void setup() {
  pinMode(ZP101_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  noTone(BUZZER_PIN);

  Wire.begin();

  lcd.init();
  lcd.backlight();
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print(F("Sensor Based Hazard"));
  lcd.setCursor(0, 1);
  lcd.print(F("Detection System"));
  lcd.setCursor(0, 2);
  lcd.print(F("Initializing..."));

  bool settingsValid = loadSettings();

  if (!settingsValid) {
    memset(&settings, 0, sizeof(settings));
    settings.magic = EEPROM_MAGIC;

    // Conservative initial defaults. The user should calibrate with B/C
    // after the 10-minute warm-up for best results.
    settings.mq2Baseline = 150;
    settings.mq5Baseline = 150;
    saveSettings();
  }

  gsmReady = initializeGsm();
  initializeDfPlayer();

  warmupStartMillis = millis();

  if (gsmReady) {
    showTemporaryMessage(F("GSM READY"),
                         F("SIM800L detected"),
                         F("SMS/Call enabled"),
                         nullptr,
                         1000);
  } else {
    showTemporaryMessage(F("GSM NOT READY"),
                         F("Will retry modem"),
                         F("automatically"),
                         nullptr,
                         1200);
    lastGsmRecoveryAttemptMillis = millis();
  }

  delay(300);

  // Do not force phone entry at boot. Missing numbers must never
  // suppress the local alarm; configure numbers using A or idle D.
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {
  handleKeypad();

  updateSensors();
  serviceGsmRecovery();

  if (!warmupComplete &&
      millis() - warmupStartMillis >= MQ_WARMUP_MS) {
    warmupComplete = true;

    showTemporaryMessage(F("WARM-UP COMPLETE"),
                         F("MQ2/MQ5 monitoring"),
                         F("now active."),
                         nullptr,
                         1500);
  }

  // Alarm processing applies to ZP101 immediately and MQ2/MQ5
  // after warm-up.
  // Hazard monitoring always takes precedence over number entry.
  if (phoneEntryMode && anyHazardActive()) phoneEntryMode = false;
  handleAlarmStateMachine();

  if (millis() - lastLcdRefreshMillis >= LCD_REFRESH_MS) {
    lastLcdRefreshMillis = millis();

    if (phoneEntryMode) {
      showPhoneEntryScreen();
    } else if (!warmupComplete) {
      updateWarmupDisplay();
    } else {
      updateNormalDisplay();
    }
  }

}
