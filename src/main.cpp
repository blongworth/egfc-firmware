/* GEMS Lander*/

// Build the teensy41_ethernet environment to enable ethernet communication.
// #define USE_ETHERNET
//
#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <MTP_Teensy.h>
#include <TimeLib.h>

#include "Config.h"
#include "ConfigStore.h"
#include "RGA.h"
#include "RuntimeConfig.h"
#include "SCALUP.h"
#include "PwmRpm.h"
#include "Turbo.h"
#include "Valve.h"

#ifdef USE_ETHERNET
#include <NativeEthernet.h>
#include <NativeEthernetUdp.h>
#endif

char FileName[32];
File dataFile;
bool file_created = false;
bool sdReady = false;
bool mtpActive = false;
uint32_t mtpStore = 0;
TurboPump turbo;
RGADevice rga(Serial4);
SCALUPDevice scalup(Serial3);
ConfigStore configStore;

DualValveController valves(VALVE_SLEEP_PIN,
                           CHAMBER_VALVE_PIN_A,
                           CHAMBER_VALVE_PIN_B,
                           FLUSH_VALVE_PIN_A,
                           FLUSH_VALVE_PIN_B,
                           VALVE_MOVE_TIME_MS);
PwmRpm pump(PUMP_CONFIG);
float pumpOnDutyPercent = PUMP_DEFAULT_PWM_DUTY_PERCENT;
bool pumpEnabled = false;

RuntimeConfig runtimeConfig;

enum class ValveExperimentState {
  Idle,
  Running,
  Flushing
};

ValveExperimentState valveExperimentState = ValveExperimentState::Idle;
elapsedMillis valveExperimentTimer;
elapsedMillis chamberValveTimer;
elapsedMillis flushTimer;
elapsedMillis flushChamberTimer;
elapsedMillis valvePreflushTimer;
bool valvePreflushEnabled = true;
bool valvePreflushActive = false;
bool preflushNextChamber = true;
bool manualFlushActive = false;
elapsedMillis manualFlushTimer;

#ifdef USE_ETHERNET
// Set up ethernet
byte mac[] = {
  ETHERNET_MAC_ADDRESS[0],
  ETHERNET_MAC_ADDRESS[1],
  ETHERNET_MAC_ADDRESS[2],
  ETHERNET_MAC_ADDRESS[3],
  ETHERNET_MAC_ADDRESS[4],
  ETHERNET_MAC_ADDRESS[5]
};
IPAddress myIP(ETHERNET_LOCAL_IP[0],
               ETHERNET_LOCAL_IP[1],
               ETHERNET_LOCAL_IP[2],
               ETHERNET_LOCAL_IP[3]);
IPAddress destinationIP(ETHERNET_DESTINATION_IP[0],
                        ETHERNET_DESTINATION_IP[1],
                        ETHERNET_DESTINATION_IP[2],
                        ETHERNET_DESTINATION_IP[3]);
unsigned int myPort = ETHERNET_LOCAL_PORT;
unsigned int destinationPort = ETHERNET_DESTINATION_PORT;
EthernetUDP Udp;
#endif

char SrfMsg[SURFACE_COMMAND_BUFFER_SIZE];
int Turbo;
int TB_Spd = TURBO_DEFAULT_SPEED_HZ;
unsigned long Timer;
int turbo_bad_ctr = 0;
elapsedMillis turbo_bad_timer;
unsigned long lastLoggedScalupSequence = 0;

enum class SystemState {
  Off,
  TurboStarting,
  TurboReady,
  RgaStarting,
  RgaReady,
  AcquisitionStarting,
  Acquiring,
  Stopping,
  Degassing,
  Error
};

SystemState systemState = SystemState::Off;
bool fullStartRequested = false;
bool stopRequested = false;
char activeTransitionCommand[8] = "";
bool autostartPending = false;
bool acquisitionStartPending = false;
elapsedMillis acquisitionStartTimer;

enum class TurboShutdownState {
  Idle,
  WaitFilamentOffAck,
  WaitFilamentStatus,
  DwellAfterFilamentOff,
  StopTurbo,
  WaitTurboStopped,
  Failed
};

TurboShutdownState turboShutdownState = TurboShutdownState::Idle;
elapsedMillis turboShutdownTimer;
elapsedMillis turboShutdownPollTimer;
uint8_t turboShutdownFilamentOffAttempts = 0;

enum class TurboStartupState {
  Idle,
  SetSpeed,
  StartCommand,
  WaitReady,
  WaitReadyDwell,
  Ready,
  Failed
};

TurboStartupState turboStartupState = TurboStartupState::Idle;
elapsedMillis turboStartupTimer;
elapsedMillis turboStartupPollTimer;
int turboStartupTargetSpeed = TURBO_DEFAULT_SPEED_HZ;
bool turboStartupStartRgaWhenReady = false;
bool turboStartupAcquireWhenRgaReady = false;
elapsedMillis turboReadyTimer;

enum class RgaAcquisitionState {
  Idle,
  StartScan,
  WaitForScan
};

RgaAcquisitionState rgaAcquisitionState = RgaAcquisitionState::Idle;
elapsedMillis rgaScanTimer;
elapsedMillis sdFlushTimer;
#if ENABLE_LOOP_RATE_LOG
unsigned long sdFlushMaxMicros = 0;
#endif
byte rgaMassIndex = 0;
int activeRgaMass = 0;

enum class DegasState {
  Idle,
  Running
};

DegasState degasState = DegasState::Idle;
elapsedMillis degasTimer;
elapsedMillis degasPollTimer;
int degasMinutes = RGA_DEGAS_DEFAULT_MIN;
SystemState degasReturnState = SystemState::TurboReady;

const char compileTime[] = " Compiled on " __DATE__ " " __TIME__;

#if ENABLE_LOOP_RATE_LOG
void printLoopRate();
#endif
void createNewDataFile();
void maybeFlushDataFile();
void GEMS_Start(int TB_Spd3);
void startTurboOnly(int TB_Spd3);
void beginTurboStartup(int speedHz, bool startRgaWhenReady, bool acquireWhenRgaReady);
void updateTurboStartup();
void updateAutostart();
void beginAcquisitionStartDelay(bool resetTimer);
void updateAcquisitionStartDelay();
void beginTurboShutdown();
bool turboShutdownInProgress();
void updateTurboShutdown();
void retryTurboShutdownFilamentOff();
void failTurboShutdown(const char *message);
void finishTurboShutdown();
bool startRGA(bool startAcquisition);
bool rgaDegassing();
void handleDegasCommand(const char *command);
void updateDegas();
void finishDegas(int status);
bool restoreAfterDegas();
void abortDegas();
void cancelDegas(const char *reason);
void StatusMsg(int M);
void formatRgaStatusFields(char *filamentText, size_t filamentSize,
                           char *totalPressureText, size_t totalPressureSize);
void readSerialCommand();
#ifdef USE_ETHERNET
void readUdpCommand();
#endif
void handleCommand(char *command);
void trimCommand(char *command);
void sendOk(const char *command);
void sendAck(const char *command);
void sendDone(const char *command);
void sendErr(const char *command, const char *message);
void sendStatus();
void sendTurboStatus();
void sendPumpStatus();
void sendValvePumpStatus();
void sendRgaTotalPressure();
void sendRgaTotalPressureSensitivity();
void sendRgaPartialPressureSensitivity();
void logTotalPressureTorr(const char *label, float totalPressureTorr);
void sendRgaErrorStatus();
void clearRgaErrorStatus();
bool turnElectronMultiplierOn();
bool turnElectronMultiplierOff();
bool handleConfigCommand(char *command);
bool handleConfigStoreCommand(const char *command);
bool configChangeAllowed();
bool mtpAllowed();
void updateMtp();
void mtpFilesChanged();
bool handleSdCommand(const char *command);
bool valveCommandAllowed(bool manualValveMove, const char **reason);
bool pumpCommandAllowed();
void sendConfigAll();
void sendConfigValue(const char *key);
void sendResponse(const char *response);
const char *systemStateName(SystemState state);
void setSystemState(SystemState state);
bool beginTransition(const char *command);
void clearTransition();
void cancelStartupTransition(const char *reason);
void stopAcquisition();
void finishPendingRgaScanBeforeStop();
bool stopRgaOnly();
bool isCommand(const char *command, const char *modern, const char *legacy);
void printDigits(int digits);
void updateRgaAcquisition();
void startNextRgaScan();
void finishRgaScan();
void logRgaMeasurement(int mass, int current);
void checkTurboDuringAcquisition();
int int_out(char aaa[50], int a, int b);
time_t getTeensy3Time();
void getTimeISO8601(char *iso8601Time, size_t bufferSize);
void logStatusRow(const char *statusRow);
void updateValveExperiment();
void updateValvePreflush();
void updateManualFlush(bool valveWasMoving);
void startManualFlush();
void stopManualFlush();
void startValveExperiment();
void startValveFlush();
void logValveChange(const char *event);
void logScalupReadingIfNew();
void logScalupDiagnostics();
void turnPumpOn();
void turnPumpOff();
bool oxygenOutsideRange();

////////////////////// Setup //////////////////////

void setup() {
  Serial.begin(9600);

  // start MTP early so the host enumerates while the blocking RGA init runs
  MTP.begin();

  // setup teensy crash reporting
  if (CrashReport) {
    Serial.print(CrashReport);
    delay(5000);
  }

  Serial.printf("\n\nGEMS Lander v%s %s \n", FIRMWARE_VERSION, compileTime);

  rga.begin(RGA_BAUD, SERIAL_8N1);
  scalup.begin(SCALUP_BAUD);

  ConfigLoadResult configLoadResult = configStore.load(runtimeConfig);
  if (configLoadResult == ConfigLoadResult::Loaded) {
    Serial.println("CFG,loaded,EEPROM");
  } else if (configLoadResult == ConfigLoadResult::NotSaved) {
    Serial.println("CFG,default,EEPROM not set");
  } else {
    Serial.println("CFG,warn,invalid EEPROM config");
  }

  pinMode(LED_PIN, OUTPUT);

  valves.begin();
  if (!pump.begin()) {
    Serial.println("Pump PWM/RPM initialization failed");
  } else if (PUMP_ON_AT_STARTUP) {
    turnPumpOn();
  } else {
    turnPumpOff();
  }

  // set the Time library to use Teensy's RTC to keep time
  setSyncProvider(getTeensy3Time);
  delay(100);
  if (timeStatus()!= timeSet) {
    Serial.println("Unable to sync with the RTC");
  } else {
    Serial.println("RTC has set the system time");
  }

  turbo.begin();

  Serial.println("Initializing RGA...");
  int rgaInitialStatus = 0;
  int rgaFilamentOffStatus = 0;
  if (rga.initialize(&rgaInitialStatus, &rgaFilamentOffStatus, RGA_STARTUP_TIMEOUT_MS)) {
    Serial.print("RGA Status: ");
    Serial.println(rgaInitialStatus, BIN);
    Serial.println("RGA filament off");
    Serial.print("RGA Status: ");
    Serial.println(rgaFilamentOffStatus, BIN);
  } else {
    Serial.println("RGA initialization failed");
  }

  // see if the card is present and can be initialized:
  Serial.println("Initializing SD card...");
  if (!SD.begin(SD_CHIP_SELECT)) {
    Serial.println("Card failed, or not present");
  }
  else {
    Serial.println("card initialized.");
    sdReady = true;
    mtpStore = MTP.addFilesystem(SD, "EGFC SD");
    mtpActive = mtpAllowed();
  }

#ifdef USE_ETHERNET
  Serial.println("Starting Ethernet...");
  Ethernet.begin(mac, myIP);
  Udp.begin(myPort);
  Serial.print("Ethernet open on IP address: ");
  Serial.println(Ethernet.localIP());
#endif

#ifdef USE_ETHERNET
  Serial.println("Getting time from surface...");
  // send a request for the current time
  Udp.beginPacket(destinationIP, destinationPort);
  Udp.print("$");
  Udp.write(13);
  Udp.endPacket();

  // wait for udp packet from surface
  // timeout after 5 seconds
  unsigned long start = millis();
  while (millis() - start < 5000)
  {
    if (Udp.parsePacket())
    {
      Udp.readBytesUntil('\r', SrfMsg, SURFACE_COMMAND_BUFFER_SIZE);
      if (SrfMsg[0] == 'T')
      {
        unsigned long unix_time = strtoul(SrfMsg + 1, NULL, 10);
        // Check if time is valid (after 2025-01-01 and before uint32 max)
        if (unix_time > 1735689600UL && unix_time < 4294967295UL)
        {
          Teensy3Clock.set(unix_time);
          setTime(unix_time);
          Serial.print("Setting time to: ");
          Serial.println(unix_time);
          break;
        }
        else
        {
          Serial.print("Invalid time received: ");
          Serial.println(unix_time);
          Serial.print("Surface message: ");
          Serial.println(SrfMsg);
        }
      }
    }
  delay(1);
  }
#endif

  createNewDataFile();
  Serial.print("DataFile Name: ");
  Serial.println(FileName);

  systemState = SystemState::Off;

#ifdef USE_ETHERNET
  sendStatus();
#endif

  Serial.println("Surface ready");

  if (runtimeConfig.autostartOnBoot) {
    autostartPending = true;
  }
}


////////////////////// Main Loop //////////////////////

void loop() {
  updateMtp();
  updateAutostart();

  readSerialCommand();
#ifdef USE_ETHERNET
  readUdpCommand();
#endif

  // Start Turbo Mass Spec and ADV
  if (fullStartRequested) {
    fullStartRequested = false;
    GEMS_Start(TB_Spd);
    sendStatus();
    digitalWrite(LED_PIN, HIGH);
  }

  if (stopRequested) {
    stopRequested = false;
    beginTurboShutdown();
  }

  updateTurboShutdown();
  updateDegas();

  // cycle file every 4 hours
  if (hour() % 4 == 0)
  {
    if (!file_created && minute() == 10)
    {
      createNewDataFile();
      mtpFilesChanged();
      file_created = true;
    }
    if (file_created && minute() != 10)
    {
      file_created = false;
    }
  }

  updateRgaAcquisition();
  updateAcquisitionStartDelay();

  updateValveExperiment();

  updateTurboStartup();

  pump.update();

  scalup.task();
  logScalupReadingIfNew();
  logScalupDiagnostics();

  turbo.task();

  // RGA flushes in startNextRgaScan(); cover the case where it isn't acquiring.
  if (rgaAcquisitionState == RgaAcquisitionState::Idle) {
    maybeFlushDataFile();
  }

#if ENABLE_LOOP_RATE_LOG
  printLoopRate();
#endif
}


////////////////////// Functions //////////////////////

#if ENABLE_LOOP_RATE_LOG
void printLoopRate() {
  static unsigned long previousMillis = 0;
  static unsigned long loopCount = 0;

  unsigned long currentMillis = millis();
  loopCount++;

  if (currentMillis - previousMillis >= 1000) {
    Serial.print("Loop rate: ");
    float loopRate = (float)loopCount / ((currentMillis - previousMillis) / 1000.0);
    Serial.print(loopRate);
    Serial.println(" Hz");
    Serial.print("SD flush max: ");
    Serial.print(sdFlushMaxMicros);
    Serial.println(" us");
    loopCount = 0;
    previousMillis = currentMillis;
  }
}
#endif


// Commit buffered rows and the directory entry at most once per
// SD_FLUSH_INTERVAL_MS, so a power loss costs at most one interval of data.
void maybeFlushDataFile() {
  if (sdFlushTimer < SD_FLUSH_INTERVAL_MS) {
    return;
  }
  sdFlushTimer = 0;
  if (!dataFile) {
    return;
  }
#if ENABLE_LOOP_RATE_LOG
  unsigned long start = micros();
#endif
  dataFile.flush();
#if ENABLE_LOOP_RATE_LOG
  unsigned long elapsed = micros() - start;
  if (elapsed > sdFlushMaxMicros) {
    sdFlushMaxMicros = elapsed;
  }
#endif
}

void createNewDataFile()
{
  if (dataFile) {
    dataFile.close();
  }
  snprintf(FileName, sizeof(FileName), "gems_%04d-%02d-%02d-%02d-%02d.txt",
           year(), month(), day(), hour(), minute());
  dataFile = SD.open(FileName, FILE_WRITE);
  if (!dataFile) {
    Serial.print("Could not create new SD file: ");
    Serial.println(FileName);
  } else {
    dataFile.printf("#:version,%s,%s\n", FIRMWARE_VERSION, compileTime);
    dataFile.flush();
  }
  Serial.print("New SD file: ");
  Serial.println(FileName);
}

void updateValveExperiment() {
  bool valveWasMoving = valves.isMoving();
  valves.update();

  if (systemState != SystemState::Acquiring) {
    valveExperimentState = ValveExperimentState::Idle;
    if (manualFlushActive) {
      updateManualFlush(valveWasMoving);
    } else {
      updateValvePreflush();
    }
    return;
  }

  manualFlushActive = false;
  valvePreflushEnabled = false;
  valvePreflushActive = false;

  if (valves.isMoving()) {
    return;
  }

  if (valveWasMoving && valveExperimentState == ValveExperimentState::Flushing) {
    flushChamberTimer = 0;
  }

  switch (valveExperimentState) {
    case ValveExperimentState::Idle:
      startValveExperiment();
      return;

    case ValveExperimentState::Running:
      if (chamberValveTimer >= runtimeConfig.chamberValveToggleIntervalMin * MILLISECONDS_PER_MINUTE) {
        chamberValveTimer = 0;
        valves.toggleChamber();
        logValveChange("CHAMBER_TOGGLE");
        return;
      }

      if (valveExperimentTimer >= runtimeConfig.maxExperimentIntervalMin * MILLISECONDS_PER_MINUTE ||
          (valveExperimentTimer >= runtimeConfig.minExperimentIntervalMin * MILLISECONDS_PER_MINUTE && oxygenOutsideRange())) {
        startValveFlush();
        return;
      }
      return;

    case ValveExperimentState::Flushing:
      if (flushTimer >= runtimeConfig.flushIntervalMin * MILLISECONDS_PER_MINUTE) {
        startValveExperiment();
        return;
      }
      if (runtimeConfig.flushChamberToggleIntervalMin > 0 &&
          flushChamberTimer >= runtimeConfig.flushChamberToggleIntervalMin * MILLISECONDS_PER_MINUTE) {
        flushChamberTimer = 0;
        valves.toggleChamber();
        logValveChange("FLUSH_CHAMBER_TOGGLE");
      }
      return;
  }
}

void startValveExperiment() {
  valves.moveFlushToRecirculate();
  logValveChange("FLUSH_RECIRCULATE");
  valves.moveChamberToA();
  logValveChange("CHAMBER_A");
  valveExperimentTimer = 0;
  chamberValveTimer = 0;
  valveExperimentState = ValveExperimentState::Running;
}

void startValveFlush() {
  valves.moveFlushToFlush();
  logValveChange("FLUSH_FLUSH");
  valves.moveChamberToA();
  logValveChange("FLUSH_CHAMBER_A");
  flushTimer = 0;
  flushChamberTimer = 0;
  valveExperimentState = ValveExperimentState::Flushing;
}

void updateValvePreflush() {
  if (!valvePreflushEnabled || !runtimeConfig.preflushOnStartup ||
      !PUMP_ON_AT_STARTUP || !pumpEnabled) {
    valvePreflushActive = false;
    return;
  }

  if (valves.isMoving()) {
    return;
  }

  if (!valvePreflushActive) {
    valvePreflushActive = true;
    preflushNextChamber = true;
    valvePreflushTimer = PREFLUSH_VALVE_INTERVAL_MS;
  }

  if (valvePreflushTimer < PREFLUSH_VALVE_INTERVAL_MS) {
    return;
  }

  valvePreflushTimer = 0;
  if (preflushNextChamber) {
    valves.toggleChamber();
    logValveChange("PREFLUSH_CHAMBER");
  } else {
    valves.toggleFlush();
    logValveChange("PREFLUSH_FLUSH");
  }
  preflushNextChamber = !preflushNextChamber;
}

void updateManualFlush(bool valveWasMoving) {
  if (valves.isMoving()) {
    return;
  }

  if (valveWasMoving) {
    manualFlushTimer = 0;
    return;
  }

  if (runtimeConfig.flushChamberToggleIntervalMin == 0 ||
      manualFlushTimer < runtimeConfig.flushChamberToggleIntervalMin * MILLISECONDS_PER_MINUTE) {
    return;
  }

  manualFlushTimer = 0;
  valves.toggleChamber();
  logValveChange("MANUAL_FLUSH_TOGGLE");
}

void startManualFlush() {
  manualFlushActive = true;
  valvePreflushEnabled = false;
  valvePreflushActive = false;
  valves.moveFlushToFlush();
  logValveChange("MANUAL_FLUSH_ON");
  valves.moveChamberToA();
  logValveChange("MANUAL_FLUSH_C1");
  manualFlushTimer = 0;
}

void stopManualFlush() {
  manualFlushActive = false;
  valvePreflushEnabled = false;
  valvePreflushActive = false;
  valves.moveFlushToRecirculate();
  logValveChange("MANUAL_FLUSH_OFF");
}

void logValveChange(const char *event) {
  (void)event;
  char iso8601Time[25];
  getTimeISO8601(iso8601Time, sizeof(iso8601Time));

  char valveRow[80];
  snprintf(valveRow, sizeof(valveRow), "V:%s,%s,%s",
           iso8601Time,
           valves.chamberTerm(),
           valves.flushTerm());
  Serial.println(valveRow);

  if (dataFile) {
    dataFile.println(valveRow);
  } else {
    Serial.print("Could not open SD file: ");
    Serial.print(FileName);
    Serial.println(" for valve write!");
  }

#ifdef USE_ETHERNET
  Udp.beginPacket(destinationIP, destinationPort);
  Udp.println(valveRow);
  Udp.write(13);
  Udp.endPacket();
#endif
}

// Format one SCALUP field, or "NA" when its group line was not received.
void formatScalupField(char *out, size_t size, float value, uint8_t fieldMask,
                       uint8_t fieldBit) {
  if (fieldMask & fieldBit) {
    snprintf(out, size, "%.3f", value);
  } else {
    snprintf(out, size, "NA");
  }
}

// Periodic health counters on the console. Off unless SCALUP_REPORT_DIAGNOSTICS
// is set; deliberately not sent over UDP so the surface data stream carries
// only P:/V:/R: rows.
void logScalupDiagnostics() {
  if (!SCALUP_REPORT_DIAGNOSTICS || SCALUP_DIAG_INTERVAL_MS == 0) {
    return;
  }

  static unsigned long lastDiagMillis = 0;
  unsigned long now = millis();
  if (now - lastDiagMillis < SCALUP_DIAG_INTERVAL_MS) {
    return;
  }
  lastDiagMillis = now;

  const SCALUPCounters &c = scalup.counters();
  char diagRow[128];
  snprintf(diagRow, sizeof(diagRow),
           "S:bytes=%lu,lines=%lu,records=%lu,incomplete=%lu,overflow=%lu",
           c.bytes, c.lines, c.records, c.incomplete, c.overflows);
  Serial.println(diagRow);
}

void logScalupReadingIfNew() {
  if (!scalup.hasReading()) {
    return;
  }

  unsigned long sequence = scalup.latestSequence();
  if (sequence == lastLoggedScalupSequence) {
    return;
  }
  lastLoggedScalupSequence = sequence;

  const SCALUPReading &reading = scalup.latest();
  char tempStr[12];
  char salStr[12];
  char pressStr[12];
  char doStr[12];
  char phStr[12];
  formatScalupField(tempStr, sizeof(tempStr), reading.tempC, reading.fieldMask,
                    SCALUP_FIELD_RDO);
  formatScalupField(salStr, sizeof(salStr), reading.salPSU, reading.fieldMask,
                    SCALUP_FIELD_COND);
  formatScalupField(pressStr, sizeof(pressStr), reading.pressureMbar,
                    reading.fieldMask, SCALUP_FIELD_PRESSURE);
  formatScalupField(doStr, sizeof(doStr), reading.doMgL, reading.fieldMask,
                    SCALUP_FIELD_RDO);
  formatScalupField(phStr, sizeof(phStr), reading.ph, reading.fieldMask,
                    SCALUP_FIELD_PH);

  char scalupRow[192];
  snprintf(scalupRow, sizeof(scalupRow),
           "P:%s,%s,%s,%s,%s,%s,%s,%u",
           reading.rtcTimestamp,
           reading.timestamp,
           tempStr,
           salStr,
           pressStr,
           doStr,
           phStr,
           reading.fieldMask);
  Serial.println(scalupRow);

  if (dataFile) {
    dataFile.println(scalupRow);
  } else {
    Serial.print("Could not open SD file: ");
    Serial.print(FileName);
    Serial.println(" for SCALUP write!");
  }

#ifdef USE_ETHERNET
  Udp.beginPacket(destinationIP, destinationPort);
  Udp.println(scalupRow);
  Udp.write(13);
  Udp.endPacket();
#endif
}

bool oxygenOutsideRange() {
  if (!scalup.hasReading()) {
    return false;
  }

  const SCALUPReading &reading = scalup.latest();
  // Never act on a value the sonde stopped updating, or on a missing DO group.
  if ((reading.fieldMask & SCALUP_FIELD_RDO) == 0) {
    return false;
  }
  if (millis() - reading.receivedMillis > SCALUP_STALE_MS) {
    return false;
  }

  float oxygenMgL = reading.doMgL;
  return oxygenMgL < runtimeConfig.oxygenMinMgL || oxygenMgL > runtimeConfig.oxygenMaxMgL;
}

void readSerialCommand() {
  static char serialCommand[SURFACE_COMMAND_BUFFER_SIZE];
  static size_t serialCommandLength = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      serialCommand[serialCommandLength] = '\0';
      if (serialCommandLength > 0) {
        handleCommand(serialCommand);
      }
      serialCommandLength = 0;
      continue;
    }

    if (serialCommandLength < SURFACE_COMMAND_BUFFER_SIZE - 1) {
      serialCommand[serialCommandLength++] = c;
    } else {
      serialCommandLength = 0;
      sendErr("SER", "Command too long");
    }
  }
}

#ifdef USE_ETHERNET
void readUdpCommand() {
  int packetSize = Udp.parsePacket();
  if (!packetSize) {
    return;
  }

  int msgLen = Udp.read(SrfMsg, SURFACE_COMMAND_BUFFER_SIZE - 1);
  if (msgLen < 0) {
    return;
  }
  SrfMsg[msgLen] = '\0';

  while (Udp.available()) {
    Udp.read();
  }

  handleCommand(SrfMsg);
}
#endif

void handleCommand(char *command) {
  trimCommand(command);
  if (command[0] == '\0') {
    return;
  }

  if (strcmp(command, "?") == 0) {
    sendStatus();
    return;
  }

  if (strcmp(command, "TSTAT") == 0) {
    sendTurboStatus();
    return;
  }

  if (handleSdCommand(command)) {
    return;
  }

  if (strcmp(command, "CFGS") == 0 || strcmp(command, "CFGL") == 0 || strcmp(command, "CFGD") == 0) {
    if (rgaDegassing()) {
      sendErr(command, "RGA degassing");
      return;
    }
    if (!handleConfigStoreCommand(command)) {
      sendErr(command, "Failed");
    }
    return;
  }

  if (strncmp(command, "CFG", 3) == 0) {
    if (!handleConfigCommand(command)) {
      sendErr("CFG", "Invalid command");
    }
    return;
  }

  if (strcmp(command, "TP") == 0) {
    if (systemState == SystemState::Acquiring) {
      sendErr("TP", "RGA acquiring");
      return;
    }
    if (rgaDegassing()) {
      sendErr("TP", "RGA degassing");
      return;
    }
    sendRgaTotalPressure();
    return;
  }

  if (strcmp(command, "ST") == 0) {
    if (systemState == SystemState::Acquiring) {
      sendErr("ST", "RGA acquiring");
      return;
    }
    if (rgaDegassing()) {
      sendErr("ST", "RGA degassing");
      return;
    }
    sendRgaTotalPressureSensitivity();
    return;
  }

  if (strcmp(command, "SP") == 0) {
    if (systemState == SystemState::Acquiring) {
      sendErr("SP", "RGA acquiring");
      return;
    }
    if (rgaDegassing()) {
      sendErr("SP", "RGA degassing");
      return;
    }
    sendRgaPartialPressureSensitivity();
    return;
  }

  if (strcmp(command, "RERR") == 0) {
    if (systemState == SystemState::Acquiring) {
      sendErr("RERR", "RGA acquiring");
      return;
    }
    if (rgaDegassing()) {
      sendErr("RERR", "RGA degassing");
      return;
    }
    sendRgaErrorStatus();
    return;
  }

  if (strcmp(command, "RCLR") == 0) {
    if (systemState == SystemState::Acquiring) {
      sendErr("RCLR", "RGA acquiring");
      return;
    }
    if (rgaDegassing()) {
      sendErr("RCLR", "RGA degassing");
      return;
    }
    clearRgaErrorStatus();
    return;
  }

  if (strcmp(command, "EMON") == 0) {
    if (turnElectronMultiplierOn()) {
      sendOk("EMON");
    }
    return;
  }

  if (strcmp(command, "EMOFF") == 0) {
    if (turnElectronMultiplierOff()) {
      sendOk("EMOFF");
    }
    return;
  }

  if (strcmp(command, "PSTAT") == 0) {
    sendPumpStatus();
    return;
  }

  if (strcmp(command, "VSTAT") == 0) {
    sendValvePumpStatus();
    return;
  }

  if (strcmp(command, "PON") == 0) {
    if (!pumpCommandAllowed()) {
      sendErr("PON", "Acquiring");
      return;
    }
    turnPumpOn();
    sendOk("PON");
    return;
  }

  if (strcmp(command, "POFF") == 0) {
    if (!pumpCommandAllowed()) {
      sendErr("POFF", "Acquiring");
      return;
    }
    turnPumpOff();
    sendOk("POFF");
    return;
  }

  if (strcmp(command, "FON") == 0) {
    const char *reason = nullptr;
    if (!valveCommandAllowed(false, &reason)) {
      sendErr("FON", reason);
      return;
    }
    startManualFlush();
    sendOk("FON");
    return;
  }

  if (strcmp(command, "FOFF") == 0) {
    stopManualFlush();
    sendOk("FOFF");
    return;
  }

  if (strcmp(command, "VC1") == 0 || strcmp(command, "VC2") == 0 ||
      strcmp(command, "VFL") == 0 || strcmp(command, "VRE") == 0) {
    const char *reason = nullptr;
    if (!valveCommandAllowed(true, &reason)) {
      sendErr(command, reason);
      return;
    }

    // a manual move wins over the startup preflush routine
    valvePreflushEnabled = false;
    valvePreflushActive = false;

    if (strcmp(command, "VC1") == 0) {
      valves.moveChamberToA();
      logValveChange("MANUAL_CHAMBER_C1");
    } else if (strcmp(command, "VC2") == 0) {
      valves.moveChamberToB();
      logValveChange("MANUAL_CHAMBER_C2");
    } else if (strcmp(command, "VFL") == 0) {
      valves.moveFlushToFlush();
      logValveChange("MANUAL_FLUSH_FL");
    } else {
      valves.moveFlushToRecirculate();
      logValveChange("MANUAL_FLUSH_RE");
    }
    sendOk(command);
    return;
  }

  if (strncmp(command, "PMP", 3) == 0) {
    if (!pumpCommandAllowed()) {
      sendErr("PMP", "Acquiring");
      return;
    }
    char *end = nullptr;
    float duty = strtof(command + 3, &end);
    if (end == command + 3 || *end != '\0' || duty < 0.0f || duty > 100.0f) {
      sendErr("PMP", "Invalid duty");
      return;
    }
    pumpOnDutyPercent = duty;
    pumpEnabled = duty > 0.0f;
    pump.setDutyCycle(duty);
    sendOk("PMP");
    return;
  }

  if (isCommand(command, "OFF", "!Z20") || strcmp(command, "!Z21") == 0 || strcmp(command, "!Z22") == 0) {
    autostartPending = false;
    cancelDegas("Cancelled");
    clearTransition();
    beginTransition("OFF");
    fullStartRequested = false;
    setSystemState(SystemState::Stopping);
    stopRequested = true;
    sendAck("OFF");
    return;
  }

  if (isCommand(command, "TON", "!Z10")) {
    if (!beginTransition("TON")) {
      sendErr("TON", "Busy");
      return;
    }
    startTurboOnly(TB_Spd);
    sendAck("TON");
    return;
  }

  if (strcmp(command, "TOFF") == 0) {
    cancelStartupTransition("Cancelled");
    cancelDegas("Cancelled");
    if (!beginTransition("TOFF")) {
      sendErr("TOFF", "Busy");
      return;
    }
    beginTurboShutdown();
    sendAck("TOFF");
    return;
  }

  if (isCommand(command, "RON", "!Z12")) {
    if (rgaDegassing()) {
      sendErr("RON", "RGA degassing");
      return;
    }
    if (turboShutdownInProgress()) {
      sendErr("RON", "Shutting down");
      return;
    }
    if (!turbo.isReady(TB_Spd)) {
      sendErr("RON", "Turbo not ready");
      return;
    }
    if (startRGA(false)) {
      sendOk("RON");
    } else {
      sendErr("RON", "RGA failed to start");
    }
    return;
  }

  if (isCommand(command, "ROFF", "!ZFS")) {
    if (turboShutdownInProgress()) {
      sendErr("ROFF", "Shutting down");
      return;
    }
    cancelDegas("Cancelled");
    if (!stopRgaOnly()) {
      sendErr("ROFF", "RGA filament did not confirm off");
      return;
    }
    sendOk("ROFF");
    return;
  }

  if (strcmp(command, "AON") == 0) {
    if (systemState == SystemState::Acquiring) {
      sendOk("AON");
      return;
    }
    if (rgaDegassing()) {
      sendErr("AON", "RGA degassing");
      return;
    }
    if (systemState != SystemState::RgaReady) {
      sendErr("AON", "RGA not ready");
      return;
    }
    setSystemState(SystemState::Acquiring);
    sendOk("AON");
    return;
  }

  if (strcmp(command, "AOFF") == 0) {
    stopAcquisition();
    sendOk("AOFF");
    return;
  }

  if (isCommand(command, "RUN", "!Z11")) {
    if (!beginTransition("RUN")) {
      sendErr("RUN", "Busy");
      return;
    }
    setSystemState(SystemState::TurboStarting);
    fullStartRequested = true;
    sendAck("RUN");
    return;
  }

  if (strcmp(command, "RDY") == 0) {
    if (!beginTransition("RDY")) {
      sendErr("RDY", "Busy");
      return;
    }
    StatusMsg(1);
    digitalWrite(LED_PIN, HIGH);
    StatusMsg(2);
    Serial.println("Turbo Starting ...");
    setSystemState(SystemState::TurboStarting);
    beginTurboStartup(TB_Spd, true, false);
    sendAck("RDY");
    return;
  }

  if (strncmp(command, "DG", 2) == 0) {
    handleDegasCommand(command);
    return;
  }

  if (strncmp(command, "SPD", 3) == 0 || strncmp(command, "!RS", 3) == 0) {
    const char *speedText = command + 3;
    int newSpeed = atoi(speedText);
    if (newSpeed <= 0) {
      sendErr("SPD", "Invalid speed");
      return;
    }
    TB_Spd = newSpeed;
    turbo.setSpeedHz(TB_Spd);
    sendOk("SPD");
    return;
  }

  if (strncmp(command, "TIME", 4) == 0 || command[0] == 'T') {
    const char *timeText = command[0] == 'T' && command[1] != 'I' ? command + 1 : command + 4;
    unsigned long unix_time = strtoul(timeText, NULL, 10);
    if (unix_time <= 1735689600UL || unix_time >= 4294967295UL) {
      sendErr("TIME", "Invalid time");
      return;
    }
    Teensy3Clock.set(unix_time);
    setTime(unix_time);
    sendOk("TIME");
    return;
  }

  if (strcmp(command, "CLR") == 0) {
    if (systemState == SystemState::Error) {
      setSystemState(SystemState::Off);
    }
    sendOk("CLR");
    return;
  }

  sendErr(command, "Unknown command");
}

void trimCommand(char *command) {
  size_t len = strlen(command);
  while (len > 0) {
    char lastChar = command[len - 1];
    if (lastChar != '\r' && lastChar != '\n' && lastChar != ' ' && lastChar != '\t') {
      break;
    }
    command[len - 1] = '\0';
    len--;
  }
}

bool handleConfigCommand(char *command) {
  if (strcmp(command, "CFG?") == 0) {
    sendConfigAll();
    return true;
  }

  if (strncmp(command, "CFG,", 4) != 0 || command[4] == '\0') {
    return false;
  }

  char *setting = command + 4;
  char *question = strchr(setting, '?');
  if (question && question[1] == '\0') {
    *question = '\0';
    sendConfigValue(setting);
    return true;
  }

  char *equals = strchr(setting, '=');
  if (!equals || equals == setting || equals[1] == '\0') {
    return false;
  }

  *equals = '\0';
  const char *key = setting;
  const char *value = equals + 1;

  if (!runtimeConfig.isKnownKey(key)) {
    sendErr("CFG", "unknown key");
    return true;
  }

  if (!runtimeConfig.isCommandSettableKey(key)) {
    sendErr("CFG", "read only");
    return true;
  }

  if (!configChangeAllowed()) {
    sendErr("CFG", "Busy");
    return true;
  }

  const char *errorMessage = nullptr;
  if (!runtimeConfig.setValue(key, value, &errorMessage)) {
    sendErr("CFG", errorMessage ? errorMessage : "invalid value");
    return true;
  }

  sendOk("CFG");
  return true;
}

bool handleConfigStoreCommand(const char *command) {
  if (!configChangeAllowed()) {
    sendErr(command, "Busy");
    return true;
  }

  if (strcmp(command, "CFGS") == 0) {
    if (!configStore.save(runtimeConfig)) {
      sendErr("CFGS", "write failed");
      return true;
    }
    sendOk("CFGS");
    return true;
  }

  if (strcmp(command, "CFGL") == 0) {
    ConfigLoadResult result = configStore.load(runtimeConfig);
    if (result == ConfigLoadResult::Loaded) {
      sendOk("CFGL");
    } else if (result == ConfigLoadResult::NotSaved) {
      sendErr("CFGL", "no saved config");
    } else {
      sendErr("CFGL", "bad config");
    }
    return true;
  }

  if (strcmp(command, "CFGD") == 0) {
    configStore.clear();
    runtimeConfig.resetToDefaults();
    sendOk("CFGD");
    return true;
  }

  return false;
}

bool configChangeAllowed() {
  return systemState != SystemState::Acquiring &&
         systemState != SystemState::AcquisitionStarting &&
         systemState != SystemState::Degassing &&
         activeTransitionCommand[0] == '\0';
}

// MTP serves the SD card only while idle, so it never does SD I/O during
// acquisition.
bool mtpAllowed() {
  return sdReady && configChangeAllowed();
}

// Service MTP when idle. On idle <-> acquiring edges, tell the host the
// storage went away / needs re-listing instead of letting it time out.
void updateMtp() {
  bool allowed = mtpAllowed();
  if (allowed != mtpActive) {
    mtpActive = allowed;
    if (allowed) {
      MTP.send_DeviceResetEvent();
    } else {
      MTP.send_StoreRemovedEvent(mtpStore);
    }
  }
  if (allowed) {
    MTP.loop();
  }
}

// Ask the host to re-list files after the firmware changes the card.
void mtpFilesChanged() {
  if (mtpActive) {
    MTP.send_DeviceResetEvent();
  }
}

// SDLS: list files. SDERA: delete gems_*.txt except the active file.
// SDFMT,YES: format the card and start a new data file.
bool handleSdCommand(const char *command) {
  bool isLs = strcmp(command, "SDLS") == 0;
  bool isEra = strcmp(command, "SDERA") == 0;
  bool isFmt = strncmp(command, "SDFMT", 5) == 0;
  if (!isLs && !isEra && !isFmt) {
    return false;
  }
  const char *name = isLs ? "SDLS" : (isEra ? "SDERA" : "SDFMT");

  if (!configChangeAllowed()) {
    sendErr(name, "Busy");
    return true;
  }
  if (!sdReady) {
    sendErr(name, "no SD card");
    return true;
  }
  if (isFmt && strcmp(command, "SDFMT,YES") != 0) {
    sendErr(name, "send SDFMT,YES to confirm");
    return true;
  }

  if (isFmt) {
    // close first so the periodic flush can't touch the old handle
    dataFile.close();
    if (!SD.format()) {
      sendErr(name, "format failed");
      return true;
    }
    if (!SD.begin(SD_CHIP_SELECT)) {
      sdReady = false;
      sendErr(name, "SD begin failed");
      return true;
    }
    createNewDataFile();
    char row[48];
    char iso8601Time[25];
    getTimeISO8601(iso8601Time, sizeof(iso8601Time));
    snprintf(row, sizeof(row), "!:%s,SDFMT", iso8601Time);
    logStatusRow(row);
    mtpFilesChanged();
    sendDone(name);
    return true;
  }

  File root = SD.open("/");
  if (!root) {
    sendErr(name, "open failed");
    return true;
  }
  // collect names first; deleting while iterating the directory is unsafe
  static char names[64][40];
  int count = 0;
  bool truncated = false;
  File entry;
  while ((entry = root.openNextFile())) {
    if (!entry.isDirectory()) {
      if (count < 64) {
        snprintf(names[count], sizeof(names[count]), "%s", entry.name());
        count++;
      } else {
        truncated = true;
      }
      if (isLs) {
        char line[80];
        snprintf(line, sizeof(line), "SDLS,%s,%lu", entry.name(),
                 static_cast<unsigned long>(entry.size()));
        sendResponse(line);
      }
    }
    entry.close();
  }
  root.close();

  if (isEra) {
    int removed = 0;
    for (int i = 0; i < count; i++) {
      if (strncmp(names[i], "gems_", 5) == 0 && strstr(names[i], ".txt") != nullptr &&
          strcmp(names[i], FileName) != 0 && SD.remove(names[i])) {
        removed++;
      }
    }
    char line[40];
    snprintf(line, sizeof(line), "SDERA,%d", removed);
    sendResponse(line);
    if (removed > 0) {
      mtpFilesChanged();
    }
    if (truncated) {
      sendErr(name, "more files remain, repeat");
      return true;
    }
  }
  sendOk(name);
  return true;
}

// Valve moves share no hardware with the turbopump or RGA, so an active
// transition does not block them. Only the acquisition valve schedule, manual
// flushing, and a move already in progress do.
bool valveCommandAllowed(bool manualValveMove, const char **reason) {
  if (systemState == SystemState::Acquiring) {
    *reason = "Acquiring";
    return false;
  }

  if (manualValveMove && manualFlushActive) {
    *reason = "Manual flush active";
    return false;
  }

  if (valves.isMoving()) {
    *reason = "Valves moving";
    return false;
  }

  return true;
}

// The circulation pump must keep running for the duration of an experiment, so
// pump changes are rejected while acquiring. PSTAT stays readable.
bool pumpCommandAllowed() {
  return systemState != SystemState::Acquiring;
}

void sendConfigAll() {
  sendConfigValue("AUTOSTART_ON_BOOT");
  sendConfigValue("PREFLUSH_ON_STARTUP");
  sendConfigValue("USE_ELECTRON_MULTIPLIER");
  sendConfigValue("RGA_ELECTRON_MULTIPLIER_BIAS_V");
  sendConfigValue("PUMP_ON_AT_STARTUP");
  sendConfigValue("RGA_MASSES");
  sendConfigValue("RGA_FILAMENT_OFF_BEFORE_TURBO_STOP_MS");
  sendConfigValue("RGA_READY_BEFORE_ACQUISITION_MIN");
  sendConfigValue("TURBO_READY_BEFORE_RGA_MIN");
  sendConfigValue("CHAMBER_VALVE_TOGGLE_INTERVAL_MIN");
  sendConfigValue("FLUSH_INTERVAL_MIN");
  sendConfigValue("FLUSH_CHAMBER_TOGGLE_INTERVAL_MIN");
  sendConfigValue("MIN_EXPERIMENT_INTERVAL_MIN");
  sendConfigValue("MAX_EXPERIMENT_INTERVAL_MIN");
  sendConfigValue("OXYGEN_MIN_MG_L");
  sendConfigValue("OXYGEN_MAX_MG_L");
}

void sendConfigValue(const char *key) {
  char response[120];
  if (!runtimeConfig.formatValue(key, response, sizeof(response))) {
    sendErr("CFG", "unknown key");
    return;
  }

  sendResponse(response);
}

void sendOk(const char *command) {
  char response[40];
  snprintf(response, sizeof(response), "OK,%s", command);
  sendResponse(response);
}

void sendAck(const char *command) {
  char response[40];
  snprintf(response, sizeof(response), "ACK,%s", command);
  sendResponse(response);
}

void sendDone(const char *command) {
  if (command[0] == '\0') {
    return;
  }
  char response[40];
  snprintf(response, sizeof(response), "DONE,%s", command);
  sendResponse(response);
}

void sendErr(const char *command, const char *message) {
  if (command[0] == '\0') {
    command = "SYS";
  }
  char response[80];
  snprintf(response, sizeof(response), "ERR,%s,%s", command, message);
  sendResponse(response);
}

void sendStatus() {
  bool turboReady = turbo.isReady(TB_Spd);
  // any byte sent to the RGA aborts a degas, so don't query FL? while degassing
  const char *rgaText = "degas";
  if (!rgaDegassing()) {
    rgaText = rga.filamentStatus() > 0.01 ? "on" : "off";
  }
  char response[120];
  snprintf(response, sizeof(response), "S,%s,SPD=%d,TURBO=%s,RGA=%s",
           systemStateName(systemState),
           TB_Spd,
           turboReady ? "ready" : "not ready",
           rgaText);
  sendResponse(response);
}

void sendTurboStatus() {
  TurboDetailedStatus turboStatus = turbo.readDetailedStatus();
  char filamentText[16];
  char totalPressureText[16];
  formatRgaStatusFields(filamentText, sizeof(filamentText),
                        totalPressureText, sizeof(totalPressureText));

  char response[180];
  snprintf(response, sizeof(response),
           "TS,ERR=%d,SPD=%d,PWR=%d,V=%d,ETEMP=%d,BTEMP=%d,MTEMP=%d,RGA=%s,TP=%s",
           turboStatus.error,
           turboStatus.actualSpeedHz,
           turboStatus.drivePowerW,
           turboStatus.driveVoltage,
           turboStatus.electronicsTemp,
           turboStatus.pumpBottomTemp,
           turboStatus.motorTemp,
           filamentText,
           totalPressureText);
  sendResponse(response);
}

void sendPumpStatus() {
  char response[80];
  snprintf(response, sizeof(response), "PS,STATE=%s,PWM=%.1f,RPM=%.1f",
           pumpEnabled ? "on" : "off",
           pump.dutyCycle(),
           pump.rpm());
  sendResponse(response);
}

void sendValvePumpStatus() {
  char response[120];
  snprintf(response, sizeof(response),
           "VS,CHAMBER=%s,FLUSH=%s,VALVES=%s,PUMP=%s,PWM=%.1f,RPM=%.1f",
           valves.chamberTerm(),
           valves.flushTerm(),
           valves.isMoving() ? "moving" : "idle",
           pumpEnabled ? "on" : "off",
           pump.dutyCycle(),
           pump.rpm());
  sendResponse(response);
}

void turnPumpOn() {
  pumpEnabled = true;
  pump.setDutyCycle(pumpOnDutyPercent);
}

void turnPumpOff() {
  pumpEnabled = false;
  pump.setDutyCycle(0.0f);
}

void logTotalPressureTorr(const char *label, float totalPressureTorr) {
  char line[48];
  snprintf(line, sizeof(line), "%s (Torr): %e", label, totalPressureTorr);
  sendResponse(line);
}

void sendRgaTotalPressure() {
  int32_t totalPressureRaw = 0;
  if (!rga.totalPressureRaw(RGA_TOTAL_PRESSURE_TIMEOUT_MS, &totalPressureRaw)) {
    sendErr("TP", "Timeout");
    return;
  }

  char response[40];
  snprintf(response, sizeof(response), "TP,%ld", static_cast<long>(totalPressureRaw));
  sendResponse(response);

  float sensitivityMaPerTorr = rga.totalPressureSensitivity(RGA_TOTAL_PRESSURE_TIMEOUT_MS);
  if (sensitivityMaPerTorr == sensitivityMaPerTorr && sensitivityMaPerTorr > 0.0f) {
    float totalPressureA = static_cast<float>(totalPressureRaw) * 1.0e-16f;
    logTotalPressureTorr("TP", totalPressureA / (sensitivityMaPerTorr * 1.0e-3f));
  }
}

void sendRgaTotalPressureSensitivity() {
  float sensitivity = rga.totalPressureSensitivity(RGA_TOTAL_PRESSURE_TIMEOUT_MS);
  if (sensitivity != sensitivity) {
    sendErr("ST", "Timeout");
    return;
  }

  char response[40];
  snprintf(response, sizeof(response), "ST,%.6f", sensitivity);
  sendResponse(response);
}

void sendRgaPartialPressureSensitivity() {
  float sensitivity = rga.partialPressureSensitivity(RGA_TOTAL_PRESSURE_TIMEOUT_MS);
  if (sensitivity != sensitivity) {
    sendErr("SP", "Timeout");
    return;
  }

  char response[40];
  snprintf(response, sizeof(response), "SP,%.6f", sensitivity);
  sendResponse(response);
}

void sendRgaErrorStatus() {
  int status = rga.errorStatus(RGA_ERROR_TIMEOUT_MS);
  if (status < 0) {
    sendErr("RERR", "Timeout");
    return;
  }

  char response[40];
  snprintf(response, sizeof(response), "RE,STATUS=%d", status);
  sendResponse(response);
}

void clearRgaErrorStatus() {
  int status = 0;
  if (!rga.clearErrors(RGA_ERROR_TIMEOUT_MS, &status)) {
    sendErr("RCLR", "Timeout");
    return;
  }

  char response[40];
  snprintf(response, sizeof(response), "RE,STATUS=%d", status);
  sendResponse(response);
}

bool turnElectronMultiplierOn() {
  if (systemState == SystemState::Acquiring) {
    sendErr("EMON", "RGA acquiring");
    return false;
  }

  if (rgaDegassing()) {
    sendErr("EMON", "RGA degassing");
    return false;
  }

  if (rga.filamentStatus() <= 0.01f) {
    sendErr("EMON", "Filament off");
    return false;
  }

  int multiplierOption = rga.electronMultiplierOption(RGA_ELECTRON_MULTIPLIER_TIMEOUT_MS);
  if (multiplierOption != 1) {
    sendErr("EMON", multiplierOption == 0 ? "No multiplier" : "Multiplier query timeout");
    return false;
  }

  if (RGA_ELECTRON_MULTIPLIER_MAX_TP_TORR > 0.0f) {
    float sensitivityMaPerTorr = rga.totalPressureSensitivity(RGA_TOTAL_PRESSURE_TIMEOUT_MS);
    if (sensitivityMaPerTorr != sensitivityMaPerTorr) {
      sendErr("EMON", "ST timeout");
      return false;
    }
    if (sensitivityMaPerTorr <= 0.0f) {
      sendErr("EMON", "Bad sensitivity");
      return false;
    }

    float totalPressureA = rga.totalPressure(RGA_TOTAL_PRESSURE_TIMEOUT_MS);
    if (totalPressureA != totalPressureA) {
      sendErr("EMON", "TP timeout");
      return false;
    }

    float totalPressureTorr = totalPressureA / (sensitivityMaPerTorr * 1.0e-3f);
    logTotalPressureTorr("CEM TP check", totalPressureTorr);
    if (totalPressureTorr >= RGA_ELECTRON_MULTIPLIER_MAX_TP_TORR) {
      sendErr("EMON", "TP too high");
      return false;
    }
  }

  if (!rga.turnElectronMultiplierOn(runtimeConfig.rgaElectronMultiplierBiasV,
                                    RGA_ELECTRON_MULTIPLIER_TIMEOUT_MS)) {
    sendErr("EMON", "HV command failed");
    return false;
  }

  return true;
}

bool turnElectronMultiplierOff() {
  if (systemState == SystemState::Acquiring) {
    sendErr("EMOFF", "RGA acquiring");
    return false;
  }

  if (rgaDegassing()) {
    sendErr("EMOFF", "RGA degassing");
    return false;
  }

  if (!rga.turnElectronMultiplierOff(RGA_ELECTRON_MULTIPLIER_TIMEOUT_MS)) {
    sendErr("EMOFF", "HV command failed");
    return false;
  }

  return true;
}

void sendResponse(const char *response) {
  Serial.println(response);
#ifdef USE_ETHERNET
  Udp.beginPacket(destinationIP, destinationPort);
  Udp.print(response);
  Udp.write(13);
  Udp.endPacket();
#endif
}

void updateAutostart() {
  if (!autostartPending) {
    return;
  }

  autostartPending = false;
  if (!beginTransition("RUN")) {
    return;
  }

  setSystemState(SystemState::TurboStarting);
  fullStartRequested = true;
  sendAck("RUN");
}

void beginAcquisitionStartDelay(bool resetTimer) {
  if (runtimeConfig.rgaReadyBeforeAcquisitionMin == 0) {
    acquisitionStartPending = false;
    setSystemState(SystemState::Acquiring);
    return;
  }

  acquisitionStartPending = true;
  if (resetTimer) {
    acquisitionStartTimer = 0;
  }
  setSystemState(SystemState::AcquisitionStarting);
}

void updateAcquisitionStartDelay() {
  if (!acquisitionStartPending) {
    return;
  }

  if (systemState != SystemState::AcquisitionStarting) {
    acquisitionStartPending = false;
    cancelStartupTransition("Acquisition cancelled");
    return;
  }

  if (acquisitionStartTimer < runtimeConfig.rgaReadyBeforeAcquisitionMin * MILLISECONDS_PER_MINUTE) {
    return;
  }

  acquisitionStartPending = false;
  setSystemState(SystemState::Acquiring);
  sendDone(activeTransitionCommand);
  clearTransition();
}

const char *systemStateName(SystemState state) {
  switch (state) {
    case SystemState::Off: return "Off";
    case SystemState::TurboStarting: return "Turbo starting";
    case SystemState::TurboReady: return "Turbo ready";
    case SystemState::RgaStarting: return "RGA starting";
    case SystemState::RgaReady: return "RGA ready";
    case SystemState::AcquisitionStarting: return "Acquisition starting";
    case SystemState::Acquiring: return "Acquiring";
    case SystemState::Stopping: return "Stopping";
    case SystemState::Degassing: return "Degassing";
    case SystemState::Error: return "Error";
  }
  return "Error";
}

void setSystemState(SystemState state) {
  systemState = state;
  if (state != SystemState::Acquiring) {
    rgaAcquisitionState = RgaAcquisitionState::Idle;
  }
  if (state == SystemState::RgaReady) {
    acquisitionStartTimer = 0;
  }
}

bool beginTransition(const char *command) {
  if (activeTransitionCommand[0] != '\0') {
    return false;
  }
  snprintf(activeTransitionCommand, sizeof(activeTransitionCommand), "%s", command);
  return true;
}

void clearTransition() {
  activeTransitionCommand[0] = '\0';
}

void cancelStartupTransition(const char *reason) {
  if (strcmp(activeTransitionCommand, "TON") == 0 ||
      strcmp(activeTransitionCommand, "RUN") == 0 ||
      strcmp(activeTransitionCommand, "RDY") == 0) {
    sendErr(activeTransitionCommand, reason);
    clearTransition();
  }
}

void stopAcquisition() {
  if (acquisitionStartPending) {
    acquisitionStartPending = false;
    cancelStartupTransition("Acquisition cancelled");
  }
  finishPendingRgaScanBeforeStop();
  if (systemState == SystemState::Acquiring || systemState == SystemState::AcquisitionStarting) {
    setSystemState(SystemState::RgaReady);
  }
}

void finishPendingRgaScanBeforeStop() {
  if (rgaAcquisitionState != RgaAcquisitionState::WaitForScan) {
    return;
  }

  Serial.print("Waiting for pending RGA mass before stopping: ");
  Serial.println(activeRgaMass);

  while (!rga.scanDataAvailable() && rgaScanTimer < RGA_SCAN_TIMEOUT_MS) {
    delay(1);
  }

  if (rga.scanDataAvailable()) {
    int current = rga.readScan();
    logRgaMeasurement(activeRgaMass, current);
  } else {
    Serial.print("RGA scan timeout before stop for mass ");
    Serial.println(activeRgaMass);
    rga.flushInput();
  }

  rgaAcquisitionState = RgaAcquisitionState::Idle;
}

bool stopRgaOnly() {
  stopAcquisition();
  if (!rga.ensureFilamentOff(10, 5000)) {
    return false;
  }
  setSystemState(turbo.isReady(TB_Spd) ? SystemState::TurboReady : SystemState::Off);
  return true;
}

bool turboShutdownInProgress() {
  return systemState == SystemState::Stopping ||
         (turboShutdownState != TurboShutdownState::Idle && turboShutdownState != TurboShutdownState::Failed);
}

void beginTurboShutdown() {
  if (turboShutdownState != TurboShutdownState::Idle && turboShutdownState != TurboShutdownState::Failed) {
    return;
  }

  stopAcquisition();
  turboStartupState = TurboStartupState::Idle;
  setSystemState(SystemState::Stopping);
  StatusMsg(6);
  digitalWrite(LED_PIN, LOW);
  turboShutdownFilamentOffAttempts = 0;
  retryTurboShutdownFilamentOff();
}

void retryTurboShutdownFilamentOff() {
  turboShutdownFilamentOffAttempts++;
  rga.requestFilamentOffNonBlocking();
  turboShutdownTimer = 0;
  turboShutdownPollTimer = 0;
  turboShutdownState = TurboShutdownState::WaitFilamentOffAck;
}

void updateTurboShutdown() {
  switch (turboShutdownState) {
    case TurboShutdownState::Idle:
      return;

    case TurboShutdownState::WaitFilamentOffAck:
      if (rga.filamentOffAckAvailable()) {
        rga.discardFilamentOffAck();
        rga.requestFilamentStatusNonBlocking();
        turboShutdownTimer = 0;
        turboShutdownState = TurboShutdownState::WaitFilamentStatus;
        return;
      }

      if (turboShutdownTimer >= RGA_ERROR_TIMEOUT_MS) {
        if (turboShutdownFilamentOffAttempts < 10) {
          retryTurboShutdownFilamentOff();
        } else {
          failTurboShutdown("RGA filament did not confirm off");
        }
      }
      return;

    case TurboShutdownState::WaitFilamentStatus: {
      float filament = 1.0f;
      if (rga.readFilamentStatusNonBlocking(&filament)) {
        if (filament <= 0.01f) {
          Serial.println("Filament off");
          if (runtimeConfig.rgaFilamentOffBeforeTurboStopMs == 0) {
            turboShutdownState = TurboShutdownState::StopTurbo;
          } else {
            Serial.print("Waiting after filament off before turbo stop: ");
            Serial.print(runtimeConfig.rgaFilamentOffBeforeTurboStopMs);
            Serial.println(" ms");
            turboShutdownTimer = 0;
            turboShutdownState = TurboShutdownState::DwellAfterFilamentOff;
          }
          return;
        }

        if (turboShutdownFilamentOffAttempts < 10) {
          retryTurboShutdownFilamentOff();
        } else {
          failTurboShutdown("RGA filament did not confirm off");
        }
        return;
      }

      if (turboShutdownTimer >= RGA_ERROR_TIMEOUT_MS) {
        if (turboShutdownFilamentOffAttempts < 10) {
          retryTurboShutdownFilamentOff();
        } else {
          failTurboShutdown("RGA filament status timeout");
        }
      }
      return;
    }

    case TurboShutdownState::DwellAfterFilamentOff:
      if (turboShutdownTimer >= runtimeConfig.rgaFilamentOffBeforeTurboStopMs) {
        turboShutdownState = TurboShutdownState::StopTurbo;
      }
      return;

    case TurboShutdownState::StopTurbo:
      StatusMsg(3);
      StatusMsg(7);
      digitalWrite(LED_PIN, HIGH);
      StatusMsg(8);
      Serial.println("Stop turbopump");
      turbo.stop();
      turboShutdownPollTimer = TURBO_STARTUP_POLL_MS;
      turboShutdownState = TurboShutdownState::WaitTurboStopped;
      return;

    case TurboShutdownState::WaitTurboStopped:
      if (turboShutdownPollTimer >= TURBO_STARTUP_POLL_MS) {
        turboShutdownPollTimer = 0;
        TurboBasicStatus turboStatus = turbo.readBasicStatus();
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
        if (turboStatus.actualSpeedHz <= 1) {
          finishTurboShutdown();
        }
      }
      return;

    case TurboShutdownState::Failed:
      return;
  }
}

void finishTurboShutdown() {
  StatusMsg(3);
  StatusMsg(9);
  setSystemState(SystemState::Off);
  sendDone(activeTransitionCommand);
  clearTransition();
  sendStatus();
  digitalWrite(LED_PIN, LOW);
  turboShutdownState = TurboShutdownState::Idle;
}

void failTurboShutdown(const char *message) {
  Serial.println(message);
  StatusMsg(5);
  setSystemState(SystemState::Error);
  sendErr(activeTransitionCommand, message);
  clearTransition();
  sendStatus();
  digitalWrite(LED_PIN, LOW);
  turboShutdownState = TurboShutdownState::Failed;
}

bool isCommand(const char *command, const char *modern, const char *legacy) {
  return strcmp(command, modern) == 0 || strcmp(command, legacy) == 0;
}

void GEMS_Start(int TB_Spd3) {
  StatusMsg(1);

  // ADV Start
  digitalWrite(LED_PIN, HIGH);

  StatusMsg(2);

  // Turbo Start
  Serial.println("Turbo Starting ...");
  beginTurboStartup(TB_Spd3, true, true);
}

void startTurboOnly(int TB_Spd3) {
  StatusMsg(1);

  digitalWrite(LED_PIN, HIGH);

  StatusMsg(2);

  // Turbo Start
  Serial.println("Turbo Starting ...");
  beginTurboStartup(TB_Spd3, false, false);
}

void beginTurboStartup(int speedHz, bool startRgaWhenReady, bool acquireWhenRgaReady) {
  turboStartupTargetSpeed = speedHz;
  turboStartupStartRgaWhenReady = startRgaWhenReady;
  turboStartupAcquireWhenRgaReady = acquireWhenRgaReady;
  setSystemState(SystemState::TurboStarting);
  turboStartupState = TurboStartupState::SetSpeed;
  turboStartupTimer = 0;
  turboStartupPollTimer = 0;
  turboReadyTimer = 0;
}

void updateTurboStartup() {
  switch (turboStartupState) {
    case TurboStartupState::Idle:
      return;

    case TurboStartupState::SetSpeed:
      turbo.setSpeedHz(turboStartupTargetSpeed);
      turboStartupState = TurboStartupState::StartCommand;
      return;

    case TurboStartupState::StartCommand:
      Serial.println("StartTurbo");
      turbo.start();
      turboStartupTimer = 0;
      turboStartupPollTimer = 0;
      turboStartupState = TurboStartupState::WaitReady;
      return;

    case TurboStartupState::WaitReady:
      if (turboStartupPollTimer >= TURBO_STARTUP_POLL_MS) {
        turboStartupPollTimer = 0;
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
        StatusMsg(3);
        Turbo = turbo.isReady(turboStartupTargetSpeed);
        if (Turbo == 1) {
          if (turboStartupStartRgaWhenReady && runtimeConfig.turboReadyBeforeRgaMin > 0) {
            Serial.println("Turbo ready, waiting before RGA start");
            turboReadyTimer = 0;
            turboStartupState = TurboStartupState::WaitReadyDwell;
          } else {
            turboStartupState = TurboStartupState::Ready;
          }
        }
      }

      if (turboStartupTimer >= TURBO_STARTUP_TIMEOUT_MS) {
        turboStartupState = TurboStartupState::Failed;
      }
      return;

    case TurboStartupState::WaitReadyDwell:
      if (turboStartupPollTimer >= TURBO_STARTUP_POLL_MS) {
        turboStartupPollTimer = 0;
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
        StatusMsg(3);
        Turbo = turbo.isReady(turboStartupTargetSpeed);
        if (Turbo != 1) {
          Serial.println("Turbo readiness lost, restarting ready timer");
          turboStartupTimer = 0;
          turboReadyTimer = 0;
          turboStartupState = TurboStartupState::WaitReady;
          return;
        }
      }

      if (turboReadyTimer >= runtimeConfig.turboReadyBeforeRgaMin * MILLISECONDS_PER_MINUTE) {
        turboStartupState = TurboStartupState::Ready;
      }
      return;

    case TurboStartupState::Ready:
      StatusMsg(3);
      Serial.print("Turbo check final:");
      Serial.println(1);
      turboStartupState = TurboStartupState::Idle;
      if (turboStartupStartRgaWhenReady) {
        if (startRGA(turboStartupAcquireWhenRgaReady)) {
          if (!acquisitionStartPending) {
            sendDone(activeTransitionCommand);
            clearTransition();
          }
        } else {
          sendErr(activeTransitionCommand, "RGA failed to start");
          clearTransition();
        }
      } else {
        setSystemState(SystemState::TurboReady);
        sendDone(activeTransitionCommand);
        clearTransition();
      }
      return;

    case TurboStartupState::Failed:
      StatusMsg(3);
      Serial.print("Turbo check final:");
      Serial.println(0);
      if (turboStartupStartRgaWhenReady) {
        Serial.println("Turbo failed to start, stopping turbo");
        StatusMsg(5);
        setSystemState(SystemState::Error);
        sendErr(activeTransitionCommand, "Turbo failed to start");
        clearTransition();
        stopRequested = true;
      } else {
        setSystemState(SystemState::Error);
        sendErr(activeTransitionCommand, "Turbo failed to start");
        clearTransition();
      }
      turboStartupState = TurboStartupState::Idle;
      return;
  }
}

bool startRGA(bool startAcquisition)
{
  Serial.println("Turbo On, ready to turn on filament");
  setSystemState(SystemState::RgaStarting);
  StatusMsg(4);
  StatusMsg(11);

  if (!rga.prepareForMeasurements(RGA_NOISE_FLOOR, RGA_STARTUP_TIMEOUT_MS)) {
    Serial.println("RGA failed to start");
    setSystemState(SystemState::Error);
    return false;
  }

  Serial.println("RGA ready!");

  if (runtimeConfig.useElectronMultiplier && !turnElectronMultiplierOn()) {
    Serial.println("RGA electron multiplier failed to start");
    setSystemState(SystemState::Error);
    return false;
  }

  setSystemState(SystemState::RgaReady);
  StatusMsg(12);
  if (startAcquisition) {
    beginAcquisitionStartDelay(true);
  }
  return true;
}

bool rgaDegassing() {
  return degasState != DegasState::Idle;
}

// DG[n]: ionizer degas for n minutes (bare DG uses the default), DG0 aborts.
// Degas never interrupts acquisition; send AOFF first.
void handleDegasCommand(const char *command) {
  if (systemState == SystemState::Acquiring || systemState == SystemState::AcquisitionStarting) {
    sendErr("DG", "RGA acquiring");
    return;
  }

  int minutes = RGA_DEGAS_DEFAULT_MIN;
  if (command[2] != '\0') {
    char *end = nullptr;
    long value = strtol(command + 2, &end, 10);
    if (end == command + 2 || *end != '\0' || value < 0 || value > RGA_DEGAS_MAX_MIN) {
      sendErr("DG", "Invalid minutes");
      return;
    }
    minutes = static_cast<int>(value);
  }

  if (minutes == 0) {
    if (!rgaDegassing()) {
      sendErr("DG", "Not degassing");
      return;
    }
    abortDegas();
    if (!restoreAfterDegas()) {
      sendErr("DG", "RGA failed to start");
      return;
    }
    sendOk("DG");
    return;
  }

  if (rgaDegassing()) {
    sendErr("DG", "RGA degassing");
    return;
  }
  if (turboShutdownInProgress()) {
    sendErr("DG", "Shutting down");
    return;
  }
  if (!turbo.isReady(TB_Spd)) {
    sendErr("DG", "Turbo not ready");
    return;
  }
  if (systemState != SystemState::TurboReady && systemState != SystemState::RgaReady) {
    sendErr("DG", "Not ready");
    return;
  }
  if (!beginTransition("DG")) {
    sendErr("DG", "Busy");
    return;
  }

  degasReturnState = systemState;
  degasMinutes = minutes;
  setSystemState(SystemState::Degassing);
  StatusMsg(13);
  rga.startDegasNonBlocking(minutes);
  degasTimer = 0;
  degasPollTimer = 0;
  degasState = DegasState::Running;
  sendAck("DG");
}

void updateDegas() {
  if (degasState != DegasState::Running) {
    return;
  }

  int status = 0;
  if (rga.readStatusByteNonBlocking(&status)) {
    Serial.print("RGA degas status: ");
    Serial.println(status);
    StatusMsg(14);
    finishDegas(status);
    return;
  }

  // the turbopump is on its own serial port, so polling it is safe here
  if (degasPollTimer >= TURBO_STARTUP_POLL_MS) {
    degasPollTimer = 0;
    if (!turbo.isReady(TB_Spd)) {
      Serial.println("Turbo not ready, aborting degas");
      abortDegas();
      StatusMsg(5);
      setSystemState(SystemState::Error);
      sendErr("DG", "Turbo not ready");
      return;
    }
  }

  if (degasTimer >= degasMinutes * MILLISECONDS_PER_MINUTE + RGA_DEGAS_TIMEOUT_MARGIN_MS) {
    Serial.println("RGA degas timeout");
    abortDegas();
    StatusMsg(5);
    setSystemState(SystemState::Error);
    sendErr("DG", "Timeout");
  }
}

void finishDegas(int status) {
  degasState = DegasState::Idle;
  bool restored = restoreAfterDegas();
  if (!restored) {
    sendErr("DG", "RGA failed to start");
  } else if (status == 0) {
    sendDone("DG");
  } else {
    char message[20];
    snprintf(message, sizeof(message), "STATUS=%d", status);
    sendErr("DG", message);
  }
  clearTransition();
}

// Degas leaves the CDEM off and restores the filament, so an RGA that was
// ready beforehand is fully re-prepared (recalibration and CDEM, if enabled).
bool restoreAfterDegas() {
  if (degasReturnState == SystemState::RgaReady) {
    return startRGA(false);
  }
  setSystemState(SystemState::TurboReady);
  return true;
}

// Blocking, like ensureFilamentOff: DG0, then wait for the RGA to restore
// its pre-degas emission. Leaves systemState for the caller to set.
void abortDegas() {
  rga.stopDegas();
  delay(RGA_DEGAS_ABORT_SETTLE_MS);
  rga.flushInput();
  degasState = DegasState::Idle;
  if (strcmp(activeTransitionCommand, "DG") == 0) {
    clearTransition();
  }
}

void cancelDegas(const char *reason) {
  if (!rgaDegassing()) {
    return;
  }
  abortDegas();
  sendErr("DG", reason);
}

void logStatusRow(const char *statusRow) {
  if (dataFile) {
    dataFile.println(statusRow);
  } else {
    Serial.print("Could not open SD file: ");
    Serial.print(FileName);
    Serial.println(" for status write!");
  }
}

// Filament and raw total pressure for the TS and !: rows. Both are NA while
// degassing, since any query would abort the degas.
void formatRgaStatusFields(char *filamentText, size_t filamentSize,
                           char *totalPressureText, size_t totalPressureSize) {
  if (rgaDegassing()) {
    snprintf(filamentText, filamentSize, "NA");
    snprintf(totalPressureText, totalPressureSize, "NA");
    return;
  }

  snprintf(filamentText, filamentSize, "%.2f", rga.filamentStatus());
  int32_t totalPressureRaw = 0;
  if (rga.totalPressureRaw(RGA_TOTAL_PRESSURE_TIMEOUT_MS, &totalPressureRaw)) {
    snprintf(totalPressureText, totalPressureSize, "%ld", static_cast<long>(totalPressureRaw));
  } else {
    snprintf(totalPressureText, totalPressureSize, "NA");
  }
}

void buildStatusRow(char *statusRow, size_t statusRowSize, int M) {
  char iso8601Time[25];
  getTimeISO8601(iso8601Time, sizeof(iso8601Time));

  if (M == 3) {
    TurboDetailedStatus turboStatus = turbo.readDetailedStatus();
    char filamentText[16];
    char totalPressureText[16];
    formatRgaStatusFields(filamentText, sizeof(filamentText),
                          totalPressureText, sizeof(totalPressureText));
    snprintf(statusRow, statusRowSize, "!:%s,%d,%d,%d,%d,%d,%d,%d,%s,%s,%.2f",
             iso8601Time, turboStatus.error, turboStatus.actualSpeedHz, turboStatus.drivePowerW,
             turboStatus.driveVoltage, turboStatus.electronicsTemp, turboStatus.pumpBottomTemp,
             turboStatus.motorTemp, filamentText, totalPressureText, pump.rpm());
  } else {
    snprintf(statusRow, statusRowSize, "!:%s,%d", iso8601Time, M);
  }
}

#ifdef USE_ETHERNET
void StatusMsg(int M) {
  char statusRow[200];
  buildStatusRow(statusRow, sizeof(statusRow), M);

  Udp.beginPacket(destinationIP, destinationPort);
  Udp.print(statusRow);
  Udp.write(13);
  Udp.endPacket();

  logStatusRow(statusRow);
}
#else
void StatusMsg(int M) {
  char statusRow[200];
  buildStatusRow(statusRow, sizeof(statusRow), M);

  Serial.println(statusRow);

  logStatusRow(statusRow);
}
#endif

#ifdef USE_ETHERNET
void printDigits(int digits) {
  // utility function for digital clock display: prints preceding colon and leading 0
  Udp.print(":");
  if (digits < 10)
    Udp.print('0');
  Udp.print(digits);
}
#else
void printDigits(int digits) {
  // utility function for digital clock display: prints preceding colon and leading 0
  Serial.print(":");
  if (digits < 10)
    Serial.print('0');
  Serial.print(digits);
}
#endif

void updateRgaAcquisition() {
  if (systemState != SystemState::Acquiring) {
    rgaAcquisitionState = RgaAcquisitionState::Idle;
    return;
  }

  switch (rgaAcquisitionState) {
    case RgaAcquisitionState::Idle:
      rgaMassIndex = 0;
      Serial.println(TB_Spd);
      rgaAcquisitionState = RgaAcquisitionState::StartScan;
      return;

    case RgaAcquisitionState::StartScan:
      startNextRgaScan();
      return;

    case RgaAcquisitionState::WaitForScan:
      if (rga.scanDataAvailable()) {
        finishRgaScan();
        return;
      }

      if (rgaScanTimer >= RGA_SCAN_TIMEOUT_MS) {
        Serial.print("RGA scan timeout for mass ");
        Serial.println(activeRgaMass);
        rgaMassIndex++;
        rgaAcquisitionState = RgaAcquisitionState::StartScan;
      }
      return;
  }
}

void startNextRgaScan() {
  if (rgaMassIndex >= runtimeConfig.rgaNumMasses) {
    StatusMsg(3);
    rgaMassIndex = 0;
  }

  activeRgaMass = runtimeConfig.rgaMasses[rgaMassIndex];
  Serial.print("Measuring mass: ");
  Serial.println(activeRgaMass);
  rga.startScanNonBlocking(activeRgaMass);
  // RGA is integrating; a slow flush here costs nothing.
  maybeFlushDataFile();
  rgaScanTimer = 0;
  rgaAcquisitionState = RgaAcquisitionState::WaitForScan;
}

void finishRgaScan() {
  int current = rga.readScan();
  logRgaMeasurement(activeRgaMass, current);
  checkTurboDuringAcquisition();
  rgaMassIndex++;
  rgaAcquisitionState = RgaAcquisitionState::StartScan;
}

void logRgaMeasurement(int mass, int current) {
  char iso8601Time[25];
  getTimeISO8601(iso8601Time, sizeof(iso8601Time));

  char csvRow[100];
  snprintf(csvRow, sizeof(csvRow), "R:%s,%d,%d", iso8601Time, mass, current);
  Serial.println(csvRow);

  if (dataFile) {
    dataFile.println(csvRow);
  } else {
    Serial.print("Could not open SD file: ");
    Serial.print(FileName);
    Serial.println(" for RGA write!");
  }

#ifdef USE_ETHERNET
  Serial.println("Writing to surface");
  Udp.beginPacket(destinationIP, destinationPort);
  Udp.println(csvRow);
  Udp.write(13);
  Udp.endPacket();
#endif
}

void checkTurboDuringAcquisition() {
  const int N_BAD_CHECKS = 2;
  const unsigned long BAD_CHECK_TIME = 20000; // 20 seconds in milliseconds

  if (!turbo.isReady(TB_Spd)) {
    StatusMsg(3);
    Serial.println("Turbo problem detected");
    if (turbo_bad_timer > BAD_CHECK_TIME) {
      turbo_bad_ctr = 1;
      turbo_bad_timer = 0;
    } else {
      turbo_bad_ctr++;
      if (turbo_bad_ctr > N_BAD_CHECKS) {
        Serial.println("Turbo problem stop GEMS!");
        StatusMsg(5);
        setSystemState(SystemState::Stopping);
        stopRequested = true;
        turbo_bad_ctr = 0;
        turbo_bad_timer = 0;
      }
    }
  } else if (turbo_bad_timer > BAD_CHECK_TIME) {
    turbo_bad_ctr = 0;
    turbo_bad_timer = 0;
  }
}

int int_out(char aaa[50], int a, int b) {
  char y[4];
  for ( int i = a; i <= b; ++i ) {
    y[i - a] = aaa[ i ];
  }
  int num = atoi(y);
  return num;
}

time_t getTeensy3Time()
{
  return Teensy3Clock.get();
}

// Get the current time in ISO-8601 format
void getTimeISO8601(char *iso8601Time, size_t bufferSize) {
    // Ensure the RTC is set up properly
    if (timeStatus() == timeNotSet) {
        snprintf(iso8601Time, bufferSize, "RTC not set");
        return;
    }
    time_t currentTime = now();

    // Format the time as ISO-8601 (e.g., "2024-12-31T23:59:59Z")
    snprintf(iso8601Time, bufferSize, "%04d-%02d-%02dT%02d:%02d:%02dZ",
             year(currentTime),   // Year (4 digits)
             month(currentTime),  // Month (2 digits)
             day(currentTime),    // Day (2 digits)
             hour(currentTime),   // Hour (2 digits)
             minute(currentTime), // Minute (2 digits)
             second(currentTime)  // Second (2 digits)
    );
}
