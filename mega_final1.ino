/*
 * mega_v5.ino
 * Arduino Mega — Sensor acquisition, relay actuator, SD backlog writer
 *
 * ── Pin map ──────────────────────────────────────────────────────────────────
 *   Aerator Relay : D8   (active-low)
 *   LED Relay      : D7   (HIGH=GREEN/safe, LOW=RED/alert)
 *   Turbidity    : A0
 *   DO           : A2
 *   pH           : A3
 *   Temperature  : D5   (OneWire)
 *   ADS1115      : SDA/SCL  (I2C, ADDR→GND → 0x48)
 *   SD card      : CS=D53, SCK=D52, MOSI=D51, MISO=D50
 *   ESP32 UART   : Serial1  (TX=D18, RX=D19)
 *
 * ── SD file layout ────────────────────────────────────────────────────────────
 *   /GATAW/
 *     BL000.CSV … BL999.CSV   — backlog files, one per logging session
 *     INDEX.TXT               — next available BLxxx index
 *
 *   BLxxx.CSV format:
 *     ts,DO,Temp,pH,Turb,Sal
 *     1710000000,6.42,28.10,7.30,123.40,31.20
 *
 * ── LOG packet received from ESP32 ───────────────────────────────────────────
 *   LOG_BEGIN
 *   <ts>,<DO>,<Temp>,<pH>,<Turb>,<Sal>
 *   LOG_END
 *   Mega replies: LOG_ACK (write ok) | LOG_NAK (parse error or SD error)
 *
 * ── File management ──────────────────────────────────────────────────────────
 *   A new BLxxx.CSV is created on the first LOG packet after the previous
 *   session's file was closed, or on first ever use.
 *   The current file stays open across multiple LOG packets in the same
 *   logging session. It is closed (flushed) after each write.
 *   A new file is started if the current one exceeds SD_FILE_MAX_ROWS.
 */

#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <RTClib.h>
#include <Adafruit_ADS1X15.h>

// ─── Sampling configuration (must match ESP32) ───────────────────────────────
#define SAMPLE_COUNT        30
#define SAMPLE_INTERVAL_MS  2000UL

// ─── Pin definitions ─────────────────────────────────────────────────────────
#define RELAY_PIN  8
#define LED_PIN    7    // D7 — water quality indicator
                        // HIGH = GREEN (NO contact, safe)
                        // LOW  = RED   (NC contact, alert)
#define SD_CS_PIN  53
#define TURB_PIN   A0
#define DO_PIN     A2
#define PH_PIN     A3
#define TEMP_PIN   5

// ─── ADC / sensor constants ───────────────────────────────────────────────────
#define VREF    5000
#define ADC_RES 1024

#define TWO_POINT_CALIBRATION 1
#define CAL1_V 1445
#define CAL1_T 37
#define CAL2_V 947
#define CAL2_T 18

// ─── Calibration ─────────────────────────────────────────────────────────────
float Vclear            = 4.65;
float Vmax              = 3.4;
float NTUmax            = 200.0;
float calibration_value = 20.64;


// ─── SD constants ─────────────────────────────────────────────────────────────
// Files written to SD root — subdir creation unreliable on this SD library
#define SD_INDEXPATH      "INDEX.TXT"
#define SD_FILE_MAX_ROWS  5000
#define SD_REINIT_MS      30000UL
#define SD_RPTRPATH       "RPTR.TXT"     // replay pointer — last uploaded ts

// ─── DO lookup table ─────────────────────────────────────────────────────────
const uint16_t DO_Table[41] = {
  14460,14220,13820,13440,13090,12740,12420,12110,11810,11530,
  11260,11010,10770,10530,10300,10080,9860,9660,9460,9270,
  9080,8900,8730,8570,8410,8250,8110,7960,7820,7690,
  7560,7430,7300,7180,7070,6950,6840,6730,6630,6530,6410
};

// ─── Hardware objects ────────────────────────────────────────────────────────
OneWire           oneWire(TEMP_PIN);
DallasTemperature tempSensor(&oneWire);
RTC_DS3231        rtc;
Adafruit_ADS1115  ads;

// ─── Sample buffers ──────────────────────────────────────────────────────────
float DO_buffer[SAMPLE_COUNT];
float Temp_buffer[SAMPLE_COUNT];
float pH_buffer[SAMPLE_COUNT];
float Turb_buffer[SAMPLE_COUNT];
float Sal_buffer[SAMPLE_COUNT];
float Volt_buffer[SAMPLE_COUNT];
float Curr_buffer[SAMPLE_COUNT];

unsigned long lastSampleTime = 0;
int           sampleIndex    = 0;

// ─── Non-blocking pH state machine ───────────────────────────────────────────
// Takes one ADC reading every PH_READ_INTERVAL_MS, collects PH_READ_COUNT
// readings, then computes trimmed mean. Runs independently of sample timer.
#define PH_READ_COUNT     10
#define PH_READ_INTERVAL_MS  30UL

int           phBuf[PH_READ_COUNT];
int           phBufIdx      = 0;
unsigned long lastPhReadMs  = 0;
bool          phReady        = false;   // true when a fresh result is available
float         phResult       = NAN;     // last computed pH value

// ─── SD state ────────────────────────────────────────────────────────────────
bool          sdReady       = false;
unsigned long lastSdInitMs  = 0;
char          currentFile[13] = "";   // e.g. "BL000.CSV" (SD root)
int           currentFileRows = 0;    // rows written to current file

// ─── LOG packet assembly ──────────────────────────────────────────────────────
bool     inLogPacket = false;
uint32_t logTs       = 0;
float    logDO       = NAN, logTemp = NAN, logPH   = NAN;
float    logTurb     = NAN, logSal  = NAN;

// ─── UART receive buffer (ESP32 → Mega via Serial1) ──────────────────────────
String espLine = "";

// ─── USB Serial receive buffer (Serial Monitor → Mega via Serial0) ───────────

// CRC-8 removed — parse validation used instead

// ─────────────────────────────────────────────────────────────────────────────
//  SD helpers
// ─────────────────────────────────────────────────────────────────────────────
bool sdInit()
{
  if (SD.begin(SD_CS_PIN))
  {
    sdReady = true;

    // Case 5: Restore currentFile after unexpected reset.
    // Read INDEX.TXT — last written file is at index-1.
    // If that file exists, restore currentFile so REPLAY_REQ can read it.
    int idx = sdReadIndex();
    if (idx > 0)
    {
      char fname[13];
      sprintf(fname, "BL%03d.CSV", (idx - 1) % 1000);
      if (SD.exists(fname))
      {
        strncpy(currentFile, fname, sizeof(currentFile));
      }
    }
    return true;
  }
  sdReady = false;
  Serial.println("[SD] Init failed");
  return false;
}

void sdCheck()
{
  if (sdReady) return;
  if (millis() - lastSdInitMs < SD_REINIT_MS) return;
  lastSdInitMs = millis();
  sdInit();
}

int sdReadIndex()
{
  if (!sdReady) return 0;
  File f = SD.open(SD_INDEXPATH, FILE_READ);
  if (!f) return 0;
  int n = f.parseInt();
  f.close();
  return n;
}

void sdWriteIndex(int n)
{
  if (!sdReady) return;
  SD.remove(SD_INDEXPATH);
  File f = SD.open(SD_INDEXPATH, O_WRITE | O_CREAT | O_TRUNC);
  if (!f) return;
  f.println(n);
  f.close();
}

// Open a new BLxxx.CSV and write the header row.
// Stores the full path in currentFile[].
bool sdOpenNewFile()
{
  if (!sdReady) return false;

  int idx = sdReadIndex();
  char fname[13];
  sprintf(fname, "BL%03d.CSV", idx % 1000);
  strncpy(currentFile, fname, sizeof(currentFile));   // root — no subdir

  if (SD.exists(currentFile)) SD.remove(currentFile);
  File f = SD.open(currentFile, O_WRITE | O_CREAT | O_TRUNC);
  if (!f)
  {
    currentFile[0] = '\0';
    return false;
  }
  f.println("ts,DO,Temp,pH,Turb,Sal,uploaded");
  f.flush();
  f.close();

  sdWriteIndex(idx + 1);
  currentFileRows = 0;

  return true;
}

// Append one validated row to the current backlog file.
bool sdAppendRow(uint32_t ts, float do_, float temp,
                 float ph,  float turb, float sal)
{
  if (!sdReady) return false;

  // Create first file if none exists yet
  if (strlen(currentFile) == 0)
    if (!sdOpenNewFile()) return false;

  // Roll to a new file if current one is full
  if (currentFileRows >= SD_FILE_MAX_ROWS)
    if (!sdOpenNewFile()) return false;

  // O_WRITE | O_CREAT | O_APPEND — correct flags for appending on Arduino SD.
  // FILE_WRITE opens at position 0 (overwrites). f.seek(f.size()) is
  // unreliable after FILE_WRITE open on some SD library versions.
  File f = SD.open(currentFile, O_WRITE | O_CREAT | O_APPEND);
  if (!f)
  {
    return false;
  }

  f.print(ts);        f.print(",");
  f.print(do_,  2);   f.print(",");
  f.print(temp, 2);   f.print(",");
  f.print(ph,   2);   f.print(",");
  f.print(turb, 2);   f.print(",");
  f.print(sal,  2);   f.println(",0");   // uploaded=0
  f.flush();
  f.close();

  currentFileRows++;
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Handle LOG_END — verify CRC and write row
// ─────────────────────────────────────────────────────────────────────────────
void handleLogEnd(const String &line)
{
  // Validate that a data line was successfully parsed.
  // CRC removed — parse validation (all 6 fields present) is sufficient.
  if (logTs == 0)
  {
    Serial1.println("LOG_NAK");
    return;
  }

  // Skip NaN rows — ACK anyway so ESP32 doesn't retry a bad cycle
  if (isnan(logDO) || isnan(logTemp) || isnan(logPH) ||
      isnan(logTurb) || isnan(logSal))
  {
    Serial1.println("LOG_ACK");
    return;
  }

  if (sdAppendRow(logTs, logDO, logTemp, logPH, logTurb, logSal))
  {
    Serial1.println("LOG_ACK");
  }
  else
  {
    Serial1.println("LOG_NAK");
  }
}


// ─────────────────────────────────────────────────────────────────────────────
//  RPTR.TXT — replay pointer (last uploaded timestamp)
// ─────────────────────────────────────────────────────────────────────────────
uint32_t rptrRead()
{
  File f = SD.open(SD_RPTRPATH, FILE_READ);
  if (!f) return 0;
  uint32_t ts = (uint32_t)f.parseInt();
  f.close();
  return ts;
}

void rptrWrite(uint32_t ts)
{
  SD.remove(SD_RPTRPATH);
  File f = SD.open(SD_RPTRPATH, O_WRITE | O_CREAT | O_TRUNC);
  if (!f) return;
  f.println(ts);
  f.flush();
  f.close();
}

// ─────────────────────────────────────────────────────────────────────────────
//  Replay — send N pending rows to ESP32 after REPLAY_REQ
//  Reads BLxxx.CSV sequentially, sends rows with uploaded=0 after afterTs.
//  Sends REPLAY_EMPTY if no pending rows found.
// ─────────────────────────────────────────────────────────────────────────────
void handleReplayReq(const String &line)
{
  if (!sdReady || strlen(currentFile) == 0)
  {
    Serial1.println("REPLAY_EMPTY");
    return;
  }

  // Parse afterTs from "REPLAY_REQ,<ts>"
  int comma = line.indexOf(',');
  uint32_t afterTs = (comma >= 0) ? (uint32_t)line.substring(comma + 1).toInt() : 0;

  File f = SD.open(currentFile, FILE_READ);
  if (!f) { Serial1.println("REPLAY_EMPTY"); return; }

  // Skip header
  if (f.available()) f.readStringUntil('\n');

  // Single pass — send MAX_ROWS then count remaining without seeking back.
  // Avoids f.seek() which is unreliable on Arduino SD library.
  const int MAX_ROWS = 10;
  int      sent    = 0;
  int      skipped = 0;   // pending rows after the page (remaining)
  uint32_t lastTs  = afterTs;

  while (f.available())
  {
    String row = f.readStringUntil('\n'); row.trim();
    if (row.length() == 0) continue;
    if (!row.endsWith(",0")) continue;   // skip already-uploaded rows

    int c = row.indexOf(',');
    if (c <= 0) continue;
    uint32_t ts = (uint32_t)row.substring(0, c).toInt();
    if (ts <= afterTs) continue;   // skip rows already confirmed

    if (sent < MAX_ROWS)
    {
      // Send this row — small delay lets ESP32 Serial2 buffer drain between lines
    String data = row.substring(0, row.length() - 2);   // strip ,0
    Serial1.print("REPLAY_DATA,"); Serial1.println(data);
    Serial1.flush();   // ensure line fully transmitted before next SD read
    lastTs = ts;
    sent++;
    }
    else
    {
      // Already sent MAX_ROWS — just count what's left
      skipped++;
    }
  }
  f.close();

  if (sent == 0)
  {
    Serial1.println("REPLAY_EMPTY");
      return;
  }

  Serial1.print("REPLAY_END,");
  Serial1.print(lastTs);
  Serial1.print(",");
  Serial1.println(skipped);

}

// ─────────────────────────────────────────────────────────────────────────────
//  Replay — handle REPLAY_ACK from ESP32
//  Mark rows as uploaded=1 in CSV, update RPTR.TXT.
//  Rewrites the file — SD FAT has no in-place line edit.
// ─────────────────────────────────────────────────────────────────────────────
void handleReplayAck(const String &line)
{
  int comma = line.indexOf(',');
  if (comma < 0) return;
  uint32_t markTs = (uint32_t)line.substring(comma + 1).toInt();

  if (!sdReady || strlen(currentFile) == 0) return;

  // Rewrite CSV marking rows with ts <= markTs as uploaded=1
  char tmpFile[] = "TMP.CSV";
  SD.remove(tmpFile);

  File src = SD.open(currentFile, FILE_READ);
  File dst = SD.open(tmpFile, O_WRITE | O_CREAT | O_TRUNC);
  if (!src || !dst)
  {
    if (src) src.close();
    if (dst) dst.close();
    return;
  }

  bool first = true;
  while (src.available())
  {
    String row = src.readStringUntil('\n'); row.trim();
    if (row.length() == 0) continue;
    if (first) { dst.println(row); first = false; continue; }   // header

    int c = row.indexOf(',');
    if (c > 0)
    {
      uint32_t rowTs = (uint32_t)row.substring(0, c).toInt();
      if (rowTs <= markTs && row.endsWith(",0"))
      {
        // Replace ,0 with ,1
        dst.println(row.substring(0, row.length() - 1) + "1");
        continue;
      }
    }
    dst.println(row);
  }
  dst.flush();
  src.close();
  dst.close();

  // Atomic swap: remove original, copy tmp → original
  SD.remove(currentFile);
  File t = SD.open(tmpFile, FILE_READ);
  File o = SD.open(currentFile, O_WRITE | O_CREAT | O_TRUNC);
  if (t && o) { while (t.available()) o.write(t.read()); o.flush(); }
  if (t) t.close();
  if (o) o.close();
  SD.remove(tmpFile);

  // Update replay pointer
  rptrWrite(markTs);
}

// ─────────────────────────────────────────────────────────────────────────────
//  Dispatch incoming lines from ESP32
// ─────────────────────────────────────────────────────────────────────────────
void handleEspLine(const String &line)
{
  // ── Aerator commands ─────────────────────────────────────────────────────
  if (line == "AERATOR_ON")
  {
    digitalWrite(RELAY_PIN, LOW);
    Serial1.println("ACK_ON");
    return;
  }
  if (line == "AERATOR_OFF")
  {
    digitalWrite(RELAY_PIN, HIGH);
    Serial1.println("ACK_OFF");
    return;
  }

  // ── LED indicator commands ────────────────────────────────────────────────
  // Driven by ESP32 DO threshold evaluation — independent of aerator state.
  // GREEN = DO safe (≥ 4.00), RED = DO alert (< 3.95), hold in between.
  if (line == "LED_GREEN")
  {
    digitalWrite(LED_PIN, HIGH);   // NO contact — green LED on
    return;
  }
  if (line == "LED_RED")
  {
    digitalWrite(LED_PIN, LOW);    // NC contact — red LED on
    return;
  }

  // ── Replay commands ──────────────────────────────────────────────────────
  if (line.startsWith("REPLAY_REQ,")) { handleReplayReq(line); return; }
  if (line.startsWith("REPLAY_ACK,")) { handleReplayAck(line); return; }

  // ── Case 4: RPTR_REQ — ESP32 boot query for pending rows ─────────────────
  if (line == "RPTR_REQ")
  {
    uint32_t ts      = rptrRead();
    int      pending = 0;

    // Count uploaded=0 rows in current backlog file
    // This is the definitive source of truth — no Firebase flag needed
    if (sdReady && strlen(currentFile) > 0)
    {
      File f = SD.open(currentFile, FILE_READ);
      if (f)
      {
        if (f.available()) f.readStringUntil('\n');   // skip header
        while (f.available())
        {
          String row = f.readStringUntil('\n'); row.trim();
          if (row.length() > 0 && row.endsWith(",0")) pending++;
        }
        f.close();
      }
    }

    // Format: RPTR,<last_confirmed_ts>,<pending_count>
    Serial1.print("RPTR,"); Serial1.print(ts);
    Serial1.print(","); Serial1.println(pending);
    return;
  }

  // ── LOG_OPEN — start a new isolated backlog session file ──────────────────
  if (line == "LOG_OPEN")
  {
    // Force a new BLxxx.CSV regardless of whether one is already open.
    // Clears currentFile so sdOpenNewFile() creates the next indexed file.
    // Also resets RPTR.TXT so REPLAY_REQ starts from ts=0 for this session.
    currentFile[0] = '\0';
    currentFileRows = 0;
    SD.remove("RPTR.TXT");
    return;
  }

  // ── LOG_CLOSE — outage session ended, replay may follow ───────────────────
  if (line == "LOG_CLOSE")
  {
    // currentFile stays set — REPLAY_REQ will read it
    return;
  }

  // ── LOG_BEGIN ─────────────────────────────────────────────────────────────
  if (line == "LOG_BEGIN")
  {
    inLogPacket = true;
    logTs = 0;
    logDO = NAN; logTemp = NAN; logPH   = NAN;
    logTurb = NAN; logSal = NAN;
    return;
  }

  // ── Inside LOG packet ─────────────────────────────────────────────────────
  if (inLogPacket)
  {
    if (line.startsWith("LOG_END"))
    {
      handleLogEnd(line);
      inLogPacket = false;
      return;
    }

    // Data line: ts,DO,Temp,pH,Turb,Sal
    // AVR sscanf cannot reliably mix %lu and %f in one format string.
    // Parse manually by splitting on commas using indexOf/substring.
    bool parseOk = false;
    {
      String s = line;
      int i0 = s.indexOf(',');
      int i1 = s.indexOf(',', i0 + 1);
      int i2 = s.indexOf(',', i1 + 1);
      int i3 = s.indexOf(',', i2 + 1);
      int i4 = s.indexOf(',', i3 + 1);

      if (i0 > 0 && i1 > 0 && i2 > 0 && i3 > 0 && i4 > 0)
      {
        logTs   = (uint32_t)s.substring(0,  i0).toInt();
        logDO   = s.substring(i0 + 1, i1).toFloat();
        logTemp = s.substring(i1 + 1, i2).toFloat();
        logPH   = s.substring(i2 + 1, i3).toFloat();
        logTurb = s.substring(i3 + 1, i4).toFloat();
        logSal  = s.substring(i4 + 1).toFloat();
        parseOk = true;
      }
    }

    if (!parseOk)
    return;
  }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Sensor reading functions
// ─────────────────────────────────────────────────────────────────────────────
float readTemperature()
{
  tempSensor.requestTemperatures();
  return tempSensor.getTempCByIndex(0);
}

float convertTurbidity()
{
  int   raw = analogRead(TURB_PIN);
  float v   = raw * (5.0f / 1023.0f);
  float ntu = (Vclear - v) / (Vclear - Vmax) * NTUmax;
  return max(0.0f, ntu);
}

// ─────────────────────────────────────────────────────────────────────────────
//  pH — non-blocking ADC collection
//  Call phTick() every loop() iteration. It takes one ADC reading every
//  PH_READ_INTERVAL_MS. After PH_READ_COUNT readings, it computes the
//  trimmed mean and sets phReady=true with the result in phResult.
//  No delay() — loop() remains fully responsive throughout.
// ─────────────────────────────────────────────────────────────────────────────
void phTick()
{
  if (millis() - lastPhReadMs < PH_READ_INTERVAL_MS) return;
  lastPhReadMs = millis();

  phBuf[phBufIdx++] = analogRead(PH_PIN);

  if (phBufIdx < PH_READ_COUNT) return;   // not enough readings yet

  // Sort buffer (bubble sort — same as original)
  for (int i = 0; i < PH_READ_COUNT - 1; i++)
    for (int j = i + 1; j < PH_READ_COUNT; j++)
      if (phBuf[i] > phBuf[j]) { int t = phBuf[i]; phBuf[i] = phBuf[j]; phBuf[j] = t; }

  // Trimmed mean — discard lowest 2 and highest 2
  unsigned long avg = 0;
  for (int i = 2; i < PH_READ_COUNT - 2; i++) avg += phBuf[i];
  float v = (float)avg * 5.0f / 1024.0f / (PH_READ_COUNT - 4);
  phResult = -5.70f * v + calibration_value;
  phReady  = true;
  phBufIdx = 0;   // reset for next collection cycle
}

int16_t readDO(uint32_t vmv, uint8_t tc)
{
#if TWO_POINT_CALIBRATION == 0
  uint16_t Vs = (uint32_t)CAL1_V + 35*tc - CAL1_T*35;
#else
  uint16_t Vs = (int16_t)((int8_t)tc - CAL2_T) *
                (CAL1_V - CAL2_V) / (CAL1_T - CAL2_T) + CAL2_V;
#endif
  return (vmv * DO_Table[tc] / Vs);
}

float convertDO(float tempC)
{
  uint8_t  ti  = constrain((int)tempC, 0, 40);
  uint16_t raw = analogRead(DO_PIN);
  uint32_t vmv = (uint32_t)VREF * raw / ADC_RES;
  return readDO(vmv, ti) / 100.0f + 2.7f;   // +2.7 offset calibration
}

float estimateSalinity(float temp, float ph)
{
  float EC = 15000.0f * (1 + 0.02f*(temp-25)) * (1 + 0.015f*(ph-7));
  return EC * 0.00065f;
}

float readBatteryVoltage()
{
  // ADS1115 ch0, GAIN_ONE (±4.096V, 0.125mV/LSB)
  // Voltage divider: 30k top / 10k bottom (ratio 0.25)
  // Calibrated from DMM (13.35V): V = raw × 0.00050404
  //   Base formula: raw × (4.096/32768) / 0.25 = raw × 0.000500
  //   Correction factor 1.008 (resistor tolerance) applied
  int16_t raw = ads.readADC_SingleEnded(0);
  return raw * 0.00050404f;
}

float readCurrent()
{
  // ADS1115 ch1, GAIN_ONE (±4.096V, 0.125mV/LSB)
  // ACS712 current sensor — 2-point calibration from DMM measurements:
  //   I (A) = (raw × 0.000125 - 0.553320) / 0.001429
  //   Verified: OFF=117.5mA (DMM=118mA), ON=327.5mA (DMM=328mA)
  int16_t raw = ads.readADC_SingleEnded(1);
  float   I   = (raw * 0.000125f - 0.553320f) / 0.001429f;
  return  I;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Send raw dataset to ESP32
// ─────────────────────────────────────────────────────────────────────────────
void sendRawDataset()
{
  DateTime now       = rtc.now();
  uint32_t timestamp = now.unixtime() + (SAMPLE_COUNT / 2);

  Serial1.println("RAW_BEGIN");
  Serial1.print("TS,"); Serial1.println(timestamp);

  for (int i = 0; i < SAMPLE_COUNT; i++)
  {
    Serial1.print(i);                   Serial1.print(",");
    Serial1.print(DO_buffer[i]);        Serial1.print(",");
    Serial1.print(Temp_buffer[i]);      Serial1.print(",");
    Serial1.print(pH_buffer[i]);        Serial1.print(",");
    Serial1.print(Turb_buffer[i]);      Serial1.print(",");
    Serial1.print(Sal_buffer[i]);       Serial1.print(",");
    Serial1.print(Volt_buffer[i]);      Serial1.print(",");
    Serial1.println(Curr_buffer[i]);
  }

  Serial1.println("RAW_END");
}

// ─────────────────────────────────────────────────────────────────────────────
//  DUMP command — reads current backlog file and prints to USB Serial
//  Triggered by typing "DUMP" in Arduino Serial Monitor (Serial0).
//  Read-only — SD card contents are not modified.
// ─────────────────────────────────────────────────────────────────────────────


// ─────────────────────────────────────────────────────────────────────────────
//  setup
// ─────────────────────────────────────────────────────────────────────────────
void setup()
{
  Serial.begin(115200);
  Serial1.begin(115200);

  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, HIGH);   // aerator OFF (active-low)
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);     // start GREEN — safe until proven otherwise

  Wire.begin();
  SPI.begin();
  tempSensor.begin();
  rtc.begin();
  ads.begin();
  ads.setGain(GAIN_ONE);   // GAIN_ONE (±4.096V) — GAIN_TWO clips at 2.048V
                            // Voltage divider output ~3.09V, ACS712 zero ~2.5V

  sdInit();   // non-fatal — will retry every SD_REINIT_MS if absent

  // Case 6: Complete interrupted ACK file rewrite if TMP.CSV exists from
  // a previous reset during handleReplayAck().
  if (sdReady && SD.exists("TMP.CSV"))
  {
    // Determine which BLxxx.CSV TMP.CSV was replacing
    // We use currentFile (restored by sdInit) as the target
    if (strlen(currentFile) > 0)
    {
      if (SD.exists(currentFile)) SD.remove(currentFile);
      // Copy TMP.CSV to currentFile
      File src = SD.open("TMP.CSV", FILE_READ);
      File dst = SD.open(currentFile, O_WRITE | O_CREAT | O_TRUNC);
      if (src && dst)
      {
        while (src.available()) dst.write(src.read());
        dst.flush();
      }
      if (src) src.close();
      if (dst) dst.close();
    }
    SD.remove("TMP.CSV");
  }

  Serial.println("MEGA READY");
}

// ─────────────────────────────────────────────────────────────────────────────
//  loop
// ─────────────────────────────────────────────────────────────────────────────
void loop()
{
  // ── pH non-blocking tick ─────────────────────────────────────────────────
  // Runs every loop() — takes one ADC reading every 30ms, no blocking
  phTick();

  // ── SD health check ───────────────────────────────────────────────────────
  sdCheck();



  // ── Read ESP32 commands ───────────────────────────────────────────────────
  while (Serial1.available())
  {
    char c = Serial1.read();
    if (c != '\n') { espLine += c; continue; }

    String line = espLine; espLine = ""; line.trim();
    if (line.length() > 0) handleEspLine(line);
  }

  // ── Sensor sampling (non-blocking) ───────────────────────────────────────
  if (millis() - lastSampleTime >= SAMPLE_INTERVAL_MS)
  {
    float temp = readTemperature();

    DO_buffer[sampleIndex]   = convertDO(temp);
    Temp_buffer[sampleIndex] = temp;
    // Use latest non-blocking pH result — phTick() runs every loop() iteration
    // so phResult is always fresh (within PH_READ_COUNT × PH_READ_INTERVAL_MS)
    pH_buffer[sampleIndex]   = phResult;
    phReady = false;   // consume result
    Turb_buffer[sampleIndex] = convertTurbidity();
    Sal_buffer[sampleIndex]  = estimateSalinity(temp, pH_buffer[sampleIndex]);
    Volt_buffer[sampleIndex] = readBatteryVoltage();
    Curr_buffer[sampleIndex] = readCurrent();

    sampleIndex++;

    if (sampleIndex >= SAMPLE_COUNT)
    {
      sendRawDataset();
      sampleIndex = 0;
    }

    lastSampleTime = millis();
  }
}
