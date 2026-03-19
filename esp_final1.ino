/*
 * gatatae2.ino
 * ESP32 — Sensor processing, Firebase sync, aerator control, SD backlog trigger
 *
 * ── Aerator control hierarchy (highest → lowest priority) ────────────────────
 *   1. Fail-Safe STATE  : force OFF  (voltage / current / DO threshold)
 *   2. Fail-Safe MODE   : force Auto (network / Firebase error)
 *   3. Manual           : follow config/aerator/command from Firebase
 *   4. Automatic        : DO hysteresis (< 3.95 → ON, ≥ 4.00 → OFF, hold in between)
 *
 * ── Aerator command polling ───────────────────────────────────────────────────
 *   Single SSL session (fbdo only). No persistent stream.
 *   pollFirebaseCommands() reads mode + command every CMD_POLL_INTERVAL_MS.
 *   It is skipped if receivingDataset==true (mid-RAW packet) to avoid UART loss.
 *   Cached values are used by applyAeratorDecision() which runs every loop()
 *   iteration — completely decoupled from both RAW_END and poll timing.
 *   Max command latency = CMD_POLL_INTERVAL_MS (default 1000ms).
 *
 * ── SD backlog logic ─────────────────────────────────────────────────────────
 *   Entry : SD_FAIL_ENTRY consecutive upload failures  → start backlogging
 *   Exit  : SD_FAIL_EXIT  consecutive upload successes → stop  backlogging
 *
 * ── Replay logic ────────────────────────────────────────────────────────────
 *   Triggered when network restores and pending backlog rows exist.
 *   Runs N rows per RAW_END cycle using the UART idle window.
 *   Rows uploaded to WaterQ_history/<ts>/ — same key as live history.
 *   Rows marked uploaded=1 on Mega only after Firebase confirms success.
 *   Network loss mid-replay: no ACK sent → Mega retains position → safe resume.
 *   System restart mid-replay: RPTR_REQ on boot reads last confirmed position.
 *
 * ── Replay protocol (ESP32 ↔ Mega, after RAW_END) ──────────────────────────
 *   ESP32 → Mega: REPLAY_REQ,<last_uploaded_ts>
 *   Mega  → ESP32: REPLAY_DATA,<ts>,<DO>,<Temp>,<pH>,<Turb>,<Sal>  (×N)
 *   Mega  → ESP32: REPLAY_END,<last_ts>,<rows_remaining>
 *   ESP32 uploads to Firebase, then:
 *   ESP32 → Mega: REPLAY_ACK,<last_ts>   (only on full success)
 *   OR     Mega: REPLAY_EMPTY            (no pending rows)
 *
 * ── Firebase nodes ───────────────────────────────────────────────────────────
 *   WaterQ_cycle/                        (1 JSON write/cycle — live snapshot)
 *     timestamp, DO, Temp, pH, Turb, Sal
 *   WaterQ_history/<timestamp>/          (1 JSON write/cycle — appended record)
 *     timestamp, DO, Temp, pH, Turb, Sal
 *   Power_monitor/                       (1 JSON write/cycle — live snapshot)
 *     voltage, current, battery_pct (SoC% — updated on resting voltage, always present)
 *   config/aerator/                      (individual writes — control state)
 *     mode, command        (app writes)
 *     state, ack           (ESP writes)
 *     failsafe, failsafe_mode (ESP writes)
 *   config/sd/
 *     logging              (ESP writes)
 */

#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include <math.h>
#include "time.h"

// ─── UART pins ───────────────────────────────────────────────────────────────
#define RXD2 16
#define TXD2 17

// ─── Credentials ─────────────────────────────────────────────────────────────
#define WIFI_SSID     "SBG6700AC-89F3D"
#define WIFI_PASSWORD "charizard006"

#define API_KEY      "AIzaSyBLahiL7WFpeDmoWV3ZlRCg288Shwxw_EE"
#define DATABASE_URL "https://prototypefishda-default-rtdb.asia-southeast1.firebasedatabase.app/"

#define USER_EMAIL    "gataw.support@gmail.com"
#define USER_PASSWORD "Fishda-67"

// ─── Sampling configuration ──────────────────────────────────────────────────
#define SAMPLE_COUNT        30
#define SAMPLE_INTERVAL_MS  2000UL

// ─── Derived timing ───────────────────────────────────────────────────────────
#define CYCLE_DURATION_MS    ((unsigned long)SAMPLE_COUNT * SAMPLE_INTERVAL_MS)
#define FB_WRITE_INTERVAL_MS   (CYCLE_DURATION_MS + 2000UL)
#define ACK_TIMEOUT_MS       5000UL   // fixed — relay responds in <10ms, 5s is generous

// ─── ACK retries ─────────────────────────────────────────────────────────────
#define ACK_RETRIES 3

// ─── Fail-safe thresholds (entry) ────────────────────────────────────────────
#define FS_VOLT_ENTRY  12.0f
#define FS_CURR_ENTRY   5.0f
#define FS_DO_ENTRY    15.0f

// ─── Fail-safe thresholds (exit / hysteresis) ────────────────────────────────
#define FS_VOLT_EXIT   12.5f
#define FS_CURR_EXIT    4.5f
#define FS_DO_EXIT     14.5f
#define FS_NET_LOSS_MS 10000UL  // 10s continuous loss before failsafe mode triggers

// ─── DO auto-control hysteresis ──────────────────────────────────────────────
#define AUTO_DO_ON   3.95f
#define AUTO_DO_OFF  4.00f

// ─── LED indicator DO thresholds ─────────────────────────────────────────────
// Independent of aerator — reflects water quality state only.
// Uses same hysteresis band to avoid flicker at boundary.
// GREEN: DO ≥ LED_DO_SAFE  (water quality OK)
// RED:   DO <  LED_DO_ALERT (water quality alert)
// Hold:  LED_DO_ALERT ≤ DO < LED_DO_SAFE (no change, prevent rapid switching)
#define LED_DO_ALERT  3.95f   // below this → RED
#define LED_DO_SAFE   4.00f   // at or above this → GREEN

// ─── SD backlog hysteresis (time-based, cycle-rate independent) ──────────────
// Entry: SD_FAIL_ENTRY_MS of continuous upload failures  → begin backlogging
// Exit : SD_FAIL_EXIT_MS  of continuous upload successes → stop  backlogging
// A single transient error/success resets the respective timer.
// Independent of SAMPLE_COUNT / CYCLE_DURATION — same behaviour at any rate.
#define SD_FAIL_ENTRY_MS  180000UL   // 3 minutes continuous failure  → start SD log
#define SD_FAIL_EXIT_MS    30000UL   // 30 seconds continuous success → stop  SD log

// ─── LOG ACK timeout ─────────────────────────────────────────────────────────
#define LOG_ACK_TIMEOUT_MS  2000UL

// ─── Firebase paths ───────────────────────────────────────────────────────────
#define FB_MODE          "config/aerator/mode"
#define FB_COMMAND       "config/aerator/command"
#define FB_STATE         "config/aerator/state"
#define FB_ACK           "config/aerator/ack"
#define FB_FAILSAFE      "config/aerator/failsafe"
#define FB_FAILSAFE_MODE "config/aerator/failsafe_mode"
#define FB_SD_LOGGING    "config/sd/logging"

// ─── Firebase objects ────────────────────────────────────────────────────────
FirebaseData   fbdo;   // single object — one SSL session only
FirebaseAuth   auth;
FirebaseConfig config;

// ─── Raw sample buffers ──────────────────────────────────────────────────────
float DO_raw[SAMPLE_COUNT];
float Temp_raw[SAMPLE_COUNT];
float pH_raw[SAMPLE_COUNT];
float Turb_raw[SAMPLE_COUNT];
float Sal_raw[SAMPLE_COUNT];
float Volt_raw[SAMPLE_COUNT];
float Curr_raw[SAMPLE_COUNT];

bool     receivingDataset = false;
uint32_t cycleTimestamp   = 0;

// ─── Processed values ────────────────────────────────────────────────────────
float PDO, PTemp, PpH, PTurb, PSal, PVolt, PCurr;

// ─── Aerator control ─────────────────────────────────────────────────────────
enum AeratorMode  { MODE_AUTO, MODE_MANUAL };
enum AeratorState { STATE_OFF, STATE_ON };

AeratorMode  aeratorMode     = MODE_AUTO;
AeratorState aeratorState    = STATE_OFF;
AeratorState lastSentCommand = STATE_OFF;

bool          failsafeActive     = false;
bool          failsafeModeActive = false;
unsigned long fsNetLossStart     = 0;    // millis() when network loss began

// ─── Battery SoC ─────────────────────────────────────────────────────────────
// Updated only when aerator is OFF (resting voltage = accurate SoC reading)
// Retained and reused when aerator is ON — avoids load sag distortion
float lastBatterySoC = -1.0f;   // -1 = not yet computed

// ─── LED indicator state ──────────────────────────────────────────────────────
// true = GREEN (safe), false = RED (alert)
// Starts green — safe until first valid PDO reading
bool ledGreen = true;

// ─── Aerator ACK tracking ─────────────────────────────────────────────────────
bool          pendingAck      = false;
AeratorState  pendingAckState = STATE_OFF;
unsigned long ackSentTime     = 0;
int           ackRetryCount   = 0;

// ─── Firebase write rate-limit ───────────────────────────────────────────────
unsigned long lastFbWriteTime     = 0;

// ─── WiFi reconnect state (non-blocking) ────────────────────────────────────
// Reconnect is attempted in the background so loop() keeps running,
// RAW_END keeps firing, and updateSdLogging() keeps counting failures.
#define WIFI_RETRY_INTERVAL_MS  5000UL   // attempt reconnect every 5s
bool          wifiReconnecting  = false;
unsigned long lastWifiRetryMs   = 0;

// ─── Replay config ───────────────────────────────────────────────────────────
// N rows uploaded to Firebase per RAW_END cycle.
// Derived from cycle duration — each setJSON ≈ 400ms, 50% safety margin.
#define REPLAY_ROWS_PER_CYCLE  max(1, (int)(CYCLE_DURATION_MS / 800UL))
#define REPLAY_REQ_TIMEOUT_MS  3000UL   // ms to wait for Mega REPLAY_DATA/EMPTY

// ─── SD backlog state ────────────────────────────────────────────────────────
bool          sdLogging          = false;   // currently backlogging?
unsigned long failStartMs        = 0;       // millis() when first failure began
unsigned long passStartMs        = 0;       // millis() when recovery began
bool          inFailWindow       = false;   // failure timer running
bool          inPassWindow       = false;   // recovery timer running

// LOG ACK tracking
bool          pendingLogAck  = false;
unsigned long logAckSentTime = 0;

// ─── Replay state machine ────────────────────────────────────────────────────
enum ReplayState { REPLAY_IDLE, REPLAY_REQUESTING, REPLAY_UPLOADING, REPLAY_CONFIRMING };
ReplayState   replayState       = REPLAY_IDLE;
uint32_t      replayLastTs      = 0;    // last ts successfully uploaded to Firebase
uint32_t      replayPageLastTs  = 0;    // last ts in current page (from REPLAY_END)
int           replayRowsRemain  = 0;    // rows remaining after current page
unsigned long replayReqSentMs   = 0;    // timestamp of last REPLAY_REQ (for timeout)
bool          replayPendingRows = false; // rows buffered waiting for Firebase upload
// Case 3 fix: survives REQ timeout so replayTick() keeps retrying
// Set true when LOG_CLOSE is sent, cleared only when remaining=0
bool          replayEverStarted = false;

// Buffered replay rows (max REPLAY_ROWS_PER_CYCLE)
struct ReplayRow { uint32_t ts; float DO, Temp, pH, Turb, Sal; };
#define REPLAY_BUF_SIZE  20
ReplayRow     replayBuf[REPLAY_BUF_SIZE];
int           replayBufCount    = 0;

// ─── Command poll cache ──────────────────────────────────────────────────────
// pollFirebaseCommands() reads Firebase every CMD_POLL_INTERVAL_MS and updates
// these. applyAeratorDecision() reads only these — never blocks on Firebase.
#define CMD_POLL_INTERVAL_MS  1000UL   // how often to read mode+command from Firebase
AeratorMode  cachedMode    = MODE_AUTO;
AeratorState cachedCommand = STATE_OFF;
unsigned long lastPollMs   = 0;
bool          pollPending  = false;

// ─── Boot reconciliation ─────────────────────────────────────────────────────
// On first poll after boot, ESP32 reads Firebase state and reconciles
// the relay without overwriting the user's command or state.
bool bootReconcileDone = false;

// ─── UART receive buffer ─────────────────────────────────────────────────────
String megaLine = "";

// CRC-8 removed — Mega uses parse validation instead

// ─────────────────────────────────────────────────────────────────────────────
//  Network helper
// ─────────────────────────────────────────────────────────────────────────────
bool isNetworkOk()
{
  return (WiFi.status() == WL_CONNECTED) && Firebase.ready();
}

// ─────────────────────────────────────────────────────────────────────────────
//  Aerator command helpers
// ─────────────────────────────────────────────────────────────────────────────
void sendAeratorCommand(AeratorState target)
{
  Serial2.println(target == STATE_ON ? "AERATOR_ON" : "AERATOR_OFF");
  pendingAck      = true;
  pendingAckState = target;
  ackSentTime     = millis();
  ackRetryCount   = 0;
}

void checkAckTimeout()
{
  if (!pendingAck) return;
  if (millis() - ackSentTime < ACK_TIMEOUT_MS) return;
  ackRetryCount++;
  if (ackRetryCount < ACK_RETRIES)
  {
    sendAeratorCommand(pendingAckState);
  }
  else
  {
    pendingAck    = false;
    ackRetryCount = 0;
  }
}

void handleMegaAck(const String &line)
{
  if (!pendingAck) return;
  bool ok = (line == "ACK_ON"  && pendingAckState == STATE_ON) ||
            (line == "ACK_OFF" && pendingAckState == STATE_OFF);
  if (!ok) return;

  pendingAck      = false;
  aeratorState    = pendingAckState;
  lastSentCommand = aeratorState;

  if (isNetworkOk())
  {
    Firebase.RTDB.setString(&fbdo, FB_STATE,
      aeratorState == STATE_ON ? "on" : "off");
    Firebase.RTDB.setBool(&fbdo, FB_ACK, true);
  }
}

// ─────────────────────────────────────────────────────────────────────────────
//  SD backlog — send one LOG packet to Mega
//  Skips silently if any logged value is NaN (Decision 3).
// ─────────────────────────────────────────────────────────────────────────────
void sendLogPacket()
{
  if (isnan(PDO) || isnan(PTemp) || isnan(PpH) || isnan(PTurb) || isnan(PSal))
  {
    return;
  }

  String data = String(cycleTimestamp)  + "," +
                String(PDO,   2) + "," +
                String(PTemp, 2) + "," +
                String(PpH,   2) + "," +
                String(PTurb, 2) + "," +
                String(PSal,  2);

  Serial2.println("LOG_BEGIN");
  Serial2.println(data);
  Serial2.println("LOG_END");

  pendingLogAck  = true;
  logAckSentTime = millis();

}

// ─────────────────────────────────────────────────────────────────────────────
//  Replay — upload buffered rows to WaterQ_history in Firebase
//  Called from replayHandleEnd() after REPLAY_END received.
//  Returns true if all rows in buffer uploaded successfully.
// ─────────────────────────────────────────────────────────────────────────────
bool replayUploadBuffer()
{
  // Upload all buffered rows. Do NOT update replayLastTs here —
  // replayLastTs is updated from replayPageLastTs only after ACK is sent.
  // This ensures replayLastTs always reflects what Mega confirmed, not
  // what the buffer happened to contain.
  for (int i = 0; i < replayBufCount; i++)
  {
    ReplayRow &r = replayBuf[i];
    FirebaseJson j;
    j.set("timestamp", (int)r.ts);
    j.set("DO",   r.DO);
    j.set("Temp", r.Temp);
    j.set("pH",   r.pH);
    j.set("Turb", r.Turb);
    j.set("Sal",  r.Sal);

    String path = "WaterQ_history/"; path += r.ts;
    if (!Firebase.RTDB.setJSON(&fbdo, path.c_str(), &j))
    {
      return false;
    }
    Serial.println("OK");
  }
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Replay — send REPLAY_REQ to Mega (called after RAW_END in idle UART window)
// ─────────────────────────────────────────────────────────────────────────────
void replayRequest()
{
  if (!isNetworkOk())                return;
  if (replayState != REPLAY_IDLE)    return;

  replayBufCount  = 0;
  replayState     = REPLAY_REQUESTING;
  replayReqSentMs = millis();

  Serial2.print("REPLAY_REQ,"); Serial2.println(replayLastTs);
}

// ─────────────────────────────────────────────────────────────────────────────
//  Replay — handle incoming REPLAY_DATA line from Mega
// ─────────────────────────────────────────────────────────────────────────────
void replayHandleData(const String &line)
{
  // Format: REPLAY_DATA,<ts>,<DO>,<Temp>,<pH>,<Turb>,<Sal>
  if (replayState == REPLAY_REQUESTING) replayState = REPLAY_UPLOADING;
  if (replayState != REPLAY_UPLOADING)  return;
  if (replayBufCount >= REPLAY_BUF_SIZE) return;   // buffer full — drop (shouldn't happen)

  ReplayRow r;
  // Parse using indexOf — avoids AVR sscanf %lu/%f mixing issue
  String s = line.substring(12);   // skip "REPLAY_DATA,"
  int i0 = s.indexOf(',');
  int i1 = s.indexOf(',', i0 + 1);
  int i2 = s.indexOf(',', i1 + 1);
  int i3 = s.indexOf(',', i2 + 1);
  int i4 = s.indexOf(',', i3 + 1);

  if (i0 < 0 || i4 < 0)
  {
    return;
  }

  r.ts   = (uint32_t)s.substring(0,      i0).toInt();
  r.DO   = s.substring(i0 + 1, i1).toFloat();
  r.Temp = s.substring(i1 + 1, i2).toFloat();
  r.pH   = s.substring(i2 + 1, i3).toFloat();
  r.Turb = s.substring(i3 + 1, i4).toFloat();
  r.Sal  = s.substring(i4 + 1).toFloat();

  replayBuf[replayBufCount++] = r;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Replay — handle REPLAY_END from Mega, upload buffer, send ACK or retry
// ─────────────────────────────────────────────────────────────────────────────
void replayHandleEnd(const String &line)
{
  // Format: REPLAY_END,<last_ts>,<rows_remaining>
  // OR:     REPLAY_EMPTY
  if (line == "REPLAY_EMPTY")
  {
    replayEverStarted = false;   // Case 3: clear — Mega confirmed nothing left
    replayState = REPLAY_IDLE;
    return;
  }

  if (replayState != REPLAY_UPLOADING) return;

  // Parse: REPLAY_END,<lastTs>,<remaining>
  // Use indexOf from 0 — searching from 11 skips the first comma and misses remaining.
  int c1 = line.indexOf(',');          // comma after "REPLAY_END" — position 10
  int c2 = (c1 >= 0) ? line.indexOf(',', c1 + 1) : -1;   // comma between ts and remaining
  replayPageLastTs = (c1 >= 0 && c2 >= 0) ? (uint32_t)line.substring(c1+1, c2).toInt() : 0;
  replayRowsRemain = (c2 >= 0) ? line.substring(c2 + 1).toInt() : 0;


  if (replayBufCount == 0)
  {
    // No rows received — something went wrong, retry
    replayState = REPLAY_IDLE;
    return;
  }

  // Upload buffer to Firebase
  if (!isNetworkOk())
  {
    replayState = REPLAY_IDLE;
    return;
  }

  replayState = REPLAY_CONFIRMING;

  if (replayUploadBuffer())
  {
    // ACK only up to the last row actually received in buffer.
    // If bufCount < what Mega sent (RX overflow), only confirm what we have.
    // Mega will re-send unconfirmed rows on next REPLAY_REQ.
    uint32_t ackTs = (replayBufCount > 0) ? replayBuf[replayBufCount-1].ts : 0;

    if (ackTs == 0)
    {
      replayState = REPLAY_IDLE;
    }
    else
    {
      replayLastTs = ackTs;
      Serial2.print("REPLAY_ACK,"); Serial2.println(ackTs);

      if (ackTs < replayPageLastTs)
      {
        // Partial page received — force remaining > 0 so next cycle requests more
        replayRowsRemain = max(1, replayRowsRemain);
      }
      else if (replayRowsRemain == 0)
      {
        replayEverStarted = false;   // Case 3: clear — nothing left
      }
      replayState = REPLAY_IDLE;
    }
  }
  else
  {
    // Upload failed — do NOT send ACK, Mega retains position
    replayState = REPLAY_IDLE;
  }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Replay — timeout watchdog (Mega didn't respond to REPLAY_REQ)
// ─────────────────────────────────────────────────────────────────────────────
void replayCheckTimeout()
{
  if (replayState != REPLAY_REQUESTING) return;
  if (millis() - replayReqSentMs < REPLAY_REQ_TIMEOUT_MS) return;
  replayState = REPLAY_IDLE;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Replay — trigger logic (called after uploadCycle each RAW_END)
//  Only fires when: network OK, replay idle, and replay is needed.
//  Replay needed = sdLogging was previously active OR replayLastTs > 0
//  (i.e. there are or were pending rows on SD)
// ─────────────────────────────────────────────────────────────────────────────
void replayTick(bool networkWasDown)
{
  if (!isNetworkOk())             return;
  if (replayState != REPLAY_IDLE) return;

  // Trigger replay when network restores after a logging session
  // OR when we know rows are pending (replayLastTs trail shows progress)
  // networkWasDown: set by updateSdLogging when sdLogging transitions false
  if (networkWasDown || replayRowsRemain > 0 || replayEverStarted)
    replayRequest();
}

// ─────────────────────────────────────────────────────────────────────────────
//  SD backlog hysteresis
//  uploadOk = true  → successful Firebase upload this cycle
//  uploadOk = false → failed Firebase upload this cycle
// ─────────────────────────────────────────────────────────────────────────────
// Returns true when sdLogging just transitioned from true→false
// (network recovered) — used by replayTick() to trigger replay.
// ─────────────────────────────────────────────────────────────────────────────
//  SD backlog hysteresis — time-based, cycle-rate independent.
//  uploadOk = true  : this cycle's live upload succeeded
//  uploadOk = false : this cycle's live upload failed (or network down)
//
//  Entry: SD_FAIL_ENTRY_MS of uninterrupted failures → start backlogging
//         Any success resets the failure timer — transient errors don't trigger.
//  Exit : SD_FAIL_EXIT_MS  of uninterrupted successes → stop backlogging
//         Any failure resets the recovery timer — unstable network doesn't stop.
//
//  Returns true when sdLogging just transitioned false (network recovered)
//  so replayTick() can fire immediately on the same RAW_END.
// ─────────────────────────────────────────────────────────────────────────────
bool updateSdLogging(bool uploadOk)
{
  // Note: justRecovered is no longer returned from here.
  // SD exit check and replay trigger run in checkSdRecovery() every loop().
  unsigned long now  = millis();
  bool justRecovered = false;   // kept for return signature compatibility

  if (uploadOk)
  {
    // Reset failure window — any success cancels failure accumulation
    inFailWindow = false;
    failStartMs  = 0;

    // Start recovery window if not already running
    if (!inPassWindow)
    {
      inPassWindow = true;
      passStartMs  = now;
    }
    // Exit check runs in checkSdRecovery() every loop() — not here
  }
  else
  {
    // Reset recovery window — any failure cancels recovery accumulation
    inPassWindow = false;
    passStartMs  = 0;

    if (!inFailWindow)
    {
      inFailWindow = true;
      failStartMs  = now;
    }

    // Check if failure threshold met
    if (!sdLogging && (now - failStartMs >= SD_FAIL_ENTRY_MS))
    {
      sdLogging        = true;
      inFailWindow     = false;
      replayLastTs      = 0;
      replayRowsRemain  = 0;
      replayEverStarted = false;   // Case 3: reset for new session
      replayState       = REPLAY_IDLE;
      if (isNetworkOk())
        Firebase.RTDB.setBool(&fbdo, FB_SD_LOGGING, true);
      Serial2.println("LOG_OPEN");
    }
  }

  // Send LOG packet this cycle if backlogging and no ACK pending
  if (sdLogging && !pendingLogAck)
    sendLogPacket();

  return justRecovered;
}

// ─────────────────────────────────────────────────────────────────────────────
//  SD recovery checker — runs every loop() iteration, fully independent of
//  RAW_END cycle timing. Stops SD logging after SD_FAIL_EXIT_MS of stable
//  uploads. Fires at its own rate so a 30s exit threshold works correctly
//  regardless of whether the cycle is 5s or 60s.
// ─────────────────────────────────────────────────────────────────────────────
void checkSdRecovery()
{
  if (!sdLogging)    return;   // not logging — nothing to check
  if (!inPassWindow) return;   // no recovery in progress

  if (millis() - passStartMs >= SD_FAIL_EXIT_MS)
  {
    sdLogging     = false;
    inPassWindow  = false;
    if (isNetworkOk())
      Firebase.RTDB.setBool(&fbdo, FB_SD_LOGGING, false);
    Serial2.println("LOG_CLOSE");
    replayEverStarted = true;   // Case 3: survives timeout, keeps retrying
    // Trigger replay immediately — don't wait for next RAW_END
    replayTick(true);
  }
}

// ─────────────────────────────────────────────────────────────────────────────
//  LOG ACK timeout — clear pending so next cycle can retry
// ─────────────────────────────────────────────────────────────────────────────
void checkLogAckTimeout()
{
  if (!pendingLogAck) return;
  if (millis() - logAckSentTime < LOG_ACK_TIMEOUT_MS) return;
  pendingLogAck = false;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Poll Firebase for mode + command
//  Called on a timer — skipped if mid-RAW packet to protect UART buffer.
//  Results cached in cachedMode / cachedCommand.
//  Never touches Serial2.
// ─────────────────────────────────────────────────────────────────────────────
// ─────────────────────────────────────────────────────────────────────────────
//  Boot reconciliation — runs ONCE after first successful Firebase connection.
//  Reads actual Firebase state instead of assuming defaults.
//  Mega always boots with relay OFF (hardware safe). ESP32 reads what Firebase
//  says the state should be and re-commands the Mega accordingly.
//  Does NOT overwrite FB_COMMAND or FB_STATE — just reads and acts.
// ─────────────────────────────────────────────────────────────────────────────
void bootReconcile()
{
  if (bootReconcileDone) return;
  if (!isNetworkOk()) return;


  // Read mode
  if (Firebase.RTDB.getString(&fbdo, FB_MODE))
  {
    String m = fbdo.stringData(); m.toLowerCase();
    cachedMode = (m == "manual") ? MODE_MANUAL : MODE_AUTO;
  }

  // Read command
  if (Firebase.RTDB.getString(&fbdo, FB_COMMAND))
  {
    String c = fbdo.stringData(); c.toLowerCase();
    cachedCommand = (c == "on") ? STATE_ON : STATE_OFF;
  }

  // Read last confirmed state — use as reference for what relay was before reset
  AeratorState fbState = STATE_OFF;
  if (Firebase.RTDB.getString(&fbdo, FB_STATE))
  {
    String s = fbdo.stringData(); s.toLowerCase();
    fbState = (s == "on") ? STATE_ON : STATE_OFF;
  }

  // Mega relay is always OFF after reset (hardware).
  // If Firebase says it should be ON, re-command it now.
  // applyAeratorDecision() will handle this naturally once
  // cachedMode/cachedCommand are set — but we force lastSentCommand
  // to STATE_OFF so the decision engine sees a mismatch and acts.
  lastSentCommand = STATE_OFF;   // reflect Mega's actual boot state
  aeratorState    = STATE_OFF;

  // Write STATE_OFF to Firebase to reflect Mega's actual boot state
  Firebase.RTDB.setString(&fbdo, FB_STATE, "off");
  Firebase.RTDB.setBool  (&fbdo, FB_ACK,   false);

  // Case 4: query Mega for last uploaded ts — detects pending rows
  // even when sdLogging=false (e.g. reset happened during replay)
  Serial2.println("RPTR_REQ");
  // Note: RPTR response handled in loop() serial reader above.
  // bootReconcileDone is set here so normal polling can begin,
  // RPTR response arrives async and primes replay if needed.

  bootReconcileDone = true;

  // Replay priming is now handled entirely by the RPTR_REQ response above.
  // Mega counts actual pending rows from SD — no Firebase flag needed.
  // RPTR response arrives async in loop() and sets replayRowsRemain if needed.
}

void pollFirebaseCommands()
{
  if (receivingDataset) return;            // skip if Mega is mid-transmission
  if (!isNetworkOk())   return;

  // Run boot reconciliation once before normal polling begins
  if (!bootReconcileDone) { bootReconcile(); return; }

  if (millis() - lastPollMs < CMD_POLL_INTERVAL_MS) return;
  lastPollMs = millis();

  if (Firebase.RTDB.getString(&fbdo, FB_MODE))
  {
    String m = fbdo.stringData(); m.toLowerCase();
    cachedMode = (m == "manual") ? MODE_MANUAL : MODE_AUTO;
  }
  if (Firebase.RTDB.getString(&fbdo, FB_COMMAND))
  {
    String c = fbdo.stringData(); c.toLowerCase();
    cachedCommand = (c == "on") ? STATE_ON : STATE_OFF;
  }
}

// ─────────────────────────────────────────────────────────────────────────────
//  LED indicator — called from RAW_END after processDataset()
//  Evaluates PDO against thresholds and sends LED_GREEN or LED_RED to Mega.
//  Uses hysteresis to prevent rapid switching at the boundary.
//  Completely independent of aerator mode or state.
// ─────────────────────────────────────────────────────────────────────────────
void applyLedIndicator()
{
  if (isnan(PDO)) return;   // no valid reading — hold current state

  bool newGreen = ledGreen;   // default: hold

  if      (PDO >= LED_DO_SAFE)  newGreen = true;    // safe zone → GREEN
  else if (PDO <  LED_DO_ALERT) newGreen = false;   // alert zone → RED
  // intermediate zone: hold current state

  if (newGreen == ledGreen) return;   // no change — don't send command

  ledGreen = newGreen;
  Serial2.println(ledGreen ? "LED_GREEN" : "LED_RED");
}

// ─────────────────────────────────────────────────────────────────────────────
//  Aerator decision engine — runs every loop() iteration
//  Uses only local cached values — zero Firebase reads, zero blocking.
//  Priority: Fail-Safe STATE > Fail-Safe MODE > Manual > Auto DO hysteresis
// ─────────────────────────────────────────────────────────────────────────────
void applyAeratorDecision()
{
  // ── 1. Fail-Safe STATE — hysteresis on all three thresholds ────────────────
  // Entry: strict thresholds — trigger when condition is dangerous
  // Exit:  relaxed thresholds — clear only when condition is genuinely safe
  // Prevents relay chatter when readings hover near the threshold boundary
  if (!failsafeActive)
  {
    // Check entry conditions
    failsafeActive = (!isnan(PVolt) && PVolt < FS_VOLT_ENTRY) ||
                     (!isnan(PCurr) && PCurr > FS_CURR_ENTRY) ||
                     (!isnan(PDO)   && PDO   > FS_DO_ENTRY);
  }
  else
  {
    // Already in failsafe — only clear when ALL conditions are back in safe zone
    bool voltSafe = isnan(PVolt) || PVolt >= FS_VOLT_EXIT;
    bool currSafe = isnan(PCurr) || PCurr <= FS_CURR_EXIT;
    bool doSafe   = isnan(PDO)   || PDO   <= FS_DO_EXIT;
    if (voltSafe && currSafe && doSafe) failsafeActive = false;
  }

  if (failsafeActive)
  {
    if (lastSentCommand != STATE_OFF && !pendingAck)
      sendAeratorCommand(STATE_OFF);
    if (isNetworkOk())
    {
      Firebase.RTDB.setBool  (&fbdo, FB_FAILSAFE, true);
      Firebase.RTDB.setString(&fbdo, FB_STATE, "off");
    }
    return;   // skip manual and auto logic
  }
  Firebase.RTDB.setBool(&fbdo, FB_FAILSAFE, false);

  // ── 2. Fail-Safe MODE — time-based hysteresis on network loss ────────────
  // Prevents false triggers during Firebase token refresh (~1-2s blips)
  // Uses same pattern as SD backlog: timer-based, any recovery resets timer
  if (!isNetworkOk())
  {
    if (!failsafeModeActive)
    {
      if (fsNetLossStart == 0) fsNetLossStart = millis();
      if (millis() - fsNetLossStart >= FS_NET_LOSS_MS)
        failsafeModeActive = true;
    }
  }
  else
  {
    fsNetLossStart   = 0;   // reset timer on any successful network check
    failsafeModeActive = false;
  }
  Firebase.RTDB.setBool(&fbdo, FB_FAILSAFE_MODE, failsafeModeActive);

  // ── 3. Manual — use cached values from last poll ──────────────────────────
  if (!failsafeModeActive && cachedMode == MODE_MANUAL)
  {
    if (cachedCommand != lastSentCommand && !pendingAck)
    {
      sendAeratorCommand(cachedCommand);
      if (isNetworkOk())
        Firebase.RTDB.setString(&fbdo, FB_STATE,
          cachedCommand == STATE_ON ? "on" : "off");
    }
    return;
  }

  // ── 4. Automatic DO hysteresis (uses fresh PDO from last RAW_END) ─────────
  if (isnan(PDO)) return;
  AeratorState target = aeratorState;
  if      (PDO >= AUTO_DO_OFF) target = STATE_OFF;
  else if (PDO <  AUTO_DO_ON)  target = STATE_ON;
  // intermediate zone: hold current state

  if (target != lastSentCommand && !pendingAck)
  {
    sendAeratorCommand(target);
    if (isNetworkOk())
      Firebase.RTDB.setString(&fbdo, FB_STATE,
        target == STATE_ON ? "on" : "off");
  }
}



// ─────────────────────────────────────────────────────────────────────────────
//  Statistical helpers
// ─────────────────────────────────────────────────────────────────────────────
bool validRange(float v, float lo, float hi) { return v >= lo && v <= hi; }

float computeMean(float *arr)
{
  float s = 0; int n = 0;
  for (int i = 0; i < SAMPLE_COUNT; i++)
    if (!isnan(arr[i])) { s += arr[i]; n++; }
  return n ? s / n : NAN;
}

float computeMedian(float *arr)
{
  float tmp[SAMPLE_COUNT]; int n = 0;
  for (int i = 0; i < SAMPLE_COUNT; i++)
    if (!isnan(arr[i])) tmp[n++] = arr[i];
  if (!n) return NAN;
  for (int i = 0; i < n-1; i++)
    for (int j = i+1; j < n; j++)
      if (tmp[i] > tmp[j]) { float t=tmp[i]; tmp[i]=tmp[j]; tmp[j]=t; }
  return tmp[n/2];
}

void removeSpikes(float *arr, float thresh)
{
  float med = computeMedian(arr);
  if (isnan(med)) return;
  for (int i = 0; i < SAMPLE_COUNT; i++)
    if (!isnan(arr[i]) && fabs(arr[i]-med) > thresh)
      arr[i] = NAN;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Process dataset
// ─────────────────────────────────────────────────────────────────────────────
void processDataset()
{
  for (int i = 0; i < SAMPLE_COUNT; i++)
  {
    if (!validRange(DO_raw[i],    0,   20)) DO_raw[i]   = NAN;
    if (!validRange(Temp_raw[i],  0,   50)) Temp_raw[i] = NAN;
    if (!validRange(pH_raw[i],    0,   14)) pH_raw[i]   = NAN;
    if (!validRange(Turb_raw[i],  0, 3000)) Turb_raw[i] = NAN;
    if (!validRange(Sal_raw[i],   0,   50)) Sal_raw[i]  = NAN;
    if (!validRange(Volt_raw[i], 10,   16)) Volt_raw[i] = NAN;
    if (!validRange(Curr_raw[i], -1,    5)) Curr_raw[i] = NAN;
  }

  removeSpikes(DO_raw,   3);
  removeSpikes(Temp_raw, 2);
  removeSpikes(pH_raw,   0.4f);
  removeSpikes(Turb_raw, 80);
  removeSpikes(Sal_raw,  3);
  removeSpikes(Volt_raw, 0.5f);
  removeSpikes(Curr_raw, 0.1f);

  PDO   = computeMean(DO_raw);
  PTemp = computeMean(Temp_raw);
  PpH   = computeMean(pH_raw);
  PTurb = computeMean(Turb_raw);
  PSal  = computeMean(Sal_raw);
  PVolt = computeMean(Volt_raw);
  PCurr = computeMean(Curr_raw);

  Serial.print("DO="); Serial.println(PDO);
}

// ─────────────────────────────────────────────────────────────────────────────
//  LiFePO4 12.8V voltage → SoC lookup table
//  Standard 4S LiFePO4 discharge curve (resting voltage, no load)
//  Accuracy: ±10% in mid-range (12.80–13.40V) due to flat plateau
//  Only called when aerator is OFF — avoids load sag distortion
// ─────────────────────────────────────────────────────────────────────────────
float voltToSoC(float v)
{
  // LiFePO4 12.8V 120Ah — Solar Homes, user-provided discharge curve
  // Charging full=14.6V, rested full=13.6V, cutoff midpoint=10.25V
  // 40% omitted — shares 13.0V with 50% (flat plateau), interpolation handles it
  const float voltTable[] = {14.60f, 13.60f, 13.40f, 13.30f, 13.20f,
                              13.10f, 13.00f, 12.90f, 12.80f, 12.00f,
                              10.25f};
  const float socTable[]  = {100.0f, 100.0f,  90.0f,  80.0f,  70.0f,
                               60.0f,  50.0f,  30.0f,  20.0f,  10.0f,
                                0.0f};
  const int   tableSize   = 11;

  if (v >= voltTable[0])             return 100.0f;
  if (v <= voltTable[tableSize - 1]) return   0.0f;

  for (int i = 0; i < tableSize - 1; i++)
  {
    if (v <= voltTable[i] && v > voltTable[i + 1])
    {
      float ratio = (v - voltTable[i + 1]) / (voltTable[i] - voltTable[i + 1]);
      return socTable[i + 1] + ratio * (socTable[i] - socTable[i + 1]);
    }
  }
  return 0.0f;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Upload live cycle to Firebase
//  Returns true if upload succeeded (or rate-limited skip).
//  Returns false on actual write failure — used by SD backlog hysteresis.
// ─────────────────────────────────────────────────────────────────────────────
bool uploadCycle()
{
  // Network check FIRST — if down, always return false regardless of rate-limit.
  // Rate-limit skip must only return true when network is genuinely healthy,
  // otherwise it masks the failure and prevents SD backlog from triggering.
  if (!isNetworkOk()) return false;

  unsigned long now = millis();
  if (now - lastFbWriteTime < FB_WRITE_INTERVAL_MS) return true;
  lastFbWriteTime = now;

  // ── Write 1: WaterQ_cycle — live water quality snapshot ──────────────────
  // Single JSON write replaces 8 individual field writes.
  // Overwritten every cycle — always reflects latest reading.
  FirebaseJson liveJson;
  liveJson.set("timestamp", (int)cycleTimestamp);
  liveJson.set("DO",        PDO);
  liveJson.set("Temp",      PTemp);
  liveJson.set("pH",        PpH);
  liveJson.set("Turb",      PTurb);
  liveJson.set("Sal",       PSal);

  bool liveOk = Firebase.RTDB.setJSON(&fbdo, "WaterQ_cycle", &liveJson);

  // ── Write 2: WaterQ_history/<timestamp> — appended water quality record ───
  // Same fields as live snapshot. Keyed by timestamp — idempotent on retry.
  // Skipped if any water quality value is NaN (no partial records).
  // Failure does NOT affect liveOk — SD backlog trigger unaffected.
  if (!isnan(PDO) && !isnan(PTemp) && !isnan(PpH) &&
      !isnan(PTurb) && !isnan(PSal))
  {
    FirebaseJson histJson;
    histJson.set("timestamp", (int)cycleTimestamp);
    histJson.set("DO",        PDO);
    histJson.set("Temp",      PTemp);
    histJson.set("pH",        PpH);
    histJson.set("Turb",      PTurb);
    histJson.set("Sal",       PSal);

    String histPath = "WaterQ_history/";
    histPath += cycleTimestamp;

    Firebase.RTDB.setJSON(&fbdo, histPath.c_str(), &histJson);
  }

  // ── Write 3: Power_monitor — live power readings ──────────────────────────
  // No timestamp — voltage and current only.
  // Not included in history — power monitoring is for live system health only.
  FirebaseJson powerJson;
  powerJson.set("voltage", PVolt);
  powerJson.set("current", PCurr);

  // Battery SoC — update stored value only when aerator is OFF
  // (resting voltage gives accurate LiFePO4 reading, no load sag)
  // Always write to Firebase so battery_pct persists in Power_monitor node.
  if (!isnan(PVolt) && lastSentCommand == STATE_OFF)
  {
    lastBatterySoC = voltToSoC(PVolt);
  }
  if (lastBatterySoC >= 0.0f)
    powerJson.set("battery_pct", (int)lastBatterySoC);

  if (!Firebase.RTDB.setJSON(&fbdo, "Power_monitor", &powerJson))

  // ── Write 4 & 5: config/aerator failsafe flags ────────────────────────────
  // Individual writes — these are control state, not sensor data.
  Firebase.RTDB.setBool(&fbdo, FB_FAILSAFE,      failsafeActive);
  Firebase.RTDB.setBool(&fbdo, FB_FAILSAFE_MODE, failsafeModeActive);

  // SD backlog hysteresis driven by live water quality write result only
  return liveOk;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Init helpers
// ─────────────────────────────────────────────────────────────────────────────
void initTime()
{
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  while (time(nullptr) < 100000) delay(200);
}

void connectWiFi()
{
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) delay(500);
  Serial.println("[WiFi] Connected");
}

void tokenStatusCallback(TokenInfo info)
{
  if (info.status == token_status_error)
  {
    Serial.print("[FB TOKEN] Error: ");
    Serial.println(info.error.message.c_str());
  }
}

void initFirebase()
{
  config.api_key      = API_KEY;
  config.database_url = DATABASE_URL;
  auth.user.email     = USER_EMAIL;
  auth.user.password  = USER_PASSWORD;

  // Single SSL session — one fbdo object, no concurrent stream connection
  fbdo.setBSSLBufferSize(2048, 512);
  fbdo.setResponseSize(2048);
  config.token_status_callback = tokenStatusCallback;

  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  unsigned long t = millis();
  while (!Firebase.ready() && millis() - t < 15000) delay(100);

  // ESP32 does NOT overwrite FB_COMMAND or FB_STATE on boot.
  // FB_COMMAND is owned by the app — overwriting it loses the user's intent.
  // FB_STATE is reconciled on first poll via bootReconcile().
  // Only ESP32-owned status flags are seeded here.
  Firebase.RTDB.setBool(&fbdo, FB_ACK,           false);
  Firebase.RTDB.setBool(&fbdo, FB_FAILSAFE,      false);
  Firebase.RTDB.setBool(&fbdo, FB_FAILSAFE_MODE, false);
  Firebase.RTDB.setBool(&fbdo, FB_SD_LOGGING,    false);

}

// ─────────────────────────────────────────────────────────────────────────────
//  setup
// ─────────────────────────────────────────────────────────────────────────────
void setup()
{
  Serial.begin(115200);
  // RX buffer sized to hold the largest expected burst:
  // RAW packet (SAMPLE_COUNT × ~55 bytes) + REPLAY page (10 × ~55 bytes)
  // Add 256 bytes headroom. Minimum 1024.
  Serial2.setRxBufferSize(max(1024, (SAMPLE_COUNT * 60) + 256));
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);

  connectWiFi();
  initTime();
  initFirebase();
}

// ─────────────────────────────────────────────────────────────────────────────
//  loop
// ─────────────────────────────────────────────────────────────────────────────
void loop()
{
  checkAckTimeout();
  checkLogAckTimeout();
  replayCheckTimeout();
  checkSdRecovery();   // SD exit check — runs every loop(), not cycle-locked

  // ── Poll Firebase for mode/command (rate-limited, skips mid-RAW) ────────
  pollFirebaseCommands();

  // ── Aerator decision — runs every iteration using cached values ──────────
  // Zero Firebase reads here. Zero cycle dependency.
  applyAeratorDecision();

  while (Serial2.available())
  {
    char c = Serial2.read();
    if (c != '\n') { megaLine += c; continue; }

    String line = megaLine; megaLine = ""; line.trim();
    if (line.length() == 0) continue;

    if      (line == "ACK_ON" || line == "ACK_OFF") handleMegaAck(line);
    else if (line.startsWith("RPTR,"))
    {
      // Boot query response: RPTR,<last_confirmed_ts>,<pending_count>
      // Definitive SD-based check — handles every reset scenario:
      //   cold restart, mid-replay reset, post-outage reset, normal boot
      // pending_count comes directly from counting uploaded=0 rows in SD file
      int c1 = line.indexOf(',');
      int c2 = (c1 >= 0) ? line.indexOf(',', c1 + 1) : -1;
      uint32_t rptrTs  = (c1 >= 0) ? (uint32_t)line.substring(c1 + 1, c2 >= 0 ? c2 : line.length()).toInt() : 0;
      int      pending = (c2 >= 0) ? line.substring(c2 + 1).toInt() : 0;


      if (pending > 0)
      {
        // Rows on SD not yet in Firebase — prime replay regardless of any flag
        replayLastTs      = rptrTs;   // resume from last confirmed point
        replayRowsRemain  = pending;
        replayEverStarted = true;
      }
    }
    else if (line == "LOG_ACK") { pendingLogAck = false; }
    else if (line == "LOG_NAK") { pendingLogAck = false; }
    else if (line.startsWith("REPLAY_DATA,"))  replayHandleData(line);
    else if (line.startsWith("REPLAY_END,") ||
             line == "REPLAY_EMPTY")           replayHandleEnd(line);
    else if (line == "RAW_BEGIN") { receivingDataset = true; }
    else if (line == "RAW_END")
    {
      receivingDataset = false;
      processDataset();
      applyLedIndicator();   // update LED based on fresh PDO
      bool ok = uploadCycle();
      // applyAeratorDecision() runs in loop() — no call needed here
      updateSdLogging(ok);
      // Replay for "rows remaining" case — fires if replayRowsRemain > 0.
      // The "just recovered" trigger is handled by checkSdRecovery() in loop().
      replayTick(false);
    }
    else if (receivingDataset && line.startsWith("TS,"))
    {
      sscanf(line.c_str(), "TS,%lu", &cycleTimestamp);
    }
    else if (receivingDataset)
    {
      int idx; float DO,T,PH,TURB,SAL,VOLT,CURR;
      if (sscanf(line.c_str(), "%d,%f,%f,%f,%f,%f,%f,%f",
                 &idx,&DO,&T,&PH,&TURB,&SAL,&VOLT,&CURR) == 8
          && idx >= 0 && idx < SAMPLE_COUNT)
      {
        DO_raw[idx]=DO; Temp_raw[idx]=T; pH_raw[idx]=PH;
        Turb_raw[idx]=TURB; Sal_raw[idx]=SAL;
        Volt_raw[idx]=VOLT; Curr_raw[idx]=CURR;
      }
    }
  }

  // ── Non-blocking WiFi reconnect ─────────────────────────────────────────
  // Does NOT block loop() — RAW_END keeps firing so updateSdLogging()
  // keeps counting consecutive failures and SD backlog triggers correctly.
  if (WiFi.status() != WL_CONNECTED)
  {
    unsigned long now = millis();

    if (!wifiReconnecting)
    {
      // First detection of loss — start reconnect process
      wifiReconnecting = true;
      lastWifiRetryMs  = 0;   // trigger immediate first attempt
      WiFi.disconnect(true);
      Serial.println("[WiFi] Lost — will reconnect in background");
    }

    if (now - lastWifiRetryMs >= WIFI_RETRY_INTERVAL_MS)
    {
      lastWifiRetryMs = now;
      Serial.println("[WiFi] Attempting reconnect...");
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
    // loop() continues — Serial2 still read, RAW_END still processed
  }
  else if (wifiReconnecting)
  {
    // WiFi just came back — reinitialise Firebase
    wifiReconnecting = false;
    Serial.println("[WiFi] Connected — reinitialising Firebase...");
    Firebase.reset(&config);
    Firebase.begin(&config, &auth);
    unsigned long t = millis();
    while (!Firebase.ready() && millis() - t < 10000) delay(100);
    Serial.println("[WiFi] Reconnected and Firebase ready");
  }
}
