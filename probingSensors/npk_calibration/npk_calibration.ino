#include <LittleFS.h>
#include <Preferences.h>
#include <math.h>

#define RXD2 16
#define TXD2 17

const uint32_t BAUD = 9600;
const uint8_t  ADDR = 0x01;

const uint16_t REG_N = 0x001E;
const uint16_t REG_P = 0x001F;
const uint16_t REG_K = 0x0020;

// Normal batch settings
const uint8_t  NUM_READINGS = 5;
const uint32_t READ_INTERVAL_MS = 1000;

// Calibration settings
const uint16_t CAL_READINGS    = 30;    // readings per 'm' measurement
const uint32_t CAL_INTERVAL_MS = 500;   // time between calibration readings
const uint8_t  MAX_CAL_POINTS  = 20;
const uint16_t SENSOR_MAX      = 1999;  // sensor saturation value

const char *LOG_FILE = "/npk_avg.jsonl";
const char *CAL_FILE = "/cal_points.csv";

volatile bool doRead = false;

// ---------------- Data types ----------------
struct NPKReading {
  uint32_t timeMs;
  uint16_t n, p, k;
  bool valid;
};

struct Cal {           // true = gain * raw + offset
  float gain, offset;
  bool valid;
};

struct CalPoint {      // a value < 0 means "not provided"
  float rawP, trueP;
  float rawK, trueK;
};

NPKReading readings[NUM_READINGS];
NPKReading avgReading;
uint8_t  avgValidCount = 0;
uint32_t batchCount = 0;

Cal calP = {1.0f, 0.0f, false};
Cal calK = {1.0f, 0.0f, false};

CalPoint pts[MAX_CAL_POINTS];
uint8_t  numPts = 0;

// Pending calibration sample (accumulates across repeated 'm' runs)
double   pendPSum = 0, pendPSq = 0, pendKSum = 0, pendKSq = 0;
uint32_t pendPCnt = 0, pendKCnt = 0;

Preferences prefs;

// ---------------- Modbus ----------------
uint16_t crc16(const uint8_t *b, uint8_t len) {
  uint16_t c = 0xFFFF;
  for (uint8_t i = 0; i < len; i++) {
    c ^= b[i];
    for (uint8_t j = 0; j < 8; j++) c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1;
  }
  return c;
}

bool readReg(uint16_t reg, uint16_t &val) {
  uint8_t req[8] = {ADDR, 0x03, (uint8_t)(reg >> 8), (uint8_t)reg, 0x00, 0x01, 0, 0};
  uint16_t c = crc16(req, 6); req[6] = c & 0xFF; req[7] = c >> 8;

  while (Serial2.available()) Serial2.read();
  Serial2.write(req, 8);
  Serial2.flush();

  uint8_t r[7], n = 0;
  uint32_t t = millis();
  while (n < 7 && millis() - t < 300)
    if (Serial2.available()) r[n++] = Serial2.read();

  if (n < 7) return false;
  uint16_t rc = crc16(r, 5);
  if (r[0] != ADDR || r[1] != 0x03 || r[2] != 2 ||
      r[5] != (rc & 0xFF) || r[6] != (rc >> 8)) return false;

  val = (r[3] << 8) | r[4];
  return true;
}

// ---------------- Calibration storage ----------------
void saveCoeffs() {
  prefs.begin("npkcal", false);
  prefs.putFloat("pg", calP.gain);  prefs.putFloat("po", calP.offset); prefs.putBool("pv", calP.valid);
  prefs.putFloat("kg", calK.gain);  prefs.putFloat("ko", calK.offset); prefs.putBool("kv", calK.valid);
  prefs.end();
}

void loadCoeffs() {
  prefs.begin("npkcal", true);
  calP.gain = prefs.getFloat("pg", 1.0f); calP.offset = prefs.getFloat("po", 0.0f); calP.valid = prefs.getBool("pv", false);
  calK.gain = prefs.getFloat("kg", 1.0f); calK.offset = prefs.getFloat("ko", 0.0f); calK.valid = prefs.getBool("kv", false);
  prefs.end();
}

void savePoints() {
  File f = LittleFS.open(CAL_FILE, FILE_WRITE);
  if (!f) { Serial.println("Cal point save failed"); return; }
  for (uint8_t i = 0; i < numPts; i++)
    f.printf("%.3f,%.3f,%.3f,%.3f\n", pts[i].rawP, pts[i].trueP, pts[i].rawK, pts[i].trueK);
  f.close();
}

void loadPoints() {
  numPts = 0;
  File f = LittleFS.open(CAL_FILE, FILE_READ);
  if (!f) return;
  while (f.available() && numPts < MAX_CAL_POINTS) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) continue;
    CalPoint &c = pts[numPts];
    if (sscanf(line.c_str(), "%f,%f,%f,%f", &c.rawP, &c.trueP, &c.rawK, &c.trueK) == 4) numPts++;
  }
  f.close();
}

float applyCal(const Cal &c, float raw) {
  if (!c.valid) return raw;
  float v = c.gain * raw + c.offset;
  return v < 0 ? 0 : v;
}

// ---------------- Calibration workflow ----------------
double stdDev(double sum, double sq, uint32_t n) {
  if (n < 2) return 0;
  double mean = sum / n;
  double var = (sq - n * mean * mean) / (n - 1);
  return var > 0 ? sqrt(var) : 0;
}

void resetPending() {
  pendPSum = pendPSq = pendKSum = pendKSq = 0;
  pendPCnt = pendKCnt = 0;
}

// 'm': take CAL_READINGS readings of P and K and add them to the pending sample.
// Run it several times on the same sample (re-inserting the probe) for a better average.
void measureCalSample() {
  Serial.printf("Measuring %u readings, keep the probe still...\n", CAL_READINGS);

  double sP = 0, qP = 0, sK = 0, qK = 0;
  uint32_t okP = 0, okK = 0;
  bool saturated = false;

  for (uint16_t i = 0; i < CAL_READINGS; i++) {
    uint16_t v;
    if (readReg(REG_P, v)) { sP += v; qP += (double)v * v; okP++; if (v >= SENSOR_MAX) saturated = true; }
    delay(50);
    if (readReg(REG_K, v)) { sK += v; qK += (double)v * v; okK++; if (v >= SENSOR_MAX) saturated = true; }
    if (i < CAL_READINGS - 1) delay(CAL_INTERVAL_MS);
  }

  if (okP == 0 && okK == 0) { Serial.println("All reads failed, nothing added"); return; }

  Serial.printf("This run:  P %.2f (sd %.2f, n=%lu)   K %.2f (sd %.2f, n=%lu)\n",
                okP ? sP / okP : 0, stdDev(sP, qP, okP), okP,
                okK ? sK / okK : 0, stdDev(sK, qK, okK), okK);
  if (saturated) Serial.println("WARNING: sensor hit 1999 (saturated). Don't use this sample.");

  pendPSum += sP; pendPSq += qP; pendPCnt += okP;
  pendKSum += sK; pendKSq += qK; pendKCnt += okK;

  Serial.printf("Pending:   P %.2f (sd %.2f, n=%lu)   K %.2f (sd %.2f, n=%lu)\n",
                pendPCnt ? pendPSum / pendPCnt : 0, stdDev(pendPSum, pendPSq, pendPCnt), pendPCnt,
                pendKCnt ? pendKSum / pendKCnt : 0, stdDev(pendKSum, pendKSq, pendKCnt), pendKCnt);
  Serial.println("Re-insert and 'm' again, or enter true values: t <P> <K>  (-1 = unknown)");
  Serial.println("----");
}

// 't <P> <K>': attach known lab values to the pending sample and store it as a cal point.
void addCalPoint(float tP, float tK) {
  if (pendPCnt == 0 && pendKCnt == 0) { Serial.println("No pending sample. Run 'm' first."); return; }
  if (numPts >= MAX_CAL_POINTS) { Serial.println("Cal point limit reached. 'u' to undo or 'x' to clear."); return; }

  CalPoint &c = pts[numPts];
  c.rawP  = pendPCnt ? pendPSum / pendPCnt : -1;
  c.trueP = (pendPCnt && tP >= 0) ? tP : -1;
  c.rawK  = pendKCnt ? pendKSum / pendKCnt : -1;
  c.trueK = (pendKCnt && tK >= 0) ? tK : -1;
  numPts++;
  savePoints();
  resetPending();

  Serial.printf("Added point #%u: P raw %.2f -> true %.3f   K raw %.2f -> true %.3f\n",
                numPts, c.rawP, c.trueP, c.rawK, c.trueK);
  Serial.println("Add more samples, or 'f' to fit.");
  Serial.println("----");
}

// Least-squares fit of true = gain * raw + offset for one nutrient.
Cal fitOne(bool isP, const char *name) {
  Cal c = {1.0f, 0.0f, false};
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  uint8_t n = 0;

  for (uint8_t i = 0; i < numPts; i++) {
    float x = isP ? pts[i].rawP  : pts[i].rawK;
    float y = isP ? pts[i].trueP : pts[i].trueK;
    if (x < 0 || y < 0) continue;
    sx += x; sy += y; sxx += (double)x * x; sxy += (double)x * y; n++;
  }

  if (n == 0) { Serial.printf("%s: no points, left uncalibrated\n", name); return c; }

  double den = n * sxx - sx * sx;
  if (n == 1 || fabs(den) < 1e-6) {
    if (sx <= 0) { Serial.printf("%s: raw readings are 0, can't calibrate\n", name); return c; }
    c.gain = sy / sx; c.offset = 0;
    Serial.printf("%s: scale-only fit (need 2+ samples with different readings for gain + offset)\n", name);
  } else {
    c.gain   = (n * sxy - sx * sy) / den;
    c.offset = (sy - c.gain * sx) / n;
  }
  c.valid = true;

  Serial.printf("%s: true = %.4f * raw + %.3f   (n=%u)\n", name, c.gain, c.offset, n);
  Serial.println("    raw      true      cal    cal err%   raw err%");

  double meanY = sy / n, ssRes = 0, ssTot = 0;
  for (uint8_t i = 0; i < numPts; i++) {
    float x = isP ? pts[i].rawP  : pts[i].rawK;
    float y = isP ? pts[i].trueP : pts[i].trueK;
    if (x < 0 || y < 0) continue;
    float cal = applyCal(c, x);
    ssRes += (cal - y) * (cal - y);
    ssTot += (y - meanY) * (y - meanY);
    if (y > 0)
      Serial.printf("  %7.2f  %7.3f  %7.2f   %+7.1f%%   %+7.1f%%\n",
                    x, y, cal, (cal - y) / y * 100, (x - y) / y * 100);
    else
      Serial.printf("  %7.2f  %7.3f  %7.2f        --         --\n", x, y, cal);
  }
  if (n >= 3 && ssTot > 0) Serial.printf("  R^2 = %.4f\n", 1 - ssRes / ssTot);

  if (c.gain <= 0) {
    Serial.printf("%s: gain <= 0, samples don't track. Calibration NOT applied.\n", name);
    c.valid = false;
  }
  return c;
}

void fitAndSave() {
  if (numPts == 0) { Serial.println("No cal points. Use 'm' then 't' first."); return; }
  calP = fitOne(true, "P");
  Serial.println();
  calK = fitOne(false, "K");
  saveCoeffs();
  Serial.println("Calibration saved. N stays uncalibrated (raw).");
  Serial.println("----");
}

void listPoints() {
  Serial.printf("%u cal point(s):\n", numPts);
  Serial.println("  #   P raw   P true    K raw   K true");
  for (uint8_t i = 0; i < numPts; i++)
    Serial.printf("  %u  %7.2f  %7.3f  %7.2f  %7.3f\n",
                  i + 1, pts[i].rawP, pts[i].trueP, pts[i].rawK, pts[i].trueK);
  Serial.printf("P cal: %s  gain %.4f  offset %.3f\n", calP.valid ? "ON " : "OFF", calP.gain, calP.offset);
  Serial.printf("K cal: %s  gain %.4f  offset %.3f\n", calK.valid ? "ON " : "OFF", calK.gain, calK.offset);
  if (pendPCnt || pendKCnt) Serial.println("(A pending sample is waiting for 't <P> <K>')");
  Serial.println("----");
}

void undoPoint() {
  if (numPts == 0) { Serial.println("No points to undo"); return; }
  numPts--;
  savePoints();
  Serial.printf("Removed point #%u. Run 'f' to refit.\n", numPts + 1);
}

void clearCal() {
  numPts = 0;
  LittleFS.remove(CAL_FILE);
  calP = {1.0f, 0.0f, false};
  calK = {1.0f, 0.0f, false};
  saveCoeffs();
  resetPending();
  Serial.println("Calibration cleared");
}

// ---------------- JSON storage ----------------
float avgPf = 0, avgKf = 0;   // unrounded averages for calibration

void logAvgJSON() {
  if (avgValidCount == 0) {
    Serial.println("No valid readings, batch not logged");
    return;
  }

  File f = LittleFS.open(LOG_FILE, FILE_APPEND);
  if (!f) { Serial.println("Log write failed"); return; }

  f.printf("{\"batch\":%lu,\"time_ms\":%lu,\"n\":%u,\"p\":%u,\"k\":%u,"
           "\"p_cal\":%.2f,\"k_cal\":%.2f,\"cal\":%s,\"valid\":%u}\n",
           batchCount, avgReading.timeMs,
           avgReading.n, avgReading.p, avgReading.k,
           applyCal(calP, avgPf), applyCal(calK, avgKf),
           (calP.valid || calK.valid) ? "true" : "false",
           avgValidCount);
  f.close();
  Serial.println("Saved average to flash");
}

void printLogJSON() {
  File f = LittleFS.open(LOG_FILE, FILE_READ);
  if (!f) { Serial.println("[]"); return; }

  Serial.println("[");
  bool first = true;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) continue;
    if (!first) Serial.println(",");
    Serial.print(line);
    first = false;
  }
  Serial.println("\n]");
  f.close();
}

void clearLog() {
  LittleFS.remove(LOG_FILE);
  batchCount = 0;
  Serial.println("Log cleared");
}

void restoreBatchCount() {
  File f = LittleFS.open(LOG_FILE, FILE_READ);
  if (!f) return;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    int i = line.indexOf("\"batch\":");
    if (i >= 0) {
      uint32_t b = line.substring(i + 8).toInt();
      if (b > batchCount) batchCount = b;
    }
  }
  f.close();
}

// ---------------- Normal readings ----------------
void takeReadings() {
  batchCount++;
  uint32_t sumN = 0, sumP = 0, sumK = 0;
  uint8_t ok = 0;

  for (uint8_t i = 0; i < NUM_READINGS; i++) {
    NPKReading &r = readings[i];
    r.timeMs = millis();

    bool gN = readReg(REG_N, r.n); delay(50);
    bool gP = readReg(REG_P, r.p); delay(50);
    bool gK = readReg(REG_K, r.k);
    r.valid = gN && gP && gK;

    if (r.valid) {
      sumN += r.n; sumP += r.p; sumK += r.k; ok++;
      Serial.printf("#%u  N: %u  P: %u (cal %.1f)  K: %u (cal %.1f) mg/kg\n",
                    i + 1, r.n, r.p, applyCal(calP, r.p), r.k, applyCal(calK, r.k));
    } else {
      r.n = r.p = r.k = 0;
      Serial.printf("#%u  read failed\n", i + 1);
    }

    if (i < NUM_READINGS - 1) delay(READ_INTERVAL_MS);
  }

  avgReading.timeMs = millis();
  avgValidCount = ok;
  avgReading.valid = ok > 0;
  avgReading.n = ok ? (sumN + ok / 2) / ok : 0;   // rounded
  avgReading.p = ok ? (sumP + ok / 2) / ok : 0;
  avgReading.k = ok ? (sumK + ok / 2) / ok : 0;
  avgPf = ok ? (float)sumP / ok : 0;
  avgKf = ok ? (float)sumK / ok : 0;

  Serial.printf("AVG  N: %u  P: %u (cal %.2f)  K: %u (cal %.2f) mg/kg (%u/%u valid)\n",
                avgReading.n, avgReading.p, applyCal(calP, avgPf),
                avgReading.k, applyCal(calK, avgKf), ok, NUM_READINGS);

  logAvgJSON();
  Serial.println("----");
}

// ---------------- Commands ----------------
void printHelp() {
  Serial.println("Commands:");
  Serial.println("  1             take a batch (raw + calibrated)");
  Serial.println("  p / c         print / clear JSON log");
  Serial.println("  m             measure calibration sample (repeatable, accumulates)");
  Serial.println("  t <P> <K>     attach known values to pending sample (-1 = unknown)");
  Serial.println("  f             fit calibration and save");
  Serial.println("  l             list cal points and coefficients");
  Serial.println("  u             undo last cal point");
  Serial.println("  x             clear all calibration");
  Serial.println("  h             help");
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  switch (cmd.charAt(0)) {
    case '1': doRead = true; break;
    case 'p': printLogJSON(); break;
    case 'c': clearLog(); break;
    case 'm': measureCalSample(); break;
    case 't': {
      float tP = -1, tK = -1;
      int got = sscanf(cmd.c_str() + 1, "%f %f", &tP, &tK);
      if (got < 1) Serial.println("Usage: t <P> <K>   e.g. t 11.347 85.2   (-1 = unknown)");
      else addCalPoint(tP, got >= 2 ? tK : -1);
      break;
    }
    case 'f': fitAndSave(); break;
    case 'l': listPoints(); break;
    case 'u': undoPoint(); break;
    case 'x': clearCal(); break;
    case 'h': printHelp(); break;
    default:  Serial.println("Unknown command, 'h' for help");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(100);
  Serial2.begin(BAUD, SERIAL_8N1, RXD2, TXD2);
  delay(1000);

  if (!LittleFS.begin(true)) Serial.println("LittleFS mount failed");
  restoreBatchCount();
  loadPoints();
  loadCoeffs();

  Serial.printf("NPK ready (%lu batches logged, %u cal points, P cal %s, K cal %s)\n",
                batchCount, numPts, calP.valid ? "ON" : "OFF", calK.valid ? "ON" : "OFF");
  printHelp();
}

void loop() {
  if (Serial.available()) handleCommand(Serial.readStringUntil('\n'));

  if (doRead) {
    takeReadings();
    doRead = false;
  }
}
