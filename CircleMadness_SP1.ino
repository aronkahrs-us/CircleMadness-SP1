#include <HID-Project.h>
#include <EEPROM.h>
#include <math.h>
#include "HX711.h"

/* =========================
   PIN DEFINITIONS
   ========================= */
constexpr uint8_t BRAKE_DT  = 2;
constexpr uint8_t BRAKE_SCK = 3;
constexpr uint8_t THROTTLE_PIN = A0;
constexpr uint8_t CLUTCH_PIN   = A1;

/* =========================
   HX711
   ========================= */
HX711 brakeLC;
float BRAKE_CALIB = -41.848526f;

/* =========================
   LOOP TIMING
   ========================= */
static uint32_t lastLoopTime = 0;
static constexpr uint32_t LOOP_INTERVAL_US = 8333; // ~120 Hz

/* =========================
   DEBUG
   ========================= */
bool DEBUG = false;
#define DBG(x)   if (DEBUG) Serial.print(x)
#define DBGLN(x) if (DEBUG) Serial.println(x)

/* =========================
   AXIS STRUCTURE
   ========================= */
struct AxisMap {
  uint16_t minVal;
  uint16_t maxVal;
  bool invert;
  uint8_t mode; // 0 linear, 1 exp, 2 log, 3 LUT
  float expK;
  float logA;
  float *lut;
};

/* =========================
   AXIS DATA
   ========================= */
uint16_t THROTTLE_MIN_VALID = 10;
uint16_t THROTTLE_MAX_VALID = 1000;
bool     THROTTLE_INVERT = false;
uint8_t  THROTTLE_MAP_MODE = 0;
float    THROTTLE_EXP_K = 2.0f;
float    THROTTLE_LOG_A = 5.0f;
float    throttleLUT[17];

uint16_t CLUTCH_MIN_VALID = 10;
uint16_t CLUTCH_MAX_VALID = 1000;
bool     CLUTCH_INVERT = false;
uint8_t  CLUTCH_MAP_MODE = 0;
float    CLUTCH_EXP_K = 2.0f;
float    CLUTCH_LOG_A = 5.0f;
float    clutchLUT[17];

/* =========================
   BRAKE DATA
   ========================= */
float BRAKE_MAX_VALID = 10.0f;
float BRAKE_DEAD_ZONE = 0.5f;
float BRAKE_ZERO_OFFSET = -86569;
uint8_t BRAKE_MAP_MODE = 0;
float BRAKE_EXP_K = 1.1f;
float BRAKE_LOG_A = 2.0f;
float brakeLUT[17];

/* =========================
   AXIS BINDINGS
   ========================= */
AxisMap throttleAxis {
  THROTTLE_MIN_VALID, THROTTLE_MAX_VALID, THROTTLE_INVERT,
  THROTTLE_MAP_MODE, THROTTLE_EXP_K, THROTTLE_LOG_A, throttleLUT
};

AxisMap clutchAxis {
  CLUTCH_MIN_VALID, CLUTCH_MAX_VALID, CLUTCH_INVERT,
  CLUTCH_MAP_MODE, CLUTCH_EXP_K, CLUTCH_LOG_A, clutchLUT
};

/* =========================
   HID
   ========================= */
uint8_t hidBuf[64];
bool uploading = false;
uint8_t uploadingAxis = 0; // 0 throttle, 1 clutch
int uploadNextIndex = 0;   // 0..16
bool send_raw = false;
bool inCommand = false;

/* =========================
   CALIBRATION
   ========================= */
bool calibrating = false;
uint8_t calibrateAxis = 0;
constexpr int CAL_SAMPLES = 256;
uint16_t calRaw[CAL_SAMPLES];
int calCount = 0;

/* =========================
   UTILS
   ========================= */
#ifndef log1p
inline float log1p(float v) { return log(1.0f + v); }
#endif


// ----------------- EEPROM layout -----------------
// Keep addresses aligned for floats
const int EEPROM_FLAG_ADDR          = 0;     // byte

const int EEPROM_THROTTLE_MIN_ADDR  = 4;     // float
const int EEPROM_THROTTLE_MAX_ADDR  = 8;     // float
const int EEPROM_THROTTLE_INV_ADDR  = 12;    // float stored as float/bool previously

const int EEPROM_CLUTCH_MIN_ADDR    = 16;    // float
const int EEPROM_CLUTCH_MAX_ADDR    = 20;    // float
const int EEPROM_CLUTCH_INV_ADDR    = 24;    // float/bool

// new
const int EEPROM_THROTTLE_MAP_MODE  = 28;    // uint8_t
const int EEPROM_CLUTCH_MAP_MODE    = 29;    // uint8_t

const int EEPROM_THROTTLE_EXP_K     = 32;    // float
const int EEPROM_THROTTLE_LOG_A     = 36;    // float
const int EEPROM_THROTTLE_LUT       = 40;    // 17 floats -> 40..(40+17*4-1)=40..107

const int EEPROM_CLUTCH_EXP_K       = 108;   // float
const int EEPROM_CLUTCH_LOG_A       = 112;   // float
const int EEPROM_CLUTCH_LUT         = 116;   // 17 floats -> 116..(116+68-1)=116..183

const int EEPROM_BRAKE_MAX_ADDR     = 188;   // float
const int EEPROM_BRAKE_DEAD_ZONE    = 192;   // float
const int EEPROM_BRAKE_ZERO_OFFSET  = 196;   // float
const int EEPROM_BRAKE_MAP_MODE     = 200;   // uint8_t
// 201..203 padding
const int EEPROM_BRAKE_EXP_K        = 204;   // float
const int EEPROM_BRAKE_LOG_A        = 208;   // float
const int EEPROM_BRAKE_LUT          = 212;   // 17 floats (212..279)

const uint8_t EEPROM_MAGIC = 0x42; // 'B'



/* =========================
   AXIS MAPPING (FAST PATH)
   ========================= */
inline int16_t mapAxis(const AxisMap &a, uint16_t raw) {
  if (raw < a.minVal) raw = a.minVal;
  else if (raw > a.maxVal) raw = a.maxVal;

  float x = (float)(raw - a.minVal) / (float)(a.maxVal - a.minVal);
  if (x < 0) x = 0;
  if (x > 1) x = 1;

  float y;
  switch (a.mode) {
    case 1: y = powf(x, a.expK); break;
    case 2: y = log1p(a.logA * x) / log1p(a.logA); break;
    case 3: {
      float pos = x * 16.0f;
      int i = (int)pos;
      if (i > 15) i = 15;
      float t = pos - i;
      y = a.lut[i] + (a.lut[i + 1] - a.lut[i]) * t;
    } break;
    default: y = x; break;
  }

  if (a.invert) y = 1.0f - y;

  int32_t out = (int32_t)(y * 65535.0f) - 32768;
  if (out < -32768) out = -32768;
  if (out >  32767) out =  32767;
  return (int16_t)out;
}

/* =========================
   BRAKE (FAST)
   ========================= */
inline int16_t readBrakeFast(int16_t &rawKg) {
  float kg = fabs(brakeLC.get_units(1)) / 1000.0;   // raw load cell value

  rawKg = (int16_t)(kg);;  // ← raw value BEFORE deadzone / mapping

  if (kg <= BRAKE_DEAD_ZONE) kg = 0.0f;
  else kg -= BRAKE_DEAD_ZONE;

  if (kg > BRAKE_MAX_VALID) kg = BRAKE_MAX_VALID;

  float x = kg * (1.0f / BRAKE_MAX_VALID);
  float y;

  switch (BRAKE_MAP_MODE) {
    case 1:
      y = powf(x, BRAKE_EXP_K);
      break;

    case 2:
      y = log1p(BRAKE_LOG_A * x) / log1p(BRAKE_LOG_A);
      break;

    case 3: {
      float pos = x * 16.0f;
      int i = (int)pos;
      if (i > 15) i = 15;
      float t = pos - i;
      y = brakeLUT[i] + (brakeLUT[i + 1] - brakeLUT[i]) * t;
    } break;

    default:
      y = x;
      break;
  }

  int32_t out = (int32_t)(y * 65535.0f) - 32768;
  if (out < -32768) out = -32768;
  if (out >  32767) out =  32767;

  return (int16_t)out;
}


/* =========================
   LUT CALIBRATION
   ========================= */
void buildHallLUT(uint8_t axis) {
  float *lut = (axis == 0) ? throttleLUT : clutchLUT;

  uint16_t minv = calRaw[0], maxv = calRaw[0];
  for (int i = 1; i < calCount; i++) {
    if (calRaw[i] < minv) minv = calRaw[i];
    if (calRaw[i] > maxv) maxv = calRaw[i];
  }

  for (int i = 0; i < 17; i++) {
    int idx = (int)((float)i / 16.0f * (calCount - 1));
    float y = (float)(calRaw[idx] - minv) / (float)(maxv - minv);
    lut[i] = constrain(y, 0.0f, 1.0f);
  }
}



// ----------------- EEPROM Functions -----------------

void eepromWriteFloat(int addr, float value) {
  EEPROM.put(addr, value);
}

float eepromReadFloat(int addr) {
  float value = 0.0f;
  EEPROM.get(addr, value);
  return value;
}

void clearEEprom(){
  for (int i = 0 ; i < EEPROM.length() ; i++) {
    EEPROM.write(i, 0);
  }
}

// ----------------- Load / Save calibration and mapping -----------------
void saveCalibrationAndMaps() {
  DBGLN("Save: ");
  DBG("THROTTLE_MIN: "); DBGLN(throttleAxis.minVal);
  DBG("THROTTLE_MAX: "); DBGLN(throttleAxis.maxVal);
  DBG("THROTTLE_INVERT: "); DBGLN(throttleAxis.invert);

  DBG("BRAKE_MAX: "); DBGLN(BRAKE_MAX_VALID);
  DBG("BRAKE_DEAD_ZONE: "); DBGLN(BRAKE_DEAD_ZONE);
  DBG("BRAKE_ZERO_OFFSET: "); DBGLN(BRAKE_ZERO_OFFSET);
  DBG("BRAKE_MODE: "); DBGLN(BRAKE_MAP_MODE);

  DBG("CLUTCH_MIN: "); DBGLN(clutchAxis.minVal);
  DBG("CLUTCH_MAX: "); DBGLN(clutchAxis.maxVal);
  DBG("CLUTCH_INVERT: "); DBGLN(clutchAxis.invert);

  EEPROM.write(EEPROM_FLAG_ADDR, EEPROM_MAGIC);
  eepromWriteFloat(EEPROM_THROTTLE_MIN_ADDR, (float)throttleAxis.minVal);
  eepromWriteFloat(EEPROM_THROTTLE_MAX_ADDR, (float)throttleAxis.maxVal);
  eepromWriteFloat(EEPROM_THROTTLE_INV_ADDR, throttleAxis.invert ? 1.0f : 0.0f);

  eepromWriteFloat(EEPROM_BRAKE_MAX_ADDR, BRAKE_MAX_VALID);
  eepromWriteFloat(EEPROM_BRAKE_DEAD_ZONE, BRAKE_DEAD_ZONE);
  eepromWriteFloat(EEPROM_BRAKE_ZERO_OFFSET, BRAKE_ZERO_OFFSET);

  eepromWriteFloat(EEPROM_CLUTCH_MIN_ADDR, (float)clutchAxis.minVal);
  eepromWriteFloat(EEPROM_CLUTCH_MAX_ADDR, (float)clutchAxis.maxVal);
  eepromWriteFloat(EEPROM_CLUTCH_INV_ADDR, clutchAxis.invert ? 1.0f : 0.0f);

  // modes
  EEPROM.write(EEPROM_THROTTLE_MAP_MODE, throttleAxis.mode);
  EEPROM.write(EEPROM_CLUTCH_MAP_MODE, clutchAxis.mode);
  EEPROM.write(EEPROM_BRAKE_MAP_MODE, BRAKE_MAP_MODE);

  // params
  EEPROM.put(EEPROM_THROTTLE_EXP_K, throttleAxis.expK);
  EEPROM.put(EEPROM_THROTTLE_LOG_A, throttleAxis.logA);
  EEPROM.put(EEPROM_THROTTLE_LUT, throttleLUT);

  EEPROM.put(EEPROM_BRAKE_EXP_K, BRAKE_EXP_K);
  EEPROM.put(EEPROM_BRAKE_LOG_A, BRAKE_LOG_A);
  EEPROM.put(EEPROM_BRAKE_LUT, brakeLUT);

  EEPROM.put(EEPROM_CLUTCH_EXP_K, clutchAxis.expK);
  EEPROM.put(EEPROM_CLUTCH_LOG_A, clutchAxis.logA);
  EEPROM.put(EEPROM_CLUTCH_LUT, clutchLUT);

  DBGLN("Calibration + maps saved to EEPROM");
}


void clearCalibrationAndMaps() {
  EEPROM.write(EEPROM_FLAG_ADDR, 0x00);
  // optional: reset to defaults
  eepromWriteFloat(EEPROM_THROTTLE_MIN_ADDR, 0.0f);
  eepromWriteFloat(EEPROM_THROTTLE_MAX_ADDR, 1023.0f);
  eepromWriteFloat(EEPROM_THROTTLE_INV_ADDR, 0.0f);

  eepromWriteFloat(EEPROM_BRAKE_MAX_ADDR, 40.0f);
  eepromWriteFloat(EEPROM_BRAKE_DEAD_ZONE, 0.5f);
  eepromWriteFloat(EEPROM_BRAKE_ZERO_OFFSET, 0.0f);


  eepromWriteFloat(EEPROM_CLUTCH_MIN_ADDR, 0.0f);
  eepromWriteFloat(EEPROM_CLUTCH_MAX_ADDR, 1023.0f);
  eepromWriteFloat(EEPROM_CLUTCH_INV_ADDR, 0.0f);

  THROTTLE_MAP_MODE = 0;
  CLUTCH_MAP_MODE = 0;
  BRAKE_MAP_MODE = 0;
  EEPROM.write(EEPROM_THROTTLE_MAP_MODE, THROTTLE_MAP_MODE);
  EEPROM.write(EEPROM_CLUTCH_MAP_MODE, CLUTCH_MAP_MODE);
  EEPROM.write(EEPROM_BRAKE_MAP_MODE, BRAKE_MAP_MODE);

  THROTTLE_EXP_K = 2.0f;
  THROTTLE_LOG_A = 5.0f;

  BRAKE_EXP_K = 2.0f;
  BRAKE_LOG_A = 5.0f;

  CLUTCH_EXP_K = 2.0f;
  CLUTCH_LOG_A = 5.0f;

  for (int i = 0; i < 17; i++){
    throttleLUT[i] = (float)i / 16.0f;
    brakeLUT[i] = (float)i / 16.0f;
    clutchLUT[i] = (float)i / 16.0f;
  }

  EEPROM.put(EEPROM_THROTTLE_EXP_K, THROTTLE_EXP_K);
  EEPROM.put(EEPROM_THROTTLE_LOG_A, THROTTLE_LOG_A);
  EEPROM.put(EEPROM_THROTTLE_LUT, throttleLUT);

  EEPROM.put(EEPROM_BRAKE_EXP_K, BRAKE_EXP_K);
  EEPROM.put(EEPROM_BRAKE_LOG_A, BRAKE_LOG_A);
  EEPROM.put(EEPROM_BRAKE_LUT, brakeLUT);

  EEPROM.put(EEPROM_CLUTCH_EXP_K, CLUTCH_EXP_K);
  EEPROM.put(EEPROM_CLUTCH_LOG_A, CLUTCH_LOG_A);
  EEPROM.put(EEPROM_CLUTCH_LUT, clutchLUT);
}

void loadCalibrationAndMaps() {
  if (EEPROM.read(EEPROM_FLAG_ADDR) == EEPROM_MAGIC) {
    throttleAxis.minVal = (uint16_t)eepromReadFloat(EEPROM_THROTTLE_MIN_ADDR);
    throttleAxis.maxVal = (uint16_t)eepromReadFloat(EEPROM_THROTTLE_MAX_ADDR);
    throttleAxis.invert = (eepromReadFloat(EEPROM_THROTTLE_INV_ADDR) > 0.5f);

    BRAKE_MAX_VALID    = eepromReadFloat(EEPROM_BRAKE_MAX_ADDR);
    BRAKE_DEAD_ZONE    = eepromReadFloat(EEPROM_BRAKE_DEAD_ZONE);
    BRAKE_ZERO_OFFSET  = eepromReadFloat(EEPROM_BRAKE_ZERO_OFFSET);

    clutchAxis.minVal = (uint16_t)eepromReadFloat(EEPROM_CLUTCH_MIN_ADDR);
    clutchAxis.maxVal = (uint16_t)eepromReadFloat(EEPROM_CLUTCH_MAX_ADDR);
    clutchAxis.invert    = (eepromReadFloat(EEPROM_CLUTCH_INV_ADDR) > 0.5f);

    throttleAxis.mode = EEPROM.read(EEPROM_THROTTLE_MAP_MODE);
    BRAKE_MAP_MODE    = EEPROM.read(EEPROM_BRAKE_MAP_MODE);
    clutchAxis.mode   = EEPROM.read(EEPROM_CLUTCH_MAP_MODE);

    EEPROM.get(EEPROM_THROTTLE_EXP_K, throttleAxis.expK);
    EEPROM.get(EEPROM_THROTTLE_LOG_A, throttleAxis.logA);
    EEPROM.get(EEPROM_THROTTLE_LUT, throttleLUT);

    EEPROM.get(EEPROM_BRAKE_EXP_K, BRAKE_EXP_K);
    EEPROM.get(EEPROM_BRAKE_LOG_A, BRAKE_LOG_A);
    EEPROM.get(EEPROM_BRAKE_LUT, brakeLUT);

    EEPROM.get(EEPROM_CLUTCH_EXP_K, clutchAxis.expK);
    EEPROM.get(EEPROM_CLUTCH_LOG_A, clutchAxis.logA);
    EEPROM.get(EEPROM_CLUTCH_LUT, clutchLUT);

    DBGLN("EEPROM calibration + maps loaded:");
    DBG("THROTTLE_MIN = "); DBGLN(throttleAxis.minVal);
    DBG("THROTTLE_MAX = "); DBGLN(throttleAxis.maxVal);
    DBG("THROTTLE_INVERT = "); DBGLN(throttleAxis.invert);
    DBG("CLUTCH_MIN = "); DBGLN(clutchAxis.minVal);
    DBG("CLUTCH_MAX = "); DBGLN(clutchAxis.maxVal);
    DBG("CLUTCH_INVERT = "); DBGLN(clutchAxis.invert);
    DBG("THROTTLE_MAP_MODE = "); DBGLN(throttleAxis.mode);
    DBG("CLUTCH_MAP_MODE = "); DBGLN(clutchAxis.mode);
  } else {
    DBGLN("No EEPROM calibration found; using defaults");
    // init LUT to linear defaults
    for (int i = 0; i < 17; i++){
      throttleLUT[i] = (float)i / 16.0f;
      brakeLUT[i] = (float)i / 16.0f;
      clutchLUT[i] = (float)i / 16.0f;
    }
  }
}


// ----------------- HID Functions -----------------
void sendSimpleResp(uint8_t code) {
  uint8_t resp[64];
  memset(resp, 0, 64);
  resp[0] = code;
  RawHID.write(resp, 64);
}
void handleHID(uint8_t *packet) {
  uint8_t cmd = packet[0];

  if (cmd == 0x01) {
      // Set Throttle Values (existing behaviour)
      throttleAxis.minVal = packet[1] | (packet[2] << 8);
      throttleAxis.maxVal = packet[3] | (packet[4] << 8);
      throttleAxis.invert = packet[5];
      DBG("THROTTLE_MIN_VALID = "); DBGLN(throttleAxis.minVal);
      DBG("THROTTLE_MAX_VALID = "); DBGLN(throttleAxis.maxVal);
      DBG("THROTTLE_INVERT = "); DBGLN(throttleAxis.invert);
      uint8_t resp[64];
      memset(resp, 0, 64);
      resp[0] = 0x10;
      resp[1] = throttleAxis.minVal & 0xFF;
      resp[2] = (throttleAxis.minVal >> 8) & 0xFF;
      resp[3] = throttleAxis.maxVal & 0xFF;
      resp[4] = (throttleAxis.maxVal >> 8) & 0xFF;
      resp[5] = throttleAxis.invert;
      RawHID.write(resp, 64);
    } else if (cmd == 0x02) { 
      // ---------------- BRAKE ----------------
      // Format: [1..4]=unused legacy, [5..8]=max, [9..12]=zero offset, [13]=map mode
      BRAKE_DEAD_ZONE  = *(float*)&packet[1];
      BRAKE_MAX_VALID  = *(float*)&packet[5];
      DBG("BRAKE_MAX_VALID = "); DBGLN(BRAKE_MAX_VALID);
      DBG("BRAKE_DEAD_ZONE = "); DBGLN(BRAKE_DEAD_ZONE);

      uint8_t resp[64];
      memset(resp, 0, 64);
      resp[0] = 0x10;
      memcpy(&resp[1],  &BRAKE_DEAD_ZONE,  sizeof(float));
      memcpy(&resp[5], &BRAKE_MAX_VALID,    sizeof(float));
      RawHID.write(resp, 64);

  } else if (cmd == 0x03) {
      // Set Clutch Values (existing behaviour)
      clutchAxis.minVal = packet[1] | (packet[2] << 8);
      clutchAxis.maxVal = packet[3] | (packet[4] << 8);
      clutchAxis.invert = packet[5];
      uint8_t resp[64];
      memset(resp, 0, 64);
      resp[0] = 0x10;
      resp[1] = clutchAxis.minVal & 0xFF;
      resp[2] = (clutchAxis.minVal >> 8) & 0xFF;
      resp[3] = clutchAxis.maxVal & 0xFF;
      resp[4] = (clutchAxis.maxVal >> 8) & 0xFF;
      resp[5] = clutchAxis.invert;
      RawHID.write(resp, 64);
    } else if (cmd == 0x04) {
      // Save calibration to EEPROM
      saveCalibrationAndMaps();
      sendSimpleResp(0x40);
    } else if (cmd == 0x05) {
      // Report Calibration (existing) + small extension: also send map modes (first packet)
      uint8_t resp[64];
      memset(resp, 0, 64);
      resp[0] = 0x50;
      resp[1] = throttleAxis.minVal & 0xFF;
      resp[2] = (throttleAxis.minVal >> 8) & 0xFF;
      resp[3] = throttleAxis.maxVal & 0xFF;
      resp[4] = (throttleAxis.maxVal >> 8) & 0xFF;
      resp[5] = throttleAxis.invert;

      memcpy(&resp[6],  &BRAKE_ZERO_OFFSET,  sizeof(float));
      memcpy(&resp[10],  &BRAKE_DEAD_ZONE,  sizeof(float));
      memcpy(&resp[14], &BRAKE_MAX_VALID,    sizeof(float));

      resp[18] = clutchAxis.minVal & 0xFF;
      resp[19] = (clutchAxis.minVal >> 8) & 0xFF;
      resp[20] = clutchAxis.maxVal & 0xFF;
      resp[21] = (clutchAxis.maxVal >> 8) & 0xFF;
      resp[22] = clutchAxis.invert;

      resp[23] = THROTTLE_MAP_MODE;
      resp[24] = BRAKE_MAP_MODE;
      resp[25] = CLUTCH_MAP_MODE;


      memcpy(&resp[26],  &throttleAxis.expK,  sizeof(float));
      memcpy(&resp[30],  &throttleAxis.logA,  sizeof(float));

      memcpy(&resp[34],  &BRAKE_EXP_K,  sizeof(float));
      memcpy(&resp[38],  &BRAKE_LOG_A,  sizeof(float));

      memcpy(&resp[42],  &clutchAxis.expK,  sizeof(float));
      memcpy(&resp[46],  &clutchAxis.logA,  sizeof(float));
      RawHID.write(resp, 64);
    } else if (cmd == 0x06) {
      // Clear calibration from EEPROM
      clearCalibrationAndMaps();
      sendSimpleResp(0x60);
    }
    // ---- New mapping commands ----
    else if (cmd == 0x20) {
      // Set map mode
      uint8_t axis = packet[1] | (packet[2] << 8); // 0 throttle, 1 brake, 2 clutch
      uint8_t mode = packet[3] | (packet[4] << 8); // 0..3
      
      DBG("AXIS = "); DBGLN(axis);
      DBG("MODE = "); DBGLN(mode);
      if (axis == 0) {
        throttleAxis.mode = mode;
      } else if (axis == 1){
        BRAKE_MAP_MODE = mode;
      } else {
        clutchAxis.mode = mode;
      }
      sendSimpleResp(0xA0); // ack
    } else if (cmd == 0x21) {
      // Set exp/log params (floats packed little-endian)
      uint8_t axis = packet[1];
      // extract floats from bytes
      float exp_k = 1.0f;
      float log_a = 1.0f;
      memcpy(&exp_k, &packet[3], sizeof(float));
      memcpy(&log_a, &packet[7], sizeof(float));
      if (axis == 0) {
        throttleAxis.expK = exp_k;
        throttleAxis.logA = log_a;
      } else if (axis == 1){
        BRAKE_EXP_K = exp_k;
        BRAKE_LOG_A = log_a;
      } else {
        clutchAxis.expK = exp_k;
        clutchAxis.logA = log_a;
      }
      DBG("AXIS = "); DBGLN(axis);
      DBG("exp_k = "); DBGLN(exp_k);
      DBG("log_a = "); DBGLN(log_a);
      sendSimpleResp(0xA1);
    } else if (cmd == 0x22) {
      // Start LUT upload
      uint8_t axis = packet[1];
      uploading = true;
      uploadingAxis = axis;
      uploadNextIndex = 0;
      sendSimpleResp(0xA2);
    } else if (cmd == 0x23) {
      // LUT chunk (floats). Format:
      // [0]=0x23 [1]=axis [2]=start_index [3..] floats...
      if (!uploading) {
        sendSimpleResp(0xE0); // error - not started
        return;
      }
      uint8_t axis = packet[1];
      uint8_t start = packet[2]; // 0,8,16 (we'll accept any 0..16)
      int pos = start;
      // number of float bytes available in packet starting at idx 3:
      int byteCount = 64 - 3;
      int floatsCount = byteCount / 4;
      for (int i = 0; i < floatsCount && pos < 17; i++, pos++) {
        float v;
        memcpy(&v, &packet[3 + i*4], 4);
        if (axis == 0) throttleLUT[pos] = constrain(v, 0.0f, 1.0f);
        else if (axis == 1) brakeLUT[pos] = constrain(v, 0.0f, 1.0f);
        else clutchLUT[pos] = constrain(v, 0.0f, 1.0f);
      }
      uploadNextIndex = pos;
      sendSimpleResp(0xA3);
    } else if (cmd == 0x24) {
      // Finish LUT upload and apply
      uploading = false;
      uploadingAxis = 0;
      uploadNextIndex = 0;
      sendSimpleResp(0xA4);
    } else if (cmd == 0x25) {
      inCommand = true;
      // Request LUT dump (we'll send two packets: throttle then clutch)
      uint8_t resp[64];
      memset(resp, 0, 64);
      resp[0] = 0xB0; // throttle LUT start
      resp[1] = 0; // axis
      // pack up to 15 floats in the packet starting at resp[2] (but 64 bytes total)
      // We'll send the full 17 floats across 2 packets: first 8 floats, next 9 floats.
      for (int i = 0; i < 8; i++) {
        memcpy(&resp[2 + i*4], &throttleLUT[i], 4);
      }
      RawHID.write(resp, 64);
      memset(resp, 0, 64);
      resp[0] = 0xB1;
      resp[1] = 0;
      for (int i = 8; i < 17; i++) {
        memcpy(&resp[2 + (i-8)*4], &throttleLUT[i], 4);
      }
      RawHID.write(resp, 64);

      // clutch
      memset(resp, 0, 64);
      resp[0] = 0xB2;
      resp[1] = 1;
      for (int i = 0; i < 8; i++) {
        memcpy(&resp[2 + i*4], &clutchLUT[i], 4);
      }
      RawHID.write(resp, 64);
      memset(resp, 0, 64);
      resp[0] = 0xB3;
      resp[1] = 1;
      for (int i = 8; i < 17; i++) {
        memcpy(&resp[2 + (i-8)*4], &clutchLUT[i], 4);
      }
      RawHID.write(resp, 64);

      // brake
      memset(resp, 0, 64);
      resp[0] = 0xB4;
      resp[1] = 2;
      for (int i = 0; i < 8; i++) {
        memcpy(&resp[2 + i*4], &brakeLUT[i], 4);
      }
      RawHID.write(resp, 64);
      memset(resp, 0, 64);
      resp[0] = 0xB5;
      resp[1] = 2;
      for (int i = 8; i < 17; i++) {
        memcpy(&resp[2 + (i-8)*4], &brakeLUT[i], 4);
      }
      RawHID.write(resp, 64);
      inCommand = false;
    } else if (cmd == 0x26) {
      // Save mapping to EEPROM
      send_raw = packet[1]==1;
    } else if (cmd == 0x27) {
      // Save mapping to EEPROM
      DEBUG = packet[1]==1;
    } else if (cmd == 0x30) {
      // Start Hall calibration
      calibrating = true;
      calibrateAxis = packet[1]; // 0 throttle, 1 clutch
      calCount = 0;
      sendSimpleResp(0xC0);
    } else if (cmd == 0x31) {
      // Finish Hall calibration
      calibrating = false;
      buildHallLUT(calibrateAxis);
      sendSimpleResp(0xC1);
    }
}

/* =========================
   SETUP
   ========================= */
void setup() {
  ADCSRA = (ADCSRA & 0xF8) | 0x04;

  pinMode(THROTTLE_PIN, INPUT);
  pinMode(CLUTCH_PIN, INPUT);

  if (DEBUG) {
    Serial.begin(115200);
    while (!Serial);
  }

  for (int i = 0; i < 17; i++) {
    throttleLUT[i] = clutchLUT[i] = brakeLUT[i] = (float)i / 16.0f;
  }

  // Initialize single HX711 (brake)
  brakeLC.begin(BRAKE_DT, BRAKE_SCK);
  unsigned long timeout = millis() + 500; // 0.5s timeout
  while (!brakeLC.is_ready() && millis() < timeout) delay(5);
  if (!brakeLC.is_ready()) {
    DBGLN("HX711 not detected, skipping...");
  } else {
    brakeLC.set_offset(BRAKE_ZERO_OFFSET);
    brakeLC.set_scale(BRAKE_CALIB);
    brakeLC.tare();
    DBGLN("HX711 initialized.");
  }

  RawHID.begin(hidBuf, sizeof(hidBuf));
  Gamepad.begin();

  loadCalibrationAndMaps();
}

int16_t brakeKg;
/* =========================
   MAIN LOOP
   ========================= */
void loop() {
  uint32_t now = micros();
  if ((uint32_t)(now - lastLoopTime) < LOOP_INTERVAL_US) return;
  lastLoopTime += LOOP_INTERVAL_US;

  if (RawHID.available()) {
    RawHID.readBytes(hidBuf, sizeof(hidBuf));
    handleHID(hidBuf);
  }

  if (calibrating) {
    if (calCount < CAL_SAMPLES) {
      calRaw[calCount++] = analogRead(calibrateAxis ? CLUTCH_PIN : THROTTLE_PIN);
    }
    return;
  }

  uint16_t rawTh = analogRead(THROTTLE_PIN);
  uint16_t rawCl = analogRead(CLUTCH_PIN);

  int16_t throttle = mapAxis(throttleAxis, rawTh);
  int16_t clutch   = mapAxis(clutchAxis, rawCl);
  int16_t brake = readBrakeFast(brakeKg);

  if (send_raw && !inCommand) {
    uint8_t r[64] = {};
    r[0] = 0x62;
    r[1] = rawTh & 0xFF;
    r[2] = rawTh >> 8;
    r[3] = brakeKg & 0xFF;
    r[4] = brakeKg >> 8;
    r[5] = rawCl & 0xFF;
    r[6] = rawCl >> 8;
    RawHID.write(r, 64);
  }

  Gamepad.yAxis(throttle);
  Gamepad.xAxis(brake);
  Gamepad.ryAxis(clutch);
  Gamepad.write();
}

