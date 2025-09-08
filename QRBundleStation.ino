/*---------------------------------------------------------------
  Feather M0 + 58mm Thermal Printer (ESC/POS)
  - Serial1 @ 19200 (printer) / 9600 (GPS)
  - Prints left-aligned IPNSIG logo from ipnsiglogo.h (PROGMEM)
  - Builds a small BPv7 (CBOR) bundle
  - Renders bundle as a left-aligned QR (banded)
  - NO malloc/free
  - NO memset/memcpy (manual loops only)
----------------------------------------------------------------*/
#include <TinyGPS++.h>
#include <SPI.h>
#include <Arduino.h>
#include <Adafruit_Thermal.h>
#include <qrcode.h>
#include <tinycbor.h>
#include <string.h>   // (okay to include; we just won't CALL memset/memcpy)
#include <stdlib.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"

#define SEALEVELPRESSURE_HPA (1013.25)
Adafruit_BME680 bme(&Wire); // I2C

// ---------- Your PROGMEM logo ----------
#include "ipnsiglogo.h"   // const unsigned char epd_bitmap_Bitmap[] PROGMEM

// ---------- Printer ----------
Adafruit_Thermal printer(&Serial1);
#define PRINTER_BAUD        19200
#define PRINTER_WIDTH_PX    384

// ---------- QR parameters ----------
#define QR_ECC              ECC_LOW
#define QR_BORDER_MODULES   4
#define QR_SCALE            7
#define MAX_VERSION         25
#define MAX_QR_BYTES        260

// ---------- Static buffers ----------
#define ROWBYTES_MAX        ((PRINTER_WIDTH_PX + 7) / 8)
#define QR_BAND_ROWS        8
#define QR_BAND_BUF_SIZE    (ROWBYTES_MAX * QR_BAND_ROWS)
#define QR_MODULE_BUF_MAX   4096
#define BUNDLE_ENCODE_MAX   512

/* =======================================================
   Tiny helpers: ASCII building (no sprintf)
   =======================================================*/
static inline void buf_append_char(char* buf, size_t maxlen, size_t& idx, char c){
  if (idx + 1 < maxlen){ buf[idx++] = c; buf[idx] = 0; }
}
static void buf_append_int(char* buf, size_t maxlen, size_t& idx, long v){
  if (v == 0){ buf_append_char(buf, maxlen, idx, '0'); return; }
  if (v < 0){ buf_append_char(buf, maxlen, idx, '-'); v = -v; }
  char tmp[16]; int n=0;
  while (v > 0 && n < 16){ tmp[n++] = (char)('0' + (v % 10)); v /= 10; }
  for (int i = n-1; i >= 0; --i) buf_append_char(buf, maxlen, idx, tmp[i]);
}
static inline void buf_append_2d(char* buf, size_t maxlen, size_t& idx, int v){
  if (v < 10) buf_append_char(buf,maxlen,idx,'0');
  buf_append_int(buf,maxlen,idx,v);
}
// write x/10 with one decimal, sign-aware (e.g., -123 -> "-12.3")
static void buf_append_fixed1_from_tenths(char* buf, size_t maxlen, size_t& idx, long tenths){
  if (tenths == 0){ buf_append_char(buf,maxlen,idx,'0'); buf_append_char(buf,maxlen,idx,'.'); buf_append_char(buf,maxlen,idx,'0'); return; }
  bool neg = tenths < 0; if (neg) tenths = -tenths;
  long whole = tenths / 10;
  long frac  = tenths % 10;
  if (neg) buf_append_char(buf,maxlen,idx,'-');
  buf_append_int(buf,maxlen,idx,whole);
  buf_append_char(buf,maxlen,idx,'.');
  buf_append_char(buf,maxlen,idx,(char)('0'+(int)frac));
}
// write E5 fixed-point lat/lon (e.g., 5932944 -> "59.32944")
static void buf_append_fixed5_from_E5(char* buf, size_t maxlen, size_t& idx, long e5){
  if (e5 == 0){ buf_append_char(buf,maxlen,idx,'0'); buf_append_char(buf,maxlen,idx,'.');
                buf_append_char(buf,maxlen,idx,'0'); buf_append_char(buf,maxlen,idx,'0');
                buf_append_char(buf,maxlen,idx,'0'); buf_append_char(buf,maxlen,idx,'0');
                buf_append_char(buf,maxlen,idx,'0'); return; }
  bool neg = e5 < 0; if (neg) e5 = -e5;
  long whole = e5 / 100000L;
  long frac  = e5 % 100000L; // 5 digits
  if (neg) buf_append_char(buf,maxlen,idx,'-');
  buf_append_int(buf,maxlen,idx,whole);
  buf_append_char(buf,maxlen,idx,'.');
  long p = 10000;
  for (int i=0;i<5;i++){ int d = (int)(frac / p); buf_append_char(buf,maxlen,idx,(char)('0'+d)); frac -= d*p; p/=10; }
}

/* =======================================================
   GPS UTC → Unix epoch (for BPv7 creationTimestamp only)
   =======================================================*/
static uint32_t gpsToUnix(TinyGPSPlus& gps) {
  int y  = gps.date.year();
  int m  = gps.date.month();
  int d  = gps.date.day();
  int hh = gps.time.hour();
  int mm = gps.time.minute();
  int ss = gps.time.second();
  int a  = (14 - m) / 12;
  int y2 = y + 4800 - a;
  int m2 = m + 12 * a - 3;
  uint32_t JDN = (uint32_t)(d + (153 * m2 + 2) / 5 + 365 * y2 + y2 / 4 - y2 / 100 + y2 / 400 - 32045);
  int32_t days_since_epoch = (int32_t)JDN - 2440588L;
  return (uint32_t)days_since_epoch * 86400UL + (uint32_t)hh * 3600UL + (uint32_t)mm * 60UL + (uint32_t)ss;
}

/* =======================================================
   Tiny DTN-ish Bundle (minimal, CRC-16 on blocks)
   =======================================================*/
#define LORABUFLENGTH 255
static uint8_t tempBuffer[LORABUFLENGTH];

struct IPNEndpointId { uint64_t nodeId; uint64_t serviceId; };

class DTNBundle {
public:
  DTNBundle(IPNEndpointId s, IPNEndpointId d, uint64_t unix_ts, uint64_t seq, uint64_t life)
  : source(s), destination(d), creationTimestamp(unix_ts - 946684800),
    sequenceNumber(seq), lifetime(life), payload(NULL), payloadLength(0) {}

  void setPayload(const char* p){
    payload = (const uint8_t*)p;
    size_t n = 0; while (p[n] != 0) n++;   // strlen w/out libc
    payloadLength = n;
  }

  size_t encodeBundle(uint8_t* out, size_t maxLen) {
    CborEncoder e;

    // Primary zero-CRC → compute
    cbor_encoder_init(&e,tempBuffer,sizeof(tempBuffer),0); encodePrimaryBlock(&e,0);
    size_t pS=cbor_encoder_get_buffer_size(&e,tempBuffer);
    if(pS>=2){ tempBuffer[pS-2]=0; tempBuffer[pS-1]=0; }
    uint16_t pCRC=calculateCRC16(tempBuffer,pS);

    // Payload zero-CRC → compute
    cbor_encoder_init(&e,tempBuffer,sizeof(tempBuffer),0); encodePayloadBlock(&e,0);
    size_t pbS=cbor_encoder_get_buffer_size(&e,tempBuffer);
    if(pbS>=2){ tempBuffer[pbS-2]=0; tempBuffer[pbS-1]=0; }
    uint16_t pbCRC=calculateCRC16(tempBuffer,pbS);

    // Full with CRCs
    cbor_encoder_init(&e,out,maxLen,0);
    CborEncoder bun;
    cbor_encoder_create_array(&e,&bun,CborIndefiniteLength);
    encodePrimaryBlock(&bun,pCRC);
    encodePayloadBlock(&bun,pbCRC);
    cbor_encoder_close_container(&e,&bun);
    return cbor_encoder_get_buffer_size(&e,out);
  }

  IPNEndpointId source, destination;
  uint64_t creationTimestamp, sequenceNumber, lifetime;
  const uint8_t* payload; size_t payloadLength;

private:
  void encodePrimaryBlock(CborEncoder* enc, uint16_t crc) {
    CborEncoder b; cbor_encoder_create_array(enc,&b,9);
    cbor_encode_uint(&b,7);
    cbor_encode_uint(&b,64);
    cbor_encode_uint(&b,1);

    CborEncoder dE; cbor_encoder_create_array(&b,&dE,2); cbor_encode_uint(&dE,2);
    CborEncoder dP; cbor_encoder_create_array(&dE,&dP,2);
    cbor_encode_uint(&dP,destination.nodeId); cbor_encode_uint(&dP,destination.serviceId);
    cbor_encoder_close_container(&dE,&dP); cbor_encoder_close_container(&b,&dE);

    CborEncoder sE; cbor_encoder_create_array(&b,&sE,2); cbor_encode_uint(&sE,2);
    CborEncoder sP; cbor_encoder_create_array(&sE,&sP,2);
    cbor_encode_uint(&sP,source.nodeId); cbor_encode_uint(&sP,source.serviceId);
    cbor_encoder_close_container(&sE,&sP); cbor_encoder_close_container(&b,&sE);

    CborEncoder rE; cbor_encoder_create_array(&b,&rE,2); cbor_encode_uint(&rE,2);
    CborEncoder rP; cbor_encoder_create_array(&rE,&rP,2);
    cbor_encode_uint(&rP,destination.nodeId); cbor_encode_uint(&rP,destination.serviceId);
    cbor_encoder_close_container(&rE,&rP); cbor_encoder_close_container(&b,&rE);

    CborEncoder ts; cbor_encoder_create_array(&b,&ts,2);
    cbor_encode_uint(&ts,creationTimestamp); cbor_encode_uint(&ts,sequenceNumber);
    cbor_encoder_close_container(&b,&ts);

    cbor_encode_uint(&b,lifetime);
    uint8_t c[2]; c[0]=(uint8_t)(crc>>8); c[1]=(uint8_t)crc;
    cbor_encode_byte_string(&b,c,2);
    cbor_encoder_close_container(enc,&b);
  }

  void encodePayloadBlock(CborEncoder* enc, uint16_t crc) {
    CborEncoder b; cbor_encoder_create_array(enc,&b,6);
    cbor_encode_uint(&b,1);
    cbor_encode_uint(&b,1);
    cbor_encode_uint(&b,1);
    cbor_encode_uint(&b,1);
    cbor_encode_byte_string(&b,payload,payloadLength);
    uint8_t c[2]; c[0]=(uint8_t)(crc>>8); c[1]=(uint8_t)crc;
    cbor_encode_byte_string(&b,c,2);
    cbor_encoder_close_container(enc,&b);
  }

  static uint16_t calculateCRC16(const uint8_t* data, size_t len){
    uint16_t crc=0xFFFF;
    for(size_t i=0;i<len;i++){
      crc^=(uint16_t)data[i];
      for(uint8_t j=0;j<8;j++) crc=(crc&1)?(crc>>1)^0x8408:(crc>>1);
    }
    return crc^0xFFFF;
  }
};

/* =======================================================
   QR: static buffers, no memset/memcpy
   =======================================================*/
static uint8_t QR_MODULE_BUF[QR_MODULE_BUF_MAX];
static uint8_t QR_MUT_DATA[MAX_QR_BYTES];
static uint8_t QR_BAND_BUF[QR_BAND_BUF_SIZE];

static void zeroBytes(uint8_t* p, size_t n) { for (size_t i = 0; i < n; i++) p[i] = 0; }
static inline void setBitMSB(uint8_t *row, uint16_t x) { row[x >> 3] |= (uint8_t)(0x80 >> (x & 7)); }

static const uint16_t QR_CAP_L[26] = {
  0, 17,32,53,78,106,134,154,192,230,271, 321,367,425,458,520,586,644,718,792,858, 929,1003,1091,1171,1273
};

static uint8_t pickVersionForLen(size_t len) {
  for (uint8_t v = 1; v <= MAX_VERSION; v++) {
    uint16_t qrSize = 17 + 4 * v;
    uint16_t imgW   = (qrSize + 2 * QR_BORDER_MODULES) * QR_SCALE;
    if (imgW > PRINTER_WIDTH_PX) break;
    if (len <= QR_CAP_L[v]) return v;
  }
  return 0;
}

static bool initQRStatic(uint8_t ver, const uint8_t* data, size_t len, QRCode& qr) {
  if (ver == 0 || ver > MAX_VERSION || len > MAX_QR_BYTES) return false;
  for (size_t i = 0; i < len; i++) QR_MUT_DATA[i] = data[i];
  size_t need = (size_t)qrcode_getBufferSize(ver);
  if (need > (size_t)QR_MODULE_BUF_MAX) return false;
  int rc = qrcode_initBytes(&qr, QR_MODULE_BUF, ver, QR_ECC, QR_MUT_DATA, (uint16_t)len);
  return rc >= 0;
}

static void printQR_left_static(const uint8_t* data, size_t len, uint8_t* outVer) {
  if (outVer) *outVer = 0;
  if (len == 0 || len > MAX_QR_BYTES) { printer.justify('L'); printer.println(F("ERR: QR length")); return; }

  uint8_t ver = pickVersionForLen(len);
  if (ver == 0) { printer.justify('L'); printer.println(F("ERR: wider QR needed")); return; }

  QRCode qr;
  while (ver <= MAX_VERSION) {
    uint16_t qrSize = 17 + 4 * ver;
    uint16_t imgW   = (qrSize + 2 * QR_BORDER_MODULES) * QR_SCALE;
    if (imgW > PRINTER_WIDTH_PX) { printer.justify('L'); printer.println(F("ERR: too wide")); return; }

    if (initQRStatic(ver, data, len, qr)) {
      const uint16_t imgH     = imgW;
      const uint16_t rowBytes = (imgW + 7) / 8;
      printer.justify('L');

      for (uint16_t y0 = 0; y0 < imgH; y0 += QR_BAND_ROWS) {
        const uint16_t rows = (y0 + QR_BAND_ROWS <= imgH) ? QR_BAND_ROWS : (imgH - y0);
        zeroBytes(QR_BAND_BUF, (size_t)rowBytes * rows);

        for (uint16_t r = 0; r < rows; r++) {
          const uint16_t y = y0 + r;
          const int qrY = (int)(y / QR_SCALE) - (int)QR_BORDER_MODULES;
          const bool inY = (qrY >= 0 && qrY < (int)qr.size);
          uint8_t* row = &QR_BAND_BUF[(size_t)r * rowBytes];

          for (uint16_t x = 0; x < imgW; x++) {
            const int qrX = (int)(x / QR_SCALE) - (int)QR_BORDER_MODULES;
            bool black = false;
            if (inY && qrX >= 0 && qrX < (int)qr.size) { black = qrcode_getModule(&qr, qrX, qrY); }
            if (black) setBitMSB(row, x);
          }
        }

        printer.printBitmap(imgW, rows, QR_BAND_BUF, /*fromProgMem=*/false);
        delay(12);
      }
      if (outVer) *outVer = ver;
      return;
    }
    ver++;
  }
  printer.justify('L'); printer.println(F("ERR: QR encode failed"));
}

// --- tiny UTC date printer (kept for existing header Exp line) ---
static inline void print2D(Adafruit_Thermal& p, uint8_t v){ if(v < 10) p.print('0'); p.print((int)v); }
static void printISODateUTC(Adafruit_Thermal& p, uint32_t t){
  uint32_t days = t / 86400UL, secs = t % 86400UL;
  uint8_t hh = secs / 3600U, mm = (secs % 3600U) / 60U;

  int64_t z = (int64_t)days + 719468;
  int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  uint32_t doe = (uint32_t)(z - era * 146097);
  uint32_t yoe = (doe - doe/1460 + doe/36524 - doe/146096) / 365;
  int y = (int)(yoe) + (int)era * 400;
  uint32_t doy = doe - (365*yoe + yoe/4 - yoe/100);
  uint32_t mp  = (5*doy + 2) / 153;
  uint8_t d = (uint8_t)(doy - (153*mp + 2)/5 + 1);
  uint8_t m = (uint8_t)(mp + (mp < 10 ? 3 : -9));
  y += (m <= 2);

  p.print(y); p.print('-'); print2D(p, m); p.print('-'); print2D(p, d);
  p.print(' '); print2D(p, hh); p.print(':'); print2D(p, mm);
}

/* =======================================================
   Payload / endpoints
   =======================================================*/
static char payloadBuf[140]; // human-readable payload
static IPNEndpointId SRC_EID = { 268484888ULL, 2ULL };
static IPNEndpointId DST_EID = { 268484612ULL, 2ULL };
static const uint64_t LIFE_MS = 30ULL * 24ULL * 60ULL * 60ULL * 1000ULL; // 30 days

// VOC-like index baseline (kΩ), simple EMA
static float gas_baseline_kohm = 0.0f;

// Append ISO8601 "YYYY-MM-DDTHH:MMZ" from TinyGPS++
static void buf_append_iso_from_gps(char* buf, size_t maxlen, size_t& idx, TinyGPSPlus& gps){
  int y  = gps.date.year();
  int m  = gps.date.month();
  int d  = gps.date.day();
  int hh = gps.time.hour();
  int mm = gps.time.minute();
  // YYYY-
  buf_append_int(buf,maxlen,idx,y); buf_append_char(buf,maxlen,idx,'-');
  buf_append_2d(buf,maxlen,idx,m);  buf_append_char(buf,maxlen,idx,'-');
  buf_append_2d(buf,maxlen,idx,d);  buf_append_char(buf,maxlen,idx,'T');
  buf_append_2d(buf,maxlen,idx,hh); buf_append_char(buf,maxlen,idx,':');
  buf_append_2d(buf,maxlen,idx,mm); buf_append_char(buf,maxlen,idx,'Z');
}

// Human-readable payload:
// "YYYY-MM-DDTHH:MMZ,T<degC>,H<%>,P<hPa>,V<voc>,lat<deg>,lon<deg>"
static void buildHumanReadable(TinyGPSPlus& gps, long t_d1, long h_d1, long p_hPa, int voc_idx, long latE5, long lonE5){
  size_t idx = 0; payloadBuf[0] = 0;

  buf_append_iso_from_gps(payloadBuf,sizeof(payloadBuf),idx,gps);   buf_append_char(payloadBuf,sizeof(payloadBuf),idx,',');

  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,'T');          // temperature
  buf_append_fixed1_from_tenths(payloadBuf,sizeof(payloadBuf),idx,t_d1);
  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,',');

  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,'H');          // humidity
  buf_append_fixed1_from_tenths(payloadBuf,sizeof(payloadBuf),idx,h_d1);
  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,',');

  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,'P');          // pressure
  buf_append_int(payloadBuf,sizeof(payloadBuf),idx,p_hPa);
  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,',');

  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,'V');          // VOC-like index
  buf_append_int(payloadBuf,sizeof(payloadBuf),idx,(long)voc_idx);
  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,',');

  // lat
  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,'l');
  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,'a');
  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,'t');
  buf_append_fixed5_from_E5(payloadBuf,sizeof(payloadBuf),idx,latE5);
  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,',');

  // lon
  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,'l');
  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,'o');
  buf_append_char(payloadBuf,sizeof(payloadBuf),idx,'n');
  buf_append_fixed5_from_E5(payloadBuf,sizeof(payloadBuf),idx,lonE5);

  payloadBuf[idx] = 0;
}

/* =======================================================
   Setup / Loop
   =======================================================*/
void setup(){
  Serial.begin(115200);
  delay(10000);
  Serial.println("****************** IPNSIG BPv7 QR Hourly Sensor Beacon *********************");

  // --- BME680 init ---
  if (!bme.begin()) {
    Serial.println("Could not find a valid BME680 sensor, check wiring!");
    while (1);
  }
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150); // 320*C for 150 ms
}

static void do_one_cycle(){
  // ---- 1) Acquire GPS time + position ----
  TinyGPSPlus gps;
  Serial1.begin(9600); // GPS module
  Serial.println("Waiting for GPS fix + valid UTC time...");
  while (!(gps.location.isValid() && gps.time.isValid() && gps.date.isValid())) {
    if (Serial1.available()) {
      char c = Serial1.read();
      gps.encode(c);
    }
  }
  Serial1.end();

  double lat = gps.location.lat();
  double lon = gps.location.lng();
  uint32_t epoch = gpsToUnix(gps); // for BPv7 creationTimestamp & Exp header only

  // ---- 2) Read BME680 right after GPS ----
  if (!bme.performReading()) {
    Serial.println("BME680 reading failed, skipping this cycle.");
    return;
  }

  // Compact numeric forms
  long latE5   = (long)(lat * 100000.0 + (lat >= 0 ? 0.5 : -0.5));
  long lonE5   = (long)(lon * 100000.0 + (lon >= 0 ? 0.5 : -0.5));
  long t_d1    = (long)(bme.temperature * 10.0 + (bme.temperature >= 0 ? 0.5 : -0.5));
  long h_d1    = (long)(bme.humidity    * 10.0 + (bme.humidity    >= 0 ? 0.5 : -0.5));
  long p_hPa   = (long)(bme.pressure / 100.0 + 0.5);
  float gas_kOhm = (float)(bme.gas_resistance / 1000.0);

  // ---- 3) VOC-like index (simple baseline/ratio + humidity penalty) ----
  if (gas_baseline_kohm <= 0.0f) gas_baseline_kohm = gas_kOhm;
  float alpha_up = 0.01f, alpha_dn = 0.001f;
  if (gas_kOhm > gas_baseline_kohm)
    gas_baseline_kohm = gas_baseline_kohm*(1.0f - alpha_up) + gas_kOhm*alpha_up;
  else
    gas_baseline_kohm = gas_baseline_kohm*(1.0f - alpha_dn) + gas_kOhm*alpha_dn;

  float ratio = gas_baseline_kohm / (gas_kOhm <= 0.001f ? 0.001f : gas_kOhm);
  int voc_idx = (int)(ratio * 100.0f + 0.5f);        // 100 ~ baseline, higher = worse
  int h_whole = (int)(bme.humidity + 0.5f);
  int deltaH  = h_whole > 40 ? (h_whole - 40) : (40 - h_whole);
  if (deltaH > 5) voc_idx += (deltaH - 5) * 2;
  if (voc_idx < 0) voc_idx = 0;
  if (voc_idx > 500) voc_idx = 500;

  // ---- 4) Build short human-readable payload ----
  buildHumanReadable(gps, t_d1, h_d1, p_hPa, voc_idx, latE5, lonE5);
  Serial.print("Payload: "); Serial.println(payloadBuf);

  // ---- 5) Create BPv7 bundle (payload = human-readable) ----
  DTNBundle bun(SRC_EID, DST_EID, (uint64_t)epoch, 1ULL, LIFE_MS);
  bun.setPayload(payloadBuf);

  static uint8_t bundleFull[BUNDLE_ENCODE_MAX];
  size_t bundleFullLen = bun.encodeBundle(bundleFull, sizeof(bundleFull));
  if (bundleFullLen > MAX_QR_BYTES) {
    Serial.print("Bundle too big for QR (len="); Serial.print((int)bundleFullLen); Serial.println(").");
    return;
  }

  // ---- 6) Print (UNCHANGED area) ----
  Serial1.begin(PRINTER_BAUD);
  printer.begin();
  printer.wake();
  printer.setDefault();
  printer.setPrintDensity(15, 7);
  printer.setHeatConfig(2,2,2);

  // Header logo (left)
  const uint16_t LOGO_W = 300;
  const uint16_t LOGO_H = 142;
  printer.justify('L');
  printer.printBitmap(LOGO_W, LOGO_H, epd_bitmap_Bitmap);
  delay(50);

  // Summary lines (left)
  uint8_t usedVer = 0;
  uint8_t bundleBuf[MAX_QR_BYTES];
  for (size_t i=0;i<bundleFullLen;i++) bundleBuf[i] = bundleFull[i];

  printer.justify('L');
  printer.print(F("BPv7QR Bundle, size:"));
  printer.print((int)bundleFullLen);
  printer.println();
  printer.justify('L');
  printer.print(F("  Exp: "));
  printISODateUTC(printer, (uint32_t)(epoch + (LIFE_MS/1000ULL)));
  printer.println();
  delay(20);

  // QR print (left)
  printQR_left_static(bundleBuf, bundleFullLen, &usedVer);

  printer.println();
  printer.println();

  Serial1.end();
}

void loop(){
  do_one_cycle();
  const unsigned long HOUR_MS = 3600000UL;
  Serial.println("Cycle complete. Sleeping for ~1 hour...");
  delay(HOUR_MS);
}
