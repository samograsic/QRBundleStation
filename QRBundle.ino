/*---------------------------------------------------------------
  Feather M0 + 58mm Thermal Printer (ESC/POS)
  - Serial1 @ 19200
  - Prints left-aligned 261x142 logo from ipnsiglogo.h (PROGMEM)
  - Builds a small BPv7 (CBOR) bundle
  - Renders bundle as a left-aligned QR (banded)
  - NO malloc/free
  - NO memset/memcpy (manual loops only)
----------------------------------------------------------------*/

#include <Arduino.h>
#include <Adafruit_Thermal.h>
#include <qrcode.h>
#include <tinycbor.h>
#include <string.h>   // (okay to include; we just won't CALL memset/memcpy)
#include <stdlib.h>   // atoi

// ---------- Your PROGMEM logo ----------
#include "ipnsiglogo.h"   // const unsigned char epd_bitmap_Bitmap[] PROGMEM

// ---------- Printer ----------
Adafruit_Thermal printer(&Serial1);

#define PRINTER_BAUD        19200
#define PRINTER_WIDTH_PX    384

// ---------- QR parameters ----------
#define QR_ECC              ECC_LOW
#define QR_BORDER_MODULES   4
#define QR_SCALE            7              // fixed scale = 7
#define MAX_VERSION         25             // logic will cap by paper width
#define MAX_QR_BYTES        260            // we will only print if bundle <= this

// Pre-computed maxima / static buffers
#define ROWBYTES_MAX        ((PRINTER_WIDTH_PX + 7) / 8)     // 48
#define QR_BAND_ROWS        8
#define QR_BAND_BUF_SIZE    (ROWBYTES_MAX * QR_BAND_ROWS)    // 384 bytes band
#define QR_MODULE_BUF_MAX   4096                             // headroom for modules

// Extra-safe CBOR output buffer (so TinyCBOR never overflows)
#define BUNDLE_ENCODE_MAX   512

// ---------- Example payload ----------
static const char* kMessage = "Welcome to the IPNSIG from the QR world!";

// ---------- Build time → Unix epoch (no memset/memcpy) ----------
static uint32_t parseBuildTimeToUnix() {
  const char* date = __DATE__; // "Mmm dd yyyy"
  const char* time = __TIME__; // "hh:mm:ss"
  const char* months = "JanFebMarAprMayJunJulAugSepOctNovDec";

  char m3[4]; m3[0]=date[0]; m3[1]=date[1]; m3[2]=date[2]; m3[3]=0;

  int month = 1;
  for (int i = 0; i < 12; i++) {
    int off = i * 3;
    bool match = (months[off] == m3[0]) && (months[off+1] == m3[1]) && (months[off+2] == m3[2]);
    if (match) { month = i + 1; break; }
  }

  int day = 0;
  if (date[4] >= '0' && date[4] <= '9') day = (date[4] - '0');
  if (date[5] >= '0' && date[5] <= '9') day = day * 10 + (date[5] - '0');

  int year = 0;
  for (int i = 7; i < 11; i++) { year = year * 10 + (date[i] - '0'); }

  int hh = (time[0]-'0')*10 + (time[1]-'0');
  int mm = (time[3]-'0')*10 + (time[4]-'0');
  int ss = (time[6]-'0')*10 + (time[7]-'0');

  int a = (14 - month) / 12;
  int y = year + 4800 - a;
  int m = month + 12 * a - 3;
  uint32_t JDN = (uint32_t)(day + (153*m + 2)/5 + 365*y + y/4 - y/100 + y/400 - 32045);
  int32_t dse = (int32_t)JDN - 2440588L;
  return (uint32_t)dse * 86400UL + (uint32_t)hh*3600UL + (uint32_t)mm*60UL + (uint32_t)ss;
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

    // Full with CRCs (caller must ensure 'out' is large enough)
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

// Work buffer for QR library (>= qrcode_getBufferSize(version))
static uint8_t QR_MODULE_BUF[QR_MODULE_BUF_MAX];
// Library wants non-const data input → scratch copy
static uint8_t QR_MUT_DATA[MAX_QR_BYTES];
// Banded 1bpp rows
static uint8_t QR_BAND_BUF[QR_BAND_BUF_SIZE];

// Simple helpers (avoid memset/memcpy)
static void zeroBytes(uint8_t* p, size_t n) { for (size_t i = 0; i < n; i++) p[i] = 0; }
static void copyBytes(uint8_t* d, const uint8_t* s, size_t n) { for (size_t i = 0; i < n; i++) d[i] = s[i]; }

static inline void setBitMSB(uint8_t *row, uint16_t x) {
  row[x >> 3] |= (uint8_t)(0x80 >> (x & 7));
}

// Capacity table for 8-bit mode, ECC-L (bytes), versions 1..25.
static const uint16_t QR_CAP_L[26] = {
  0,
  17, 32, 53, 78, 106, 134, 154, 192, 230, 271,
  321, 367, 425, 458, 520, 586, 644, 718, 792, 858,
  929, 1003, 1091, 1171, 1273
};

static uint8_t pickVersionForLen(size_t len) {
  for (uint8_t v = 1; v <= MAX_VERSION; v++) {
    uint16_t qrSize = 17 + 4 * v;
    uint16_t imgW   = (qrSize + 2 * QR_BORDER_MODULES) * QR_SCALE;
    if (imgW > PRINTER_WIDTH_PX) break;    // too wide → stop searching
    if (len <= QR_CAP_L[v]) return v;
  }
  return 0; // none fits at this scale/paper width
}

static bool initQRStatic(uint8_t ver, const uint8_t* data, size_t len, QRCode& qr) {
  if (ver == 0 || ver > MAX_VERSION || len > MAX_QR_BYTES) return false;

  // Copy input → mutable buffer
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
        delay(12); // pacing for heater/UART
      }

      if (outVer) *outVer = ver;
      return;
    }
    ver++;
  }

  printer.justify('L'); printer.println(F("ERR: QR encode failed"));
}

// --- tiny UTC date printer (no malloc/memset) ---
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
   Setup / Print
   =======================================================*/
void setup(){
  Serial1.begin(PRINTER_BAUD);
  printer.begin();

  // Consistent, darkish output
  printer.wake();
  printer.setDefault();
  printer.setPrintDensity(15, 7);
  printer.setHeatConfig(2,2,2);
	 	

  // ----- Print left-aligned header logo -----
  const uint16_t LOGO_W = 300;
  const uint16_t LOGO_H = 142;
  printer.justify('L');
  printer.printBitmap(LOGO_W, LOGO_H, epd_bitmap_Bitmap); // PROGMEM logo (3-arg)
  delay(50); // brief breather after big bitmap

  // ----- Build a BPv7 bundle -----
  IPNEndpointId src = { 268484888ULL, 2ULL };
  IPNEndpointId dst = { 268484612ULL, 2ULL };
  const uint64_t nowEpoch = parseBuildTimeToUnix();
  const uint64_t life_ms  = 30ULL * 24ULL * 60ULL * 60ULL * 1000ULL;

  DTNBundle b(src, dst, nowEpoch, 1ULL, life_ms);
  b.setPayload(kMessage);

  // Encode bundle into a SAFE large buffer first (prevents TinyCBOR overflow)
  static uint8_t bundleFull[BUNDLE_ENCODE_MAX];
  size_t bundleFullLen = b.encodeBundle(bundleFull, sizeof(bundleFull));

  // Only proceed to QR if it fits our QR byte cap
  uint8_t usedVer = 0;
  if (bundleFullLen <= MAX_QR_BYTES) {
    // Copy into small working buffer for QR (no memcpy)
    uint8_t bundleBuf[MAX_QR_BYTES];
    for (size_t i=0;i<bundleFullLen;i++) bundleBuf[i] = bundleFull[i];
// ----- Two summary lines (left) -----
printer.justify('L');

printer.print(F("BPv7QR Bundle, size:"));
printer.print((int)bundleFullLen);
printer.println();                 // <-- terminate line 1
printer.justify('L');
printer.print(F("  Exp: "));
printISODateUTC(printer, (uint32_t)(nowEpoch + (life_ms/1000ULL)));
printer.println();                 // <-- terminate line 2 (important)
delay(20);                         // tiny breather before heavy QR/bitmap

    // ----- Print QR (left) with static buffers -----
    printQR_left_static(bundleBuf, bundleFullLen, &usedVer);
  } else {
    printer.justify('L');
    printer.println(F("Bundle too big for QR v<=7 @ s7"));
  }


  printer.println();
  printer.println();
}

void loop(){}
