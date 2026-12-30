#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <inttypes.h>
#include "pico/stdlib.h"
#include "hardware/irq.h"
#include "pico/util/queue.h"
#include "uart_gps_rx.pio.h"
#include "uart_gps_tx.pio.h"
#include "gps.h"
#include "param.h"
#include "tools.h"
#include "hardware/pio.h"

#define LOCATION_SCALING_FACTOR 1.1131884502145034f
#define DEG_TO_RAD_FOR_GPS 0.017453292519943295769236907684886f

extern CONFIG config;
extern field fields[];

queue_t gpsRxQueue;

PIO gpsPio = pio1;
uint gpsSmTx = 0;
uint gpsSmRx = 0;

uint32_t GPS_last_fix_millis;
int32_t GPS_last_fix_lon;
int32_t GPS_last_fix_lat;

// NMEA Parser Puffer und Hilfsvariablen
#define NMEA_MAX_LEN 100
static char nmeaLine[NMEA_MAX_LEN];
static uint8_t nmeaIdx = 0;
static bool nmeaHasFix = false;
static uint8_t nmeaNumSat = 0;

GPS::GPS(void) {}

void gpsPioRxHandlerIrq() {
    irq_clear(PIO1_IRQ_0);
    while (!pio_sm_is_rx_fifo_empty(gpsPio, gpsSmRx)) {
        uint8_t c = pio_sm_get(gpsPio, gpsSmRx) >> 24;
        queue_try_add(&gpsRxQueue, &c);
    }
}

void GPS::gpsInitRx() {
    // RX-Pin (für oXs-TX zum GPS) auf High halten, wird bei NMEA 9600 nicht zum Senden benötigt
    if (config.pinGpsRx != 255) {
        gpio_deinit(config.pinGpsRx);
        gpio_init(config.pinGpsRx);
        gpio_set_dir(config.pinGpsRx, true);
        gpio_put(config.pinGpsRx, true);
    }

    queue_init(&gpsRxQueue, sizeof(uint8_t), 500);

    irq_set_exclusive_handler(PIO1_IRQ_0, gpsPioRxHandlerIrq);
    irq_set_enabled(PIO1_IRQ_0, true);
    if (pio_can_add_program(gpsPio, &uart_rx_program) == false) {
        printf("Error: can't add pio program for GPS Rx\n");
        sleep_ms(1000);
        while (1) { ; }
    }
    uint gpsOffsetRx = pio_add_program(gpsPio, &uart_rx_program);
    // Fest auf 9600 Baud für Standard NEO-6M NMEA-Ausgabe initialisieren
    uart_rx_program_init(gpsPio, gpsSmRx, gpsOffsetRx, config.pinGpsTx, 9600);

    busy_wait_us(1000);
    uint8_t dummy;
    while (!queue_is_empty(&gpsRxQueue)) queue_try_remove(&gpsRxQueue, &dummy);
    _step = 0;
    nmeaIdx = 0;
}

void GPS::setupGps(void) {
    if (config.pinGpsTx == 255) return;
    // Direkt ohne Konfigurations-Sequenz mit 9600 Baud Empfang starten
    gpsInitRx();
    gpsState = GPS_CONFIGURED;
}

// Prüft die NMEA-Prüfsumme (*XX am Zeilenende)
static bool checkNmeaChecksum(const char *sentence) {
    if (sentence[0] != '$') return false;
    uint8_t cs = 0;
    const char *p = sentence + 1;
    while (*p && *p != '*') {
        cs ^= (uint8_t)(*p);
        p++;
    }
    if (*p != '*') return false;
    uint8_t expected = (uint8_t)strtol(p + 1, NULL, 16);
    return (cs == expected);
}

// Wandelt NMEA-Koordinate (DDMM.MMMMM) + Richtung (N/S/E/W) in 1e-7 Grad um
static int32_t parseNmeaCoord(const char *val, const char *hemi) {
    if (!val || !*val || !hemi || !*hemi) return 0;
    double raw = atof(val);
    int deg = (int)(raw / 100.0);
    double min = raw - (deg * 100.0);
    double decDeg = (double)deg + (min / 60.0);
    int32_t res = (int32_t)llround(decDeg * 10000000.0);
    if (*hemi == 'S' || *hemi == 'W') {
        res = -res;
    }
    return res;
}

// Extrahiert das n-te Komma-getrennte Feld aus einem NMEA-Satz
static const char* getNmeaField(char *buf, uint8_t fieldIdx, char *out, size_t outSize) {
    uint8_t cur = 0;
    char *p = buf;
    out[0] = '\0';
    while (*p && *p != '*') {
        if (cur == fieldIdx) {
            size_t i = 0;
            while (*p && *p != ',' && *p != '*' && i < outSize - 1) {
                out[i++] = *p++;
            }
            out[i] = '\0';
            return out;
        }
        if (*p == ',') cur++;
        p++;
    }
    return out;
}

void GPS::processNmeaLine(char *line) {
    if (!checkNmeaChecksum(line)) {
        gpsDataErrors++;
        return;
    }
    GPS_packetCount++;

    char f0[16], f1[20], f2[20], f3[8], f4[20], f5[8], f6[16], f7[16], f8[16], f9[16];
    getNmeaField(line, 0, f0, sizeof(f0));

    // $GPGGA oder $GNGGA: Fix, Satelliten, HDOP, Höhe
    if (strcmp(f0, "$GPGGA") == 0 || strcmp(f0, "$GNGGA") == 0) {
        gpsInstalled = true;
        getNmeaField(line, 2, f2, sizeof(f2)); // Latitude
        getNmeaField(line, 3, f3, sizeof(f3)); // N/S
        getNmeaField(line, 4, f4, sizeof(f4)); // Longitude
        getNmeaField(line, 5, f5, sizeof(f5)); // E/W
        getNmeaField(line, 6, f6, sizeof(f6)); // Fix Quality (0=kein Fix, 1=GPS, 2=DGPS)
        getNmeaField(line, 7, f7, sizeof(f7)); // Anzahl Satelliten
        getNmeaField(line, 8, f8, sizeof(f8)); // HDOP
        getNmeaField(line, 9, f9, sizeof(f9)); // Altitude MSL in m

        int fixQual = atoi(f6);
        nmeaNumSat = (uint8_t)atoi(f7);
        nmeaHasFix = (fixQual > 0 && nmeaNumSat >= 4);

        uint8_t satVal = nmeaNumSat;
        if (nmeaHasFix) {
            GPS_fix = true;
            GPS_fix_type = 3; // 3D Fix für Hott / ELRS / CRSF melden
            satVal += 100;    // oXs-Konvention: +100 bei 3D-Fix
        } else {
            GPS_fix = false;
            GPS_fix_type = 0;
        }
        sent2Core0(NUMSAT, satVal);

        if (f8[0] != '\0') {
            GPS_pdop = (uint16_t)(atof(f8) * 100.0f);
            sent2Core0(GPS_PDOP, GPS_pdop);
        }

        if (nmeaHasFix && f2[0] != '\0' && f4[0] != '\0') {
            int32_t lat = parseNmeaCoord(f2, f3);
            int32_t lon = parseNmeaCoord(f4, f5);
            int32_t altCm = (int32_t)(atof(f9) * 100.0f); // m in cm

            sent2Core0(LATITUDE, lat);
            sent2Core0(LONGITUDE, lon);
            sent2Core0(ALTITUDE, altCm);

            if (GPS_home_lat == 0) {
                GPS_home_lat = lat;
                GPS_home_lon = lon;
                GPS_last_lat = lat;
                GPS_last_lon = lon;
                GPS_cumulativeDistCm = 0;
                GPS_scale = cosf(GPS_home_lat * 1.0e-7f * DEG_TO_RAD_FOR_GPS);
            }

            sent2Core0(GPS_HOME_DISTANCE, 0.01f * GpsDistanceCm(GPS_home_lat - lat, GPS_home_lon - lon));

            int32_t off_x = lon - GPS_home_lon;
            int32_t off_y = (lat - GPS_home_lat) / GPS_scale;
            GPS_bearing = 90 + atan2f(-off_y, off_x) * 57.2957795f;
            if (GPS_bearing < 0) GPS_bearing += 360;
            sent2Core0(GPS_HOME_BEARING, (int32_t)GPS_bearing);

            int32_t deltaDistanceCm = GpsDistanceCm(GPS_last_lat - lat, GPS_last_lon - lon);
            if (deltaDistanceCm > 200 && deltaDistanceCm < 100000) {
                GPS_cumulativeDistCm += deltaDistanceCm;
                GPS_last_lat = lat;
                GPS_last_lon = lon;
            }
            sent2Core0(GPS_CUMUL_DIST, GPS_cumulativeDistCm * 0.01f);

            GPS_last_fix_millis = millisRp();
            GPS_last_fix_lon = lon;
            GPS_last_fix_lat = lat;
        }
    }
    // $GPRMC oder $GNRMC: Geschwindigkeit, Kurs, Datum, Uhrzeit
    else if (strcmp(f0, "$GPRMC") == 0 || strcmp(f0, "$GNRMC") == 0) {
        gpsInstalled = true;
        getNmeaField(line, 1, f1, sizeof(f1)); // Zeit hhmmss.ss
        getNmeaField(line, 2, f2, sizeof(f2)); // Status A=Active, V=Void
        getNmeaField(line, 7, f7, sizeof(f7)); // Speed in Knoten
        getNmeaField(line, 8, f8, sizeof(f8)); // Course/Heading in Grad
        getNmeaField(line, 9, f9, sizeof(f9)); // Datum ddmmyy

        if (f2[0] == 'A' && GPS_fix) {
            // Knoten in cm/s umrechnen (1 Knoten = 51.444444 cm/s)
            int32_t speedCmS = (int32_t)(atof(f7) * 51.444444f);
            // Heading in Grad mit 2 Dezimalstellen (wie UBX heading_2d / 1000)
            int32_t heading = (int32_t)(atof(f8) * 100.0f);

            sent2Core0(GROUNDSPEED, speedCmS);
            sent2Core0(HEADING, heading);
        }

        if (strlen(f1) >= 6 && strlen(f9) >= 6) {
            uint8_t day   = (f9[0] - '0') * 10 + (f9[1] - '0');
            uint8_t month = (f9[2] - '0') * 10 + (f9[3] - '0');
            uint8_t year  = (f9[4] - '0') * 10 + (f9[5] - '0');

            uint8_t hour  = (f1[0] - '0') * 10 + (f1[1] - '0');
            uint8_t min   = (f1[2] - '0') * 10 + (f1[3] - '0');
            uint8_t sec   = (f1[4] - '0') * 10 + (f1[5] - '0');

            gpsDate = ((uint32_t)year << 24) | ((uint32_t)month << 16) | ((uint32_t)day << 8) | 0xFF;
            gpsTime = ((uint32_t)hour << 24) | ((uint32_t)min << 16) | ((uint32_t)sec << 8);
            if (prevGpsTime != gpsTime) {
                prevGpsTime = gpsTime;
                sent2Core0(GPS_DATE, gpsDate);
                sent2Core0(GPS_TIME, gpsTime);
            }
        }
    }
}

void GPS::readGps() {
    
    if (config.pinGpsTx == 255) return;
    uint8_t data;
    while (!queue_is_empty(&gpsRxQueue)) {
        if (queue_try_remove(&gpsRxQueue, &data)) {
 //printf("%c", data); // <-- Zeigt alle rohen GPS-Zeichen direkt im oXs-Terminal an

            if (data == '$') {
                nmeaIdx = 0;
                nmeaLine[nmeaIdx++] = '$';
            } else if (nmeaIdx > 0) {
                if (data == '\r' || data == '\n') {
                    nmeaLine[nmeaIdx] = '\0';
                    if (nmeaIdx > 6) {
                        processNmeaLine(nmeaLine);
                    }
                    nmeaIdx = 0;
                } else if (nmeaIdx < NMEA_MAX_LEN - 1) {
                    nmeaLine[nmeaIdx++] = (char)data;
                } else {
                    nmeaIdx = 0; // Überlauf verwerfen
                }
            }
        }
    }
}

void GPS::handleGpsUblox() {}
bool GPS::parseGpsUblox(void) { return false; }
void GPS::readGpsCasic() {}
bool GPS::parseGpsCasic(void) { return false; }

int32_t GPS::GpsDistanceCm(int32_t deltaLat, int32_t deltaLon) {
    float deltaLatFloat = (float)deltaLat;
    float deltaLonFloat = (float)deltaLon * GPS_scale;
    return (int32_t)(sqrtf(deltaLatFloat * deltaLatFloat + deltaLonFloat * deltaLonFloat) * LOCATION_SCALING_FACTOR);
}
