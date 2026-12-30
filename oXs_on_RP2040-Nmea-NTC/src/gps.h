#pragma once

#include "config.h"

#define UBLOX_PAYLOAD_SIZE 344
#define UBLOX_BUFFER_SIZE 100

typedef struct {
    uint32_t time;
    int32_t longitude;
    int32_t latitude;
    int32_t altitude_ellipsoid;
    int32_t altitude_msl;
    uint32_t horizontal_accuracy;
    uint32_t vertical_accuracy;
} __attribute__((__packed__)) ubx_nav_posllh;

typedef struct {
    uint32_t time;
    uint8_t fix_type;
    uint8_t fix_status;
    uint8_t differential_status;
    uint8_t res;
    uint32_t time_to_first_fix;
    uint32_t uptime;
} __attribute__((__packed__)) ubx_nav_status;

typedef struct {
    uint32_t time;
    int32_t time_nsec;
    int16_t week;
    uint8_t fix_type;
    uint8_t fix_status;
    int32_t ecef_x;
    int32_t ecef_y;
    int32_t ecef_z;
    uint32_t position_accuracy_3d;
    int32_t ecef_x_velocity;
    int32_t ecef_y_velocity;
    int32_t ecef_z_velocity;
    uint32_t speed_accuracy;
    uint16_t position_DOP;
    uint8_t res;
    uint8_t satellites;
    uint32_t res2;
} __attribute__((__packed__)) ubx_nav_solution;

typedef struct {
    uint32_t time;
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t min;
    uint8_t sec;
    uint8_t valid;
    uint32_t time_acc;
    int32_t nano;
    uint8_t fix_type;
    uint8_t fix_status;
    uint8_t additional_flags;
    uint8_t satellites;
    uint32_t longitude;
    uint32_t latitude;
    int32_t height;
    int32_t height_above_sea_level;
    uint32_t hacc;
    uint32_t vacc;
    int32_t velocity_noord;
    int32_t velocity_east;
    int32_t velocity_down;
    int32_t gspeed_2d_mm;
    int32_t head_mot_2d;
    uint32_t speed_accuracy;
    uint32_t head_accuracy;
    uint16_t position_DOP;
    uint16_t flag3;
    uint32_t res;
    int32_t  head_velocity;
    int16_t magnetic_declination;
    uint16_t magnetic_accuracy;  
} __attribute__((__packed__)) ubx_nav_pvt;

typedef struct {
    uint32_t time;
    int32_t ned_north;
    int32_t ned_east;
    int32_t ned_down;
    uint32_t speed_3d;
    uint32_t speed_2d;
    int32_t heading_2d;
    uint32_t speed_accuracy;
    uint32_t heading_accuracy;
} __attribute__((__packed__)) ubx_nav_velned;

typedef struct {
    uint8_t chn;
    uint8_t svid;
    uint8_t flags;
    uint8_t quality;
    uint8_t cno;
    uint8_t elev;
    int16_t azim;
    int32_t prRes;
} __attribute__((__packed__)) ubx_nav_svinfo_channel;

typedef struct {
    uint32_t time;
    uint8_t numCh;
    uint8_t globalFlags;
    uint16_t reserved2;
    ubx_nav_svinfo_channel channel[16];
} __attribute__((__packed__)) ubx_nav_svinfo;

struct __attribute__((__packed__)) casic_nav_pv_info {
    uint16_t header;
    uint16_t length;
    uint16_t identifier;
    uint32_t runTime;
    uint8_t  posValid;
    uint8_t  velValid;
    uint8_t  system;
    uint8_t  numSV;
    uint8_t  numSVGPS;
    uint8_t  numSVBDS;
    uint8_t  numSVGLN;
    uint8_t  reserve;
    float    pDop;
    double   lon;
    double   lat;
    float    height;
    float    sepGeoid;
    float    hAcc;
    float    vAcc;
    float    veIN;
    float    veIE;
    float    veIU;
    float    speed3D;
    float    speed2D;
    float    heading;
    float    sAcc;
    float    cAcc;
    uint32_t checksum;
};

#define    PREAMBLE1  0xb5
#define    PREAMBLE2  0x62
#define    CLASS_NAV  0x01
#define    CLASS_ACK  0x05
#define    CLASS_CFG  0x06
#define    MSG_ACK_NACK  0x00
#define    MSG_ACK_ACK  0x01
#define    MSG_POSLLH  0x2
#define    MSG_STATUS  0x3
#define    MSG_SOL  0x6
#define    MSG_PVT  0x7
#define    MSG_VELNED  0x12
#define    MSG_SVINFO  0x30
#define    MSG_CFG_PRT  0x00
#define    MSG_CFG_RATE  0x08
#define    MSG_CFG_SET_RATE  0x01
#define    MSG_CFG_NAV_SETTINGS  0x24

#define    FIX_NONE  0
#define    FIX_DEAD_RECKONING  1
#define    FIX_2D  2
#define    FIX_3D  3
#define    FIX_GPS_DEAD_RECKONING  4
#define    FIX_TIME  5

#define    NAV_STATUS_FIX_VALID  1

enum {
    GPS_WAIT_END_OF_RESET = 0,
    GPS_M10_IN_RECONFIGURATION,
    GPS_M6_IN_RECONFIGURATION,
    GPS_CONFIGURED,
};

class GPS {
public:
    bool gpsInstalled = false;
    uint8_t gpsState = GPS_WAIT_END_OF_RESET;
    uint16_t initGpsIdx = 0;

    bool    GPS_speed_3dAvailable = false;
    uint16_t GPS_speed_2d;
    bool    GPS_speed_2dAvailable = false;

    uint8_t GPS_fix_type;
    uint16_t GPS_pdop = 9999;
    uint16_t GPS_packetCount = 0;

    uint32_t gpsDate;
    uint32_t gpsTime;
    uint32_t prevGpsTime = 0;

    int16_t GPS_distance;
    int16_t GPS_heading;
    int32_t GPS_home_lat;
    int32_t GPS_home_lon;
    int32_t GPS_last_lat;
    int32_t GPS_last_lon;
    int32_t GPS_cumulativeDistCm;
    float GPS_scale;
    int16_t GPS_bearing;

    bool GPS_fix = false;
    bool new_position = false;
    bool new_speed = false;

    explicit GPS(void);

    void setupGps();
    void gpsInitRx();
    void pioRxHandlerIrq();
    void setupGpsUblox();
    void handleGpsUblox();
    void readGps();
    void readGpsUblox();
    void readGpsCasic();
    void processNmeaLine(char *line);
    bool parseGps(void);
    bool parseGpsUblox(void);
    bool parseGpsCasic(void);

    int32_t GpsDistanceCm(int32_t deltaLat, int32_t deltaLon);

private:
    uint16_t gpsDataErrors;

    uint8_t _ck_a;
    uint8_t _ck_b;
    bool _skip_packet = false;
    uint8_t _step;
    uint8_t _class;
    uint16_t _payload_length;
    uint16_t _payload_counter;
    uint8_t _msg_id;
};

void uboxChecksum();
