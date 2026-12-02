#ifndef GPSDO_GPS_H
#define GPSDO_GPS_H

#include <stdint.h>
#include "gpsdo_pps_offset.h"

typedef struct {
    bool     detected;          /* valid receiver traffic seen           */
    bool     nmea_seen;         /* at least one valid NMEA sentence       */
    bool     ubx_seen;          /* valid UBX response received            */
    uint32_t baud;              /* detected receiver baud; 0 if unknown   */

    char sw_version[31];        /* MON-VER swVersion                      */
    char hw_version[11];        /* MON-VER hwVersion                      */
    char model[31];             /* MON-VER MOD= value, if reported        */
    char fw_version[31];        /* MON-VER FWVER= value, if reported      */
    char prot_version[16];      /* MON-VER PROTVER= value, if reported    */
} gpsdo_gnss_info_t;

void gpsdo_gps_init(void);
const gpsdo_gnss_info_t *gpsdo_gps_info(void);

/* Effective automatic contribution plus the requested manual offset.
 * An unsupported receiver never receives this requested timing plan. */
struct PpsTimingCal_t;
PpsOffsetPlan gpsdo_pps_timing_plan(const PpsTimingCal_t &cal);
bool gpsdo_pps_timing_supported(void);
bool gpsdo_pps_timing_query(void);
bool gpsdo_pps_timing_busy(void);
/* ControlTask alone queues writes, with the transition guard already set.
 * GPS task owns Serial1; no blocking UART transactions in ControlTask. */
/* Check pending work and clear a redundant retry when the mailbox is idle. */
bool gpsdo_pps_timing_check_update(int32_t receiver_ns);
bool gpsdo_pps_timing_apply(int32_t receiver_ns);
void gpsdo_pps_timing_retry(void);
extern volatile bool g_pps_timing_transition;

#endif