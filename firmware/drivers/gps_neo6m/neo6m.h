#ifndef NEO6M_H
#define NEO6M_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * u-blox NEO-6M GPS Driver + Portable NMEA 0183 Parser
 *
 * Parses $GPRMC / $GNRMC (position, fix status, speed, course) and
 *        $GPGGA / $GNGGA (fix quality, satellites, HDOP, altitude).
 * Checksum verified on every sentence.
 * ============================================================================ */

#define NEO6M_LINE_MAX 128U

typedef struct {
    bool     has_rmc;
    bool     has_gga;
    bool     fix_valid;        /* RMC='A' and GGA quality > 0 (or RMC='A') */
    uint8_t  fix_quality;      /* GGA: 0=invalid, 1=GPS, 2=DGPS */
    uint8_t  satellites;
    double   lat_deg;
    double   lon_deg;
    int32_t  lat_e7;
    int32_t  lon_e7;
    float    speed_mps;
    float    heading_deg;
    float    hdop;
    float    altitude_m;
    float    pos_unc_m;        /* Estimated horizontal uncertainty sigma (m) */
    uint32_t last_fix_ms;      /* Local monotonic ms of last valid RMC/GGA fix */
    uint32_t sentences_ok;
    uint32_t sentences_bad_cs;
    char     line_buf[NEO6M_LINE_MAX];
    uint8_t  line_len;
} neo6m_data_t;

void neo6m_data_init(neo6m_data_t *gps);

/* Pure portable NMEA checksum verifier */
bool neo6m_verify_checksum(const char *sentence);

/* Pure portable NMEA single-line parser (returns true if valid sentence parsed) */
bool neo6m_parse_line(neo6m_data_t *gps, const char *line, uint32_t now_ms);

/* Check if fix is currently fresh and usable */
bool neo6m_is_valid(const neo6m_data_t *gps, uint32_t now_ms, uint32_t stale_ms);

#ifndef GG_HOST_TEST
/* Initialize UART1 (GP8 TX, GP9 RX @ 9600 baud) */
void neo6m_hw_init(neo6m_data_t *gps);

/* Drain all available UART bytes and parse completed lines */
void neo6m_poll(neo6m_data_t *gps, uint32_t now_ms);
#endif

#ifdef __cplusplus
}
#endif

#endif /* NEO6M_H */
