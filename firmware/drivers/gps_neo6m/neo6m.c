#include "neo6m.h"
#include <stdlib.h>
#include <string.h>

static int hex_val(char c) {
    if (c >= '0' && c <= '9') return (int)(c - '0');
    if (c >= 'A' && c <= 'F') return (int)(c - 'A' + 10);
    if (c >= 'a' && c <= 'f') return (int)(c - 'a' + 10);
    return -1;
}

void neo6m_data_init(neo6m_data_t *gps) {
    if (!gps) return;
    memset(gps, 0, sizeof(*gps));
    gps->hdop = 99.9f;
    gps->pos_unc_m = 99.9f;
}

bool neo6m_verify_checksum(const char *s) {
    if (!s || s[0] != '$') return false;
    uint8_t calc = 0;
    const char *p = s + 1;
    while (*p && *p != '*') {
        calc ^= (uint8_t)(*p);
        p++;
    }
    if (*p != '*') return false;
    int hi = hex_val(p[1]);
    int lo = hex_val(p[2]);
    if (hi < 0 || lo < 0) return false;
    uint8_t rx = (uint8_t)((hi << 4) | lo);
    return calc == rx;
}

/* Parse NMEA ddmm.mmmm or dddmm.mmmm into decimal degrees */
static bool parse_nmea_coord(const char *field, char hemi, double *out_deg) {
    if (!field || !field[0] || !out_deg) return false;
    double raw = strtod(field, NULL);
    if (raw == 0.0 && field[0] != '0') return false;
    int deg = (int)(raw / 100.0);
    double mins = raw - (double)(deg * 100);
    double val = (double)deg + (mins / 60.0);
    if (hemi == 'S' || hemi == 'W') val = -val;
    else if (hemi != 'N' && hemi != 'E') return false;
    *out_deg = val;
    return true;
}

/* Extract comma-delimited field index into dst */
static bool get_field(const char *line, uint8_t idx, char *dst, uint8_t dst_len) {
    uint8_t cur = 0;
    const char *p = line;
    while (cur < idx) {
        if (*p == '\0' || *p == '*') return false;
        if (*p == ',') cur++;
        p++;
    }
    uint8_t n = 0;
    while (*p && *p != ',' && *p != '*' && *p != '\r' && *p != '\n') {
        if (n + 1U < dst_len) dst[n++] = *p;
        p++;
    }
    dst[n] = '\0';
    return true;
}

static void update_pos_unc(neo6m_data_t *gps) {
    /* NEO-6M standalone horizontal accuracy baseline ~2.5 m CEP */
    float u = gps->hdop * 2.5f;
    if (u < 2.5f) u = 2.5f;
    if (u > 99.9f) u = 99.9f;
    gps->pos_unc_m = u;
}

bool neo6m_parse_line(neo6m_data_t *gps, const char *line, uint32_t now_ms) {
    if (!gps || !line || line[0] != '$') return false;
    if (!neo6m_verify_checksum(line)) {
        gps->sentences_bad_cs++;
        return false;
    }

    char talker[16];
    if (!get_field(line, 0, talker, sizeof(talker))) return false;
    size_t tlen = strlen(talker);
    if (tlen < 6U) return false;
    const char *msg = &talker[tlen - 3U];

    char f[24], h[8];

    if (strcmp(msg, "RMC") == 0) {
        /* $GPRMC,time,status,lat,N/S,lon,E/W,spd_kn,cog,date,... */
        if (!get_field(line, 2, f, sizeof(f))) return false;
        bool active = (f[0] == 'A');
        gps->has_rmc = true;
        if (!active) {
            gps->fix_valid = false;
            gps->sentences_ok++;
            return true;
        }

        double lat = 0.0, lon = 0.0;
        bool ok_lat = get_field(line, 3, f, sizeof(f)) &&
                      get_field(line, 4, h, sizeof(h)) &&
                      parse_nmea_coord(f, h[0], &lat);
        bool ok_lon = get_field(line, 5, f, sizeof(f)) &&
                      get_field(line, 6, h, sizeof(h)) &&
                      parse_nmea_coord(f, h[0], &lon);
        if (ok_lat && ok_lon) {
            gps->lat_deg = lat;
            gps->lon_deg = lon;
            gps->lat_e7  = (int32_t)(lat * 1e7 + (lat >= 0.0 ? 0.5 : -0.5));
            gps->lon_e7  = (int32_t)(lon * 1e7 + (lon >= 0.0 ? 0.5 : -0.5));
            gps->fix_valid = true;
            gps->last_fix_ms = now_ms;
        }

        if (get_field(line, 7, f, sizeof(f)) && f[0] != '\0') {
            float knots = (float)strtod(f, NULL);
            gps->speed_mps = (knots >= 0.0f) ? (knots * 0.514444f) : 0.0f;
        }
        if (get_field(line, 8, f, sizeof(f)) && f[0] != '\0') {
            float hdg = (float)strtod(f, NULL);
            while (hdg < 0.0f) hdg += 360.0f;
            while (hdg >= 360.0f) hdg -= 360.0f;
            gps->heading_deg = hdg;
        }
        gps->sentences_ok++;
        return true;
    }

    if (strcmp(msg, "GGA") == 0) {
        /* $GPGGA,time,lat,N/S,lon,E/W,qual,sats,hdop,alt,M,... */
        gps->has_gga = true;
        if (get_field(line, 6, f, sizeof(f)) && f[0] != '\0') {
            gps->fix_quality = (uint8_t)strtoul(f, NULL, 10);
        } else {
            gps->fix_quality = 0U;
        }
        if (get_field(line, 7, f, sizeof(f)) && f[0] != '\0') {
            gps->satellites = (uint8_t)strtoul(f, NULL, 10);
        }
        if (get_field(line, 8, f, sizeof(f)) && f[0] != '\0') {
            float hdop = (float)strtod(f, NULL);
            if (hdop > 0.0f) {
                gps->hdop = hdop;
                update_pos_unc(gps);
            }
        }
        if (get_field(line, 9, f, sizeof(f)) && f[0] != '\0') {
            gps->altitude_m = (float)strtod(f, NULL);
        }
        if (gps->fix_quality > 0U) {
            double lat = 0.0, lon = 0.0;
            bool ok_lat = get_field(line, 2, f, sizeof(f)) &&
                          get_field(line, 3, h, sizeof(h)) &&
                          parse_nmea_coord(f, h[0], &lat);
            bool ok_lon = get_field(line, 4, f, sizeof(f)) &&
                          get_field(line, 5, h, sizeof(h)) &&
                          parse_nmea_coord(f, h[0], &lon);
            if (ok_lat && ok_lon) {
                gps->lat_deg = lat;
                gps->lon_deg = lon;
                gps->lat_e7  = (int32_t)(lat * 1e7 + (lat >= 0.0 ? 0.5 : -0.5));
                gps->lon_e7  = (int32_t)(lon * 1e7 + (lon >= 0.0 ? 0.5 : -0.5));
                gps->fix_valid = true;
                gps->last_fix_ms = now_ms;
            }
        } else {
            gps->fix_valid = false;
        }
        gps->sentences_ok++;
        return true;
    }

    return false;
}

bool neo6m_is_valid(const neo6m_data_t *gps, uint32_t now_ms, uint32_t stale_ms) {
    if (!gps || !gps->fix_valid) return false;
    return ((now_ms - gps->last_fix_ms) <= stale_ms);
}

#ifndef GG_HOST_TEST

#include "gg_config.h"
#include "hardware/gpio.h"
#include "hardware/uart.h"

void neo6m_hw_init(neo6m_data_t *gps) {
    neo6m_data_init(gps);
    uart_init(GG_GPS_UART_PORT, GG_GPS_BAUD_RATE);
    gpio_set_function(GG_GPS_PIN_TX, GPIO_FUNC_UART);
    gpio_set_function(GG_GPS_PIN_RX, GPIO_FUNC_UART);
    uart_set_format(GG_GPS_UART_PORT, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(GG_GPS_UART_PORT, true);
}

void neo6m_poll(neo6m_data_t *gps, uint32_t now_ms) {
    if (!gps) return;
    while (uart_is_readable(GG_GPS_UART_PORT)) {
        char c = (char)uart_getc(GG_GPS_UART_PORT);
        if (c == '$') {
            gps->line_len = 0U;
            gps->line_buf[gps->line_len++] = c;
        } else if (c == '\r' || c == '\n') {
            if (gps->line_len > 0U) {
                gps->line_buf[gps->line_len] = '\0';
                neo6m_parse_line(gps, gps->line_buf, now_ms);
                gps->line_len = 0U;
            }
        } else if (gps->line_len > 0U && gps->line_len < (NEO6M_LINE_MAX - 1U)) {
            gps->line_buf[gps->line_len++] = c;
        } else {
            gps->line_len = 0U; /* overflow reset */
        }
    }
}

#endif /* GG_HOST_TEST */
