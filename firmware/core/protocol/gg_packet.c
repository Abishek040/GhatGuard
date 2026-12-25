#include "gg_packet.h"
#include <stddef.h>
#include <string.h>

static void put_u16_le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void put_i16_le(uint8_t *p, int16_t v) {
    put_u16_le(p, (uint16_t)v);
}

static void put_u32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void put_i32_le(uint8_t *p, int32_t v) {
    put_u32_le(p, (uint32_t)v);
}

static uint16_t get_u16_le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t get_i16_le(const uint8_t *p) {
    return (int16_t)get_u16_le(p);
}

static uint32_t get_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static int32_t get_i32_le(const uint8_t *p) {
    return (int32_t)get_u32_le(p);
}

uint16_t gg_crc16_ccitt(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; ++b) {
            if (crc & 0x8000U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

gg_pkt_status_t gg_packet_encode(const gg_packet_t *pkt, uint8_t out[GG_PKT_WIRE_SIZE]) {
    if (!pkt || !out) {
        return GG_PKT_ERR_NULL;
    }
    if (pkt->vehicle_id != 1U && pkt->vehicle_id != 2U) {
        return GG_PKT_ERR_VEHICLE_ID;
    }
    if (pkt->heading_cdeg >= 36000U) {
        return GG_PKT_ERR_HEADING_RANGE;
    }

    out[0] = GG_PKT_MAGIC_0;
    out[1] = GG_PKT_MAGIC_1;
    out[2] = pkt->version ? pkt->version : GG_PKT_VERSION;
    out[3] = pkt->vehicle_id;
    put_u16_le(&out[4],  pkt->seq_num);
    put_u32_le(&out[6],  pkt->tx_timestamp_ms);
    put_i32_le(&out[10], pkt->lat_e7);
    put_i32_le(&out[14], pkt->lon_e7);
    put_u16_le(&out[18], pkt->speed_cms);
    put_u16_le(&out[20], pkt->heading_cdeg);
    out[22] = pkt->hdop_d10;
    out[23] = pkt->pos_unc_dm;
    out[24] = pkt->satellites;
    out[25] = pkt->reserved;
    put_i16_le(&out[26], pkt->imu_ax_mg);
    put_i16_le(&out[28], pkt->imu_ay_mg);
    put_i16_le(&out[30], pkt->imu_az_mg);
    put_i16_le(&out[32], pkt->imu_gz_dps10);
    put_i16_le(&out[34], pkt->route_progress_dm);
    put_u16_le(&out[36], pkt->flags);
    uint16_t crc = gg_crc16_ccitt(out, (uint16_t)(GG_PKT_WIRE_SIZE - 2U));
    put_u16_le(&out[GG_PKT_WIRE_SIZE - 2U], crc);
    return GG_PKT_OK;
}

gg_pkt_status_t gg_packet_decode(const uint8_t *buf, uint16_t len, gg_packet_t *out) {
    if (!buf || !out) {
        return GG_PKT_ERR_NULL;
    }
    if (len != GG_PKT_WIRE_SIZE) {
        return GG_PKT_ERR_LENGTH;
    }
    if (buf[0] != GG_PKT_MAGIC_0 || buf[1] != GG_PKT_MAGIC_1) {
        return GG_PKT_ERR_MAGIC;
    }
    if (buf[2] != GG_PKT_VERSION) {
        return GG_PKT_ERR_VERSION;
    }
    uint16_t calc_crc = gg_crc16_ccitt(buf, (uint16_t)(GG_PKT_WIRE_SIZE - 2U));
    uint16_t rx_crc   = get_u16_le(&buf[GG_PKT_WIRE_SIZE - 2U]);
    if (calc_crc != rx_crc) {
        return GG_PKT_ERR_CRC;
    }

    uint8_t vid = buf[3];
    if (vid != 1U && vid != 2U) {
        return GG_PKT_ERR_VEHICLE_ID;
    }
    uint16_t heading = get_u16_le(&buf[20]);
    if (heading >= 36000U) {
        return GG_PKT_ERR_HEADING_RANGE;
    }

    memset(out, 0, sizeof(*out));
    out->version           = buf[2];
    out->vehicle_id        = vid;
    out->seq_num           = get_u16_le(&buf[4]);
    out->tx_timestamp_ms   = get_u32_le(&buf[6]);
    out->lat_e7            = get_i32_le(&buf[10]);
    out->lon_e7            = get_i32_le(&buf[14]);
    out->speed_cms         = get_u16_le(&buf[18]);
    out->heading_cdeg      = heading;
    out->hdop_d10          = buf[22];
    out->pos_unc_dm        = buf[23];
    out->satellites        = buf[24];
    out->reserved          = buf[25];
    out->imu_ax_mg         = get_i16_le(&buf[26]);
    out->imu_ay_mg         = get_i16_le(&buf[28]);
    out->imu_az_mg         = get_i16_le(&buf[30]);
    out->imu_gz_dps10      = get_i16_le(&buf[32]);
    out->route_progress_dm = get_i16_le(&buf[34]);
    out->flags             = get_u16_le(&buf[36]);
    return GG_PKT_OK;
}

const char *gg_pkt_status_str(gg_pkt_status_t s) {
    switch (s) {
        case GG_PKT_OK:                return "OK";
        case GG_PKT_ERR_NULL:          return "NULL";
        case GG_PKT_ERR_LENGTH:        return "BAD_LEN";
        case GG_PKT_ERR_MAGIC:         return "BAD_MAGIC";
        case GG_PKT_ERR_VERSION:       return "BAD_VER";
        case GG_PKT_ERR_CRC:           return "BAD_CRC";
        case GG_PKT_ERR_VEHICLE_ID:    return "BAD_ID";
        case GG_PKT_ERR_HEADING_RANGE: return "BAD_HDG";
        default:                       return "UNKNOWN";
    }
}

void gg_rx_tracker_init(gg_rx_tracker_t *tr, uint8_t expected_peer_id) {
    if (!tr) return;
    memset(tr, 0, sizeof(*tr));
    tr->expected_peer_id = expected_peer_id;
    tr->is_stale = true;
    tr->is_timed_out = true;
    tr->last_rssi_dbm = -140;
    tr->est_comm_delay_s = 0.085f;
}

bool gg_rx_tracker_ingest(gg_rx_tracker_t *tr,
                          const uint8_t *raw,
                          uint16_t len,
                          uint32_t local_now_ms,
                          int16_t rssi_dbm,
                          float snr_db,
                          float est_toa_s,
                          gg_pkt_status_t *out_status) {
    if (!tr) {
        if (out_status) *out_status = GG_PKT_ERR_NULL;
        return false;
    }

    gg_packet_t pkt;
    gg_pkt_status_t st = gg_packet_decode(raw, len, &pkt);
    if (out_status) *out_status = st;

    if (st != GG_PKT_OK) {
        if (st == GG_PKT_ERR_CRC) {
            tr->rx_crc_err_count++;
        } else {
            tr->rx_invalid_count++;
        }
        return false;
    }

    if (tr->expected_peer_id != 0U && pkt.vehicle_id != tr->expected_peer_id) {
        tr->rx_invalid_count++;
        if (out_status) *out_status = GG_PKT_ERR_VEHICLE_ID;
        return false;
    }

    if (tr->has_peer) {
        int16_t diff = (int16_t)(pkt.seq_num - tr->last_seq);
        if (diff == 0) {
            tr->rx_dup_count++;
            return false;
        }
        /* Detect peer reboot (remote timestamp jumped backwards significantly) */
        bool peer_rebooted = (pkt.tx_timestamp_ms + 5000U < tr->last_tx_remote_ms);
        if (diff < 0 && !peer_rebooted) {
            /* Out-of-order old packet */
            tr->rx_dup_count++;
            return false;
        }
        if (diff > 1 && !peer_rebooted) {
            tr->rx_missed_est += (uint32_t)(diff - 1);
        }
    }

    tr->has_peer          = true;
    tr->is_stale          = false;
    tr->is_timed_out      = false;
    tr->last_seq          = pkt.seq_num;
    tr->last_rx_local_ms  = local_now_ms;
    tr->last_tx_remote_ms = pkt.tx_timestamp_ms;
    tr->last_rssi_dbm     = rssi_dbm;
    tr->last_snr_db       = snr_db;
    tr->est_comm_delay_s  = (est_toa_s > 0.005f) ? est_toa_s : 0.085f;
    tr->last_pkt          = pkt;
    tr->rx_valid_count++;
    return true;
}

void gg_rx_tracker_update_age(gg_rx_tracker_t *tr,
                              uint32_t local_now_ms,
                              uint32_t stale_ms,
                              uint32_t timeout_ms) {
    if (!tr) return;
    if (!tr->has_peer) {
        tr->is_stale = true;
        tr->is_timed_out = true;
        return;
    }
    uint32_t age_ms = local_now_ms - tr->last_rx_local_ms;
    tr->is_stale     = (age_ms > stale_ms);
    tr->is_timed_out = (age_ms > timeout_ms);
}

float gg_rx_tracker_age_s(const gg_rx_tracker_t *tr, uint32_t local_now_ms) {
    if (!tr || !tr->has_peer) return -1.0f;
    uint32_t age_ms = local_now_ms - tr->last_rx_local_ms;
    return (float)age_ms * 0.001f + tr->est_comm_delay_s;
}

float gg_rx_tracker_pdr(const gg_rx_tracker_t *tr) {
    if (!tr) return 0.0f;
    uint32_t total = tr->rx_valid_count + tr->rx_missed_est;
    if (total == 0U) return 0.0f;
    return (float)tr->rx_valid_count / (float)total;
}
