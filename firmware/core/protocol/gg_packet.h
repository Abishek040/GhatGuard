#ifndef GG_PACKET_H
#define GG_PACKET_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * GHATGUARD Over-the-Air LoRa Packet Format (v1)
 *
 * Fixed-length, little-endian, packed explicitly via serialize/deserialize
 * functions (no unsafe struct-cast UB across architectures).
 * Total wire size: 40 bytes (38 bytes header+payload + 2 bytes CRC-16/CCITT).
 * ============================================================================ */

#define GG_PKT_MAGIC_0          0x47U   /* 'G' */
#define GG_PKT_MAGIC_1          0x47U   /* 'G' */
#define GG_PKT_VERSION          0x01U
#define GG_PKT_WIRE_SIZE        40U

/* Validity and status flags (bitfield, uint16_t) */
#define GG_FLAG_GPS_VALID       (1U << 0)
#define GG_FLAG_IMU_VALID       (1U << 1)
#define GG_FLAG_SIM_MODE        (1U << 2)
#define GG_FLAG_APPROACHING     (1U << 3)
#define GG_FLAG_ROUTE_VALID     (1U << 4)
#define GG_FLAG_HARD_BRAKE      (1U << 5)
#define GG_FLAG_HIGH_YAW_RATE   (1U << 6)
#define GG_FLAG_MANUAL_HAZARD   (1U << 7)
#define GG_FLAG_LOW_BATTERY     (1U << 8)
#define GG_FLAG_PAST_CURVE      (1U << 9)

typedef struct {
    uint8_t  version;
    uint8_t  vehicle_id;        /* 1 = Vehicle A, 2 = Vehicle B */
    uint16_t seq_num;           /* Monotonic sequence counter */
    uint32_t tx_timestamp_ms;   /* Sender monotonic uptime (ms) */
    int32_t  lat_e7;            /* Latitude  * 1e7 (degrees) */
    int32_t  lon_e7;            /* Longitude * 1e7 (degrees) */
    uint16_t speed_cms;         /* Ground speed in cm/s (0.01 m/s) */
    uint16_t heading_cdeg;      /* Course over ground in 0.01 deg [0..35999] */
    uint8_t  hdop_d10;          /* HDOP * 10 (clamped 0..255 => 0.0..25.5) */
    uint8_t  pos_unc_dm;        /* Horizontal position sigma in 0.1 m [0..255] */
    uint8_t  satellites;        /* Satellites used in fix */
    uint8_t  reserved;          /* Reserved (0x00) for future use */
    int16_t  imu_ax_mg;         /* Accel X in milli-g */
    int16_t  imu_ay_mg;         /* Accel Y in milli-g */
    int16_t  imu_az_mg;         /* Accel Z in milli-g */
    int16_t  imu_gz_dps10;      /* Yaw rate Z in 0.1 deg/s */
    int16_t  route_progress_dm; /* Signed route distance to curve center (0.1 m) */
    uint16_t flags;             /* GG_FLAG_* bitmask */
} gg_packet_t;

typedef enum {
    GG_PKT_OK = 0,
    GG_PKT_ERR_NULL,
    GG_PKT_ERR_LENGTH,
    GG_PKT_ERR_MAGIC,
    GG_PKT_ERR_VERSION,
    GG_PKT_ERR_CRC,
    GG_PKT_ERR_VEHICLE_ID,
    GG_PKT_ERR_HEADING_RANGE
} gg_pkt_status_t;

typedef struct {
    bool     has_peer;
    bool     is_stale;
    bool     is_timed_out;
    uint16_t last_seq;
    uint32_t last_rx_local_ms;
    uint32_t last_tx_remote_ms;
    int16_t  last_rssi_dbm;
    float    last_snr_db;
    float    est_comm_delay_s;
    uint32_t rx_valid_count;
    uint32_t rx_dup_count;
    uint32_t rx_crc_err_count;
    uint32_t rx_invalid_count;
    uint32_t rx_missed_est;
    gg_packet_t last_pkt;
    uint8_t  expected_peer_id;
} gg_rx_tracker_t;

/* CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) */
uint16_t gg_crc16_ccitt(const uint8_t *data, uint16_t len);

/* Serialize packet to exactly GG_PKT_WIRE_SIZE bytes */
gg_pkt_status_t gg_packet_encode(const gg_packet_t *pkt, uint8_t out[GG_PKT_WIRE_SIZE]);

/* Validate and deserialize wire buffer */
gg_pkt_status_t gg_packet_decode(const uint8_t *buf, uint16_t len, gg_packet_t *out);

/* Human-readable status string */
const char *gg_pkt_status_str(gg_pkt_status_t s);

/* Initialize peer reception tracker */
void gg_rx_tracker_init(gg_rx_tracker_t *tr, uint8_t expected_peer_id);

/* Submit a received raw packet buffer into the tracker.
 * Returns true if packet is valid, from expected peer, and not duplicate. */
bool gg_rx_tracker_ingest(gg_rx_tracker_t *tr,
                          const uint8_t *raw,
                          uint16_t len,
                          uint32_t local_now_ms,
                          int16_t rssi_dbm,
                          float snr_db,
                          float est_toa_s,
                          gg_pkt_status_t *out_status);

/* Update stale/timeout flags using local monotonic clock */
void gg_rx_tracker_update_age(gg_rx_tracker_t *tr,
                              uint32_t local_now_ms,
                              uint32_t stale_ms,
                              uint32_t timeout_ms);

/* Get packet age in seconds (time since local reception + nominal ToA).
 * Returns -1.0f if no peer packet has ever been received. */
float gg_rx_tracker_age_s(const gg_rx_tracker_t *tr, uint32_t local_now_ms);

/* Compute estimated packet delivery ratio (0.0..1.0) */
float gg_rx_tracker_pdr(const gg_rx_tracker_t *tr);

#ifdef __cplusplus
}
#endif

#endif /* GG_PACKET_H */
