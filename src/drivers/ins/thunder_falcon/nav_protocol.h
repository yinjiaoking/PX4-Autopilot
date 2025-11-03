#ifndef NAV_PROTOCOL_H
#define NAV_PROTOCOL_H

#include <stdint.h>

#define FRAME_HEADER_1 0x55
#define FRAME_HEADER_2 0xAA

#define MSG_ID_IMU_BARO_MAG_AIRSPEED 0x01

#if defined(__GNUC__) || defined(__clang__)
#  define PACKED __attribute__((__packed__))
#else
#  define PACKED
#endif

typedef struct PACKED {
    uint8_t header1;   // 0x55
    uint8_t header2;   // 0xAA
    uint8_t msg_id;    // 0x01
} frame_header_t;

typedef struct PACKED {
    uint64_t imu_update_time;          // us
    float    pitch_rate;               // rad/s
    float    roll_rate;                // rad/s
    float    yaw_rate;                 // rad/s
    float    pitch_var;
    float    roll_var;
    float    yaw_var;
    float    pitch_offset;
    float    roll_offset;
    float    yaw_offset;
    float    accel_x;                  // m/s^2
    float    accel_y;
    float    accel_z;
    double   accel_x_var;              // double per spec
    double   accel_y_var;
    double   accel_z_var;
    float    accel_x_offset;
    float    accel_y_offset;
    float    accel_z_offset;
    float    baro_alt;                 // m
    float    diff_pressure;            // Pa
    float    airspeed;                 // m/s (unused)
    uint64_t gps_update_time;          // ms
    float    gps_lon;                  // deg
    float    gps_lat;                  // deg
    float    gps_alt;                  // m
    float    gps_vel_n;                // m/s
    float    gps_vel_e;                // m/s
    float    gps_vel_d;                // m/s
    float    gps_yaw;                  // deg
    uint8_t  gps_pos_type;             // B8
    uint8_t  gps_yaw_type;             // B8
    float    lat_std_deviation;
    float    lon_std_deviation;
    float    alt_std_deviation;
    float    hor_std_deviation;
    float    vel_d_std_deviation;
    float    ptch_std_deviation;	//(unused)
    float    hdg_std_deviation;	   	// (unused)
    float    HDOP;			// (unused)
    float    gps_satellite_number;
    float    pitch;                    // rad fused pitch angle
    float    roll;                     // rad fused roll angle
    float    yaw;                      // rad fused yaw angle
    float    lon;                      // deg fused longitude
    float    lat;                      // deg fused latitude
    float    alt;                      // m fused altitude
    float    vel_n;                    // m/s fused north velocity
    float    vel_e;                    // m/s fused east velocity
    float    vel_d;                    // m/s fused down velocity
    uint8_t  error_state;              // B8
    uint8_t  pos_state;                // B8 For debugging
    uint8_t  alt_state;                // B8 For debugging
    uint8_t  heading_state;            // B8 For debugging
} payload_f1_t;

typedef struct PACKED {
    frame_header_t header;
    payload_f1_t   payload;
    uint16_t       checksum;           // simple unsigned byte sum
} full_frame_f1_t;

static inline unsigned int Check_data(unsigned char *temp_buffer, unsigned char buff_size)
{
    unsigned int sum = 0u;
    for (unsigned int i = 0; i < buff_size; i++) {
        sum += temp_buffer[i];
    }
    return sum;
}

#define TF_HEADER_SIZE   ((int)sizeof(frame_header_t))
#define TF_PAYLOAD_SIZE  ((int)sizeof(payload_f1_t))
#define TF_CHECKSUM_SIZE 2
#define TF_FRAME_SIZE    (TF_HEADER_SIZE + TF_PAYLOAD_SIZE + TF_CHECKSUM_SIZE)

#endif // NAV_PROTOCOL_H
