/****************************************************************************
 *
 *   ThunderFalcon INS/IMU UART Driver (minimal)
 *
 ****************************************************************************/
#include "ThunderFalcon.hpp"

#include <errno.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>

#include <px4_platform_common/getopt.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/serial.h>
#include <parameters/param.h>
#include <uORB/uORB.h>

using matrix::Eulerf;
using matrix::Quatf;

ThunderFalcon::ThunderFalcon(const char *port)
: ModuleParams(nullptr)
, ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port))
, _att_pub((_param_mode.get() == 0) ? ORB_ID(external_ins_attitude) : ORB_ID(vehicle_attitude))
, _lpos_pub((_param_mode.get() == 0) ? ORB_ID(external_ins_local_position) : ORB_ID(vehicle_local_position))
, _gpos_pub((_param_mode.get() == 0) ? ORB_ID(external_ins_global_position) : ORB_ID(vehicle_global_position))
{
    strncpy(_port, port, sizeof(_port)-1);

    device::Device::DeviceId id{};
    id.devid_s.devtype = DRV_INS_DEVTYPE_THUNDERFALCON;
    id.devid_s.bus_type = device::Device::DeviceBusType_SERIAL;
    _px4_accel.set_device_id(id.devid);
    _px4_gyro.set_device_id(id.devid);
    // If running in INS takeover mode, ensure PX4 doesn't try to use onboard IMU/MAG selection
    if (_param_mode.get() == 1) {
        int32_t v = 0;
        param_set(param_find("SENS_IMU_MODE"), &v);
        param_set(param_find("SENS_MAG_MODE"), &v);
    }
}

ThunderFalcon::~ThunderFalcon()
{
    if (_fd >= 0) { ::close(_fd); _fd = -1; }
    perf_free(_perfc_read);
    perf_free(_perfc_parse);
    perf_free(_perfc_err);
}

int ThunderFalcon::print_status()
{
    PX4_INFO("port: %s fd=%d", _port, _fd);
    perf_print_counter(_perfc_read);
    perf_print_counter(_perfc_parse);
    perf_print_counter(_perfc_err);
    return 0;
}

bool ThunderFalcon::open_serial(const char *port, unsigned baud)
{
    _fd = ::open(port, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (_fd < 0) { PX4_ERR("open %s failed: %d", port, errno); return false; }

    termios uart{};
    if (tcgetattr(_fd, &uart) != 0) { PX4_ERR("tcgetattr failed"); return false; }

    cfmakeraw(&uart);
    uart.c_cflag |= (CLOCAL | CREAD);
    uart.c_cflag &= ~CSTOPB;
    uart.c_cflag &= ~PARENB;
    uart.c_cflag &= ~CRTSCTS;

    speed_t speed = B115200;
    switch (baud) {
        case 9600: speed = B9600; break;
        case 19200: speed = B19200; break;
        case 38400: speed = B38400; break;
        case 57600: speed = B57600; break;
        case 115200: speed = B115200; break;
#ifdef B230400
        case 230400: speed = B230400; break;
#endif
#ifdef B460800
        case 460800: speed = B460800; break;
#endif
#ifdef B921600
        case 921600: speed = B921600; break;
#endif
        default: speed = B115200; break;
    }
    cfsetispeed(&uart, speed);
    cfsetospeed(&uart, speed);
    if (tcsetattr(_fd, TCSANOW, &uart) != 0) { PX4_ERR("tcsetattr failed"); return false; }
    return true;
}

bool ThunderFalcon::init()
{
    const unsigned baud = (unsigned)_param_baud.get();
    if (!open_serial(_port, baud)) { return false; }

    // In INS takeover mode we don't automatically modify EKF2_EN.
    // Warn user if both ThunderFalcon INS (TF_MODE=1) and EKF2 are enabled simultaneously.
    if (_param_mode.get() == 1) {
        param_t ekf2_en_h = param_find("EKF2_EN");
        if (ekf2_en_h != PARAM_INVALID) {
            int32_t ekf2_en = 0;
            if (param_get(ekf2_en_h, &ekf2_en) == PX4_OK && ekf2_en != 0) {
                PX4_WARN("Both ThunderFalcon INS (TF_MODE=1) and EKF2 are enabled; this can lead to unexpected behavior");
            }
        }
    }
    ScheduleOnInterval(5_ms);
    return true;
}

void ThunderFalcon::Run()
{
    if (should_exit()) { ScheduleClear(); return; }
    if (_fd < 0) { return; }

    uint8_t buf[512];
    const int n = ::read(_fd, buf, sizeof(buf));
    if (n > 0) {
        perf_begin(_perfc_read);
        if (_rx_len + n <= sizeof(_rx_buf)) { memcpy(_rx_buf + _rx_len, buf, n); _rx_len += n; }
        else { _rx_len = 0; perf_count(_perfc_err); }
        perf_end(_perfc_read);
        (void)parse_and_publish();
    }
}

bool ThunderFalcon::parse_and_publish()
{
    bool any = false;
    size_t i = 0;
    while (_rx_len - i >= (size_t)TF_FRAME_SIZE) {
        while (i + 3 <= _rx_len) {
            if (_rx_buf[i] == FRAME_HEADER_1 && _rx_buf[i+1] == FRAME_HEADER_2 && _rx_buf[i+2] == MSG_ID_IMU_BARO_MAG_AIRSPEED) break;
            i++;
        }
        if (i + TF_FRAME_SIZE > _rx_len) break;

        const size_t sum_len = TF_HEADER_SIZE + TF_PAYLOAD_SIZE;
        unsigned int sum = 0; for (size_t k=0;k<sum_len;k++) sum += _rx_buf[i+k];
        const uint16_t rx_sum = *(uint16_t*)(&_rx_buf[i + sum_len]);
        if ((sum & 0xFFFFu) != rx_sum) { i++; perf_count(_perfc_err); continue; }

        full_frame_f1_t frame{}; memcpy(&frame, &_rx_buf[i], TF_FRAME_SIZE);
        const hrt_abstime ts = hrt_absolute_time();

        publish_sensors(frame.payload, ts);
        publish_baro(frame.payload, ts);
        publish_differential_pressure(frame.payload, ts);
        publish_gps(frame.payload, ts);
        // Publish fused INS outputs to the selected topics (vehicle_* in INS mode or external_ins_* in sensors-only mode)
        publish_ins_att_pos(frame.payload, ts);

        perf_count(_perfc_parse);
        any = true;
        i += TF_FRAME_SIZE;
    }
    if (i > 0) { memmove(_rx_buf, _rx_buf + i, _rx_len - i); _rx_len -= i; }
    return any;
}

void ThunderFalcon::publish_sensors(const payload_f1_t &p, hrt_abstime ts)
{
    const float gyro_xyz[3]  = { p.roll_rate,  p.pitch_rate, p.yaw_rate };
    const float accel_xyz[3] = { p.accel_x,    p.accel_y,    p.accel_z };
    _px4_gyro.update(ts,  gyro_xyz[0],  gyro_xyz[1],  gyro_xyz[2]);
    _px4_accel.update(ts, accel_xyz[0], accel_xyz[1], accel_xyz[2]);
}

void ThunderFalcon::publish_baro(const payload_f1_t &p, hrt_abstime ts)
{
    // Our payload does not provide static pressure, only baro-derived altitude.
    // sensor_baro_s expects static pressure (Pa). Without it we skip publishing here
    // to avoid feeding invalid data into VehicleAirData/EKF.
    (void)ts; (void)p;
}

void ThunderFalcon::publish_gps(const payload_f1_t &p, hrt_abstime ts)
{
    if (!PX4_ISFINITE(p.gps_lon) || !PX4_ISFINITE(p.gps_lat)) return;
    sensor_gps_s gps{};
    gps.timestamp_sample = ts;
    gps.timestamp = hrt_absolute_time();
    gps.device_id = 0; // unknown device id for now
    gps.latitude_deg = (double)p.gps_lat;
    gps.longitude_deg = (double)p.gps_lon;
    gps.altitude_msl_m = p.gps_alt;
    gps.altitude_ellipsoid_m = NAN;
    gps.s_variance_m_s = PX4_ISFINITE(p.hor_std_deviation) ? p.hor_std_deviation : NAN;
    gps.c_variance_rad = NAN;
    // derive accuracy and validity gating
    const float eph_from_components = (PX4_ISFINITE(p.lon_std_deviation) && PX4_ISFINITE(p.lat_std_deviation))
        ? sqrtf(p.lon_std_deviation * p.lon_std_deviation + p.lat_std_deviation * p.lat_std_deviation)
        : NAN;
    const float eph = PX4_ISFINITE(p.hor_std_deviation) ? p.hor_std_deviation : eph_from_components;
    const float epv = PX4_ISFINITE(p.alt_std_deviation) ? p.alt_std_deviation : NAN;
    const int sats = PX4_ISFINITE(p.gps_satellite_number) ? (int)roundf(p.gps_satellite_number) : -1;

    const bool eph_ok = PX4_ISFINITE(eph) && (eph <= _param_eph_max.get());
    const bool epv_ok = PX4_ISFINITE(epv) && (epv <= _param_epv_max.get());
    const bool sats_ok = (sats < 0) || (sats >= _param_min_sats.get());

    // map to fix_type heuristically
    if (eph_ok && sats_ok) {
        gps.fix_type = epv_ok ? sensor_gps_s::FIX_TYPE_3D : sensor_gps_s::FIX_TYPE_2D;
    } else {
        gps.fix_type = sensor_gps_s::FIX_TYPE_NONE;
    }
    gps.eph = PX4_ISFINITE(eph) ? eph : NAN;
    gps.epv = PX4_ISFINITE(epv) ? epv : NAN;
    // Protocol marks HDOP as unused -> do not publish
    gps.hdop = NAN;
    gps.vdop = NAN;
    gps.noise_per_ms = 0;
    gps.automatic_gain_control = 0;
    gps.jamming_state = sensor_gps_s::JAMMING_STATE_UNKNOWN;
    gps.jamming_indicator = 0;
    gps.spoofing_state = sensor_gps_s::SPOOFING_STATE_UNKNOWN;
    gps.authentication_state = sensor_gps_s::AUTHENTICATION_STATE_UNKNOWN;
    gps.vel_m_s = sqrtf(p.gps_vel_n * p.gps_vel_n + p.gps_vel_e * p.gps_vel_e);
    gps.vel_n_m_s = p.gps_vel_n;
    gps.vel_e_m_s = p.gps_vel_e;
    gps.vel_d_m_s = p.gps_vel_d;
    gps.cog_rad = NAN;
    gps.vel_ned_valid = true;
    gps.timestamp_time_relative = 0;
    gps.time_utc_usec = 0;
    gps.satellites_used = (uint8_t)(PX4_ISFINITE(p.gps_satellite_number) ? p.gps_satellite_number : 0);
    gps.system_error = sensor_gps_s::SYSTEM_ERROR_OK;
    gps.heading = NAN;
    gps.heading_offset = NAN;
    gps.heading_accuracy = NAN;
    gps.rtcm_injection_rate = 0.f;
    gps.selected_rtcm_instance = 0;
    gps.rtcm_crc_failed = false;
    gps.rtcm_msg_used = sensor_gps_s::RTCM_MSG_USED_UNKNOWN;
    _sensor_gps_pub.publish(gps);
}

void ThunderFalcon::publish_ins_att_pos(const payload_f1_t &p, hrt_abstime ts)
{
    if (PX4_ISFINITE(p.pitch) && PX4_ISFINITE(p.roll) && PX4_ISFINITE(p.yaw)) {
        Eulerf eul(p.roll, p.pitch, p.yaw); Quatf q(eul);
        vehicle_attitude_s att{}; att.timestamp=ts; att.q[0]=q(0); att.q[1]=q(1); att.q[2]=q(2); att.q[3]=q(3); att.timestamp_sample=ts; _att_pub.publish(att);
    }
    // Global position (lat/lon/alt + accuracy/validity)
    const float eph_from_components = (PX4_ISFINITE(p.lon_std_deviation) && PX4_ISFINITE(p.lat_std_deviation))
        ? sqrtf(p.lon_std_deviation * p.lon_std_deviation + p.lat_std_deviation * p.lat_std_deviation)
        : NAN;
    const float eph = PX4_ISFINITE(p.hor_std_deviation) ? p.hor_std_deviation : eph_from_components;
    const float epv = PX4_ISFINITE(p.alt_std_deviation) ? p.alt_std_deviation : NAN;
    const int sats = PX4_ISFINITE(p.gps_satellite_number) ? (int)roundf(p.gps_satellite_number) : -1;

    const bool eph_ok = PX4_ISFINITE(eph) && (eph <= _param_eph_max.get());
    const bool epv_ok = PX4_ISFINITE(epv) && (epv <= _param_epv_max.get());
    const bool sats_ok = (sats < 0) || (sats >= _param_min_sats.get());

    if (PX4_ISFINITE(p.lon) && PX4_ISFINITE(p.lat)) {
        vehicle_global_position_s g{};
        g.timestamp_sample = ts;
        g.timestamp = hrt_absolute_time();
        g.lat = (double)p.lat;
        g.lon = (double)p.lon;
        if (PX4_ISFINITE(p.alt)) { g.alt = p.alt; } else { g.alt = NAN; }
        g.alt_ellipsoid = NAN;
    // validity gating (do not use HDOP or debug states from protocol)
    g.lat_lon_valid = eph_ok && sats_ok;
    g.alt_valid = PX4_ISFINITE(p.alt) && epv_ok;
        // Accuracy estimates (meters)
        g.eph = PX4_ISFINITE(eph) ? eph : NAN;
        g.epv = PX4_ISFINITE(epv) ? epv : NAN;
        g.dead_reckoning = false;
        _gpos_pub.publish(g);

        // Initialize local frame projection on first valid global fix
        if (!_map_projection.isInitialized() && g.lat_lon_valid) {
            _map_projection.initReference((double)p.lat, (double)p.lon, ts);
            if (g.alt_valid) { _ref_alt = p.alt; }
        }
    }

    // Local position (prefer full x/y/z if projection available; otherwise publish velocities only)
    if ((PX4_ISFINITE(p.vel_n) && PX4_ISFINITE(p.vel_e) && PX4_ISFINITE(p.vel_d))
        || (_map_projection.isInitialized() && PX4_ISFINITE(p.lat) && PX4_ISFINITE(p.lon))) {
        vehicle_local_position_s l{};
        l.timestamp_sample = ts;
        l.timestamp = hrt_absolute_time();
        // Position
    if (_map_projection.isInitialized() && PX4_ISFINITE(p.lat) && PX4_ISFINITE(p.lon) && eph_ok) {
            float x = NAN, y = NAN;
            _map_projection.project((double)p.lat, (double)p.lon, x, y);
            l.x = x;
            l.y = y;
            l.xy_valid = true;

            if (PX4_ISFINITE(p.alt) && PX4_ISFINITE(_ref_alt) && epv_ok) {
                l.z = _ref_alt - p.alt; // NED down: positive down
                l.z_valid = true;
            } else {
                l.z = NAN;
                l.z_valid = false;
            }

            // Global reference info
            l.xy_global = true;
            l.z_global = l.z_valid;
            l.ref_timestamp = _map_projection.getProjectionReferenceTimestamp();
            l.ref_lat = _map_projection.getProjectionReferenceLat();
            l.ref_lon = _map_projection.getProjectionReferenceLon();
            l.ref_alt = PX4_ISFINITE(_ref_alt) ? _ref_alt : 0.f;
        } else {
            // Position unknown -> mark invalid
            l.xy_valid = false;
            l.z_valid = false;
            l.xy_global = false;
            l.z_global = false;
        }
        // Velocity valid flags and values
        if (PX4_ISFINITE(p.vel_n) && PX4_ISFINITE(p.vel_e)) {
            l.v_xy_valid = true; l.vx = p.vel_n; l.vy = p.vel_e;
        } else {
            l.v_xy_valid = false; l.vx = NAN; l.vy = NAN;
        }
        if (PX4_ISFINITE(p.vel_d)) {
            l.v_z_valid = true; l.vz = p.vel_d;
        } else {
            l.v_z_valid = false; l.vz = NAN;
        }
        l.z_deriv = NAN;
        // Accuracy estimates if available
        l.eph = PX4_ISFINITE(eph) ? eph : NAN;
        l.epv = PX4_ISFINITE(epv) ? epv : NAN;
        l.evh = PX4_ISFINITE(p.hor_std_deviation) ? p.hor_std_deviation : PX4_ISFINITE(eph) ? eph : NAN;
        l.evv = PX4_ISFINITE(p.vel_d_std_deviation) ? p.vel_d_std_deviation : NAN;
        l.dead_reckoning = false;
        // Heading: protocol marks hdg_std_deviation and heading_state as unused/debug ->
        // publish yaw as heading if finite, but leave variance unknown
        if (PX4_ISFINITE(p.yaw)) {
            l.heading = p.yaw;
            l.heading_var = NAN;
        }
        // Limits and auxiliary fields
        l.vxy_max = INFINITY;
        l.vz_max = INFINITY;
        l.hagl_min = INFINITY;
        l.hagl_max_z = INFINITY;
        l.hagl_max_xy = INFINITY;
        l.unaided_heading = NAN;
        _lpos_pub.publish(l);
    }
}

void ThunderFalcon::publish_differential_pressure(const payload_f1_t &p, hrt_abstime ts)
{
    if (!PX4_ISFINITE(p.diff_pressure)) {
        return;
    }

    differential_pressure_s dp{};
    dp.timestamp_sample = ts;
    dp.timestamp = hrt_absolute_time();
    dp.device_id = 0; // unknown device id for now
    dp.differential_pressure_pa = p.diff_pressure;
    dp.temperature = NAN;
    _diff_pressure_pub.publish(dp);
}

int ThunderFalcon::task_spawn(int argc, char *argv[])
{
    const char *device_path = nullptr;
    int ch; while ((ch = px4_getopt(argc, argv, "d:", nullptr)) != EOF) {
        if (ch=='d') device_path=px4_optarg; else return print_usage("unrecognized option");
    }
    if (!device_path) return print_usage("-d <serial device> required");

    ThunderFalcon *instance = new ThunderFalcon(device_path);
    if (!instance) { PX4_ERR("alloc failed"); return PX4_ERROR; }
    _object.store(instance); _task_id = task_id_is_work_queue;
    if (!instance->init()) { PX4_ERR("init failed"); delete instance; _object.store(nullptr); return PX4_ERROR; }
    return PX4_OK;
}

int ThunderFalcon::custom_command(int, char **)
{ return print_usage(); }

int ThunderFalcon::print_usage(const char *reason)
{
    if (reason) { PX4_WARN("%s", reason); }
    PRINT_MODULE_DESCRIPTION(
        R"DESCR(
        ThunderFalcon INS/IMU UART driver.
        Start example:
          thunder_falcon start -d /dev/ttyS1
        )DESCR");
    PRINT_MODULE_USAGE_NAME("thunder_falcon", "drivers");
    PRINT_MODULE_USAGE_COMMAND("start");
    PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, nullptr, "UART device", true);
    PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
    return 0;
}

extern "C" __EXPORT int thunder_falcon_main(int argc, char *argv[])
{ return ThunderFalcon::main(argc, argv); }
