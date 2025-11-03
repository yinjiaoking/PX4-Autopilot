/****************************************************************************
 *
 *   ThunderFalcon INS/IMU UART Driver (minimal)
 *
 ****************************************************************************/
#pragma once

#include <inttypes.h>
#include <termios.h>

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <drivers/drv_sensor.h>
#include <drivers/drv_hrt.h>
#include <lib/drivers/accelerometer/PX4Accelerometer.hpp>
#include <lib/drivers/gyroscope/PX4Gyroscope.hpp>
#include <lib/perf/perf_counter.h>
#include <lib/geo/geo.h>

#include <matrix/matrix/math.hpp>

#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/sensor_accel.h>
#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/sensor_baro.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/differential_pressure.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_global_position.h>

#include "nav_protocol.h"

using namespace time_literals;

class ThunderFalcon : public ModuleBase<ThunderFalcon>, public ModuleParams, public px4::ScheduledWorkItem {
public:
    ThunderFalcon(const char *port);
    ~ThunderFalcon() override;

    static int task_spawn(int argc, char *argv[]);
    static int custom_command(int argc, char *argv[]);
    static int print_usage(const char *reason = nullptr);

    int print_status() override;

private:
    bool init();
    void Run() override;
    bool parse_and_publish();

    bool open_serial(const char *port, unsigned baud);

    // helpers
    void publish_sensors(const payload_f1_t &p, hrt_abstime ts);
    void publish_ins_att_pos(const payload_f1_t &p, hrt_abstime ts);
    void publish_gps(const payload_f1_t &p, hrt_abstime ts);
    void publish_baro(const payload_f1_t &p, hrt_abstime ts);
    void publish_differential_pressure(const payload_f1_t &p, hrt_abstime ts);

private:
    char _port[32]{};
    int  _fd{-1};

    uint8_t _rx_buf[4096]{};
    size_t  _rx_len{0};

    perf_counter_t _perfc_read{perf_alloc(PC_ELAPSED, "thunder_falcon:read")};
    perf_counter_t _perfc_parse{perf_alloc(PC_COUNT, "thunder_falcon:parse")};
    perf_counter_t _perfc_err{perf_alloc(PC_COUNT, "thunder_falcon:err")};

    PX4Accelerometer _px4_accel{0};
    PX4Gyroscope     _px4_gyro{0};

    uORB::PublicationMulti<sensor_baro_s> _sensor_baro_pub{ORB_ID(sensor_baro)};
    uORB::PublicationMulti<sensor_gps_s>  _sensor_gps_pub{ORB_ID(sensor_gps)};
    uORB::PublicationMulti<differential_pressure_s> _diff_pressure_pub{ORB_ID(differential_pressure)};

    // Publish fused INS outputs to either external_ins_* (Sensors-only mode) or vehicle_* (INS takeover)
    uORB::PublicationMulti<vehicle_attitude_s>        _att_pub;
    uORB::PublicationMulti<vehicle_local_position_s>  _lpos_pub;
    uORB::PublicationMulti<vehicle_global_position_s> _gpos_pub;

    // Local frame projection (lat/lon -> N/E) reference and altitude reference
    MapProjection _map_projection{};
    float _ref_alt{NAN};

    DEFINE_PARAMETERS(
        (ParamInt<px4::params::TF_MODE>) _param_mode,
        (ParamInt<px4::params::TF_BAUD>) _param_baud,
        (ParamFloat<px4::params::TF_EPH_MAX>) _param_eph_max,
        (ParamFloat<px4::params::TF_EPV_MAX>) _param_epv_max,
        (ParamFloat<px4::params::TF_HDOP_MAX>) _param_hdop_max,
        (ParamInt<px4::params::TF_MIN_SATS>) _param_min_sats,
        (ParamFloat<px4::params::TF_HDG_ACC_MAX>) _param_hdg_acc_max
    )
};
