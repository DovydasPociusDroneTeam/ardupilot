#include "Plane.h"

#include <AP_Notify/AP_Notify.h>

/*
  Smart battery RTL failsafe — wind-aware return time and remaining
  flight time (ported from plane-wind-fs.lua). Runs at 10Hz after
  battery monitor read.
 */

static struct {
    bool triggered;
    bool monitoring_started;
    bool home_reached_announced;
    bool home_loiter_announced;
    uint32_t flying_start_ms;
    uint32_t rtl_trigger_ms;
    uint32_t home_reached_ms;
    uint32_t last_report_ms;
    uint32_t last_pre_report_ms;
} batt_rtl_failsafe_state;

static void battery_rtl_reset_state(uint32_t now_ms)
{
    batt_rtl_failsafe_state.triggered = false;
    batt_rtl_failsafe_state.monitoring_started = false;
    batt_rtl_failsafe_state.home_reached_announced = false;
    batt_rtl_failsafe_state.home_loiter_announced = false;
    batt_rtl_failsafe_state.flying_start_ms = now_ms;
    batt_rtl_failsafe_state.rtl_trigger_ms = 0;
    batt_rtl_failsafe_state.home_reached_ms = 0;
    batt_rtl_failsafe_state.last_report_ms = 0;
    batt_rtl_failsafe_state.last_pre_report_ms = 0;
}

void Plane::battery_rtl_monitor_before_trigger(uint32_t now_ms, const BatteryRTLEstimate &est)
{
    const uint8_t report_interval_s = uint8_t(MAX(g2.fs_brtl_pre_report, 0));
    if (report_interval_s == 0 ||
        now_ms - batt_rtl_failsafe_state.last_pre_report_ms < uint32_t(report_interval_s) * 1000U) {
        return;
    }

    batt_rtl_failsafe_state.last_pre_report_ms = now_ms;
    gcs().send_text(MAV_SEVERITY_INFO,
                    "Smart RTL: %.0fs flight remaining before RTL",
                    (double)est.buffer_time_s);
}

float Plane::battery_rtl_home_reached_radius_m() const
{
    float radius_m = fabsf(float(g.rtl_radius));
    if (radius_m <= 1.0f) {
        radius_m = fabsf(float(aparm.loiter_radius));
        if (radius_m <= 1.0f) {
            radius_m = LOITER_RADIUS_DEFAULT;
        }
    }
    return radius_m * 2.0f;
}

bool Plane::battery_rtl_should_skip_monitoring() const // think about changing naming
{
    if (failsafe_in_landing_sequence()) {
        return true;
    }
#if MODE_AUTOLAND_ENABLED
    if (control_mode == &mode_autoland) {
        return true;
    }
#endif
#if HAL_QUADPLANE_ENABLED
    if (control_mode == &mode_qland || control_mode == &mode_loiter_qland) {
        return true;
    }
#endif
    return false;
}

bool Plane::battery_rtl_estimate(BatteryRTLEstimate &est)
{
    est = {};

    float airspeed_ms;
    if (!ahrs.airspeed_EAS(airspeed_ms)) {
        return false;
    }
    if (airspeed_ms < aparm.airspeed_min * 0.75f) {
        return false;
    }

    if (!ahrs.home_is_set() || !have_position) {
        return false;
    }

    const Location &home_loc = ahrs.get_home();
    if (!home_loc.initialised() || !current_loc.initialised()) {
        return false;
    }

    Vector3f wind_ne_ms;
    if (!ahrs.wind_estimate(wind_ne_ms)) {
        return false;
    }

    const float cruise_airspeed_ms = aparm.airspeed_cruise;
    est.tth = batt_rtl_failsafe.estimate_time_to_home(
        home_loc,
        current_loc,
        wind_ne_ms,
        ahrs.get_yaw_rad(),
        cruise_airspeed_ms,
        aparm.min_groundspeed,
        aparm.roll_limit,
        float(g2.fs_brtl_loiter));

    est.pack_capacity_mah = battery.pack_capacity_mah(AP_BATT_PRIMARY_INSTANCE);
    if (est.pack_capacity_mah <= 0) {
        return false;
    }

    float crit_mah = 0.0f;
    enum ap_var_type ptype;
    AP_Float *crit_param = (AP_Float *)AP_Param::find("BATT_CRT_MAH", &ptype);
    if (crit_param != nullptr) {
        crit_mah = crit_param->get();
    }

    batt_rtl_failsafe.set_rated_capacity_mah(float(est.pack_capacity_mah) - crit_mah);

    if (!battery.consumed_mah(est.consumed_mah, AP_BATT_PRIMARY_INSTANCE)) {
        return false;
    }

    const float return_airspeed_ms = is_positive(est.tth.return_airspeed_ms) ? est.tth.return_airspeed_ms : cruise_airspeed_ms;
    const bool airspeed_normalize = g2.fs_brtl_aspd_nrm != 0;
    est.remaining = batt_rtl_failsafe.estimate_remaining_time(
        battery,
        AP_BATT_PRIMARY_INSTANCE,
        return_airspeed_ms,
        airspeed_ms,
        airspeed_normalize,
        AP::baro(),
        est.consumed_mah,
        est.dynamic_pressure);

    if (!est.remaining.valid()) {
        return false;
    }

    const float margin_s = float(g2.fs_brtl_margin);
    const float time_sf = MAX(g2.fs_brtl_time_sf, 1.0f);
    est.buffer_time_s = est.remaining.remaining_time_s - margin_s;
    if (est.tth.valid()) {
        est.buffer_time_s -= est.tth.return_time_s * time_sf;
    }

    return true;
}

void Plane::battery_rtl_monitor_during_rtl(uint32_t now_ms, const BatteryRTLEstimate &est)
{
    const Location &home_loc = ahrs.get_home();
    const float home_dist_m = current_loc.get_distance(home_loc);
    const float reached_radius_m = battery_rtl_home_reached_radius_m();

    if (home_dist_m < reached_radius_m) {
        if (!batt_rtl_failsafe_state.home_reached_announced) {
            batt_rtl_failsafe_state.home_reached_announced = true;
            batt_rtl_failsafe_state.home_reached_ms = now_ms;
            const uint32_t rtl_elapsed_s = (now_ms - batt_rtl_failsafe_state.rtl_trigger_ms) / 1000U;
            const float mah_remain = float(est.pack_capacity_mah) - est.consumed_mah;
            gcs().send_text(MAV_SEVERITY_WARNING,
                            "Smart RTL: reached home, RTL took %us, %.0fmAh remain",
                            (unsigned)rtl_elapsed_s,
                            (double)mah_remain);
        }

        const uint16_t loiter_time_s = uint16_t(MAX(g2.fs_brtl_loiter, 0));
        if (loiter_time_s > 0 &&
            !batt_rtl_failsafe_state.home_loiter_announced &&
            batt_rtl_failsafe_state.home_reached_ms != 0 &&
            now_ms - batt_rtl_failsafe_state.home_reached_ms >= uint32_t(loiter_time_s) * 1000U) {
            batt_rtl_failsafe_state.home_loiter_announced = true;
            const float mah_remain = float(est.pack_capacity_mah) - est.consumed_mah;
            gcs().send_text(MAV_SEVERITY_WARNING,
                            "Smart RTL: %us loiter at home, %.0fmAh remain",
                            (unsigned)loiter_time_s,
                            (double)mah_remain);
        }
    } else {
        batt_rtl_failsafe_state.home_reached_announced = false;
        batt_rtl_failsafe_state.home_loiter_announced = false;
        batt_rtl_failsafe_state.home_reached_ms = 0;
    }

    const uint8_t report_interval_s = uint8_t(MAX(g2.fs_brtl_report, 0));
    if (report_interval_s > 0 &&
        now_ms - batt_rtl_failsafe_state.last_report_ms >= uint32_t(report_interval_s) * 1000U) {
        batt_rtl_failsafe_state.last_report_ms = now_ms;
        if (est.tth.impossible()) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Smart RTL: cannot reach home (wind)");
        } else if (est.tth.valid()) {
            gcs().send_text(MAV_SEVERITY_INFO,
                            "Smart RTL: %.0fs buffer, %.0fs to home",
                            (double)est.buffer_time_s,
                            (double)est.tth.return_time_s);
        }
    }
}


void Plane::check_battery_rtl_failsafe()
{
    if (g2.fs_brtl_enable != 1) {
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();

    // reset state when disarmed or not flying
    if (!arming.is_armed() || !get_likely_flying()) {
        // clear notify only if smart RTL set it (not threshold BATT failsafe)
        if (!arming.is_armed() && batt_rtl_failsafe_state.triggered && !battery.has_failsafed()) {
#ifndef HAL_BUILD_AP_PERIPH
            AP_Notify::flags.failsafe_battery = false;
#endif
        }
        batt_rtl_failsafe.reset();
        battery_rtl_reset_state(now_ms);
        return;
    }

#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode()) {
        batt_rtl_failsafe_state.flying_start_ms = now_ms;
        return;
    }
#endif

    if (!batt_rtl_failsafe_state.triggered) {
        if (is_positive(g2.fs_brtl_min_alt)) {
            Vector3f rel_pos_ned;
            if (!ahrs.get_relative_position_NED_home(rel_pos_ned)) {
                return;
            }
            if (-rel_pos_ned.z < g2.fs_brtl_min_alt) {
                batt_rtl_failsafe_state.flying_start_ms = now_ms;
                return;
            }
        }

        const uint32_t min_flying_time_ms = uint32_t(g2.fs_brtl_min_time) * 1000U;
        if (now_ms - batt_rtl_failsafe_state.flying_start_ms < min_flying_time_ms) {
            return;
        }

        if (!batt_rtl_failsafe_state.monitoring_started) {
            batt_rtl_failsafe_state.monitoring_started = true;
            gcs().send_text(MAV_SEVERITY_INFO, "Smart Battery RTL started monitoring");
        }

        if (control_mode == &mode_rtl) {
            return;
        }

        if (battery_rtl_should_skip_monitoring()) {
            return;
        }
    } else {
        if (battery_rtl_should_skip_monitoring()) {
            return;
        }
        if (control_mode != &mode_rtl) {
            return;
        }
    }

    BatteryRTLEstimate est;
    if (!battery_rtl_estimate(est)) {
        return;
    }

#if HAL_LOGGING_ENABLED
    const uint32_t rtl_elapsed_s = batt_rtl_failsafe_state.triggered ?
        (now_ms - batt_rtl_failsafe_state.rtl_trigger_ms) / 1000U : 0U;
    Log_Write_BRTL(est, batt_rtl_failsafe_state.triggered, rtl_elapsed_s);
#endif

    if (!batt_rtl_failsafe_state.triggered) {
        const bool should_trigger = est.tth.impossible() || (est.tth.valid() && est.buffer_time_s < 0.0f);
        if (!should_trigger) {
            battery_rtl_monitor_before_trigger(now_ms, est);
            return;
        }

        if (est.tth.impossible()) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Failsafe: ground speed low cannot get home");
        } else {
            gcs().send_text(MAV_SEVERITY_WARNING, "Failsafe: Smart RTL Triggered, Estimated %.0fs to home", est.tth.return_time_s);
        }

        batt_rtl_failsafe_state.triggered = true;
        batt_rtl_failsafe_state.rtl_trigger_ms = now_ms;
        batt_rtl_failsafe_state.last_report_ms = now_ms;
#ifndef HAL_BUILD_AP_PERIPH
        AP_Notify::flags.failsafe_battery = true;
#endif
        handle_battery_failsafe("smart", Failsafe_Action_RTL);
        return;
    }

    battery_rtl_monitor_during_rtl(now_ms, est);
}
