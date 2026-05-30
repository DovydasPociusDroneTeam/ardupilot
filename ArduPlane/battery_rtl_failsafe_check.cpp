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
    uint32_t flying_start_ms;
} batt_rtl_failsafe_state;

// should be called at 10hz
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
        batt_rtl_failsafe_state.triggered = false;
        batt_rtl_failsafe_state.monitoring_started = false;
        batt_rtl_failsafe_state.flying_start_ms = now_ms;
        return;
    }

    if (batt_rtl_failsafe_state.triggered) {
        return;
    }

#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode()) {
        batt_rtl_failsafe_state.flying_start_ms = now_ms;
        return;
    }
#endif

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

    float airspeed_ms;
    if (!ahrs.airspeed_EAS(airspeed_ms)) {
        return;
    }
    if (airspeed_ms < aparm.airspeed_min * 0.75f) {
        return;
    }

    if (!ahrs.home_is_set() || !have_position) {
        return;
    }

    if (control_mode == &mode_rtl) {
        return;
    }

    if (failsafe_in_landing_sequence()) {
        return;
    }

#if MODE_AUTOLAND_ENABLED
    if (control_mode == &mode_autoland) {
        return;
    }
#endif

#if HAL_QUADPLANE_ENABLED
    if (control_mode == &mode_qland || control_mode == &mode_loiter_qland) {
        return;
    }
#endif

    const Location &home_loc = ahrs.get_home();
    if (!home_loc.initialised() || !current_loc.initialised()) {
        return;
    }

    Vector3f wind_ne_ms;
    if (!ahrs.wind_estimate(wind_ne_ms)) {
        return;
    }

    const float cruise_airspeed_ms = aparm.airspeed_cruise;
    const BatteryRTLFailsafe::TimeToHome tth = batt_rtl_failsafe.estimate_time_to_home(
        home_loc,
        current_loc,
        wind_ne_ms,
        ahrs.get_yaw_rad(),
        cruise_airspeed_ms,
        aparm.min_groundspeed,
        aparm.roll_limit);

    const int32_t pack_capacity_mah = battery.pack_capacity_mah(AP_BATT_PRIMARY_INSTANCE);
    if (pack_capacity_mah <= 0) {
        return;
    }

    float crit_mah = 0.0f;
    enum ap_var_type ptype;
    AP_Float *crit_param = (AP_Float *)AP_Param::find("BATT_CRT_MAH", &ptype);
    if (crit_param != nullptr) {
        crit_mah = crit_param->get();
    }

    batt_rtl_failsafe.set_rated_capacity_mah(float(pack_capacity_mah) - crit_mah);

    float consumed_mah = 0.0f;
    if (!battery.consumed_mah(consumed_mah, AP_BATT_PRIMARY_INSTANCE)) {
        return;
    }

    const float return_airspeed_ms = is_positive(tth.return_airspeed_ms) ? tth.return_airspeed_ms : cruise_airspeed_ms;
    const bool airspeed_normalize = g2.fs_brtl_aspd_nrm != 0;
    const BatteryRTLFailsafe::RemainingTime remaining = batt_rtl_failsafe.estimate_remaining_time(
        battery,
        AP_BATT_PRIMARY_INSTANCE,
        return_airspeed_ms,
        airspeed_ms,
        airspeed_normalize,
        AP::baro(),
        consumed_mah);

    if (!remaining.valid()) {
        return;
    }

    const float margin_s = float(g2.fs_brtl_margin);
    const float time_sf = MAX(g2.fs_brtl_time_sf, 1.0f);
    float buffer_time_s = remaining.remaining_time_s - margin_s;

    if (tth.valid()) {
        buffer_time_s -= tth.return_time_s * time_sf;
    }

    const bool should_trigger = tth.impossible() || (tth.valid() && buffer_time_s < 0.0f);
    if (!should_trigger) {
        return;
    }

    if (tth.impossible()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Failsafe: ground speed low cannot get home");
    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, "Failsafe: Estimated %.0fs to home", tth.return_time_s);
    }

    batt_rtl_failsafe_state.triggered = true;
#ifndef HAL_BUILD_AP_PERIPH
    AP_Notify::flags.failsafe_battery = true;
#endif
    handle_battery_failsafe("smart", Failsafe_Action_RTL);
}
