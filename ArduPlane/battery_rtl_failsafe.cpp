#include "battery_rtl_failsafe.h"

#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_Baro/AP_Baro.h>

BatteryRTLFailsafe::BatteryRTLFailsafe() :
    _filtered_norm_amps(0.0f),
    _rated_capacity_mah(0.0f),
    _rated_capacity_valid(false)
{
}

void BatteryRTLFailsafe::reset()
{
    _filtered_norm_amps = 0.0f;
    _rated_capacity_valid = false;
}

void BatteryRTLFailsafe::set_rated_capacity_mah(float rated_capacity_mah)
{
    _rated_capacity_mah = rated_capacity_mah;
    _rated_capacity_valid = is_positive(_rated_capacity_mah);
}

BatteryRTLFailsafe::TimeToHome BatteryRTLFailsafe::estimate_time_to_home(const Location &home,
                                                                           const Location &position,
                                                                           const Vector3f &wind_ne_ms,
                                                                           float yaw_rad,
                                                                           float cruise_airspeed_ms,
                                                                           float min_groundspeed_ms,
                                                                           float roll_limit_deg,
                                                                           float home_loiter_time_s) const
{
    TimeToHome ret {};
    ret.return_airspeed_ms = cruise_airspeed_ms;

    if (!is_positive(cruise_airspeed_ms) || !home.initialised() || !position.initialised()) {
        ret.return_time_s = 0.0f;
        return ret;
    }

    const float bearing = position.get_bearing(home);
    const float wind_north = wind_ne_ms.x;
    const float wind_east = wind_ne_ms.y;

    // rotate wind into home-bearing frame (tail / cross)
    const float tail_wind = sinf(bearing) * wind_east + cosf(bearing) * wind_north;
    const float cross_wind = cosf(bearing) * wind_east + sinf(bearing) * wind_north;

    if (fabsf(cross_wind) > cruise_airspeed_ms) {
        ret.return_time_s = -1.0f;
        return ret;
    }

    const float crab_angle = asinf(-cross_wind / cruise_airspeed_ms);
    const float home_airspeed = cruise_airspeed_ms * cosf(crab_angle);
    float effective_speed = home_airspeed + tail_wind;
    float return_airspeed = cruise_airspeed_ms;

    float turn_angle_rad = bearing - crab_angle - yaw_rad;
    turn_angle_rad = wrap_PI(turn_angle_rad);

    if (is_positive(min_groundspeed_ms) && effective_speed < min_groundspeed_ms) {
        effective_speed = min_groundspeed_ms;
        const float along = effective_speed - tail_wind;
        return_airspeed = safe_sqrt(sq(along) + sq(cross_wind));
    }

    if (!is_positive(effective_speed)) {
        ret.return_time_s = -1.0f;
        ret.return_airspeed_ms = return_airspeed;
        return ret;
    }

    const float roll_max_angle_in_rad = radians(MAX(roll_limit_deg, 1.0f));
    const float turn_radius = sq(cruise_airspeed_ms) / (GRAVITY_MSS * tanf(roll_max_angle_in_rad));
    const float distance_m = position.get_distance(home);
    const float turn_time_s = fabsf(turn_angle_rad * turn_radius) / cruise_airspeed_ms;

    ret.return_time_s = (distance_m / effective_speed) + turn_time_s + MAX(home_loiter_time_s, 0.0f);
    ret.return_airspeed_ms = return_airspeed;
    return ret;
}

float BatteryRTLFailsafe::dynamic_pressure(float airspeed_ms, AP_Baro &baro) const
{
    const float pressure = baro.get_pressure();
    const float temp_K = C_TO_KELVIN(baro.get_external_temperature());
    if (!is_positive(temp_K) || !is_positive(pressure) || !is_positive(airspeed_ms)) {
        return 1.0f;
    }
    const float density = pressure / (temp_K * 287.058f);
    return 0.5f * density * sq(airspeed_ms);
}

BatteryRTLFailsafe::RemainingTime BatteryRTLFailsafe::estimate_remaining_time(AP_BattMonitor &battery,
                                                                                  uint8_t instance,
                                                                                  float return_airspeed_ms,
                                                                                  float current_airspeed_ms,
                                                                                  bool airspeed_normalize,
                                                                                  AP_Baro &baro,
                                                                                  float consumed_mah,
                                                                                  DynamicPressure &pressure)
{
    RemainingTime ret {};
    pressure = {};

    if (!_rated_capacity_valid) {
        return ret;
    }

    float amps;
    if (!battery.current_amps(amps, instance)) {
        return ret;
    }

    float dynamic_pressure_at_current_airspeed = 1.0f;
    float dynamic_pressure_at_return_airspeed = 1.0f;
    if (airspeed_normalize) {
        // more accurate for estimation of return amps
        dynamic_pressure_at_current_airspeed = dynamic_pressure(current_airspeed_ms, baro);
        dynamic_pressure_at_return_airspeed = dynamic_pressure(return_airspeed_ms, baro);
    }

    pressure.at_current_airspeed = dynamic_pressure_at_current_airspeed;
    pressure.at_return_airspeed = dynamic_pressure_at_return_airspeed;

    if (!is_positive(dynamic_pressure_at_current_airspeed) || !is_positive(dynamic_pressure_at_return_airspeed)) {
        return ret;
    }

    // it will give airspeed independent normalized current draw per aerodynamic pressure
    const float norm_amps = amps / dynamic_pressure_at_current_airspeed;
    _filtered_norm_amps = (_filtered_norm_amps * CURRENT_FILTER_GAIN) + (norm_amps * (1.0f - CURRENT_FILTER_GAIN));

    ret.return_amps = _filtered_norm_amps * dynamic_pressure_at_return_airspeed;
    if (!is_positive(ret.return_amps)) {
        return ret;
    }

    const float remaining_capacity_amp_s = (_rated_capacity_mah - consumed_mah) * 3.6f;
    if (!is_positive(remaining_capacity_amp_s)) {
        return ret;
    }

    ret.remaining_time_s = remaining_capacity_amp_s / ret.return_amps;
    return ret;
}
