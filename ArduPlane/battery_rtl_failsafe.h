#pragma once

/*
  Smart battery RTL failsafe — wind-aware return time and remaining
  flight time estimates (ported from plane-wind-fs.lua).
 */

#include <AP_Common/Location.h>
#include <AP_Math/AP_Math.h>

class AP_BattMonitor;
class AP_Baro;

class BatteryRTLFailsafe {
public:
    static constexpr float CURRENT_FILTER_GAIN = 0.9f;

    struct TimeToHome {
        float return_time_s;
        float return_airspeed_ms;

        bool valid() const
        {
            return is_positive(return_time_s);
        }

        bool impossible() const
        {
            return return_time_s < 0.0f;
        }
    };

    struct DynamicPressure {
        float at_current_airspeed;
        float at_return_airspeed;
    };

    struct RemainingTime {
        float remaining_time_s;
        float return_amps;

        bool valid() const
        {
            return is_positive(remaining_time_s) && is_positive(return_amps);
        }
    };

    BatteryRTLFailsafe();

    void reset();

    // Rated pack capacity minus CRT_MAH and margin reserved at home (mAh).
    void set_rated_capacity_mah(float rated_capacity_mah);

    /*
      Estimate seconds to reach home and the airspeed used for the return leg.
      return_time_s: 0 if inputs unavailable, -1 if return is impossible (crosswind).
     */
    TimeToHome estimate_time_to_home(const Location &home,
                                     const Location &position,
                                     const Vector3f &wind_ne_ms,
                                     float yaw_rad,
                                     float cruise_airspeed_ms,
                                     float min_groundspeed_ms,
                                     float roll_limit_deg,
                                     float home_loiter_time_s) const;

    /*
      Estimate remaining flight time at return airspeed using filtered current draw.
      Updates the low-pass filtered normalized current when amps are valid.
     */
    RemainingTime estimate_remaining_time(AP_BattMonitor &battery,
                                          uint8_t instance,
                                          float return_airspeed_ms,
                                          float current_airspeed_ms,
                                          bool airspeed_normalize,
                                          AP_Baro &baro,
                                          float consumed_mah,
                                          DynamicPressure &pressure);

private:
    float _filtered_norm_amps;
    float _rated_capacity_mah;
    bool _rated_capacity_valid;

    float dynamic_pressure(float airspeed_ms, AP_Baro &baro) const;
};

struct BatteryRTLEstimate {
    BatteryRTLFailsafe::TimeToHome tth;
    BatteryRTLFailsafe::RemainingTime remaining;
    float buffer_time_s;
    float consumed_mah;
    int32_t pack_capacity_mah;
    BatteryRTLFailsafe::DynamicPressure dynamic_pressure;
};
