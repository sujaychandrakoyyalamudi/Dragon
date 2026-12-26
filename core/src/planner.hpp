// Turns the subject estimate and the selected shot into a velocity, yaw-rate and cradle command.
#pragma once

#include "math.hpp"

namespace dragon {

// Half-plane a.v <= b with |a| = 1.
struct Barrier {
    Vec2 a;
    double b;
    uint32_t flag;
};

// Closest velocity to `wanted` inside the speed disc and all barriers.  Barriers are ordered by importance; one that
// cannot be met together with the ones before it is met as well as possible.  flags collects the barriers that
// changed the result.
Vec2 closest_allowed(Vec2 wanted, Barrier* barriers, int n, double max_speed, uint32_t& flags);

struct PlanInput {
    int status;               // dr_track_status
    bool have_vehicle;        // recent telemetry; veh is valid
    bool have_camera;         // cam is valid
    dr_vehicle_state veh;     // moved to the time of the step
    double terrain_rate;      // m/s, rise of the ground below the vehicle
    CameraPose cam;
    Vec3 pos, vel;            // subject's feet, moved to the time of the step
    double body_height;
    double pos_var[3];        // xx, xy, yy of the horizontal position
    double course;
    bool course_valid;
};

class Planner {
public:
    Planner() { shot_.hold_position = 1; }
    void set_shot(double t, const dr_shot& s) { shot_ = s; shot_t_ = t; restart(); }
    void restart() { resolved_ = false; clock_ = 0; turn_dir_ = 0; }  // take the station from the current geometry again
    void disengage() { flying_ = false; }                          // the next command starts from the measured velocity
    dr_command step(const PlanInput& in, const dr_config& cfg, double t, double dt);

private:
    void follow(const PlanInput& in, const dr_config& cfg, double t, double dt, Vec2& v, double& up, uint32_t& flags);
    void aim(const PlanInput& in, const dr_config& cfg, double dt, dr_command& cmd);

    dr_shot shot_{};
    double shot_t_ = 0, clock_ = 0;
    bool resolved_ = false;
    double distance_ = 0, height_ = 0, azimuth_ = 0;  // station; azimuth is NaN until it can be resolved
    int turn_dir_ = 0;

    bool flying_ = false;
    Vec2 v_{};      // last commanded velocity
    double up_ = 0;
    Vec2 lean_{};              // m/s2, horizontal thrust that resists the wind, averaged
    double lean_var_ = 0;      // its variance: gusts and turbulence

    bool cam_ready_ = false;
    double cam_ref_ = 0, cam_lag_ = 0, cam_trim_ = 0;
    int yaw_dir_ = 0;
    double sweep_t_ = 0, sweep_sign_ = 1;
};

}  // namespace dragon
