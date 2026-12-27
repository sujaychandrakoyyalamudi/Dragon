// Turns the subject estimate and the task into a velocity, yaw-rate and cradle command inside the safety limits.
#pragma once

#include "obstacles.hpp"

namespace dragon {

// Half-plane a.v <= b with |a| = 1.  Barriers of one group are equally important.
struct Barrier {
    Vec2 a;
    double b;
    uint32_t flag;
    int group;
};

// Closest velocity to `wanted` inside the speed disc and all barriers.  Groups are ordered by importance; one that
// cannot be met together with those before it is relaxed by the same amount for all its members, as little as possible.
// flags collects the barriers that changed the result.
Vec2 closest_allowed(Vec2 wanted, Barrier* barriers, int n, double max_speed, uint32_t& flags);

// Speed from which the vehicle stops within `room` when it brakes with `accel` after `react` s: the inverse of
// v * react + v^2 / (2 * accel).  0 when there is no room.
double stopping_speed(double room, double accel, double react);

// Speed at `far` m before a corner that the vehicle may cut by 0.3 m; `bend` is the sine of half its angle.
double corner_speed(double bend, double far, double accel);

// A shot in progress.  A tripod until something else is chosen.
struct Station {
    dr_shot shot{DR_AZ_FREE, 1, NAN, NAN, NAN, 0, 0, 0, 0, 0, 0};
    double since = 0;      // when it was selected
    double clock = 0;      // s that its rates have run
    bool resolved = false;
    double distance = 0, height = 0, azimuth = 0;  // azimuth is NaN until it can be resolved
    int turn_dir = 0;

    void set(double t, const dr_shot& s) { shot = s; since = t; restart(); }
    void restart() { resolved = false; clock = 0; turn_dir = 0; }  // take the station from the current geometry again
};

// What the vehicle and the camera do in this step, chosen by the mission layer.
struct Task {
    enum Move { kStay, kStation, kPoint } move = kStay;
    Station* station = nullptr;   // kStation; also gives the place of the subject in the picture
    Vec3 velocity{};              // kPoint: NED
    Vec3 goal{};                  // kPoint: where that leads
    Vec2 via{};                   // kPoint: next point on the way
    double speed = 0;             // m/s, limit for this task; 0 = none
    double exact = 1.0;           // m, on top of the clearance: how close to a goal inside an obstacle the vehicle has to get
    bool fresh = false;           // the goal is not the one of the last step

    enum Look { kPerson, kAt, kToward } look = kPerson;
    bool keep_looking = false;    // kPerson: also when they are lost
    Vec3 at{};                    // kAt: NED
    double az = 0, el = 0, az_rate = 0;  // kToward
};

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
    double speed_share;       // of max_speed_xy that the wind leaves

    bool tracked() const { return status == DR_TRACK_TRACKING || status == DR_TRACK_COASTING; }
    bool expected() const { return tracked() || status == DR_TRACK_SEARCHING; }  // pos is where they are or should be
    bool flying() const { return have_vehicle && veh.armed && veh.guided; }
};

class Planner {
public:
    void disengage() { flying_ = false; }        // the next command starts from the measured velocity
    dr_command step(const PlanInput& in, const Task& task, const ObstacleMap& map, const dr_config& cfg, double t, double dt);
    const Route& route() const { return route_; }
    double off_station() const { return off_; }  // m to the place that the shot asks for

private:
    struct Wish {             // what the task alone would do
        Vec2 v;
        double up;
        Vec3 goal;
        Vec2 via;
    };
    Wish follow(const PlanInput& in, const Task& task, const Space& space, const dr_config& cfg, double t, double dt, double fastest, bool goal_taken,
                uint32_t& flags);
    void go_round(const PlanInput& in, const Task& task, const Space& space, const dr_config& cfg, double t, double dt, double fastest, Wish& w);
    double sight(Vec2 v, const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double stop_short) const;
    void keep_clear(const PlanInput& in, const Task& task, const Space& space, const dr_config& cfg, double t, double dt, Vec2& v, double& up,
                    uint32_t& flags);
    void aim(const PlanInput& in, const Task& task, const dr_config& cfg, double dt, dr_command& cmd);

    bool flying_ = false;
    Vec2 v_{};                // last commanded velocity
    double up_ = 0;
    Vec2 lean_{};             // m/s2, horizontal thrust that resists the wind, averaged
    double lean_var_ = 0;     // its variance: gusts and turbulence
    double dip_[2]{};         // m/m, slope of the vehicle's own plane to north and east, averaged; positive goes down
    double off_ = kFar;
    double pinned_ = 0;       // s that something has kept the vehicle from moving

    Navigator navigator_;
    Route route_{};           // of the newest step
    Barrier barrier_[2 * kMaxCells + 2]{};

    bool cam_ready_ = false;
    double cam_ref_ = 0, cam_lag_ = 0, cam_trim_ = 0;
    int yaw_dir_ = 0;
    double sweep_t_ = 0, sweep_sign_ = 1;
};

}  // namespace dragon
