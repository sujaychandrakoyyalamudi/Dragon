// Turns the subject estimate and the task into a velocity, yaw-rate and cradle command inside the safety limits.
#pragma once

#include <limits>

#include "obstacles.hpp"

namespace dragon {

// Half-plane a.v <= b with |a| = 1.  Barriers of one group are equally important.
struct Barrier {
    Vec2 a;
    double b;
    uint32_t flag;
    int group;
    double asks = kFar;     // m/s away from whatever it is, before others made it give way
};

// Closest velocity to `wanted` inside the speed disc and all barriers.  Groups are ordered by importance.  One that cannot be met together
// with those before it at a speed that it is worth gives up as little as possible, and only what the slowest way out needs.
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
    double since = kNever; // when it was selected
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
    double lowest = kFar;         // m above the subject at the end of the way, for a station that sinks on the way
    double floor = kFar;          // NED z below which it does not go for this task
    double exact = 1.0;           // m, on top of the clearance: how close to a goal inside an obstacle the vehicle has to get
    double known = 0;             // m/s: up to this the way is free, because the vehicle has flown it before
    bool fresh = false;           // the goal is not the one of the last step
    bool replan = false;          // nor is it, but the vehicle is still on its way round the same things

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
    double level = std::numeric_limits<double>::quiet_NaN();      // NED z of the ground at their feet, for the heights of the flight: steadier than pos.z; NaN = pos.z
    double body_height;
    double pos_var[3];        // xx, xy, yy of the horizontal position
    double course;
    bool course_valid;
    double speed_share;       // of max_speed_xy that the wind leaves
    // Where the rangefinder may see something that stands on the ground, veh.agl is NaN, and these are what it reads and the NED z of the
    // last ground that it has seen.
    double reading = kUnknown, last_ground = kUnknown;
    double stands_at = kUnknown;  // NED z of the ground at the person's feet: level without the allowance for their distance
    const Bystander* others = nullptr;     // everybody else who is or was in the picture
    int other_count = 0;

    static constexpr double kUnknown = std::numeric_limits<double>::quiet_NaN();
    bool tracked() const { return status == DR_TRACK_TRACKING || status == DR_TRACK_COASTING; }
    bool expected() const { return tracked() || status == DR_TRACK_SEARCHING; }  // pos is where they are or should be
    bool flying() const { return have_vehicle && veh.armed && veh.guided; }
    double feet() const { return std::isfinite(level) ? level : pos.z; }
    // m from the vehicle to whatever is right below; NaN = unknown.
    double below() const { return std::isfinite(veh.agl) ? veh.agl : reading; }
    // NED z of the ground below the vehicle; kFar when that is not known.  Whoever stands right below is not the ground, although the
    // rangefinder may see their head.
    double ground_below() const {
        const bool above_them = status != DR_TRACK_IDLE && std::hypot(pos.x - veh.pos.x, pos.y - veh.pos.y) < kUnderneath;
        const double z = std::isfinite(veh.agl) ? veh.pos.z + veh.agl : last_ground;
        return std::isfinite(z) && !above_them ? z : kFar;
    }
    // NED z of the highest level that is allowed: over the person's feet or the ground below, whichever is higher, or over home when neither
    // is known.
    double top(const dr_limits& lim) const {
        const double z = std::min(status != DR_TRACK_IDLE ? feet() : kFar, ground_below());
        return std::max((z < kFar ? z : 0.0) - lim.max_height, -lim.max_alt_above_home);
    }
    // NED z of the ground below as well as it is known: from the rangefinder, or else as high as the person's feet, or as home.
    double guessed_ground() const {
        const double z = ground_below();
        return z < kFar ? z : status == DR_TRACK_IDLE ? 0.0 : std::isfinite(stands_at) ? stands_at : feet();
    }
};

class Planner {
public:
    void disengage() { flying_ = false; }        // the next command starts from the measured velocity
    void rebase() { glances_ = 0; }              // the autopilot's position has jumped
    void new_clock() { disengage(); rebase(); glance_t_ = kNever; }
    dr_command step(const PlanInput& in, const Task& task, const ObstacleMap& map, const dr_config& cfg, double t, double dt);
    bool above() const { return navigator_.above(); }
    const Route& route() const { return route_; }
    // What says that the vehicle must not go higher.
    static uint32_t top_flags(const dr_config& cfg) {
        return cfg.careful && cfg.careful_ceiling <= cfg.limits.max_height ? DR_LIM_HEIGHT | DR_LIM_CAREFUL_CEILING : DR_LIM_HEIGHT;
    }
    double stand_off(const PlanInput& in, double h, double frame_x, double frame_y, const dr_limits& lim) const;
    double off_station() const { return off_; }  // m to the place that the shot asks for; without the height when something below is in the way
    double kept_off() const { return kept_; }    // s that other people have kept the vehicle from getting on
    // Fastest that the sensors allow in the direction u, in the wind of the last seconds; `looking`: the camera is turned that way.
    double cruise(Vec2 u, bool looking, const ObstacleMap& map, const dr_config& cfg, double t) const;
    // Along a way that the vehicle has flown before; slower when nothing would see what has come there since.
    static double again(const ObstacleMap& map, double t) { return map.alive(3, t) ? 2.0 : 1.0; }
    static constexpr double kSink = 0.5;         // m/s, straight down near obstacles: there only the rangefinder looks
    static constexpr double kLift = 0.7;         // of min_agl: so far above the ceiling it goes to keep that over a hedge or a car
    static constexpr double kLookAside = deg(12);   // from the camera's direction: there its depth covers the way
    static constexpr double kLooked = 6.0;       // s that a look of the scanner at the way counts, so what it showed has to be remembered as long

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
    double scan_reach(Vec2 u, const dr_vehicle_state& veh, const dr_config& cfg) const;
    double around(Vec2 u, const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double stop_short, bool pushed) const;
    double swept(Vec2 u, bool high, const dr_vehicle_state& veh, const dr_config& cfg) const;
    static double nodding(const dr_config& cfg);
    double nod_push(bool high, double from, Vec2 u, const dr_config& cfg) const;
    void nod(Vec2 wanted, double up, const PlanInput& in, const Task& task, const ObstacleMap& map, const dr_config& cfg, double t, double dt);
    static double ahead(Vec3 way, const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double stop_short);
    static double onward(Vec2 v, double up, const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double stop_short);
    double sight(Vec2 v, double up, const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double stop_short, bool pushed = false) const;
    double careful_sink(Vec2 v, const PlanInput& in, const Space& space, const dr_config& cfg, double t) const;
    double sinking(Vec2 way, double up, Vec2 v, const PlanInput& in, const Task& task, const Space& space, const dr_config& cfg, double t) const;
    static double downhill(const PlanInput& in, const Task& task);
    int barriers(const PlanInput& in, const Space& space, const dr_config& cfg);
    void keep_clear(const PlanInput& in, const Task& task, const Space& space, const dr_config& cfg, double t, double dt, Vec2& v, double& up,
                    uint32_t& flags);
    void aim(const PlanInput& in, const Task& task, const dr_config& cfg, double dt, dr_command& cmd);

    bool flying_ = false;
    Vec2 v_{};                // last commanded velocity
    double up_ = 0;
    Vec2 thrust_{}, slow_{};  // m/s2 and m/s, horizontal thrust and velocity, averaged alike
    Vec2 lean_{};             // m/s2, the part of the thrust that resists the wind, averaged
    double lean_var_ = 0;     // its variance: gusts and turbulence
    Vec2 dip_{};              // m/m, slope of the vehicle's own plane to north and east, averaged; positive goes down
    // The last seconds of the scanner: where the vehicle was and how the plane lay.
    struct Glance { double t; Vec3 at; Vec2 dip; };
    static constexpr int kGlances = 60;
    Glance glance_[kGlances]{};
    int glances_ = 0;
    double glance_t_ = kNever;
    Vec2 lay_{};              // m/m, like dip_, but of the last tenth of a second
    double nod_ = 0;          // s since a nod began; 0 = none
    Vec2 nod_push_{}, nod_from_{};      // m/s2 and m/s: largest acceleration of this nod, velocity when it began
    bool nod_high_ = false;   // the look that takes more, and comes last: above the way, or below it
    double nod_got_ = 0;      // m/s2, what the vehicle made of it in that direction
    double follow_ = 0.7;     // share of a nod that the vehicle follows
    Vec2 sway_{};             // m/s, the part of the last command that is a nod
    double off_ = kFar, off_flat_ = kFar;
    bool held_ = false;       // an obstacle at the edge of its margin has shaped the last command
    double pinned_ = 0;       // s that one has kept the vehicle from moving
    double kept_ = 0;         // the same for the circle of somebody else

    Navigator navigator_;
    double vain_ = 0;         // s of nodding without getting on, for a vehicle that has to go down as well ...
    Vec2 vain_at_{};          // ... from here
    bool resting_ = false;    // from nodding: it goes down
    Route route_{};           // of the newest step
    Barrier barrier_[3 * kMaxCells + 2 * kMaxOthers + 2]{};

    bool cam_ready_ = false, cam_idle_ = false;
    double cam_ref_ = 0, cam_lag_ = 0, cam_trim_ = 0;
    int yaw_dir_ = 0;
    double sweep_t_ = 0, sweep_sign_ = 1;
    bool below_ = false;            // what the camera looks at is (nearly) right below
};

}  // namespace dragon
