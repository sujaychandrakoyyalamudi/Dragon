// Modes, the flight plan, coming back to the person, and the wind limit: decides what the planner is asked to do.
#pragma once

#include "planner.hpp"

namespace dragon {

// Progress along a line of way-points.
struct Line {
    Vec3 start{};          // where it began
    Vec3 from{};           // where the present leg begins: a way-point, or the end of a detour
    int next = 0;          // the way-point to go to
    double nearest = kFar; // smallest distance to it so far
    double idle = 0;       // s since that got smaller
    double stuck = 0;      // s without any way to it
};

class Mission {
public:
    void set_shot(double t, const dr_shot& s) { shot_.set(t, s); fresh_ = true; }
    void set_mode(int mode);
    int set_plan(const dr_plan_item* items, int n, const Vec3* points, int m);
    void plan_start(double t);
    void plan_next() { if (mode_ == DR_MODE_PLAN) go_on_ = true; }
    void new_subject();
    void new_clock();
    void rebase(Vec3 pivot, Vec3 shift, double turn);

    int mode() const { return mode_; }
    bool returning() const { return mode_ == DR_MODE_RETURN || (mode_ == DR_MODE_PLAN && item_ >= 0 && items_[item_].kind == DR_ITEM_RETURN); }

    // One step: begin() says what to do, finish() draws the conclusions from what the planner made of it.
    Task begin(PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double dt);
    void finish(const PlanInput& in, const Planner& planner, ObstacleMap& map, const dr_config& cfg, double dt, dr_command& cmd);
    void report(dr_mission_status& out) const;

private:
    static constexpr int kTrail = 512, kOwn = 512;

    void stop_plan(int mode);
    void begin_item(const PlanInput& in, double t);
    Task run_item(const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double dt);
    Task come_back(const PlanInput& in, const ObstacleMap& map, const dr_config& cfg, double t, double dt);
    void set_phase(int phase);
    double look_down(const PlanInput& in, double far) const;
    template <class Point>
    bool along(Line& line, int n, const Point& point, double exact, double speed, const PlanInput& in, const dr_config& cfg, double dt, Task& task);
    void watch_wind(PlanInput& in, const dr_config& cfg, double dt);
    void update_home(const PlanInput& in, const ObstacleMap& map, const dr_config& cfg);
    double way_back(const PlanInput& in, const Planner& planner, const ObstacleMap& map, const dr_config& cfg, double t) const;
    void weigh_own_way(const PlanInput& in, const Planner& planner, ObstacleMap& map, const dr_config& cfg, double t);

    int oldest_step() const { return std::max(0, trail_n_ - kTrail); }
    const Vec3& step_at(int i) const { return trail_[i % kTrail]; }
    int trail_count() const { return (trail_n_ - trail_from_ + kStride - 1) / kStride; }
    Vec3 trail_point(int i, const dr_config& cfg) const;

    static constexpr int kStride = 3;    // way-points on the trail are 3 m apart, so that noise does not look like corners

    int mode_ = DR_MODE_SHOT;
    int events_ = 0;
    bool fresh_ = true;                  // the goal is another one than in the last step
    bool replan_ = false;                // the same, with a new phase of the return
    bool nearest_ = false, blocked_ = false, direct_ = true, blind_ = false;  // what the planner found in the last step
    double aside_ = 0;                   // rad, from the way that was asked for to the one that the limits leave
    double blind_t_ = 0;                 // s that the vehicle has held because it does not see the way, without going down
    double kept_ = 0;                    // s that other people have kept it from getting on
    double silent_ = 0;                  // s that the scanner has not reported
    uint32_t cut_ = 0;                   // limits beyond which the next way-point is
    Station shot_, item_shot_, back_;

    dr_plan_item items_[DR_PLAN_MAX_ITEMS]{};
    Vec3 points_[DR_PLAN_MAX_POINTS]{};
    int count_ = 0, item_ = -1;
    double start_ = kNever;              // time from which the plan runs
    bool begun_ = false, go_on_ = false; // the item has begun; it is over
    bool hover_ = true;                  // WAIT stays here instead of at a station around the subject
    double clock_ = 0, progress_ = 0;
    Vec3 origin_{};                      // of the way-points
    Line path_;
    int ahead_ = -1;                     // way-point on the way to which the camera looks ahead, because nothing else does; on the way back: any

    int phase_ = DR_RET_IDLE;
    double phase_t_ = 0;                 // s in this phase
    bool given_up_ = false;              // because nothing sees the way, although the person may be in view
    double settled_ = 0;                 // s at the goal
    Vec2 slow_{}, slow_rel_{};           // m/s, velocity averaged over a second: over ground, and relative to the person
    Line way_;
    Vec3 trail_[kTrail]{}, last_{};      // where the person walked, about one point per metre, and was last seen
    int trail_n_ = 0, trail_from_ = 0;   // steps ever stored; first one of the way back
    double last_course_ = 0;
    double look_az_ = 0;
    int turn_ = 1;

    // Back along the way that the vehicle has flown itself.
    bool own_ = false, own_pays_ = false;  // on it; it is a good deal faster than the direct way
    Vec3 own_way_[kOwn]{};
    int own_n_ = 0;
    double own_eta_ = kFar;                // s
    double own_new_ = kFar, own_least_ = kFar;  // s from here to the end now and when it was last taken, for a person who stands at ...
    Vec3 own_for_{};
    double own_closed_ = kNever, held_ = kNever, weighed_ = kNever;  // times when something stood in it, when the direct way was closed, and
                                                                  // when they were compared

    double share_ = 1, leaning_ = 0;     // of the speed limit; s of leaning too much
    bool home_valid_ = false;
    Vec3 home_{};
    double eta_ = 0;
};

}  // namespace dragon
