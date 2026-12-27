#include "doctest.h"

#include <algorithm>
#include <array>
#include <map>

#include "planner.hpp"
#include "rig.hpp"

using namespace dragon;

// ------------------------------------------------------------------------------------------------ speed cap

namespace {

// A planner that wants to fly north as fast as it can, with a perfect vehicle.
struct Sprinter {
    dr_config cfg;
    Planner planner;
    ObstacleMap map;
    Vec3 pos{0, 0, -10}, vel{0, 0, 0};
    double t = 0, roll = 0, pitch = 0, look = 0, agl = kNaN;
    dr_command cmd{};

    explicit Sprinter(int vehicle) : cfg(dr_vehicle_config(vehicle)) {}
    void step(Vec3 want = {99, 0, 0}) {
        constexpr double dt = 0.05;
        t += dt;
        PlanInput in{};
        in.status = DR_TRACK_IDLE;
        in.speed_share = 1;
        in.have_vehicle = in.have_camera = true;
        in.veh = {t, pos, vel, roll, pitch, 0, agl, 1, 1};
        in.cam.pos = pos;
        in.cam.az = look;
        in.cam.set_axes();
        Task task;
        task.move = Task::kPoint;
        task.velocity = want;
        task.goal = pos + 100.0 * want;
        task.via = {task.goal.x, task.goal.y};
        cmd = planner.step(in, task, map, cfg, t, dt);
        vel = cmd.vel;
    }
    double speed_after(double seconds, std::initializer_list<int> alive, Vec3 want = {99, 0, 0}) {
        for (int i = 0; i < seconds * 20; ++i) {
            for (int source : alive) map.heard(source, t);
            step(want);
        }
        return std::hypot(cmd.vel.x, cmd.vel.y);
    }
};

}  // namespace

TEST_CASE("the vehicle flies no faster than it can stop within the reach of its sensors") {
    // Measured in the flight-controller simulator: distance to stop = v * react + v^2 / (2 * brake).
    struct { int vehicle; double radius, margin, reach, cap; } cases[] = {
        {DR_VEHICLE_S, 0.15, 1.3, 2.5, 1.58}, {DR_VEHICLE_S, 0.15, 1.3, 3.5, 2.36}, {DR_VEHICLE_S, 0.15, 1.3, 6.0, 3.71},
        {DR_VEHICLE_L, 0.24, 2.3, 2.5, 0.00}, {DR_VEHICLE_L, 0.24, 2.3, 6.0, 3.27}, {DR_VEHICLE_L, 0.24, 2.3, 10.0, 5.55},
    };
    for (const auto& c : cases) {
        INFO("vehicle ", c.vehicle, " reach ", c.reach);
        const double brake = c.vehicle == DR_VEHICLE_S ? 1.9 : 4.0, react = c.vehicle == DR_VEHICLE_S ? 0.25 : 0.65;
        const double room = c.reach - c.radius - c.margin, cap = stopping_speed(room, brake, react);
        CHECK(cap == doctest::Approx(c.cap).epsilon(0.002));
        if (room > 0) CHECK(cap * react + cap * cap / (2 * brake) == doctest::Approx(room));

        for (int source : {0, 1, 3}) {  // the same reach from the ring, the depth camera or the scanner
            Sprinter s(c.vehicle);
            CHECK(s.cfg.obstacle_brake == brake);
            CHECK(s.cfg.obstacle_react == react);
            s.cfg.vehicle_radius = c.radius, s.cfg.obstacle_margin = c.margin;
            s.cfg.sense_range = source == 0 ? c.reach : 0.5;
            s.cfg.depth_range = s.cfg.scan_range = c.reach;
            CHECK(s.speed_after(10, {source}) == doctest::Approx(cap).epsilon(0.002));
            CHECK((s.cmd.limit_flags & DR_LIM_OBSTACLE) != 0);
        }
    }
    MESSAGE("caps with the defaults, S: ring 2.5 m " << stopping_speed(2.5 - 1.3, 1.9, 0.25) << ", ring 3.5 m " << stopping_speed(3.5 - 1.3, 1.9, 0.25)
            << ", depth 5 m " << stopping_speed(5 - 1.3, 1.9, 0.25) << ", scanner 10 m " << stopping_speed(10 - 1.3, 1.9, 0.25) << " m/s; L: "
            << stopping_speed(2.5 - 2.3, 4, 0.65) << ", " << stopping_speed(3.5 - 2.3, 4, 0.65) << ", " << stopping_speed(5 - 2.3, 4, 0.65) << ", "
            << stopping_speed(10 - 2.3, 4, 0.65) << " m/s");
}

TEST_CASE("the reach that counts is that of the sensors that look there and still report") {
    Sprinter s(DR_VEHICLE_S);
    s.cfg.limits.max_speed_xy = 12;
    const auto cap = [&](double reach) { return stopping_speed(reach - s.cfg.vehicle_radius - s.cfg.obstacle_margin, s.cfg.obstacle_brake, s.cfg.obstacle_react); };
    s.cfg.scan_range = 8;
    CHECK(s.speed_after(8, {}) == doctest::Approx(12).epsilon(0.001));       // no sensor has ever reported: no cap
    CHECK(s.speed_after(8, {0}) == doctest::Approx(cap(2.5)).epsilon(0.002));
    CHECK(s.speed_after(8, {0, 1}) == doctest::Approx(cap(5)).epsilon(0.002));
    s.look = deg(29);
    CHECK(s.speed_after(8, {0, 1}) == doctest::Approx(cap(5)).epsilon(0.002));
    s.look = deg(31);                                                           // the camera looks past it
    CHECK(s.speed_after(8, {0, 1}) == doctest::Approx(cap(2.5)).epsilon(0.002));
    CHECK(s.speed_after(8, {0, 1, 3}) == doctest::Approx(cap(8)).epsilon(0.002));
    s.pitch = deg(-20);                                                         // the scan plane leaves the layer that has to be free
    CHECK(s.speed_after(8, {0, 3}) == doctest::Approx(cap(1.3 / std::tan(deg(20)))).epsilon(0.01));
    s.pitch = 0;
    s.agl = 1.0;
    s.pitch = deg(-10);                                                         // it hits the ground first
    s.cfg.limits.min_agl = 0;
    CHECK(s.speed_after(8, {0, 3}) == doctest::Approx(cap(0.5 / std::tan(deg(10)))).epsilon(0.01));
    s.cfg.sense_range = 0;                                                      // declared open space
    CHECK(s.speed_after(8, {0}) == doctest::Approx(12).epsilon(0.001));
}

TEST_CASE("without sight the vehicle holds and says why") {
    Sprinter s(DR_VEHICLE_S);
    CHECK(s.speed_after(5, {0}) > 1.5);
    CHECK(s.speed_after(0.5, {}) > 0.5);     // it brakes, not at once
    CHECK(s.speed_after(1.5, {}) == 0);
    CHECK((s.cmd.limit_flags & DR_LIM_OBSTACLE) != 0);
    CHECK(s.speed_after(1, {}, {0, 0, -9}) == 0);
    CHECK(s.cmd.vel.z == doctest::Approx(0).epsilon(1e-6));                     // no climbing into the unknown either
    CHECK((s.cmd.limit_flags & DR_LIM_OBSTACLE) != 0);
    CHECK(s.speed_after(5, {0}) > 1.5);

    // Dragon-L with the ring alone needs more room to stop than the ring can see, by a hair more than nothing with the defaults.
    Sprinter l(DR_VEHICLE_L);
    l.cfg.obstacle_margin += 0.24;
    CHECK(l.speed_after(20, {0}) == 0);
    CHECK((l.cmd.limit_flags & DR_LIM_OBSTACLE) != 0);
    CHECK(l.planner.route().blind);
    CHECK_FALSE(l.planner.route().blocked);
    CHECK(l.cmd.vel.z == 0);
}

// --------------------------------------------------------------------------------------------------- memory

TEST_CASE("the memory keeps the nearest point of every cell, forgets in time and stays bounded") {
    Rng rng(40);
    struct Entry { Vec3 pos; double radius, first, seen, gap; long touched; };
    std::map<std::array<int, 3>, Entry> wanted;     // the same thing written down plainly
    ObstacleMap map;
    long touch = 0;
    double t = 0;
#ifdef DRAGON_SLOW_BUILD
    constexpr int kScans = 1500;
#else
    constexpr int kScans = 6000;
#endif
    int full = 0;
    for (int scan = 0; scan < kScans; ++scan) {
        t += rng.uniform(0, 0.2);
        const Vec3 veh{rng.gauss(3), rng.gauss(3), rng.gauss(1)};
        const double size = scan / 500 % 2 ? 30 : 6;    // more cells than fit, then few
        for (int i = rng.below(size > 10 ? 300 : 60); i > 0; --i) {
            const Vec3 p{rng.uniform(-size, size), rng.uniform(-size, size), rng.uniform(-size, size)};
            const double r = rng.uniform(0, 0.4), at = rng.below(20) ? t : t - rng.uniform(0, 1), gap = norm(p - veh) - r;
            map.add(p, r, at, veh);
            const std::array<int, 3> key{static_cast<int>(std::floor(p.x / 0.5)), static_cast<int>(std::floor(p.y / 0.5)), static_cast<int>(std::floor(p.z / 0.5))};
            const auto old = wanted.find(key);
            if (old == wanted.end()) {
                if (wanted.size() == static_cast<size_t>(kMaxCells))
                    wanted.erase(std::min_element(wanted.begin(), wanted.end(), [](const auto& a, const auto& b) { return a.second.touched < b.second.touched; }));
                Entry e{p, r, at, at, gap, ++touch};
                for (int side : {-1, 1})        // pieces of a wall one above the other belong together
                    if (const auto by = wanted.find({key[0], key[1], key[2] + side}); by != wanted.end()) e.first = std::min(e.first, by->second.first);
                wanted[key] = e;
            } else if (at >= old->second.seen) {
                Entry& e = old->second;
                if (at > e.seen || gap < e.gap) e.pos = p, e.radius = r, e.gap = gap;
                e.seen = at;
                e.touched = ++touch;
            }
        }
        if (rng.below(3) == 0) {
            const double memory = rng.uniform(1, 10);
            map.forget(t, memory);
            for (auto i = wanted.begin(); i != wanted.end();)
                i = t - i->second.seen > (i->second.seen - i->second.first >= 1.0 ? memory : std::min(memory, 3.0)) ? wanted.erase(i) : std::next(i);
        }
        full += map.size() == kMaxCells;
        REQUIRE(map.size() == static_cast<int>(wanted.size()));
        if (scan % 20) continue;
        int n = 0;
        map.each([&](const Obstacle& o) {
            ++n;
            const auto e = wanted.find({o.key[0], o.key[1], o.key[2]});
            REQUIRE(e != wanted.end());
            CHECK(norm(o.pos - e->second.pos) == 0);
            CHECK(o.radius == e->second.radius);
            CHECK(o.seen == e->second.seen);
        });
        CHECK(n == map.size());
    }
    CHECK(full > 100);
    map.clear();
    CHECK(map.size() == 0);
}

TEST_CASE("somebody who walks by is forgotten sooner than a tree") {
    ObstacleMap map;
    for (int i = 0; i <= 20; ++i) map.add({5, 0, 0}, 0.1, 0.1 * i, {0, 0, 0});              // two seconds long
    for (int i = 0; i <= 5; ++i) map.add({0, 5, 0}, 0.1, 1.5 + 0.1 * i, {0, 0, 0});
    map.forget(4.9, 15);
    CHECK(map.size() == 2);
    map.forget(5.1, 15);
    CHECK(map.size() == 1);
    map.forget(16.9, 15);
    CHECK(map.size() == 1);
    map.forget(17.1, 15);
    CHECK(map.size() == 0);
}

TEST_CASE("the parts of a wall that the vehicle climbs along are remembered as long as the rest") {
    ObstacleMap map;
    for (int i = 0; i <= 20; ++i) map.add({5, 0, -1.2}, 0.1, 0.1 * i, {0, 0, 0});          // hovers for two seconds
    for (int i = 0; i <= 40; ++i) map.add({5, 0, -1.2 - 0.1 * i}, 0.1, 2 + 0.1 * i, {0, 0, 0});    // climbs with 1 m/s: 0.5 s for each cell
    const int all = map.size();
    CHECK(all == 9);
    map.forget(15, 15);
    CHECK(map.size() == all);
    map.forget(20.95, 15);
    CHECK(map.size() == 1);
}

TEST_CASE("what the sensors look through again and again is forgotten, thin things are not") {
    // A wall 6 m away behind a place where something stood until the autopilot's position moved.
    ObstacleMap map;
    double t = 0;
    for (int i = 0; i < 20; ++i, t += 0.1) map.add({3, 0.03, 0}, 0.1, t, {0, 0, 0});
    REQUIRE(map.size() == 1);
    const auto look = [&] {
        map.look_through({0, 0, 0}, {6, 0, 0}, 0.3, t);
        map.add({6, 0, 0}, 0.3, t, {0, 0, 0});
    };
    look();
    REQUIRE(map.size() == 2);
    int scans = 1;
    for (; map.size() == 2 && scans < 100; ++scans, t += 0.1) look();
    CHECK(scans >= 5);
    CHECK(scans <= 20);
    CHECK(map.size() == 1);
    // A thin post there that only one scan in four hits stays.
    for (int i = 0; i < 400; ++i, t += 0.1) {
        if (i % 4 == 0) map.add({3, 0.03, 0}, 0.1, t, {0, 0, 0});
        look();
        CHECK(map.size() == 2);
    }
    // The beam passes beside it, in front of it, or hits nothing behind it: that says nothing.
    ObstacleMap other;
    other.add({3, 0.4, 0}, 0.1, 0, {0, 0, 0});
    for (int i = 1; i < 100; ++i) other.look_through({0, 0, 0}, {6, 0, 0}, 0.3, 0.1 * i), other.look_through({0, 0, 0}, {2.9, 0.387, 0}, 0.3, 0.1 * i + 0.05);
    CHECK(other.size() == 1);
}

TEST_CASE("a reset of the autopilot's position moves the memory along") {
    Rng rng(41);
    ObstacleMap map;
    std::vector<Vec3> points;
    for (int i = 0; i < 300; ++i) {
        points.push_back({2.0 * (i % 20) + 0.2, 2.0 * (i / 20) + 0.3, rng.uniform(-3, 3)});
        map.add(points.back(), 0.1, 1.0, {0, 0, 0});
    }
    REQUIRE(map.size() == 300);
    const Vec3 pivot{4, -7, -5}, shift{12.3, -4.5, 1.7};
    const double turn = 0.8;
    map.rebase(pivot, shift, turn);
    const Mat3 r = rot_z(turn);
    int found = 0;
    map.each([&](const Obstacle& o) {
        for (const Vec3& p : points) {
            const Vec3 d = p - pivot;
            found += norm(pivot + d.x * column(r, 0) + d.y * column(r, 1) + d.z * column(r, 2) + shift - o.pos) < 1e-9;
        }
        map.each([&](const Obstacle& q) { if (&q != &o) CHECK(norm(q.pos - o.pos) > 0.5); });
    });
    CHECK(found == 300);
    // The index still works: the same places are found again, and everything can be forgotten.
    std::vector<Vec3> moved;
    map.each([&](const Obstacle& o) { moved.push_back(o.pos); });
    for (const Vec3& p : moved) map.add(p, 0.1, 2.0, {0, 0, 0});
    CHECK(map.size() == 300);
    map.forget(30, 15);
    CHECK(map.size() == 0);
}

// ------------------------------------------------------------------------------------- what counts as an obstacle

namespace {

struct Eye {    // a core with a vehicle and a camera, and what its obstacle memory says
    dr_core* core = dr_core_create(nullptr);
    dr_vehicle_state veh{0, {0, 0, -3}, {0, 0, 0}, 0, 0, 0, 3, 1, 1};
    dr_camera_attitude cam{0, -0.2, 0, kNaN};
    ~Eye() { dr_core_destroy(core); }
    void at(double t) {
        veh.t = cam.t = t;
        dr_core_set_vehicle(core, &veh);
        dr_core_set_camera(core, &cam);
        dr_core_step(core, t);
    }
    int count() const {
        dr_mission_status m;
        dr_core_mission(core, &m);
        return m.obstacle_count;
    }
    double nearest() const {
        dr_mission_status m;
        dr_core_mission(core, &m);
        return m.nearest_obstacle;
    }
    // Shows one point in a fresh memory and tells whether it was kept.
    bool keeps(int frame, Vec3 p, double radius = 0.1) {
        const int before = count();
        const dr_obstacle o{p, radius};
        dr_core_obstacles(core, 0, frame, veh.t, &o, 1);
        return count() > before;
    }
};

}  // namespace

TEST_CASE("points in the three frames land in the same place") {
    Rng rng(42);
    for (int i = 0; i < 400; ++i) {
        Eye e;
        e.veh.pos = {rng.uniform(-50, 50), rng.uniform(-50, 50), -rng.uniform(5, 50)};
        e.veh.roll = rng.uniform(-0.6, 0.6), e.veh.pitch = rng.uniform(-0.6, 0.6), e.veh.yaw = rng.uniform(-kPi, kPi);
        e.veh.agl = 1000;
        const double tilt = rng.uniform(-1.2, 0.5);
        const Mat3 body = rot_z(e.veh.yaw) * rot_y(e.veh.pitch) * rot_x(e.veh.roll), camera = body * rot_y(tilt);
        const Vec3 f = column(camera, 0);
        e.cam.elevation = std::asin(-f.z);
        const Mat3 level = camera_axes(std::atan2(f.y, f.x), e.cam.elevation, 0);
        e.cam.roll = std::atan2(dot(column(camera, 1), column(level, 2)), dot(column(camera, 1), column(level, 1)));
        if (std::fabs(tilt + std::atan2(std::sin(e.veh.pitch), std::cos(e.veh.pitch) * std::cos(e.veh.roll))) > 1.5) continue;  // upside down
        e.at(0);
        const double r = rng.uniform(0.05, 0.4);
        const Vec3 d{rng.uniform(1, 6), rng.uniform(-4, 4), rng.uniform(-4, 4)};  // in the body frame
        const Vec3 world = d.x * column(body, 0) + d.y * column(body, 1) + d.z * column(body, 2);
        const dr_obstacle points[3] = {{e.veh.pos + world, r}, {d, r}, {{dot(world, column(camera, 1)), dot(world, column(camera, 2)), dot(world, column(camera, 0))}, r}};
        for (int frame = 0; frame < 3; ++frame) {
            dr_core_obstacles(e.core, 0, frame, 0, &points[frame], 1);
            CHECK(e.count() == 1);
            CHECK(e.nearest() == doctest::Approx(norm(d) - r).epsilon(1e-9));
        }
    }
}

TEST_CASE("points are placed with the attitude the vehicle had when the light came back") {
    Eye e;
    e.veh.agl = 1000;
    for (int i = 0; i <= 10; ++i) {     // turns with 2 rad/s and climbs with 1 m/s
        e.veh.yaw = 0.1 * i;
        e.veh.pos.z = -10 - 0.05 * i;
        e.veh.vel.z = -1;
        e.at(0.05 * i);
    }
    const dr_obstacle ahead{{4, 0, 0}, 0.1};
    dr_core_obstacles(e.core, 3, DR_FRAME_BODY, 0.275, &ahead, 1);     // while the yaw was 0.55
    REQUIRE(e.count() == 1);
    const dr_vehicle_state& v = e.veh;
    const Vec3 there{4 * std::cos(0.55), 4 * std::sin(0.55), -10.275};
    CHECK(e.nearest() == doctest::Approx(norm(there - v.pos) - 0.1));
}

TEST_CASE("the ground, the person and the airframe are not obstacles") {
    SUBCASE("flat ground of known height") {
        Eye e;
        e.at(0);
        CHECK_FALSE(e.keeps(DR_FRAME_NED, {2, 1, 0}));
        CHECK_FALSE(e.keeps(DR_FRAME_NED, {2, 1, -0.45}));
        CHECK(e.keeps(DR_FRAME_NED, {2, 1, -0.55}));        // a rock
        CHECK(e.keeps(DR_FRAME_NED, {2, 3, -6}));
    }
    SUBCASE("unknown height: what is more than 25 deg below the horizon") {
        Eye e;
        e.veh.agl = kNaN;
        e.at(0);
        CHECK_FALSE(e.keeps(DR_FRAME_NED, {2, 0, -3 + 2 * std::tan(deg(26))}));
        CHECK(e.keeps(DR_FRAME_NED, {2, 0, -3 + 2 * std::tan(deg(24))}));
    }
    SUBCASE("the scan plane of a vehicle that leans forward hits the ground ahead") {
        Eye e;
        e.veh.agl = 3;
        e.veh.pitch = deg(-20);
        e.at(0);
        const double hit = 3 / std::sin(deg(20));
        CHECK_FALSE(e.keeps(DR_FRAME_BODY, {hit, 0, 0}));
        CHECK_FALSE(e.keeps(DR_FRAME_BODY, {hit / std::cos(deg(15)), hit * std::tan(deg(15)) / std::cos(deg(15)) * 0.5, 0}));
        CHECK(e.keeps(DR_FRAME_BODY, {0.7 * hit, 0, 0}));   // something 0.9 m above the ground
        CHECK(e.keeps(DR_FRAME_BODY, {-hit, 0, 0}));        // behind, 6 m up
    }
    SUBCASE("a slope: the person stands on the ground too") {
        for (double slope : {-0.35, 0.35}) {
            Eye e;
            const Vec3 feet{10, 0, -10 * slope};
            e.veh.pos = {0, 0, -4};
            e.veh.agl = 4;
            e.cam.elevation = elevation_of(feet - Vec3{0, 0, 0.9} - e.veh.pos);
            e.at(0);
            const dr_detection d = look({e.veh.pos, 0, e.cam.elevation}, {feet});
            REQUIRE(dr_core_lock(e.core, 0, &d, 1, 0) == 0);
            for (double x : {-5.0, 3.0, 6.0, 8.0, 12.0}) {
                INFO("slope ", slope, " x ", x);
                CHECK_FALSE(e.keeps(DR_FRAME_NED, {x, 1, -x * slope}));
                CHECK(e.keeps(DR_FRAME_NED, {x, 2, -x * slope - 1.6}));
            }
        }
    }
    SUBCASE("the person, but not what stands behind them") {
        Eye e;
        const Vec3 feet{5, 0, 0};
        e.at(0);
        const dr_detection d = look({e.veh.pos, 0, e.cam.elevation}, {feet});
        REQUIRE(dr_core_lock(e.core, 0, &d, 1, 0) == 0);
        CHECK_FALSE(e.keeps(DR_FRAME_NED, {4.8, 0.1, -1.2}));
        CHECK_FALSE(e.keeps(DR_FRAME_NED, {5.2, 0.5, -1.9}));   // a raised hand
        CHECK(e.keeps(DR_FRAME_NED, {6.5, 0.2, -1.2}));
        CHECK(e.keeps(DR_FRAME_NED, {5.0, 0.0, -3.5}));         // a branch above
    }
    SUBCASE("the airframe") {
        Eye e;
        e.at(0);
        CHECK_FALSE(e.keeps(DR_FRAME_BODY, {0.2, 0.1, 0}));
        CHECK(e.keeps(DR_FRAME_BODY, {0.4, 0.1, 0}));
    }
    SUBCASE("nonsense") {
        Eye e;
        e.at(0);
        for (double x : {kNaN, kInf, -kInf, 1e9, 300.0}) CHECK_FALSE(e.keeps(DR_FRAME_NED, {x, 0, -3}));
        const dr_obstacle o{{2, 0, -3}, 0.1};
        dr_core_obstacles(e.core, -1, DR_FRAME_NED, 0, &o, 1);
        dr_core_obstacles(e.core, 4, DR_FRAME_NED, 0, &o, 1);
        dr_core_obstacles(e.core, 0, 3, 0, &o, 1);
        dr_core_obstacles(e.core, 0, DR_FRAME_NED, 2.0, &o, 1);     // no attitude for this time
        dr_core_obstacles(e.core, 0, DR_FRAME_NED, 0, nullptr, 1);
        dr_core_obstacles(e.core, 0, DR_FRAME_NED, 0, &o, -5);
        CHECK(e.count() == 0);
        CHECK(std::isnan(e.nearest()));
        dr_core_obstacles(e.core, 0, DR_FRAME_NED, 0, &o, 1);
        CHECK(e.count() == 1);
        CHECK(e.nearest() == doctest::Approx(1.9));
    }
}

// ----------------------------------------------------------------------------------------------- safety filter

TEST_CASE("closest_allowed relaxes groups of limits as little as possible, the least important ones first") {
    Rng rng(43);
    int relaxed = 0, many = 0;
    for (int run = 0; run < 1500; ++run) {
        const double vmax = rng.uniform(1, 12);
        std::vector<Barrier> given;
        for (int group = 0; group < 4; ++group)
            for (int i = group % 2 ? rng.below(2) : rng.below(rng.below(4) ? 6 : 200); i > 0; --i) {
                const double a = rng.uniform(-kPi, kPi), b = group == 0 ? rng.uniform(0, 1) : group == 2 ? -rng.uniform(0, 0.5) : rng.uniform(-1, 1);
                given.push_back({{std::cos(a), std::sin(a)}, b * vmax, 1u << group, group});
            }
        many += given.size() > 100;
        const Vec2 wanted{rng.uniform(-1.5, 1.5) * vmax, rng.uniform(-1.5, 1.5) * vmax};
        std::vector<Barrier> used = given;
        uint32_t flags = 0;
        const int n = static_cast<int>(given.size());
        const Vec2 v = closest_allowed(wanted, used.data(), n, vmax, flags);
        CHECK(norm(v) <= vmax * (1 + 1e-6));
        // Grid over the disc: what is possible at all?
        std::vector<Vec2> open;
        for (int x = -40; x <= 40; ++x)
            for (int y = -40; y <= 40; ++y)
                if (x * x + y * y <= 1600) open.push_back({x * vmax / 40, y * vmax / 40});
        for (int from = 0, to = 0; from < n; from = to) {
            double least = kInf, most = 0;
            while (to < n && given[static_cast<size_t>(to)].group == given[static_cast<size_t>(from)].group) ++to;
            const auto excess = [&](const std::vector<Barrier>& b, Vec2 g) {
                double e = 0;
                for (int i = from; i < to; ++i) e = std::max(e, dot(b[static_cast<size_t>(i)].a, g) - b[static_cast<size_t>(i)].b);
                return e;
            };
            for (Vec2 g : open) least = std::min(least, excess(given, g));
            for (int i = from; i < to; ++i) most = std::max(most, used[static_cast<size_t>(i)].b - given[static_cast<size_t>(i)].b);
            CHECK(excess(used, v) <= 1e-5 * vmax);          // the limits it settled for hold
            CHECK(most <= least + 1e-5 * vmax);             // and no more was given up than on the best grid point
            relaxed += most > 1e-3;
            open.erase(std::remove_if(open.begin(), open.end(), [&](Vec2 g) { return excess(used, g) > 0; }), open.end());
        }
        double closest = kInf;
        for (Vec2 g : open) closest = std::min(closest, norm(g - wanted));
        CHECK(norm(v - wanted) <= closest + 1e-5 * vmax);
    }
    CHECK(relaxed > 100);
    CHECK(many > 100);
}

TEST_CASE("nothing remembered is ever approached faster than the stopping law allows") {
    Rng rng(44);
    long beside = 0, active = 0, under = 0;
#ifdef DRAGON_SLOW_BUILD
    constexpr int kRuns = 400;
#else
    constexpr int kRuns = 4000;
#endif
    for (int run = 0; run < kRuns; ++run) {
        dr_config cfg = dr_vehicle_config(rng.below(2));
        cfg.sense_range = rng.below(4) ? rng.uniform(2, 12) : 0;
        if (rng.below(2)) cfg.obstacle_margin = rng.uniform(0.3, 3), cfg.obstacle_brake = rng.uniform(0.5, 6), cfg.obstacle_react = rng.uniform(0, 1);
        const dr_limits& l = cfg.limits;
        const double r = cfg.vehicle_radius + cfg.obstacle_margin;
        ObstacleMap map;
        Planner planner;
        Station shot;
        shot.set(0, station(rng.below(3), rng.uniform(3, 20), rng.uniform(1, 10), rng.uniform(-kPi, kPi)));
        PlanInput in{};
        in.speed_share = 1;
        in.have_vehicle = in.have_camera = true;
        in.veh.pos = {rng.uniform(-20, 20), rng.uniform(-20, 20), -rng.uniform(3, 20)};
        in.veh.vel = {rng.gauss(2), rng.gauss(2), rng.gauss(0.5)};
        in.veh.armed = in.veh.guided = 1;
        in.veh.agl = kNaN;
        in.status = rng.below(3) ? DR_TRACK_TRACKING : DR_TRACK_LOST;
        in.pos = {in.veh.pos.x + rng.uniform(-15, 15), in.veh.pos.y + rng.uniform(-15, 15), in.veh.pos.z + rng.uniform(1, 10)};
        in.vel = {rng.gauss(1.5), rng.gauss(1.5), 0};
        in.body_height = 1.75;
        in.pos_var[0] = in.pos_var[2] = 0.05;
        const int kind = rng.below(3);
        for (int i = rng.below(rng.below(3) ? 30 : 600); i > 0; --i) {
            const double a = rng.uniform(-kPi, kPi), d = rng.uniform(0, 8);
            const Vec3 p = kind == 0 ? Vec3{rng.uniform(-8, 8), rng.uniform(-8, 8), rng.uniform(-5, 5)}                        // anywhere
                         : kind == 1 ? Vec3{d * std::cos(a), d * std::sin(a), rng.uniform(-1, 1)}                               // all round
                                     : Vec3{3, rng.uniform(-8, 8), rng.uniform(-4, 4)};                                         // a wall
            map.add(in.veh.pos + p, rng.uniform(0, 0.3), 0, in.veh.pos);
        }
        Task task;
        if (rng.below(2)) {
            task.move = Task::kStation;
            task.station = &shot;
        } else {
            task.move = Task::kPoint;
            task.velocity = {rng.gauss(4), rng.gauss(4), rng.gauss(1)};
            task.goal = in.veh.pos + 3.0 * task.velocity;
            task.via = {task.goal.x, task.goal.y};
        }
        for (int step = 0; step < 10; ++step) {
            const double t = 0.05 * step;
            in.veh.t = t;
            in.veh.roll = rng.gauss(0.2), in.veh.pitch = rng.gauss(0.2), in.veh.yaw = rng.uniform(-kPi, kPi);
            in.cam.pos = in.veh.pos, in.cam.az = in.veh.yaw, in.cam.el = -0.3;
            in.cam.set_axes();
            for (int s = 0; s < 4; ++s)
                if (rng.below(2)) map.heard(s, t);
            const dr_command c = planner.step(in, task, map, cfg, t, 0.05);
            REQUIRE(c.valid == 1);
            const Vec2 v{c.vel.x, c.vel.y};
            for (double x : {v.x, v.y, c.vel.z, c.yaw_rate, c.cam_elevation}) REQUIRE(std::isfinite(x));
            CHECK(norm(v) <= l.max_speed_xy * (1 + 1e-6));
            double worst = -kInf;
            bool above_too_close = false, below_too_close = false, above_near = false, below_near = false;
            map.each([&](const Obstacle& o) {
                if (in.tracked() && std::hypot(o.pos.x - in.pos.x, o.pos.y - in.pos.y) < 0.7 + o.radius && o.pos.z < in.pos.z + 0.5 && o.pos.z > in.pos.z - 2.45) return;
                const Vec2 to{o.pos.x - in.veh.pos.x, o.pos.y - in.veh.pos.y};
                const double far = norm(to), above = in.veh.pos.z - o.pos.z, need = r + o.radius;
                if (std::fabs(above) < need && far >= std::fabs(above) && far > 0.05) {
                    const double room = far - need, a = cfg.obstacle_brake, s = cfg.obstacle_react, closing = dot((1 / far) * to, v);
                    worst = std::max(worst, closing - (room <= 0 ? 0.0 : -a * s + std::sqrt(a * a * s * s + 2 * a * room)));
                    ++beside;
                } else if (std::fabs(above) < need) {
                    (above > 0 ? above_near : below_near) = true;
                    if (norm(o.pos - in.veh.pos) < need) (above > 0 ? above_too_close : below_too_close) = true;
                }
            });
            CHECK(worst <= 1e-5);
            active += worst > -1e-3;
            if (above_too_close && !below_near) CHECK(-c.vel.z <= 1e-6);
            if (below_too_close && !above_near) CHECK(-c.vel.z >= -1e-6);
            under += above_too_close + below_too_close;
            in.veh.vel = {0.8 * in.veh.vel.x + 0.2 * v.x, 0.8 * in.veh.vel.y + 0.2 * v.y, 0.8 * in.veh.vel.z + 0.2 * c.vel.z};
            in.veh.pos = in.veh.pos + 0.05 * in.veh.vel;
        }
    }
    MESSAGE(beside << " obstacles beside the vehicle, the filter at its limit in " << active << " steps; " << under << " close above or below");
    CHECK(active > kRuns);
    CHECK(under > kRuns);
}

namespace {

// Trunks and poles in a plane, a vehicle that answers late, sensors that report late, and the whole core in between.
struct Woods {
    struct Trunk { double x, y, r; };
    dr_config cfg;
    dr_core* core;
    Rng rng;
    std::vector<Trunk> trunks;
    Vec3 pos{0, 0, -3}, vel{0, 0, 0}, acc{0, 0, 0};
    dr_command cmd{};
    double t = 0, clearance = 1e9, reach;
    int events[6] = {};

    Woods(int vehicle, unsigned long seed, double reach_) : cfg(dr_vehicle_config(vehicle)), core(nullptr), rng(seed), reach(reach_) {
        if (vehicle == DR_VEHICLE_L) pos.z = -6;
        cfg.sense_range = reach;
        cfg.scan_range = 0;
        core = dr_core_create(&cfg);
    }
    ~Woods() { dr_core_destroy(core); }
    Woods(const Woods&) = delete;
    Woods& operator=(const Woods&) = delete;

    double gap(Vec3 p) const {
        double least = 1e9;
        for (const Trunk& k : trunks) least = std::min(least, std::hypot(k.x - p.x, k.y - p.y) - k.r);
        return least;
    }
    void look_around() {    // what the ring sees now arrives 0.1 s later; see tick()
        seen.clear();
        for (const Trunk& k : trunks) {
            const double dx = k.x - pos.x, dy = k.y - pos.y, d = std::hypot(dx, dy), far = d - k.r;
            if (far > reach || rng.below(20) == 0) continue;
            for (double z : {-1.0, 0.0, 1.0}) seen.push_back({{pos.x + dx * far / d + rng.gauss(0.03), pos.y + dy * far / d + rng.gauss(0.03), pos.z + z}, 0.1});
        }
        seen_t = t;
    }
    std::vector<dr_obstacle> seen;
    double seen_t = 0;
    int ticks = 0;

    void tick() {           // 10 ms
        constexpr double dt = 0.01, lag = 0.2;
        t += dt;
        const double limit = cfg.obstacle_brake == 1.9 ? 3.5 : 4.0, jerk = 15;
        Vec3 want = (1 / lag) * ((cmd.valid ? cmd.vel : Vec3{0, 0, 0}) - vel);
        if (std::hypot(want.x, want.y) > limit) want = (limit / std::hypot(want.x, want.y)) * want;
        Vec3 change = want - acc;
        if (norm(change) > jerk * dt) change = (jerk * dt / norm(change)) * change;
        acc = acc + change;
        vel = vel + dt * acc;
        pos = pos + dt * vel;
        clearance = std::min(clearance, gap(pos));
        ++ticks;
        if (ticks % 2 == 0) {
            const dr_vehicle_state s{t, pos, vel, acc.y / 9.81, -acc.x / 9.81, 0, -pos.z, 1, 1};
            const dr_camera_attitude a{t, -0.3, 0, kNaN};
            dr_core_set_vehicle(core, &s);
            dr_core_set_camera(core, &a);
        }
        if (ticks % 10 == 0) {
            if (ticks > 10) dr_core_obstacles(core, 0, DR_FRAME_NED, seen_t, seen.data(), static_cast<int>(seen.size()));
            look_around();
        }
        if (ticks % 5 == 0) {
            cmd = dr_core_step(core, t);
            for (int i = 0; i < 6; ++i) events[i] += cmd.events >> i & 1;
        }
    }
};

}  // namespace

TEST_CASE("random woods: no collision, and most ways lead to the goal") {
#ifdef DRAGON_SLOW_BUILD
    constexpr int kWoods = 6;
#else
    constexpr int kWoods = 60;
#endif
    int arrived = 0, flights = 0;
    double least = 1e9;
    for (int run = 0; run < kWoods; ++run) {
        const bool large = run % 2;
        Woods w(large ? DR_VEHICLE_L : DR_VEHICLE_S, 100 + static_cast<unsigned long>(run), large ? 6.0 : run % 4 ? 2.5 : 3.5);
        const double r = w.cfg.vehicle_radius + w.cfg.obstacle_margin, size = large ? 40 : 20;
        const Vec3 goal{size, w.rng.uniform(-5, 5), w.pos.z};
        for (int i = 0; i < (large ? 14 : 16); ++i) {
            const Woods::Trunk k{w.rng.uniform(0, size), w.rng.uniform(-size / 2, size / 2), w.rng.uniform(0.05, 0.6)};
            if (std::hypot(k.x, k.y) < r + 1.5 || std::hypot(k.x - goal.x, k.y - goal.y) < r + 1.5) continue;
            w.trunks.push_back(k);
        }
        dr_plan_item item{};
        item.kind = DR_ITEM_PATH;
        item.path_count = 1;
        item.speed = large ? 8 : 4;
        item.aim = DR_AIM_AHEAD;
        REQUIRE(dr_core_set_plan(w.core, &item, 1, &goal, 1) == 0);
        dr_core_plan_start(w.core, 0);
        while (w.t < 90 && w.events[1] == 0) w.tick();
        const double left = norm(w.pos - goal);
        INFO("run ", run, " clearance ", w.clearance, " left ", left);
        CHECK(w.clearance > w.cfg.vehicle_radius + 0.3);
        arrived += w.events[1] == 1 && std::hypot(w.pos.x - goal.x, w.pos.y - goal.y) < 1.0;
        ++flights;
        least = std::min(least, w.clearance - w.cfg.vehicle_radius);
    }
    MESSAGE(arrived << " of " << flights << " flights reached the goal; smallest gap between propellers and trunks " << least << " m");
    CHECK(arrived >= flights * 9 / 10);
}
