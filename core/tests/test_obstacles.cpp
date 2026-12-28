#include "doctest.h"

#include <algorithm>
#include <array>
#include <map>

#include "planner.hpp"
#include "rig.hpp"

using namespace dragon;

// ------------------------------------------------------------------------------------------------ speed cap

namespace {

// A planner that wants to fly north as fast as it can.  Its vehicle answers after 0.3 s and leans for it, on top of what the wind asks for.
struct Sprinter {
    dr_config cfg;
    Planner planner;
    ObstacleMap map;
    Vec3 pos{0, 0, -10}, vel{0, 0, 0};
    double t = 0, roll = 0, pitch = 0, look = 0, lift = 0, agl = kNaN;      // look, lift: azimuth and elevation of the camera
    double nose = 0;                    // its attitude: pitch, and what the acceleration adds
    bool stiff = false;                 // it does not lean for it, or does not say so
    dr_command cmd{};

    explicit Sprinter(int vehicle) : cfg(dr_vehicle_config(vehicle)) { cfg.limits.max_radius_from_home = 1e4, cfg.limits.max_height = 100; }
    // Scanner and camera together: the one sees its plane from afar, the other what is above it and below, and that may come closer.
    double both() const { return std::min(cap(cfg.scan_range), stopping_speed(cfg.depth_range - cfg.vehicle_radius - 0.5 * cfg.obstacle_margin, cfg.obstacle_brake, cfg.obstacle_react)); }
    double cap(double reach) const { return std::min(cfg.limits.max_speed_xy, stopping_speed(reach - cfg.vehicle_radius - cfg.obstacle_margin, cfg.obstacle_brake, cfg.obstacle_react)); }
    void step(Vec3 want = {99, 0, 0}) {
        constexpr double dt = 0.05;
        t += dt;
        PlanInput in{};
        in.status = DR_TRACK_IDLE;
        in.speed_share = 1;
        in.have_vehicle = in.have_camera = true;
        const Vec3 push = (stiff ? 0 : 1 / (0.3 * 9.81)) * (cmd.vel - vel);
        nose = pitch - std::atan(push.x);
        in.veh = {t, pos, vel, roll + std::atan(push.y), nose, 0, agl, 1, 1};
        in.cam.pos = pos;
        in.cam.az = look, in.cam.el = lift;
        in.cam.set_axes();
        Task task;
        task.move = Task::kPoint;
        task.velocity = want;
        task.goal = pos + 100.0 * want;
        task.via = {task.goal.x, task.goal.y};
        cmd = planner.step(in, task, map, cfg, t, dt);
        vel = vel + (dt / 0.3) * (cmd.vel - vel);
        pos = pos + dt * vel;
    }
    double speed_after(double seconds, std::initializer_list<int> alive, Vec3 want = {99, 0, 0}) {
        for (int i = 0; i < seconds * 20; ++i) {
            for (int source : alive) map.heard(source, t);
            step(want);
        }
        return std::hypot(cmd.vel.x, cmd.vel.y);
    }
    // Averaged over some nods, and the largest of all.
    double average(double seconds, std::initializer_list<int> alive, double* most = nullptr) {
        double sum = 0;
        for (int i = 0; i < seconds * 20; ++i) {
            const double v = speed_after(0.05, alive);
            sum += v / (seconds * 20);
            if (most) *most = std::max(*most, v);
        }
        return sum;
    }
};

}  // namespace

TEST_CASE("the vehicle flies no faster than it can stop within the reach of its sensors") {
    // Distance to stop = v * react + v^2 / (2 * brake), with the figures of the preset from the flight-controller simulator.
    // The scanner by day and in dim light, the phone's depth, the ring by day and in dim light.
    struct { int source; double reach; } cases[] = {{3, 6.0}, {3, 10.0}, {1, 4.0}, {0, 0.3}, {0, 0.8}};
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) for (const auto& c : cases) {
        INFO("vehicle ", vehicle, " source ", c.source, " reach ", c.reach);
        Sprinter s(vehicle);
        const double brake = s.cfg.obstacle_brake, react = s.cfg.obstacle_react, room = c.reach - s.cfg.vehicle_radius - s.cfg.obstacle_margin;
        const double cap = stopping_speed(room, brake, react);
        if (room > 0) CHECK(cap * react + cap * cap / (2 * brake) == doctest::Approx(room));
        CHECK((cap > 0) == (c.source != 0));        // the ring sees less far than the vehicle keeps clear of things
        CHECK(s.cfg.sense_range == 0);
        if (c.source == 1) CHECK(s.cfg.depth_range == c.reach);
        if (c.source == 3 && c.reach < 10) CHECK(s.cfg.scan_range == c.reach);
        s.cfg.scan_range = c.source == 3 ? c.reach : 0;
        s.cfg.sense_range = c.source == 0 ? c.reach : 0;
        s.cfg.limits.max_speed_xy = 12;
        s.speed_after(10, {c.source});
        CHECK((s.cmd.limit_flags & DR_LIM_OBSTACLE) != 0);
        if (c.source != 3) {
            CHECK(s.speed_after(0.05, {c.source}) == doctest::Approx(cap).epsilon(0.002));
            CHECK(s.planner.route().blind == (cap == 0));
            continue;
        }
        // With the scanner alone it nods, and on average it is a little slower than what it could stop from.
        double most = 0;
        const double v = s.average(9, {3}, &most), expected = s.planner.cruise({1, 0}, false, s.map, s.cfg, s.t);
        CHECK(expected > 0.5 * cap);
        CHECK(expected < cap);
        CHECK(v > 0.85 * expected);
        CHECK(v < 1.02 * cap);
        CHECK(most < cap + 1.0);
        CHECK_FALSE(s.planner.route().blind);
    }
}

TEST_CASE("on the scanner alone the vehicle flies evenly: the next look comes before the last one is used up") {
    // Uphill as well: a climb does not cost it what it has seen above.
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) for (double lean : {-5.0, -2.0, 0.0, 2.0, 4.0}) for (double climb : {0.0, 0.3}) {
        INFO("vehicle ", vehicle, " lean ", lean, " climb ", climb);
        Sprinter s(vehicle);
        s.pitch = deg(lean);
        const Vec3 way{99, 0, -climb};
        s.speed_after(12, {3}, way);
        const double cruise = s.planner.cruise({1, 0}, false, s.map, s.cfg, s.t);
        double least = kInf, sum = 0;
        for (int i = 0; i < 30 * 20; ++i) {
            const double v = s.speed_after(0.05, {3}, way) * (s.cmd.vel.x < 0 ? -1 : 1);
            least = std::min(least, v), sum += v / (30 * 20);
        }
        CHECK(sum > 0.85 * cruise);
        CHECK(least > 0.2 * cruise);
    }
}

TEST_CASE("the reach that counts is that of the sensors that look there and still report") {
    Sprinter s(DR_VEHICLE_S);
    s.cfg.limits.max_speed_xy = 12;
    CHECK(s.speed_after(8, {}) == 0);                                          // no sensor has ever reported: nothing is known
    CHECK((s.cmd.limit_flags & DR_LIM_OBSTACLE) != 0);
    s.cfg.careful = 0;                                                          // declared free by the owner
    for (std::initializer_list<int> alive : {std::initializer_list<int>{}, {0, 1, 3}}) CHECK(s.speed_after(8, alive) == doctest::Approx(12).epsilon(0.001));
    s.cfg.careful = 1;
    CHECK(s.speed_after(8, {1}) == doctest::Approx(s.cap(4)).epsilon(0.002));
    CHECK(s.speed_after(8, {0, 1, 3}) == doctest::Approx(s.both()).epsilon(0.002));     // no need to nod
    CHECK(s.both() > s.cap(4) + 0.2);
    CHECK(s.both() < s.cap(6));
    s.look = deg(24);
    CHECK(s.speed_after(8, {1}) == doctest::Approx(s.cap(4)).epsilon(0.002));
    s.look = deg(26);                                                           // the camera looks past it
    CHECK(s.speed_after(8, {1}) == 0);
    CHECK(s.speed_after(8, {3}) > 1);                                           // the scanner looks everywhere
}

TEST_CASE("what ends or hangs at the vehicle's own height is seen in time, however the wind makes it lean") {
    // The scanner sees one plane, above the rest of the vehicle, whose beam rises by up to 2 degrees.  Across the way, 12 m ahead,
    // something stands that ends at the vehicle's height, or hangs down to it.  `lean`: nose up for the wind from behind.
    double least = kInf;
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) for (double lean : {-9.0, -6.0, -3.0, 0.0, 3.0, 5.0}) for (bool hangs : {false, true})
        for (double edge : {-0.12, -0.05, 0.0, 0.05, 0.12, 0.3}) for (double rise : {0.5, 2.0}) {
            INFO("vehicle ", vehicle, " lean ", lean, " hangs ", hangs, " edge ", edge, " beam ", rise);
            const double low = vehicle ? 0.13 : 0.12, plane = vehicle ? 0.11 : 0.09, first = 12, height = vehicle ? 5 : 3;
            const double bottom = hangs ? height + edge : 0, top = hangs ? height + edge + 1 : height + edge;
            if (bottom > height + plane || top < height - low) continue;    // out of the vehicle's way
            Sprinter s(vehicle);
            s.pos.z = -height;
            s.agl = height;
            s.pitch = deg(lean);
            double gap = kInf, far = 0;
            for (int i = 0; i < 30 * 20 && s.pos.x < first + 2; ++i) {
                const double d = first - s.pos.x, up = -s.pos.z + plane + d * (std::tan(s.nose) + std::tan(deg(rise)));
                if (i % 2 == 0) {                                           // ten turns a second
                    if (d > 0 && d < s.cfg.scan_range && up > bottom && up < top)
                        for (double y = -3; y <= 3; y += 0.5) s.map.add({first, y, -up}, 0.1, s.t, s.pos);
                    s.map.heard(3, s.t);
                }
                s.step();
                const double beside = std::hypot(first - s.pos.x, std::max(std::fabs(s.pos.y) - 3, 0.0)) - s.cfg.vehicle_radius;
                const double over = std::max({-s.pos.z - low - top, bottom - (-s.pos.z + plane), 0.0});
                gap = std::min(gap, std::hypot(std::max(beside, 0.0), over));
                far = std::max(far, s.pos.x);
            }
            CHECK(gap > 0.3);
            CHECK(far > 5);         // and it does fly up to there, rather than wait where it is
            least = std::min(least, gap);
        }
    MESSAGE("smallest gap " << least << " m");
}

TEST_CASE("where the wind is too strong for a nod the vehicle holds, unless the camera or its own way will do") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) for (double lean : {-20.0, 13.0}) {
        INFO("vehicle ", vehicle, " lean ", lean);
        Sprinter s(vehicle);
        s.pitch = deg(lean);
        CHECK(s.speed_after(10, {3}) == 0);
        CHECK(s.planner.route().blind);
        CHECK(norm(s.vel) < 1e-3);
        CHECK(s.planner.cruise({1, 0}, false, s.map, s.cfg, s.t) == 0);
        CHECK(s.planner.cruise({1, 0}, true, s.map, s.cfg, s.t) == 0);
        // The plane that goes down ahead sees the ground soon, the one that goes up looks as far as ever.
        const double seen = lean < 0 ? s.cap((s.cfg.vehicle_radius + s.cfg.obstacle_margin) / std::tan(deg(-lean))) : s.both();
        CHECK(s.speed_after(5, {1, 3}) == doctest::Approx(std::max(std::min(seen, s.both()), s.cap(4))).epsilon(0.002));
        CHECK(s.planner.cruise({1, 0}, true, s.map, s.cfg, s.t) == doctest::Approx(s.cmd.vel.x).epsilon(0.002));
    }
}

TEST_CASE("a nod leads nowhere by itself, and there is none where it is not needed") {
    const auto swing = [](Sprinter& s, double seconds, std::initializer_list<int> alive, Vec3 want) {
        double lo = kInf, hi = -kInf;
        for (int i = 0; i < seconds * 20; ++i) s.speed_after(0.05, alive, want), lo = std::min(lo, s.cmd.vel.x), hi = std::max(hi, s.cmd.vel.x);
        return hi - lo;
    };
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO("vehicle ", vehicle);
        Sprinter s(vehicle);
        // The scan plane goes up ahead by 4 degrees: it has to nod for a slow flight as well as for a fast one.
        s.pitch = deg(4);
        double least = 0, most = 0;
        for (int i = 0; i < 12 * 20; ++i) s.speed_after(0.05, {3}), least = std::min(least, s.pos.x);
        CHECK(s.pos.x > 12);
        CHECK(least > -0.5);        // before it knows the way it may sway back a little
        CHECK(swing(s, 6, {3}, {1, 0, 0}) > 0.4);
        // A look that never succeeds: it nods, but stays where it is.
        Sprinter stiff(vehicle);
        stiff.pitch = deg(4);
        stiff.stiff = true;
        for (int i = 0; i < 30 * 20; ++i) {
            stiff.speed_after(0.05, {3});
            least = std::min(least, stiff.pos.x), most = std::max(most, stiff.pos.x);
        }
        CHECK(most - least > 0.2);
        CHECK(most - least < 1.2);
        CHECK(std::fabs(stiff.pos.x) < 1);
        // No nod while it holds, in open field, where the camera looks, and with room to spare in calm air.
        Sprinter still(vehicle);
        still.pitch = deg(4);
        CHECK(swing(still, 10, {3}, {0, 0, 0}) < 1e-9);
        still.speed_after(8, {1, 3}, {1, 0, 0});
        CHECK(swing(still, 6, {1, 3}, {1, 0, 0}) < 1e-6);
        still.cfg.careful = 0;
        still.speed_after(8, {3}, {1, 0, 0});
        CHECK(swing(still, 6, {3}, {1, 0, 0}) < 1e-6);
    }
}

TEST_CASE("a jump of the autopilot's position does not carry over what the scanner has looked at") {
    Sprinter s(DR_VEHICLE_L);
    CHECK(s.average(12, {3}) > 1);
    while (s.planner.route().blind) s.speed_after(0.05, {3});
    s.planner.rebase();
    s.speed_after(0.05, {3});
    CHECK(s.planner.route().blind);
}

TEST_CASE("on its way down the vehicle passes over what it does not see with room to spare") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO("vehicle ", vehicle);
        Sprinter s(vehicle);
        s.cfg.careful = 0;
        s.speed_after(8, {}, {0, 0, 9});
        CHECK(s.cmd.vel.z == doctest::Approx(s.cfg.limits.max_speed_down).epsilon(0.001));
        s.cfg.careful = 1;
        s.speed_after(8, {3}, {0, 0, 9});
        CHECK(s.cmd.vel.z == doctest::Approx(0.5).epsilon(0.001));      // straight down: only the rangefinder looks there
        CHECK((s.cmd.limit_flags & DR_LIM_CAREFUL_SINK) != 0);
        CHECK((s.cmd.limit_flags & DR_LIM_OBSTACLE) == 0);              // that would mean that something is in its way
        // On the way: the slope of the scan plane leaves half a metre between the propellers and what comes into view at full range.
        for (double nose_up : {-20.0, -12.0, -5.0, 0.0, 5.0}) {
            INFO("nose up ", nose_up);
            Sprinter down(vehicle);
            down.pitch = deg(nose_up);
            down.pos.z = -30;
            const auto slope = [&](double lift) {
                down.lift = lift;
                down.speed_after(8, {1, 3}, {9, 0, 9});
                double on = 0, sunk = 0;
                constexpr int kSteps = 72 * 20;     // 48 nods: where in a nod the average begins must not matter
                for (int i = 0; i < kSteps; ++i) on += down.speed_after(0.05, {1, 3}, {9, 0, 9}), sunk += down.cmd.vel.z;
                CHECK(on / kSteps > (nose_up < -15 && lift > 0 ? 0.7 : 0.9));     // so steep a plane does not look at the way ahead
                return sunk / on;
            };
            // The camera sees the way ahead, not what is below it; then a little of that as well.
            const double alone = slope(deg(10)), seen = clamp(std::tan(deg(-nose_up)) - (down.cfg.vehicle_radius + 0.5) / 6, 0, 0.3);
            if (nose_up > -15) CHECK(alone < seen + 0.002);     // no steeper than it sees ...
            if (nose_up > -15) CHECK(alone > seen - 0.02);      // ... and not much flatter
            const double both = slope(0);
            CHECK(both > 0.2);
            CHECK(both < 0.31);
        }
    }
}

TEST_CASE("what the vehicle cannot stop before any more it does not sink on to") {
    for (bool late : {false, true}) {
        Sprinter s(DR_VEHICLE_L);
        s.cfg.scan_range = 10;
        s.pitch = deg(-14);
        const double v = s.speed_after(8, {1, 3}, {9, 0, 1.4});
        CHECK(v > 1.4);
        CHECK(s.cmd.vel.z > 0.2);
        // The top of a hedge comes into view 1.5 m below: 2 m ahead, or so far that there is room to stop.
        for (double y : {-0.5, 0.0, 0.5}) s.map.add(s.pos + Vec3{late ? 2.0 : 8.0, y, 1.5}, 0.1, s.t, s.pos);
        s.step({9, 0, 1.4});
        CHECK((s.cmd.vel.z <= 0) == late);
    }
}

TEST_CASE("without sight the vehicle holds and says why, but it may still climb") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        Sprinter s(vehicle);
        s.speed_after(4, {3});
        CHECK(s.average(6, {3}) > 1);
        CHECK(s.speed_after(0.5, {}) > 0.3);     // it brakes, not at once
        CHECK(s.speed_after(2.5, {}) == 0);
        CHECK((s.cmd.limit_flags & DR_LIM_OBSTACLE) != 0);
        CHECK(s.planner.route().blind);
        CHECK_FALSE(s.planner.route().blocked);
        CHECK(s.speed_after(4, {}, {0, 0, -9}) == 0);
        CHECK(s.cmd.vel.z == doctest::Approx(-s.cfg.limits.max_speed_up).epsilon(0.01));    // nothing ever looks up: the ceiling limits that
        s.speed_after(4, {3});
        CHECK(s.average(6, {3}) > 1.5);
    }
}

TEST_CASE("where the vehicle has been it may go without seeing the way, slowly") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (double wind : {0.0, 25.0}) {
            INFO("vehicle ", vehicle, " leans against a wind from the north by ", wind);
            Sprinter s(vehicle);
            const auto fly = [&](double seconds, std::initializer_list<int> alive, Vec3 want) {
                for (int i = 0; i < seconds * 20; ++i) {
                    s.speed_after(0.05, alive, want);
                    s.map.flown.visit(s.pos, 2.5 * s.cfg.vehicle_radius, false);
                }
                return -s.vel.x;
            };
            fly(17, {3}, {9, 0, 0});
            const double out = s.pos.x;
            CHECK(out > 20);
            fly(3, {3}, {0, 0, 0});
            s.pitch = deg(-wind);                       // on the way back, to the south, the wind comes from behind: the scan plane goes up ahead
            const double back = fly(5, {3}, {-9, 0, 0});
            CHECK(back == doctest::Approx(2).epsilon(0.01));                        // no need to nod there
            CHECK(fly(4, {}, {-9, 0, 0}) == doctest::Approx(1).epsilon(0.01));      // no sensor at all
            CHECK(fly(60, {}, {-9, 0, 0}) == doctest::Approx(0).epsilon(0.001));    // not beyond the place where it began
            CHECK(s.pos.x > -0.8);
            CHECK(s.pos.x < 0.8);
            CHECK(fly(4, {}, {0, 9, 0}) == doctest::Approx(0).epsilon(0.001));      // nor to the side
            CHECK(std::fabs(s.pos.y) < 0.8);
        }
    }
}

// ----------------------------------------------------------------------------------- places the vehicle has been to

TEST_CASE("the way back along the places flown is the shortest that is known, and leaves them where straight on is faster") {
    static Flown f;             // too large for the stack of some systems
    f.clear();
    const auto nothing = [](Vec3) { return kFar; };
    CHECK(f.plan(nothing, 2.0) == kFar);
    // North 30 m, round a square of 10 m that ends where it began, then east 20 m.
    std::vector<Vec3> corner{{0, 0, -3}, {30, 0, -3}, {40, 0, -3}, {40, 10, -3}, {30, 10, -3}, {30, 0, -3}, {30, -20, -3}};
    for (size_t i = 0; i + 1 < corner.size(); ++i) {
        const Vec3 leg = corner[i + 1] - corner[i];
        for (double s = 0; s < norm(leg); s += 0.05) f.visit(corner[i] + (s / norm(leg)) * leg, 0.5, false);
    }
    f.visit(corner.back(), 0.5, false);
    static Vec3 way[512];
    const auto home = [](Vec3 p) { return std::hypot(p.x, p.y) / 0.01; };       // seconds straight on from p: hardly any speed
    CHECK(f.plan(home, 2.0) == doctest::Approx(25).epsilon(0.1));               // 20 m + 30 m, not round the square
    const int n = f.route(way, 512);
    REQUIRE(n > 20);
    CHECK(norm(way[n - 1] - corner[0]) < 0.6);
    for (int i = 0; i < n; ++i) {
        CHECK(std::min(std::fabs(way[i].y), std::fabs(way[i].x - 30)) < 0.6);
        CHECK(norm(way[i] - (i ? way[i - 1] : corner.back())) < 2.0);
        CHECK(way[i].x < 30.6);
    }
    CHECK(f.route(way, 7) == 7);
    // Straight on to a place beside the way at a good speed: it leaves the way flown there.
    const auto beside = [](Vec3 p) { return std::hypot(p.x - 15, p.y - 4) / (p.y > -1 ? 1.0 : 0.01); };
    CHECK(f.plan(beside, 2.0) < 10 + 15 / 2.0 + 4 + 1);
    const int m = f.route(way, 512);
    REQUIRE(m > 5);
    CHECK(way[m - 1].x < 20);
    CHECK(way[m - 1].x > 12);
    // The direct way is the fastest: no way at all along the places.
    CHECK(f.plan([&](Vec3 p) { return norm(p - corner[0]) / 3.0; }, 2.0) == doctest::Approx(norm(corner.back() - corner[0]) / 3).epsilon(0.02));
    CHECK(f.route(way, 512) == 0);

    // How far it may go along them, from a place between two of them.
    CHECK(f.reach({30.2, -12, -3}, {0, 1, 0}) >= 7.0);
    CHECK(f.reach({30, -17, -3}, {0, -1, 0}) == doctest::Approx(3).epsilon(0.15));     // up to its end, not beyond
    CHECK(f.reach({30, -12, -3}, {1, 0, 0}) < 0.8);
    CHECK(f.reach({30, -12, -3}, {0, std::cos(0.5), -std::sin(0.5)}) < 1.5);            // not up from it
    CHECK(f.reach({30, -12, -5}, {0, 1, 0}) == 0);
    CHECK(f.reach({15, 3, -3}, {1, 0, 0}) == 0);
    // A reset of the autopilot's position takes them along; a jump that it did not announce leaves no way across.
    f.rebase({30, -12, -3}, {5, 6, 1}, kPi / 2);
    CHECK(f.reach({35, -6, -2}, {-1, 0, 0}) >= 7.0);
    f.visit({500, 0, -2}, 0.5, false);
    f.visit({500.5, 0, -2}, 0.5, false);
    CHECK(f.plan(home, 2.0) > 4e4);
}

TEST_CASE("on its way back the vehicle leaves its own way only at places that it knew before") {
    static Flown f;
    f.clear();
    const auto fly = [&](Vec3 a, Vec3 b, bool returning) {
        for (double s = 0; s <= 1; s += 0.05 / norm(b - a)) f.visit(a + s * (b - a), 0.5, returning);
    };
    static Vec3 way[512];
    const auto on = [](Vec3 p) { return (30 - p.x) / 0.03; };       // seconds straight on: to the north, with hardly any speed
    fly({0, 0, -3}, {0, 10, -3}, false);
    fly({0, 10, -3}, {2, 10, -3}, false);
    fly({2, 10, -3}, {0, 5, -3}, false);
    // Back: 8 m to the north into a dead end and out again to the west.  The place nearest to the goal is the end of the dead end.
    fly({0, 5, -3}, {8, 5, -3}, true);
    fly({8, 5, -3}, {0, 5, -3}, true);
    fly({0, 5, -3}, {0, 0, -3}, true);
    CHECK(f.plan(on, 2.0) == doctest::Approx(on({2, 10, -3}) + 6).epsilon(0.02));
    int n = f.route(way, 512);
    REQUIRE(n > 5);
    CHECK(norm(way[n - 1] - Vec3{2, 10, -3}) < 0.6);
    // On the next way back it is a place like the others.
    fly({0, 0, -3}, {0, 1, -3}, false);
    fly({0, 1, -3}, {0, 0, -3}, true);
    CHECK(f.plan(on, 2.0) == doctest::Approx(on({8, 5, -3}) + 6.5).epsilon(0.02));
    n = f.route(way, 512);
    REQUIRE(n > 5);
    CHECK(norm(way[n - 1] - Vec3{8, 5, -3}) < 0.6);
}

TEST_CASE("the memory of the places flown is bounded, and stays right when it is full") {
    static Flown f;
    f.clear();
    static Vec3 way[512];
    Rng rng(45);
    Vec3 p{0, 0, -5}, v{1, 0, 0};
    std::vector<Vec3> path;
    for (int i = 0; i < 60000; ++i) {           // 3 km in long bends, some of it more than once
        v = v + Vec3{rng.gauss(0.08), rng.gauss(0.08), rng.gauss(0.02)} - Vec3{1e-4 * p.x, 1e-4 * p.y, 1e-3 * (p.z + 5)};
        v = (1 / norm(v)) * v;
        p = p + 0.05 * v;
        path.push_back(p);
        f.visit(p, 0.5, false);
        if (i % 2000 != 1999) continue;
        // To the place where it was 30 m ago: never longer than back along that way, never shorter than the straight line.
        const Vec3 goal = path[path.size() - 600];
        const double time = f.plan([&](Vec3 q) { return norm(q - goal) < 0.45 ? 0.0 : kFar; }, 1.0);
        CHECK(time < 30 * 1.1 + 1);
        CHECK(time > norm(goal - p) - 1.0);
        const int n = f.route(way, 512);
        for (int k = 0; k < n; ++k) CHECK(norm(way[k] - (k ? way[k - 1] : p)) < 2.0);
        if (n > 0) CHECK(norm(way[n - 1] - goal) < 0.5);
    }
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

TEST_CASE("what a look of the scanner has shown is remembered as long as the look counts") {
    // The top of a hedge comes into the scan plane for as long as a nod lasts.  Somebody who walks by looks the same.
    for (int careful : {1, 0}) {
        INFO("careful ", careful);
        Eye e;
        dr_config cfg = dr_default_config();
        cfg.careful = careful;
        dr_core_set_config(e.core, &cfg);
        const dr_obstacle hedge{{4, 0, -2.9}, 0.1};
        const auto seen_after = [&](double from, double seconds) {
            for (int i = 0; i <= 3; ++i) {
                e.at(from + 0.1 * i);
                dr_core_obstacles(e.core, 3, DR_FRAME_NED, e.veh.t, &hedge, 1);
            }
            for (double t = from + 0.35; t < from + 0.3 + seconds; t += 0.05) e.at(t);
            return e.count() == 1;
        };
        CHECK(seen_after(0, 2.9));
        CHECK(seen_after(20, Planner::kLooked + 0.3) == (careful != 0));
        CHECK_FALSE(seen_after(40, Planner::kLooked + 1));
        cfg.obstacle_memory = 2;        // however short a memory the caller asks for
        dr_core_set_config(e.core, &cfg);
        CHECK(seen_after(60, Planner::kLooked + 0.3) == (careful != 0));
    }
}

TEST_CASE("points in the three frames land in the same place") {
    Rng rng(42);
    for (int i = 0; i < 400; ++i) {
        Eye e;
        e.veh.pos = {rng.uniform(-50, 50), rng.uniform(-50, 50), -1000};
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
        // Right after the lock their distance is known to about a metre only.
        CHECK_FALSE(e.keeps(DR_FRAME_NED, {6.5, 0.2, -1.2}));
        CHECK(e.keeps(DR_FRAME_NED, {7.0, 0.2, -1.2}));
        CHECK(e.keeps(DR_FRAME_NED, {5.0, 0.0, -3.5}));         // a branch above
        for (int i = 1; i <= 60; ++i) {
            e.at(0.05 * i);
            dr_core_frame(e.core, 0.05 * i, &d, 1);
            dr_core_step(e.core, 0.05 * i);
        }
        REQUIRE(dr_core_subject(e.core).pos_sigma < 0.6);
        CHECK(e.keeps(DR_FRAME_NED, {6.5, 0.2, -1.2}));
        CHECK_FALSE(e.keeps(DR_FRAME_NED, {5.2, 0.5, -1.9}));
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
    long beside = 0, active = 0, under = 0, deep = 0, nearer = 0;
#ifdef DRAGON_SLOW_BUILD
    constexpr int kRuns = 400;
#else
    constexpr int kRuns = 4000;
#endif
    for (int run = 0; run < kRuns; ++run) {
        dr_config cfg = dr_vehicle_config(rng.below(2));
        cfg.careful = rng.below(4) != 0;
        cfg.scan_range = rng.uniform(0, 12), cfg.sense_range = rng.uniform(0, 3);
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
        const double free = rng.below(2) ? cfg.vehicle_radius + 0.7 * cfg.obstacle_margin + 0.3 : 0;        // half of the time nothing is very near
        for (int i = rng.below(rng.below(3) ? 30 : 600); i > 0; --i) {
            const double a = rng.uniform(-kPi, kPi), d = rng.uniform(0, 8);
            const Vec3 p = kind == 0 ? Vec3{rng.uniform(-8, 8), rng.uniform(-8, 8), rng.uniform(-5, 5)}                        // anywhere
                         : kind == 1 ? Vec3{d * std::cos(a), d * std::sin(a), rng.uniform(-1, 1)}                               // all round
                                     : Vec3{3, rng.uniform(-8, 8), rng.uniform(-4, 4)};                                         // a wall
            if (std::hypot(p.x, p.y) > free) map.add(in.veh.pos + p, rng.uniform(0, 0.3), 0, in.veh.pos);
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
            // Out of the inner part of the margin it goes at once, away from what is deepest in it.  Only then it may come nearer to something else,
            // and never as near as to that: `depth` is how fast it wants to get away from the deepest, `inside` the worst excess over the law
            // that lets the vehicle stop where the inner part begins.
            double worst = -kInf, depth = 0, inside = -kInf;
            bool above_too_close = false, below_too_close = false, above_near = false, below_near = false;
            const Vec2 flown{in.veh.vel.x, in.veh.vel.y};
            map.each([&](const Obstacle& o) {
                if (in.tracked() && std::hypot(o.pos.x - in.pos.x, o.pos.y - in.pos.y) < 0.7 + std::sqrt(in.pos_var[0]) + o.radius && o.pos.z < in.pos.z + 0.5 && o.pos.z > in.pos.z - 2.45) return;
                const Vec2 to{o.pos.x - in.veh.pos.x, o.pos.y - in.veh.pos.y};
                const double far = norm(to), above = in.veh.pos.z - o.pos.z, need = r + o.radius;
                if (std::fabs(above) < need && far >= std::fabs(above) && far > 0.05) {
                    const double room = far - need, a = cfg.obstacle_brake, s = cfg.obstacle_react, closing = dot((1 / far) * to, v);
                    worst = std::max(worst, closing - (room <= 0 ? 0.0 : -a * s + std::sqrt(a * a * s * s + 2 * a * room)));
                    const double left = room + 0.4 * cfg.obstacle_margin - 0.4 * std::max(dot((1 / far) * to, flown), 0.0);       // the vehicle answers 0.4 s late
                    depth = std::max(depth, std::min(0.5, -left));
                    inside = std::max(inside, closing - (left <= 0 ? -std::min(0.5, -left) : -a * s + std::sqrt(a * a * s * s + 2 * a * (room + 0.4 * cfg.obstacle_margin))));
                    ++beside;
                    const double short_of = far - cfg.vehicle_radius - 0.3, fast = dot((1 / far) * to, flown);     // too late to stop before it
                    if (fast > 0 && fast * 0.4 + fast * fast / (2 * a) > short_of) (above > 0 ? above_near : below_near) = true;
                } else if (std::fabs(above) < need) {
                    (above > 0 ? above_near : below_near) = true;
                    if (norm(o.pos - in.veh.pos) < need) (above > 0 ? above_too_close : below_too_close) = true;
                }
            });
            if (depth <= 0) CHECK(worst <= 1e-5);
            CHECK(inside <= depth + 1e-5);
            active += depth <= 0 && worst > -1e-3;
            deep += depth > 0, nearer += worst > 1e-3;
            if (above_too_close && !below_near) CHECK(-c.vel.z <= 1e-6);
            if (below_too_close && !above_near) CHECK(-c.vel.z >= -1e-6);
            under += above_too_close + below_too_close;
            in.veh.vel = {0.8 * in.veh.vel.x + 0.2 * v.x, 0.8 * in.veh.vel.y + 0.2 * v.y, 0.8 * in.veh.vel.z + 0.2 * c.vel.z};
            in.veh.pos = in.veh.pos + 0.05 * in.veh.vel;
        }
    }
    MESSAGE(beside << " obstacles beside the vehicle, the filter at its limit in " << active << " steps; " << under << " close above or below; " << deep << " steps too near to something, in " << nearer << " of them it comes nearer to something else");
    CHECK(active > kRuns / 4);
    CHECK(deep > kRuns);
    CHECK(nearer > kRuns / 10);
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
        cfg.scan_range = reach;
        cfg.careful_ceiling = 100;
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
    void look_around() {    // what the scanner sees now arrives 0.1 s later; see tick()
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
        const double limit = std::max(2 * cfg.obstacle_brake, 3.0), jerk = 15;      // the preset leaves room for wind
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
            if (ticks > 10) dr_core_obstacles(core, 3, DR_FRAME_NED, seen_t, seen.data(), static_cast<int>(seen.size()));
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
        Woods w(large ? DR_VEHICLE_L : DR_VEHICLE_S, 100 + static_cast<unsigned long>(run), run % 4 > 1 ? 10.0 : 6.0);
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

namespace {

void row(Loop& w, double x0, double y0, double x1, double y1) {     // of trunks that nothing passes, 20 m high
    const int n = static_cast<int>(std::hypot(x1 - x0, y1 - y0) / 0.4);
    for (int i = 0; i <= n; ++i) w.trunks.push_back({x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, 0.05, 20});
}

struct Watched { double least = 1e9, most = 0, top = 0; };

// A person at (10, 0) and the drone in front of them, both among trunks; `more` sets the drone's place and the shot.
Watched watch(Loop& w, const dr_shot& shot, double seconds) {
    w.careful(6);
    w.add({{10, 0, 0}});
    w.face(0);
    w.run(0.5);
    REQUIRE(w.lock(0));
    w.set_shot(shot);
    Watched f;
    for (int i = 0; i < static_cast<int>(100 * seconds); ++i) {
        w.tick();
        f.least = std::min(f.least, w.distance());
        f.most = std::max(f.most, w.distance());
        f.top = std::max(f.top, -w.pos.z);
    }
    return f;
}

}  // namespace

TEST_CASE("a wall behind the vehicle shortens the shot instead of being flown over") {
    Loop w({5.5, 0, -2.5});
    row(w, 3.5, -8, 3.5, 8);
    const Watched f = watch(w, station(DR_AZ_WORLD, 9, 2.5, kPi), 30);
    CHECK(w.clearance > 1.2);
    CHECK(f.top < 3.0);
    CHECK(w.distance() > 4.4);      // the wall is 6.5 m from the person, the vehicle keeps 1.3 m from it
    CHECK(w.distance() < 5.4);
    CHECK((w.cmd.limit_flags & DR_LIM_OBSTACLE) != 0);
    CHECK(w.news.empty());
}

TEST_CASE("when a trunk stands where the shot wants the vehicle, a place next to it will do") {
    Loop w({6.6, 2.4, -2.5});
    w.trunks.push_back({5, 0, 0.3, 20});
    const Watched f = watch(w, station(DR_AZ_WORLD, 5, 2.5, kPi), 30);
    CHECK(w.clearance > 1.2);
    CHECK(f.top < 3.0);
    CHECK(f.least > 3.0);
    CHECK(std::hypot(w.pos.x - 5, w.pos.y) < 2.6);
    CHECK(norm(w.vel) < 0.1);
    CHECK(w.news.empty());
}

// Held by what is behind it, or by what it cannot see there, the vehicle does not get out of the way of somebody who walks at it.
// Then it must at least not go on down to the height of the shot, on to them.
TEST_CASE("the vehicle does not come down on a person who walks under it") {
    for (const int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (const bool wall : {false, true}) {
            CAPTURE(vehicle);
            CAPTURE(wall);
            const bool large = vehicle == DR_VEHICLE_L;
            const double far = large ? 22 : 8, high = large ? 15 : 7, low = large ? 5 : 2.5;
            Loop f({0, 0, -high}, vehicle);
            f.add({{far, 0, 0}});
            f.face(0);
            f.set_shot(station(DR_AZ_FREE, large ? 14 : 5, low, 0));
            f.lock(0);
            f.careful(6);
            if (wall)
                for (double y = -30; y <= 30; y += 0.5) f.trunks.push_back({large ? -3.0 : -2.0, y, 0.2, 100});
            f.people[0].vel = {-1, 0, 0};
            f.run(3);
            f.silent = !wall;
            const double circle = f.cfg.limits.min_distance;
            double entered = 0, lowest = 100, nearest = 100;
            for (int i = 0; i < 100 * static_cast<int>(far + 4); ++i) {
                f.tick();
                nearest = std::min(nearest, f.distance());
                if (f.distance() < 0.1 * circle) f.people[0].vel = {1, 0, 0};       // and back
                if (f.distance() > 0.95 * circle) continue;
                if (entered == 0) entered = -f.pos.z;
                lowest = std::min(lowest, -f.pos.z);
            }
            CHECK(nearest < 0.4 * circle);              // it does happen
            CHECK(entered > low + 0.5);                 // on its way down
            CHECK(lowest > entered - 0.5 * f.cfg.limits.max_speed_down);    // it needs that long to stop
            f.run(15);
            f.people[0].vel = {0, 0, 0};
            f.run(40);                                  // they have gone: down to its height
            CHECK(-f.pos.z < low + 0.6);
        }
    }
}

TEST_CASE("between a wall and a person the vehicle neither drifts into the wall nor goes down") {
    for (const int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        CAPTURE(vehicle);
        const bool large = vehicle == DR_VEHICLE_L;
        const double high = large ? 9 : 4;
        Loop f({0, 0, -high}, vehicle);
        f.add({{large ? 14.0 : 5.0, 0, 0}});
        f.face(0);
        f.set_shot(station(DR_AZ_FREE, large ? 14 : 5, large ? 5 : 2.5, 0));
        f.lock(0);
        f.careful(6);
        for (double y = -30; y <= 30; y += 0.5) f.trunks.push_back({large ? -2.9 : -1.8, y, 0.2, 100});
        f.people[0].vel = {-1, 0, 0};
        while (f.distance() > 0.7 * f.cfg.limits.min_distance) f.tick();
        f.people[0].vel = {0, 0, 0};
        f.run(3);
        const double before = -f.pos.z;
        f.drift = {0.06, 0};        // the position drifts: towards the wall, away from them
        double lowest = 100;
        for (int i = 0; i < 4000; ++i) { f.tick(); lowest = std::min(lowest, -f.pos.z); }
        CHECK(f.distance() < f.cfg.limits.min_distance);
        CHECK(lowest > before - 0.1);
        CHECK(f.clearance > f.cfg.vehicle_radius + (large ? 1.0 : 0.55));
    }
}

TEST_CASE("the vehicle comes out of a corner that it has drifted into, whoever stands under it, and does not touch the walls of a narrow gap") {
    for (const int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const bool large = vehicle == DR_VEHICLE_L;
        const dr_config c = dr_vehicle_config(vehicle);
        const double inner = c.vehicle_radius + 0.6 * c.obstacle_margin;       // so near it comes to things for the person's sake, and no nearer
        for (const double angle : {60.0, 90.0, 120.0, 0.0}) {                  // between two walls behind it; 0: they are parallel, on its left and right
            for (const bool near : {false, true}) {
                CAPTURE(vehicle);
                CAPTURE(angle);
                CAPTURE(near);
                Loop f({0, 0, large ? -9.0 : -4.0}, vehicle);
                f.add({{near ? 1.0 : large ? 14.0 : 5.0, 0, 0}});
                f.face(0);
                f.set_shot(tripod());
                f.careful(6);
                // It is 0.7 of that distance from both walls (0.8 and 1.2 in the gap), and the position drifts: further into the corner, or to one side.
                const double half = 0.5 * deg(angle), gap = angle > 0 ? 0.7 * inner : inner;
                for (double s = 0; s <= 20; s += 0.3)
                    for (const double side : {-1.0, 1.0}) {
                        const Vec2 corner{-(gap + 0.2) / std::sin(std::max(half, 0.1)), 0};
                        const Vec2 at = angle > 0 ? corner + s * Vec2{std::cos(half), side * std::sin(half)} : Vec2{s - 10, side * (gap + 0.2) + 0.2 * inner};
                        f.trunks.push_back({at.x, at.y, 0.2, 100});
                    }
                const auto fly = [&](double seconds) {
                    f.clearance = 1e9;
                    for (int i = 0; i < 100 * seconds; ++i) f.agl = -f.pos.z, f.tick();
                };
                fly(1);
                f.lock(0);
                f.drift = angle > 0 ? Vec2{0.06, 0} : Vec2{0, 0.04};
                fly(8);
                CHECK(f.clearance > 0.6 * inner);
                fly(60);
                CHECK(f.clearance > (angle > 0 ? 0.85 * inner : 0.6 * inner));
                CHECK(-f.pos.z > (large ? 8.9 : 3.9));
            }
        }
    }
}

TEST_CASE("a vehicle that holds in front of something drifts neither into it nor along it, even when nothing sees behind the vehicle") {
    for (const int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (const bool wall : {false, true}) {
            CAPTURE(vehicle);
            CAPTURE(wall);
            const bool large = vehicle == DR_VEHICLE_L;
            const double x = large ? 2.9 : 1.6;
            Loop f({0, 0, -8}, vehicle);
            f.add({{large ? 20.0 : 8.0, 0, 0}});
            f.face(0);
            f.set_shot(tripod());
            f.lock(0);
            f.careful(6);
            for (double y = wall ? -30.0 : 0.0; y <= 30; y += wall ? 0.5 : 100) f.trunks.push_back({x, y, 0.2, 100});
            f.run(3);
            f.silent = true;
            f.drift = {-0.06, 0};
            double low = 100, high = 0;
            for (int i = 0; i < 6000; ++i) {
                f.tick();
                low = std::min(low, -f.pos.z);
                high = std::max(high, -f.pos.z);
                if (i % 10) continue;
                std::vector<dr_obstacle> seen;      // by the camera, which has less of it below than above
                for (const Loop::Trunk& k : f.trunks) {
                    const double dx = k.x - f.pos.x, dy = k.y - f.pos.y, d = std::hypot(dx, dy), far = d - k.r;
                    if (far < 4 && std::fabs(dy) < 0.5 * dx)
                        for (const double up : {-0.4, 0.0, 0.4, 0.9}) seen.push_back({{f.pos.x + dx * far / d, f.pos.y + dy * far / d, f.pos.z - up}, 0.1});
                }
                dr_core_obstacles(f.core, 1, DR_FRAME_NED, f.t, seen.data(), static_cast<int>(seen.size()));
            }
            CHECK(f.clearance > f.cfg.vehicle_radius + (large ? 1.0 : 0.55));
            CHECK(low > 7.9);
            CHECK(high < 8.1);
        }
    }
}

// "Land" is a mode of the flight controller: the app sends it no more commands and says guided = 0.
TEST_CASE("a landing that was asked for goes down beside the person, and the core does not object") {
    for (const int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        CAPTURE(vehicle);
        const bool large = vehicle == DR_VEHICLE_L;
        Loop f({0, 0, large ? -8.0 : -5.0}, vehicle);
        f.add({{large ? 14.0 : 6.0, 0, 0}});
        f.face(0);
        f.set_shot(tripod());
        f.lock(0);
        f.careful(6);
        f.run(1);
        f.silent = true;            // the scanner has failed: it does not get out of the way
        f.people[0].vel = {-1, 0, 0};
        while (f.distance() > 1) f.tick();
        f.people[0].vel = {0, 0, 0};
        dr_core_set_mode(f.core, DR_MODE_RETURN);       // "come back and land": it cannot, and says so
        const double high = -f.pos.z;
        f.run(25);
        CHECK(f.count(DR_EVT_RETURN_FAILED) == 1);
        CHECK(-f.pos.z == doctest::Approx(high).epsilon(0.05));
        const size_t said = f.news.size();
        f.guided = 0;
        f.landing = true;
        f.run(high / 0.5 + 2);
        CHECK(-f.pos.z < 0.2);
        CHECK(f.distance() < 1.5);
        CHECK(f.news.size() == said);
    }
}

TEST_CASE("a person who leaves no room to pass is not flown over") {
    Loop w({5, 0, -2.5});
    row(w, 1, -2.3, 19, -2.3);
    row(w, 1, 2.3, 19, 2.3);
    const Watched f = watch(w, station(DR_AZ_WORLD, 5, 2.5, 0), 40);     // the station is behind the person
    CHECK(w.clearance > 1.2);
    CHECK(f.least > 2.9);
    CHECK(f.top < 3.0);
    CHECK(w.count(DR_EVT_BLOCKED) == 0);
    CHECK(w.subject.status == DR_TRACK_TRACKING);
}
