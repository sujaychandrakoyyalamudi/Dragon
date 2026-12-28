// Modes, flight plans, the way back to the person, the wind limit.
#include "doctest.h"
#include "planner.hpp"
#include "rig.hpp"

using namespace dragon;

namespace {

dr_plan_item shot_item(int tag, double seconds, const dr_shot& s) {
    dr_plan_item i{};
    i.kind = DR_ITEM_SHOT, i.tag = tag, i.duration = seconds, i.shot = s;
    return i;
}
dr_plan_item wait_item(int tag, double seconds) {
    dr_plan_item i{};
    i.kind = DR_ITEM_WAIT, i.tag = tag, i.duration = seconds;
    return i;
}
dr_plan_item path_item(int tag, int first, int count, double speed, int frame = DR_PATH_WORLD, int aim = DR_AIM_SUBJECT) {
    dr_plan_item i{};
    i.kind = DR_ITEM_PATH, i.tag = tag, i.path_first = first, i.path_count = count, i.speed = speed, i.path_frame = frame, i.aim = aim;
    return i;
}
dr_plan_item return_item(int tag) {
    dr_plan_item i{};
    i.kind = DR_ITEM_RETURN, i.tag = tag;
    return i;
}

// A drone 6 m behind a person who stands 10 m north of the origin, locked and settled.
struct Flight : Loop {
    explicit Flight(int vehicle = DR_VEHICLE_S, Vec3 start = {0, 0, -2.5}, Vec3 person = {6, 0, 0}) : Loop(start, vehicle) {
        add({person});
        face(0);
        set_shot(tripod());
        REQUIRE(lock(0));
        run(1.0);
    }
    int plan(const std::vector<dr_plan_item>& items, const std::vector<Vec3>& points = {}) {
        return dr_core_set_plan(core, items.data(), static_cast<int>(items.size()), points.data(), static_cast<int>(points.size()));
    }
    void start() { dr_core_plan_start(core, t); }
    // Runs until the event comes; false if it does not within `seconds`.
    bool until(int event, double seconds) {
        const int before = count(event);
        for (const double end = t + seconds; t < end;) {
            tick();
            if (count(event) > before) return true;
        }
        return false;
    }
};

}  // namespace

TEST_CASE("a flight plan is checked, and a bad one leaves the old one in place") {
    Flight f;
    REQUIRE(f.plan({wait_item(7, 1.0)}) == 0);
    const std::vector<Vec3> two{{1, 0, -3}, {2, 0, -3}};
    const auto rejected = [&](dr_plan_item i) { return f.plan({wait_item(1, 1), i}, two); };
    CHECK(dr_core_set_plan(f.core, nullptr, 1, nullptr, 0) == -1);
    CHECK(f.plan({}) == -1);
    CHECK(f.plan(std::vector<dr_plan_item>(DR_PLAN_MAX_ITEMS + 1, wait_item(1, 1))) == -1);
    const dr_plan_item one = wait_item(1, 1);
    CHECK(dr_core_set_plan(f.core, &one, 1, nullptr, 1) == -2);
    CHECK(dr_core_set_plan(f.core, &one, 1, two.data(), -1) == -2);
    CHECK(f.plan({one}, std::vector<Vec3>(DR_PLAN_MAX_POINTS + 1)) == -2);
    CHECK(f.plan({one}, {{0, kNaN, 0}}) == -3);
    CHECK(f.plan({one}, {{0, 0, kInf}}) == -3);
    dr_plan_item i = one;
    for (int kind : {-1, 4}) { i.kind = kind; CHECK(rejected(i) == -4); }
    for (double seconds : {-1.0, kNaN, kInf}) CHECK(rejected(wait_item(1, seconds)) == -5);
    i = shot_item(1, 1, tripod());
    i.shot.distance = kInf;
    CHECK(rejected(i) == -6);
    i = shot_item(1, 1, tripod());
    i.shot.azimuth_rate = kNaN;
    CHECK(rejected(i) == -6);
    CHECK(rejected(path_item(1, 0, 3, 2)) == -7);
    CHECK(rejected(path_item(1, 1, 2, 2)) == -7);
    CHECK(rejected(path_item(1, -1, 1, 2)) == -7);
    CHECK(rejected(path_item(1, 0, 0, 2)) == -7);
    CHECK(rejected(path_item(1, 2147483647, 2, 2)) == -7);
    CHECK(rejected(path_item(1, 0, 2, 2, 5)) == -8);
    for (double speed : {0.0, -1.0, kNaN}) CHECK(rejected(path_item(1, 0, 2, speed)) == -9);
    CHECK(rejected(path_item(1, 0, 2, 2, DR_PATH_WORLD, 3)) == -10);
    i = path_item(1, 0, 2, 2, DR_PATH_WORLD, DR_AIM_POINT);
    i.aim_point.y = kNaN;
    CHECK(rejected(i) == -10);
    // NaN means "as it is" for the first three numbers of a shot, and the longest plan allowed is fine.
    CHECK(f.plan(std::vector<dr_plan_item>(DR_PLAN_MAX_ITEMS, shot_item(1, 1, tripod())), std::vector<Vec3>(DR_PLAN_MAX_POINTS)) == 0);
    REQUIRE(f.plan({wait_item(7, 1.0)}) == 0);
    CHECK(rejected(path_item(1, 0, 3, 2)) == -7);
    f.start();
    f.run(0.5);
    CHECK(f.mission.mode == DR_MODE_PLAN);
    CHECK(f.mission.tag == 7);
}

TEST_CASE("the items of a plan run in order, and each event comes once") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const double k = vehicle ? 2.5 : 1;
        Flight f(vehicle, {0, 0, -2.5 * k}, {6 * k, 0, 0});
        dr_shot rise = station(DR_AZ_FREE, kNaN, kNaN, kNaN);
        rise.height_rate = 0.4;
        const std::vector<Vec3> points{{0, 6 * k, -4 * k}, {6 * k, 9 * k, -4 * k}, {12 * k, 6 * k, -3 * k}, {12 * k, -4 * k, -3 * k}};
        const double speed = 2 * k;
        REQUIRE(f.plan({shot_item(11, 4, rise), wait_item(12, 3), path_item(13, 0, 4, speed), return_item(14)}, points) == 0);
        f.start();
        double progress = 0, fastest = 0;
        std::vector<double> nearest(points.size(), kInf);
        std::vector<int> tags;
        for (int i = 0; i < 9000 && f.count(DR_EVT_PLAN_DONE) == 0; ++i) {
            f.tick();
            if (f.mission.item < 0) continue;
            if (tags.empty() || tags.back() != f.mission.tag) tags.push_back(f.mission.tag), progress = 0;
            CHECK(f.mission.item == static_cast<int>(tags.size()) - 1);
            CHECK(f.mission.item_progress >= progress);
            CHECK(f.mission.item_progress <= 1);
            progress = f.mission.item_progress;
            if (f.mission.tag != 13) continue;
            fastest = std::max(fastest, norm(f.vel));
            for (size_t n = 0; n < points.size(); ++n) nearest[n] = std::min(nearest[n], norm(f.pos - points[n]));
        }
        CHECK(tags == std::vector<int>{11, 12, 13, 14});
        CHECK(f.count(DR_EVT_ITEM_CHANGED) == 4);
        CHECK(f.count(DR_EVT_ARRIVED) == 1);
        CHECK(f.count(DR_EVT_PLAN_DONE) == 1);
        CHECK(f.count(DR_EVT_RETURN_FAILED) + f.count(DR_EVT_BLOCKED) + f.count(DR_EVT_WIND_LIMIT) == 0);
        CHECK(f.news[1].t - f.news[0].t == doctest::Approx(4).epsilon(0.03));
        CHECK(f.news[2].t - f.news[1].t == doctest::Approx(3).epsilon(0.03));
        CHECK(fastest < 1.05 * speed);
        CHECK(fastest > 0.8 * speed);
        for (double d : nearest) CHECK(d < 1.0);
        CHECK(f.mission.mode == DR_MODE_HOLD);
        CHECK(f.mission.item == -1);
        CHECK(f.distance() == doctest::Approx(f.cfg.return_distance).epsilon(0.15));
        CHECK(f.people[0].pos.z - f.pos.z == doctest::Approx(f.cfg.return_height).epsilon(0.15));
    }
}

TEST_CASE("a plan can be interrupted, continued, cut short and replaced") {
    Flight f;
    dr_core_set_mode(f.core, DR_MODE_PLAN);     // there is none yet
    f.run(0.1);
    CHECK(f.mission.mode == DR_MODE_HOLD);
    dr_core_plan_start(f.core, f.t);
    f.run(0.1);
    CHECK(f.mission.mode == DR_MODE_HOLD);

    const std::vector<dr_plan_item> plan{wait_item(1, 5), wait_item(2, 0), wait_item(3, 5), shot_item(4, 0, tripod())};
    REQUIRE(f.plan(plan) == 0);
    f.start();
    f.run(2);
    CHECK(f.mission.item_elapsed == doctest::Approx(2).epsilon(0.05));
    dr_core_set_mode(f.core, DR_MODE_HOLD);
    f.run(3);
    CHECK(f.mission.mode == DR_MODE_HOLD);
    CHECK(f.mission.item == -1);
    dr_core_set_mode(f.core, DR_MODE_PLAN);
    f.run(1);
    CHECK(f.mission.item == 0);
    CHECK(f.mission.item_elapsed == doctest::Approx(3).epsilon(0.05));
    CHECK(f.count(DR_EVT_ITEM_CHANGED) == 1);

    dr_core_plan_next(f.core);                  // the wait of 0 s after this one is over at once
    f.run(0.3);
    CHECK(f.mission.item == 2);
    CHECK(f.count(DR_EVT_ITEM_CHANGED) == 3);
    f.run(5.5);
    CHECK(f.mission.item == 3);                 // without a duration it lasts until somebody says "next"
    f.run(20);
    CHECK(f.mission.item == 3);
    CHECK(f.count(DR_EVT_PLAN_DONE) == 0);
    dr_core_plan_next(f.core);
    f.run(0.2);
    CHECK(f.count(DR_EVT_PLAN_DONE) == 1);
    CHECK(f.mission.mode == DR_MODE_HOLD);

    f.start();                                  // the same one again from the start
    f.run(1);
    CHECK(f.mission.item == 0);
    REQUIRE(f.plan({wait_item(9, 5)}) == 0);
    f.run(0.1);
    CHECK(f.mission.mode == DR_MODE_HOLD);
    dr_core_set_mode(f.core, DR_MODE_PLAN);     // a new plan has to be started
    f.run(0.1);
    CHECK(f.mission.mode == DR_MODE_HOLD);
    dr_core_set_mode(f.core, 17);
    f.run(0.1);
    CHECK(f.mission.mode == DR_MODE_HOLD);
    dr_core_set_mode(f.core, DR_MODE_SHOT);
    f.run(0.1);
    CHECK(f.mission.mode == DR_MODE_SHOT);
}

TEST_CASE("the clocks of a plan stand still while the pilot flies") {
    Flight f;
    REQUIRE(f.plan({wait_item(1, 5), wait_item(2, 5)}) == 0);
    f.start();
    f.run(2);
    f.guided = 0;
    f.run(10);
    CHECK(f.cmd.valid == 0);
    CHECK(f.mission.item == 0);
    f.guided = 1;
    f.run(2);
    CHECK(f.mission.item == 0);
    f.run(1.5);
    CHECK(f.mission.item == 1);
}

TEST_CASE("without the person a shot of the plan ends in the way back, a path goes on") {
    SUBCASE("shot") {
        Flight f;
        REQUIRE(f.plan({shot_item(1, 60, station(DR_AZ_FREE, 5, 2.5, kNaN)), wait_item(2, 5)}) == 0);
        f.start();
        f.run(3);
        f.hidden[0] = true;
        const double gone = f.t;
        while (f.mission.mode == DR_MODE_PLAN && f.t < gone + 60) f.tick();
        CHECK(f.t - gone == doctest::Approx(f.cfg.lost_time).epsilon(0.05));
        CHECK(f.mission.mode == DR_MODE_RETURN);
        CHECK(f.count(DR_EVT_PLAN_DONE) == 0);
    }
    SUBCASE("path in the world") {
        Flight f;
        REQUIRE(f.plan({path_item(1, 0, 2, 2)}, {{0, 20, -4}, {0, 40, -4}}) == 0);
        f.start();
        f.run(3);
        f.hidden[0] = true;
        REQUIRE(f.until(DR_EVT_PLAN_DONE, 60));
        CHECK(f.mission.mode == DR_MODE_HOLD);
        CHECK(norm(f.pos - Vec3{0, 40, -4}) < 0.7);
    }
    SUBCASE("path around the person") {
        Flight f;
        REQUIRE(f.plan({path_item(1, 0, 1, 2), path_item(2, 1, 2, 2, DR_PATH_SUBJECT)}, {{0, 0, -4}, {-6, 0, -4}, {0, 6, -3}}) == 0);
        f.start();
        REQUIRE(f.until(DR_EVT_ITEM_CHANGED, 5));
        REQUIRE(f.until(DR_EVT_ITEM_CHANGED, 20));
        f.people[0].vel = {0.5, 0, 0};          // walks on; the path stays where it was at the start of the item
        const Vec3 origin = f.people[0].pos;
        REQUIRE(f.until(DR_EVT_PLAN_DONE, 40));
        CHECK(norm(f.pos - (origin + Vec3{0, 6, -3})) < 1.0);

        REQUIRE(f.plan({path_item(2, 1, 2, 2, DR_PATH_SUBJECT)}, {{0, 0, -4}, {-6, 0, -4}, {0, 6, -3}}) == 0);
        f.hidden[0] = true;
        f.run(f.cfg.coast_time + 1);
        f.start();
        f.run(0.2);
        CHECK(f.mission.mode == DR_MODE_RETURN);
    }
}

TEST_CASE("coming back to a person in view") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const double k = vehicle ? 2.5 : 1;
        Flight f(vehicle, {0, 0, -8 * k}, {20 * k, 0, 0});
        f.noise = 0.01;
        dr_core_set_mode(f.core, DR_MODE_RETURN);
        f.run(0.2);
        CHECK(f.mission.return_phase == DR_RET_DIRECT);
        const double eta = f.mission.return_eta, begin = f.t;
        double fastest = 0;
        while (f.count(DR_EVT_ARRIVED) == 0 && f.t < begin + 60) {
            f.tick();
            fastest = std::max(fastest, std::hypot(f.vel.x, f.vel.y));
        }
        CHECK(f.count(DR_EVT_ARRIVED) == 1);
        CHECK(f.mission.return_phase == DR_RET_ARRIVED);
        CHECK(fastest < f.cfg.return_speed + 0.8);      // the estimate of a person who stands still moves a little
        CHECK(f.t - begin > 0.7 * eta);
        CHECK(f.t - begin < 2.5 * eta);
        CHECK(f.distance() == doctest::Approx(f.cfg.return_distance).epsilon(0.2));
        // It stays with a person who walks on, and does not announce that again.
        f.people[0].vel = {1.0, 0, 0};
        f.run(20);
        CHECK(f.mission.return_phase == DR_RET_ARRIVED);
        CHECK(f.distance() < f.cfg.return_distance + 2.5);
        CHECK(f.distance() > f.cfg.limits.min_distance);
        CHECK(f.count(DR_EVT_ARRIVED) == 1);
        // Asked again, it comes again.
        f.people[0].vel = {0, 0, 0};
        dr_core_set_mode(f.core, DR_MODE_RETURN);
        CHECK(f.until(DR_EVT_ARRIVED, 15));
    }
}

TEST_CASE("the time to come back counts with the speed that the sensors allow") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const bool large = vehicle == DR_VEHICLE_L;
        INFO("vehicle ", vehicle);
        Flight f(vehicle, {0, 0, large ? -4.0 : -2.0}, {60, 0, 0});
        const auto eta = [&](double nose_up, std::initializer_list<int> alive) {
            f.pitch = nose_up;
            for (int i = 0; i < 300; ++i) {     // 30 s: the wind is an average of several seconds
                for (int source : alive) dr_core_obstacles(f.core, source, DR_FRAME_NED, f.t, nullptr, 0);
                f.run(0.1);
            }
            return f.mission.return_eta;
        };
        const double way = 60 - f.cfg.return_distance;
        CHECK(f.mission.return_eta == doctest::Approx(way / f.cfg.return_speed).epsilon(0.08));     // open space
        f.cfg.careful = 1;
        f.configure(f.cfg);
        const auto stop = [&](double room, double late) { return stopping_speed(room, f.cfg.obstacle_brake, f.cfg.obstacle_react + late); };
        const auto takes = [&](double speed) { return doctest::Approx(way / std::min(f.cfg.return_speed, speed)).epsilon(0.08); };
        const double r = f.cfg.vehicle_radius, clear = r + f.cfg.obstacle_margin;
        const double camera = stop(f.cfg.depth_range - r - 0.5 * f.cfg.obstacle_margin, 0), nods = 0.9 * std::min(stop(f.cfg.scan_range - clear, 0), stop(f.cfg.scan_range - r - 0.5 * f.cfg.obstacle_margin, 1.5));
        for (double lean : {-5.0, 0.0, 5.0}) {                      // the wind blows from the person, or towards them
            CHECK(eta(deg(lean), {3}) == takes(nods));
            CHECK(eta(deg(lean), {1, 3}) == takes(std::max(nods, camera)));     // the phone's depth looks at the person
        }
        CHECK(eta(deg(20), {3}) == doctest::Approx(way / 0.3).epsilon(0.08));   // too much wind for a nod: nothing sees the way
        CHECK(eta(deg(20), {1, 3}) == takes(camera));
    }
}

TEST_CASE("back along its own way where the direct one cannot be seen") {
    // Out along an L of 40 m and 30 m, then a wind from behind that lets the scan plane go up over the way home.
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (bool hidden : {false, true}) {
            INFO("vehicle ", vehicle, " hidden ", hidden);
            const double h = vehicle ? 4 : 2, off = vehicle ? 9 : 5;
            Flight f(vehicle, {0, 0, -h}, {off, 0, 0});
            f.careful(6);
            const std::vector<Vec3> out{{0, 40, -h}, {-30, 40, -h}};
            REQUIRE(f.plan({path_item(1, 0, 2, 3), wait_item(2, 0)}, out) == 0);
            f.start();
            std::vector<Vec3> flown;
            while (f.count(DR_EVT_PLAN_DONE) == 0 && f.t < 90) f.tick(), flown.push_back(f.pos);
            f.hidden[0] = hidden;
            const double gone = f.t;
            double aside = 0, fastest = 0, eta = 0, begin = kInf;
            bool trail = false, end = false;
            double there = kInf;
            while (f.mission.return_phase != DR_RET_ARRIVED && f.mission.return_phase != DR_RET_SEARCH && f.t < gone + 120) {
                // The wind blows from the south-east, straight home: the vehicle leans against it, wherever it looks.
                const double n = std::tan(deg(25)) * std::cos(deg(127)), e = std::tan(deg(25)) * std::sin(deg(127));
                f.pitch = -std::atan(n * std::cos(f.yaw) + e * std::sin(f.yaw));
                f.roll = std::atan(e * std::cos(f.yaw) - n * std::sin(f.yaw));
                f.tick();
                if (begin == kInf && f.t > gone + 10) {
                    dr_core_set_mode(f.core, DR_MODE_RETURN);
                    begin = f.t, eta = f.mission.return_eta;
                }
                if (begin == kInf) continue;
                trail = trail || f.mission.return_phase == DR_RET_TRAIL;
                end = end || f.distance() < f.cfg.return_distance + 2.1;     // from there on straight to the person
                if (end) there = std::min(there, f.t - begin);
                if (f.mission.return_phase == DR_RET_TRAIL && !end) {
                    double off_it = kInf;
                    for (const Vec3& p : flown) off_it = std::min(off_it, norm(p - f.pos));
                    aside = std::max(aside, off_it);
                }
                fastest = std::max(fastest, std::hypot(f.vel.x, f.vel.y));
            }
            CHECK(trail);
            CHECK(eta == doctest::Approx(38).epsilon(0.15));    // 70 m at 2 m/s, and the end
            CHECK(there < 1.1 * eta);
            CHECK(f.t - begin < 1.35 * eta + 5);     // a hidden person: on to 5 m from where they were last seen, then it looks around
            CHECK(aside < 0.6);
            CHECK(fastest < 2.3);       // where it has flown before: 2 m/s
            CHECK(f.count(DR_EVT_RETURN_FAILED) == 0);
        }
    }
}

TEST_CASE("a camera that has to see the way stays on it up to the corner") {
    // The scanner's plane shows only what reaches into it, and the vehicle gets nothing from a nod.
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (int aim : {DR_AIM_SUBJECT, DR_AIM_AHEAD}) {
            INFO("vehicle ", vehicle, " aim ", aim);
            Flight f(vehicle, {0, 0, -3}, {vehicle ? 9.0 : 5.0, 0, 0});
            f.careful(6);
            f.stiff = f.depth = true;
            const std::vector<Vec3> way{{-10, 0, -3}, {-10, 10, -3.5}, {-2, 2, -4}, {-2, 16, -3}};      // turns by 90 and 135 degrees
            REQUIRE(f.plan({path_item(1, 0, 4, 3, DR_PATH_WORLD, aim)}, way) == 0);
            f.start();
            CHECK(f.until(DR_EVT_PLAN_DONE, 60));
            CHECK(f.count(DR_EVT_BLOCKED) == 0);
            CHECK(norm(f.pos - way.back()) < 1);
        }
    }
}

TEST_CASE("held on the direct way although it should be seen, the vehicle goes back along its own") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO("vehicle ", vehicle);
        const double h = vehicle ? 4 : 2;
        Flight f(vehicle, {0, 0, -h}, {vehicle ? 9.0 : 5.0, 0, 0});
        f.careful(6);
        const std::vector<Vec3> out{{0, 40, -h}, {-30, 40, -h}};
        REQUIRE(f.plan({path_item(1, 0, 2, 3), wait_item(2, 0)}, out) == 0);
        f.start();
        while (f.count(DR_EVT_PLAN_DONE) == 0 && f.t < 90) f.tick();
        f.hidden[0] = true;                 // the camera does not look along the way home
        f.stiff = true;
        f.run(3);
        dr_core_set_mode(f.core, DR_MODE_RETURN);
        const double begin = f.t;
        double corner = kInf;
        while (f.mission.return_phase != DR_RET_SEARCH && f.mission.return_phase != DR_RET_FAILED && f.t < begin + 120)
            f.tick(), corner = std::min(corner, norm(f.pos - out[0]));
        CHECK(f.mission.return_phase == DR_RET_SEARCH);
        CHECK(f.t - begin < 75);            // 70 m at 2 m/s, and what it takes to find out
        CHECK(corner < 1.5);
        CHECK(f.distance() < 1.5 * f.cfg.return_distance);
    }
}

TEST_CASE("held on a planned path is no reason to come back the long way round") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO("vehicle ", vehicle);
        const double h = vehicle ? 4 : 2;
        Flight f(vehicle, {0, 0, -h}, {vehicle ? 9.0 : 5.0, 0, 0});
        f.careful(6);
        const std::vector<Vec3> out{{0, 30, -h}, {20, 30, -h}, {20, 15, -h}};
        REQUIRE(f.plan({path_item(1, 0, 3, 3)}, out) == 0);
        f.start();
        while (f.pos.y < 29 || f.pos.x < 19) f.tick();
        f.stiff = true;         // nothing sees the last leg
        f.run(6);
        const Vec3 held = f.pos;
        f.run(2);
        CHECK(norm(f.pos - held) < 0.5);
        f.stiff = false;        // but the way home
        dr_core_set_mode(f.core, DR_MODE_RETURN);
        const double begin = f.t;
        while (f.mission.return_phase != DR_RET_ARRIVED && f.t < begin + 60) {
            f.tick();
            REQUIRE(f.mission.return_phase != DR_RET_TRAIL);
        }
        CHECK(f.t - begin < 30);
    }
}

TEST_CASE("coming down is no standstill, although the camera looks too steeply to see the way") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const bool large = vehicle == DR_VEHICLE_L;
        const double high = large ? 20 : 8, d = dr_vehicle_config(vehicle).return_distance;
        for (double far : {1.02 * d, 1.5 * d}) {        // at its place already, and beside it
            INFO("vehicle ", vehicle, " far ", far);
            Flight f(vehicle, {0, 0, -high}, {far, 0, 0});
            f.careful(6, high + 2);
            f.stiff = f.depth = true;       // the scanner's plane alone does not do, and the vehicle gets nothing from a nod
            f.agl = high;
            SUBCASE("on the way back") {
                dr_core_set_mode(f.core, DR_MODE_RETURN);
                for (int i = 0; i < 6000 && f.count(DR_EVT_ARRIVED) == 0; ++i) f.tick(), f.agl = -f.pos.z;
                CHECK(f.count(DR_EVT_ARRIVED) == 1);
                CHECK(f.count(DR_EVT_RETURN_FAILED) == 0);
                CHECK(std::fabs(f.distance() / d - 1) < 0.25);
            }
            SUBCASE("in a plan") {
                REQUIRE(f.plan({shot_item(1, 60, station(DR_AZ_FREE, d, f.cfg.return_height, kNaN)), wait_item(2, 0)}) == 0);
                f.start();
                for (int i = 0; i < 7000 && f.count(DR_EVT_PLAN_DONE) == 0; ++i) f.tick(), f.agl = -f.pos.z;
                CHECK(f.count(DR_EVT_PLAN_DONE) == 1);
                CHECK(f.count(DR_EVT_BLOCKED) == 0);
                CHECK(-f.pos.z < f.cfg.return_height + 0.5);
            }
        }
    }
}

TEST_CASE("with height to lose the vehicle gets on as well: it nods as high as it is, and goes down where it has arrived") {
    // High above the person and far away it is to circle them, much lower down.  The scanner has to look at the way with nods, and what it
    // has seen counts for the height that the vehicle had.  Sinking meanwhile it would stand there until it is down.
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO("vehicle ", vehicle);
        const bool large = vehicle == DR_VEHICLE_L;
        const double far = large ? 28 : 14, high = large ? 22 : 9, d = large ? 15 : 5.5, h = large ? 7 : 2.5;
        Flight f(vehicle, {0, 0, -high}, {far, 0, 0});
        f.depth = true;
        f.careful(6, 40);
        dr_shot round = station(DR_AZ_WORLD, d, h, kNaN);
        round.azimuth_rate = large ? 0.15 : 0.2;
        REQUIRE(f.plan({shot_item(1, 40, round), return_item(2)}) == 0);
        f.start();
        double still = 0, longest = 0;      // s without getting on, although it is not where it should be
        Vec3 before = f.pos;
        for (int i = 0; i < 40 * 20; ++i) {
            f.run(0.05);
            if (i % 60 == 59) {             // two nods
                const bool moved = std::hypot(f.pos.x - before.x, f.pos.y - before.y) > 0.6 || f.pos.z - before.z > 0.9;
                still = moved || std::fabs(f.distance() - d) < 0.2 * d ? 0 : still + 3;
                longest = std::max(longest, still);
                before = f.pos;
            }
        }
        CHECK(longest <= 3);
        CHECK(f.distance() == doctest::Approx(d).epsilon(0.2));
        CHECK(f.count(DR_EVT_BLOCKED) == 0);
        // Then back: down beside the person, without giving up on the way.
        REQUIRE(f.until(DR_EVT_ARRIVED, 90));
        CHECK(f.count(DR_EVT_RETURN_FAILED) == 0);
        CHECK(-f.pos.z < f.cfg.return_height + 1.1);
    }
}

TEST_CASE("where the wind keeps it from nodding, it goes closer and down along the line of sight, and does not wait there") {
    // The wind blows from behind on its way round the person, and the camera looks at them.  Neither sees the way, but closer to the person
    // the camera sees it: along a line that goes down.
    Flight f(DR_VEHICLE_L, {0, 0, -16}, {20, 0, 0});
    f.depth = true;
    f.careful(6, 40);
    f.roll = deg(-15);                      // from the left, and it wants to go to the right
    f.set_shot(station(DR_AZ_WORLD, 13, 6, deg(90)));
    dr_core_set_mode(f.core, DR_MODE_SHOT);
    f.run(3);
    const Vec3 before = f.pos;
    f.run(10);
    CHECK((f.cmd.limit_flags & DR_LIM_NOD) == 0);
    CHECK(f.distance() < 14.5);
    CHECK(f.pos.z - before.z > 1);
    f.run(20);
    CHECK(-f.pos.z < 7);
}

TEST_CASE("from high above the person the way back ends, and it has arrived only when it is down") {
    // The camera cannot look down so steeply, so the vehicle has to go out first, and then down.  The wind from behind is too strong for a
    // nod on the way in again.  Its own trail leads there, but it lies high above: up and down between the two it would never end.
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L})
        for (bool depth : {true, false})
            for (double off : {0.0, 1.8}) {
                INFO("vehicle ", vehicle, " depth ", depth, " off ", off);
                const bool large = vehicle == DR_VEHICLE_L;
                const double high = large ? 34 : 16;
                Flight f(vehicle, {0, 0, -high}, {dr_vehicle_config(vehicle).return_distance + off, 0, 0});
                f.depth = depth;
                f.careful(6, 40);
                f.pitch = deg(15);
                dr_core_set_mode(f.core, DR_MODE_RETURN);
                double most = high;
                for (; f.count(DR_EVT_ARRIVED) + f.count(DR_EVT_RETURN_FAILED) == 0 && f.t < 130; f.run(0.05)) most = std::max(most, -f.pos.z);
                CHECK(f.count(DR_EVT_ARRIVED) + f.count(DR_EVT_RETURN_FAILED) == 1);
                CHECK(most < high + 1);
                if (depth) CHECK(f.count(DR_EVT_ARRIVED) == 1);
                if (f.count(DR_EVT_ARRIVED)) CHECK(-f.pos.z < f.cfg.return_height + 1.1);
                else CHECK(-f.pos.z < 0.6 * high);
            }
}

TEST_CASE("coming back round a wall: the camera looks where nothing else sees the way") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO("vehicle ", vehicle);
        const double h = vehicle ? 4 : 2;
        Flight f(vehicle, {0, 0, -h}, {vehicle ? 24.0 : 16.0, 0, 0});
        for (double y = -5; y <= 5; y += 0.5) f.trunks.push_back({8, y, 0.3, 20});
        f.careful(6, h + 1);
        f.stiff = f.depth = true;       // the scanner's plane alone does not do, and the vehicle gets nothing from a nod
        dr_core_set_mode(f.core, DR_MODE_RETURN);
        CHECK(f.until(DR_EVT_ARRIVED, 60));
        CHECK(f.count(DR_EVT_RETURN_FAILED) == 0);
        CHECK(f.clearance > (vehicle ? 2.3 : 1.3) - 0.35);
    }
}

TEST_CASE("coming back round a wall: not back and forth between two ways") {
    // Its own way leads up to the middle of the wall, which is nearer to the person than the way round.
    Flight f(DR_VEHICLE_S, {0, 0, -2}, {20, 0, 0});
    for (double y = -8; y <= 8; y += 0.5) f.trunks.push_back({12, y, 0.3, 20});
    f.careful(6, 3);
    const std::vector<Vec3> way{{9, 0, -2}, {0, 0, -2}};
    REQUIRE(f.plan({path_item(1, 0, 2, 3)}, way) == 0);
    f.start();
    REQUIRE(f.until(DR_EVT_PLAN_DONE, 40));
    dr_core_set_mode(f.core, DR_MODE_RETURN);
    const double begin = f.t;
    double hold = 0;            // on the way round nothing sees the way for a moment
    int back = 0;
    for (int phase = f.mission.return_phase; phase != DR_RET_ARRIVED && f.t < begin + 100; phase = f.mission.return_phase) {
        if (hold == 0 && std::fabs(f.pos.y) > 4) hold = f.t + 5;
        f.stiff = f.t < hold;
        f.tick();
        back += f.mission.return_phase == DR_RET_TRAIL && phase != DR_RET_TRAIL;
    }
    CHECK(back == 1);
    CHECK(f.mission.return_phase == DR_RET_ARRIVED);
    CHECK(f.t - begin < 50);
}

TEST_CASE("coming back round a wall: not back to the place in front of it where it has just been") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO("vehicle ", vehicle);
        const double k = vehicle ? 1.6 : 1;
        Flight f(vehicle, {0, 0, -2 * k}, {20 * k, 0, 0});
        for (double y = -8 * k; y <= 8 * k; y += 0.5) f.trunks.push_back({12, y, 0.3, 20});
        f.careful(6, 3 * k);
        dr_core_set_mode(f.core, DR_MODE_RETURN);
        double hold = 0;            // on the way round nothing sees the way for a while
        int back = 0;
        for (int phase = f.mission.return_phase; phase != DR_RET_ARRIVED && f.t < 100; phase = f.mission.return_phase) {
            if (hold == 0 && std::fabs(f.pos.y) > 5 * k) hold = f.t + 5;
            f.stiff = f.t < hold;
            f.tick();
            back += f.mission.return_phase == DR_RET_TRAIL && phase != DR_RET_TRAIL;
        }
        CHECK(hold > 0);
        CHECK(back == 0);
        CHECK(f.mission.return_phase == DR_RET_ARRIVED);
        CHECK(f.t < 60);
    }
}

TEST_CASE("coming back to a person out of sight: along the way they walked, then looking around, then giving up") {
    Flight f;
    f.set_shot(tripod());
    f.people[0].vel = {1.4, 0, 0};
    f.run(10);
    f.people[0].vel = {0, 1.4, 0};              // turns right, and disappears a little later
    f.run(4);
    f.hidden[0] = true;
    const Vec3 last = f.people[0].pos;
    dr_core_set_mode(f.core, DR_MODE_RETURN);
    f.run(f.cfg.coast_time + 0.2);
    CHECK(f.mission.return_phase == DR_RET_TRAIL);
    const Vec3 corner{last.x, 0, 0};
    double at_corner = kInf, turned = 0;
    const double begin = f.t;
    while (f.mission.return_phase == DR_RET_TRAIL && f.t < begin + 60) {
        f.tick();
        at_corner = std::min(at_corner, std::hypot(f.pos.x - corner.x, f.pos.y - corner.y));
    }
    REQUIRE(f.mission.return_phase == DR_RET_SEARCH);
    CHECK(at_corner < 2.0);
    CHECK(std::hypot(f.pos.x - last.x, f.pos.y - last.y) < 1.5);
    CHECK(-f.pos.z > 1.75 + 0.5);               // well above the head of somebody who may stand there
    const double searching = f.t;
    double yaw = f.yaw;
    while (f.mission.return_phase == DR_RET_SEARCH && f.t < searching + 60) {
        f.tick();
        turned += wrap(f.yaw - yaw);
        yaw = f.yaw;
        CHECK(std::hypot(f.vel.x, f.vel.y) < 2.0);
    }
    CHECK(f.t - searching == doctest::Approx(f.cfg.search_time).epsilon(0.03));
    CHECK(std::fabs(turned) == doctest::Approx(4 * kPi).epsilon(0.05));
    CHECK(f.mission.return_phase == DR_RET_FAILED);
    CHECK(f.count(DR_EVT_RETURN_FAILED) == 1);
    CHECK(f.count(DR_EVT_ARRIVED) == 0);
    f.run(3);
    CHECK(norm(f.vel) < 0.05);

    // Found again while it looks around: near the last place whoever is there alone, farther away who looks like them.
    f.people[0].vel = {0, 0, 0};
    for (const double looks : {kNaN, 0.5, 0.8}) {
        for (const double far : {3.0, 9.0}) {
            CAPTURE(looks);
            CAPTURE(far);
            f.hidden[0] = true;
            f.news.clear();
            dr_core_set_mode(f.core, DR_MODE_HOLD);
            f.run(f.cfg.lost_time + 1);
            dr_core_set_mode(f.core, DR_MODE_RETURN);
            f.run(3);
            CHECK(f.mission.return_phase != DR_RET_FAILED);
            f.hidden[0] = false;
            f.people[0].appearance = looks;
            const double away = std::atan2(f.pos.y - last.y, f.pos.x - last.x) + 1;
            f.people[0].pos = last + far * Vec3{std::cos(away), std::sin(away), 0};
            CHECK(f.until(DR_EVT_ARRIVED, 60) == (looks > 0.6 || far < 5));
            if (f.count(DR_EVT_ARRIVED)) CHECK(f.distance() == doctest::Approx(f.cfg.return_distance).epsilon(0.2));
        }
    }
}

TEST_CASE("nobody to come back to") {
    Loop f({0, 0, -3});
    f.run(0.5);
    dr_core_set_mode(f.core, DR_MODE_RETURN);
    f.run(0.2);
    CHECK(f.mission.return_phase == DR_RET_FAILED);
    CHECK(f.count(DR_EVT_RETURN_FAILED) == 1);
    CHECK(f.cmd.valid == 1);
    CHECK(norm(f.cmd.vel) == 0);
}

TEST_CASE("the home point lies beside the person, and stays where they were last seen") {
    Flight f;
    f.run(1);
    REQUIRE(f.mission.home_valid);
    const auto beside = [&](Vec3 person) {
        const Vec3 d = f.mission.home_point - person;
        CHECK(std::hypot(d.x, d.y) == doctest::Approx(f.cfg.return_distance).epsilon(0.1));
        CHECK(-d.z == doctest::Approx(f.cfg.return_height).epsilon(0.1));
        CHECK(dot(d, f.pos - person) > 0);  // on the side of the vehicle
    };
    beside(f.people[0].pos);
    f.people[0].vel = {1.2, 0, 0};
    f.run(4);
    beside(f.people[0].pos);
    f.hidden[0] = true;
    f.run(1);
    const Vec3 frozen = f.mission.home_point;
    f.run(20);
    CHECK(f.mission.home_valid);
    CHECK(norm(f.mission.home_point - frozen) < 1e-9);
    dr_core_lock(f.core, f.t, nullptr, 0, -1);  // it is still the best place to go to
    f.run(0.1);
    CHECK(f.mission.home_valid);
    f.hidden[0] = false;
    f.people[0].pos = f.pos + Vec3{8 * std::cos(f.yaw), 8 * std::sin(f.yaw), -f.pos.z};
    REQUIRE(f.lock(0));                         // somebody else
    dr_core_mission(f.core, &f.mission);
    CHECK_FALSE(f.mission.home_valid);
    f.run(1);
    CHECK(f.mission.home_valid);
    beside(f.people[0].pos);
}

TEST_CASE("strong wind slows the flight down, and says so once") {
    Flight f(DR_VEHICLE_S, {0, 0, -30}, {6, 0, 0});
    f.cfg.limits.max_height = 60;
    f.configure(f.cfg);
    REQUIRE(f.plan({path_item(1, 0, 1, 10)}, {{0, 400, -30}}) == 0);
    f.cfg.limits.max_radius_from_home = 1000;
    f.configure(f.cfg);
    f.start();
    f.run(6);
    const double full = f.cfg.limits.max_speed_xy;
    CHECK(std::hypot(f.vel.x, f.vel.y) == doctest::Approx(full).epsilon(0.05));
    f.roll = 0.9 * f.cfg.limits.max_tilt;
    f.run(0.9);
    CHECK(f.count(DR_EVT_WIND_LIMIT) == 0);
    f.run(0.3);
    CHECK(f.count(DR_EVT_WIND_LIMIT) == 1);
    f.run(0.7);
    CHECK((f.cmd.limit_flags & DR_LIM_TILT) != 0);
    f.run(20);
    CHECK(std::hypot(f.vel.x, f.vel.y) == doctest::Approx(1.0).epsilon(0.05));     // never slower than that
    CHECK(f.count(DR_EVT_WIND_LIMIT) == 1);
    f.roll = 0.7 * f.cfg.limits.max_tilt;       // in between nothing changes
    f.run(5);
    CHECK(std::hypot(f.vel.x, f.vel.y) == doctest::Approx(1.0).epsilon(0.05));
    f.roll = 0.3 * f.cfg.limits.max_tilt;       // 10 % a second
    f.run(4);
    CHECK(std::hypot(f.vel.x, f.vel.y) < 0.75 * full);
    f.run(5);
    CHECK(std::hypot(f.vel.x, f.vel.y) == doctest::Approx(full).epsilon(0.05));
    CHECK((f.cmd.limit_flags & DR_LIM_TILT) == 0);
    f.roll = -f.cfg.limits.max_tilt;            // the next time is news again
    f.run(1.5);
    CHECK(f.count(DR_EVT_WIND_LIMIT) == 2);
}

TEST_CASE("a scanner that fails ends a plan in the way back along the way flown; for a moment it does not matter") {
    const std::vector<Vec3> way{{0, 8, -2.5}, {0, 16, -2.5}, {0, 40, -2.5}};
    SUBCASE("for a moment") {
        Flight f;
        f.careful(6);
        REQUIRE(f.plan({path_item(1, 0, 3, 3)}, way) == 0);
        f.start();
        std::vector<double> nearest(3, kInf);
        while (f.count(DR_EVT_PLAN_DONE) == 0 && f.t < 120) {
            f.silent = std::fmod(f.t, 8) < 2.4;
            f.tick();
            for (size_t i = 0; i < 3; ++i) nearest[i] = std::min(nearest[i], norm(f.pos - way[i]));
        }
        CHECK(f.count(DR_EVT_PLAN_DONE) == 1);
        for (double d : nearest) CHECK(d < 0.8);    // it has not left out any way-point
        CHECK(f.count(DR_EVT_BLOCKED) == 0);
    }
    SUBCASE("for good") {
        Flight f;
        f.careful(6);
        REQUIRE(f.plan({path_item(1, 0, 3, 3)}, way) == 0);
        f.start();
        f.run(11);
        const double out = f.pos.y, begin = f.t;
        CHECK(out > 12);
        f.silent = true;
        f.run(2.5);
        CHECK(f.mission.mode == DR_MODE_PLAN);
        CHECK(norm(f.vel) < 0.2);                   // holds
        CHECK((f.cmd.limit_flags & DR_LIM_OBSTACLE) != 0);
        f.run(1.5);
        CHECK(f.mission.mode == DR_MODE_RETURN);
        double fastest = 0, aside = 0;
        while (f.count(DR_EVT_ARRIVED) + f.count(DR_EVT_RETURN_FAILED) == 0 && f.t < begin + 90) {
            f.tick();
            fastest = std::max(fastest, std::hypot(f.vel.x, f.vel.y));
            aside = std::max(aside, std::fabs(f.pos.x));
        }
        CHECK(f.count(DR_EVT_ARRIVED) == 1);
        CHECK(fastest < 1.15);
        CHECK(aside < 0.8);
        CHECK(std::fabs(f.pos.y) < 3);
        CHECK(f.count(DR_EVT_BLOCKED) == 0);
    }
    SUBCASE("in a shot around the person") {
        Flight f;
        f.careful(6);
        f.people[0].vel = {1.2, 0, 0};
        f.set_shot(station(DR_AZ_FREE, 6, 2.5, kNaN));
        f.run(8);
        f.silent = true;
        f.run(2);
        const Vec3 held = f.pos;
        f.run(6);
        CHECK((f.cmd.limit_flags & DR_LIM_OBSTACLE) != 0);
        CHECK(norm(f.pos - held) < 0.1);            // it does not fly on into what it does not see
        CHECK(f.mission.mode == DR_MODE_SHOT);
        CHECK(f.count(DR_EVT_BLOCKED) == 0);
        f.silent = false;
        f.run(18);                                  // it catches up with 1.9 m/s, they walk with 1.2 m/s
        CHECK(f.distance() < 9);
    }
}

TEST_CASE("at the edge of its area the vehicle goes along with the person, careful as well as in open field") {
    // The person walks along a circle 4 m outside.  The place behind them is out of reach all the time, and nothing is in the way.
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const bool large = vehicle == DR_VEHICLE_L;
        const double edge = 30, out = edge + 4, d = large ? 12 : 5, h = large ? 5 : 2.5;
        double farthest[2]{}, still[2]{};
        for (bool careful : {false, true}) {
            INFO("vehicle ", vehicle, " careful ", careful);
            Flight f(vehicle, {std::sqrt(28 * 28 - d * d), -d, -h}, {out, 0, 0});
            f.cfg.limits.max_radius_from_home = edge;
            if (careful) f.careful(6);
            else f.configure(f.cfg);
            f.set_shot(station(DR_AZ_COURSE, d, h, kPi));
            double obstacle = 0, longest = 0, fence = 0;
            for (int i = 0; i < 4500; ++i) {
                const double a = 0.01 * i * 1.4 / out;
                f.people[0].vel = {-1.4 * std::sin(a), 1.4 * std::cos(a), 0};
                f.tick();
                if (i < 500) continue;
                farthest[careful] = std::max(farthest[careful], f.distance());
                still[careful] += norm(f.vel) < 0.15 ? 0.01 : 0;
                fence += f.cmd.limit_flags & DR_LIM_GEOFENCE ? 0.01 : 0;
                obstacle = f.cmd.limit_flags & DR_LIM_OBSTACLE ? obstacle + 0.01 : 0;
                longest = std::max(longest, obstacle);
                CHECK(norm(Vec3{f.pos.x, f.pos.y, 0}) < edge + 0.5);
            }
            CHECK(fence > 25);              // that is the reason, and it is the one that is named
            if (!large) CHECK(longest < 1.5);       // Dragon-L has to catch up, and may not fly faster than it can see
            CHECK(f.count(DR_EVT_BLOCKED) == 0);
        }
        INFO("vehicle ", vehicle, " farthest ", farthest[0], " and ", farthest[1], ", still for ", still[0], " and ", still[1], " s");
        CHECK(farthest[0] < 1.2 * d + 4);
        CHECK(farthest[1] < farthest[0] + 0.4 * d);
        CHECK(still[1] < still[0] + 2);
    }
}

TEST_CASE("something on the way to a place outside the area is no reason to give up") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO("vehicle ", vehicle);
        const bool large = vehicle == DR_VEHICLE_L;
        Flight f(vehicle, large ? Vec3{20, -14, -3} : Vec3{26, -9, -3}, {33, 0, 0});
        f.trunks.push_back({large ? 26.0 : 29.0, large ? -10.5 : -7.5, 0.2, 9});
        f.cfg.limits.max_radius_from_home = 30;
        f.careful(10, 3);
        f.set_shot(station(DR_AZ_WORLD, large ? 12 : 5, 3, 0));     // on the far side of the person, 8 and 15 m outside
        f.run(30);
        CHECK(f.count(DR_EVT_BLOCKED) == 0);
        CHECK(f.clearance > (large ? 2.3 : 1.3));
        CHECK(std::hypot(f.pos.x, f.pos.y) > 29);
        CHECK(std::hypot(f.pos.x, f.pos.y) < 30.1);
    }
}

TEST_CASE("when careful the vehicle climbs at its usual speed up to what the owner has released, and says so there") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO("vehicle ", vehicle);
        const bool large = vehicle == DR_VEHICLE_L;
        const double usual = large ? 5 : 3, d = large ? 14 : 5;
        CHECK(dr_vehicle_config(vehicle).careful_ceiling == usual);
        Flight f(vehicle, {0, 0, large ? -2.5 : -1.5}, {d, 0, 0});
        f.careful(6, usual);
        dr_shot rocket = station(DR_AZ_FREE, d, large ? 2.5 : 1.5, kNaN);
        rocket.height_rate = large ? 2.5 : 0.9, rocket.duration = 60;
        double top = 0, fastest = 0;
        const auto fly = [&](double seconds) {
            top = fastest = 0;
            for (int i = 0; i < 100 * seconds; ++i) {
                f.tick();
                top = std::max(top, -f.pos.z), fastest = std::max(fastest, -f.vel.z);
            }
        };
        const auto stopped = [&] { return (f.cmd.limit_flags & DR_LIM_CAREFUL_CEILING) != 0; };
        f.set_shot(rocket);
        fly(0.5);
        CHECK_FALSE(stopped());
        fly(6);
        CHECK(top == doctest::Approx(usual).epsilon(0.04));
        CHECK(-f.pos.z == doctest::Approx(usual).epsilon(0.03));
        CHECK(stopped());
        CHECK((f.cmd.limit_flags & DR_LIM_HEIGHT) != 0);
        f.careful(6, large ? 20 : 7);               // "ceiling 7 metres": the move goes on
        fly(3);
        CHECK(fastest > 0.85 * rocket.height_rate);
        CHECK_FALSE(stopped());
        fly(10);
        CHECK(top == doctest::Approx(large ? 20 : 7).epsilon(0.03));
        CHECK(stopped());
        f.careful(6, 100);                          // more than the vehicle's own limit
        fly(25);
        CHECK(top == doctest::Approx(f.cfg.limits.max_height).epsilon(0.03));
        CHECK((f.cmd.limit_flags & DR_LIM_HEIGHT) != 0);
        CHECK_FALSE(stopped());                     // that is not for the owner to release

        // Down again, below the ceiling that counts then, and no word about it.
        f.careful(6, usual);
        dr_shot down = station(DR_AZ_FREE, d, kNaN, kNaN);
        f.set_shot(down);
        fly(1);
        CHECK_FALSE(stopped());
        fly(130);                                   // at 0.5 m/s, where nothing looks down
        CHECK(-f.pos.z == doctest::Approx(usual).epsilon(0.04));
        down.height_rate = -0.4, down.duration = 4;
        f.set_shot(down);
        fly(8);
        CHECK(top < usual * 1.03);
        CHECK(-f.pos.z == doctest::Approx(usual - 1.6).epsilon(0.05));
        CHECK_FALSE(stopped());
        // In open field the ceiling does not count.
        f.cfg.careful = 0;
        f.configure(f.cfg);
        f.set_shot(station(DR_AZ_FREE, d, usual + 2, kNaN));
        fly(8);
        CHECK(-f.pos.z == doctest::Approx(usual + 2).epsilon(0.03));
    }
}

TEST_CASE("a climb ends at the ceiling, also when the task changes on the way or something below has pushed") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const bool large = vehicle == DR_VEHICLE_L;
        for (int careful : {1, 0}) {
            for (double before : {1.5, 1.0, 0.5, 0.2}) {        // m below the ceiling
                for (int change : {0, 1, 2, 3, 4}) {
                    INFO("vehicle ", vehicle, ", careful ", careful, ", ", before, " m below, change ", change);
                    const double ceiling = careful ? 9 : 12, fastest = dr_vehicle_config(vehicle).limits.max_speed_up;
                    Flight f(vehicle, {0, 0, large ? -2.5 : -1.5}, {large ? 14.0 : 5.0, 0, 0});
                    f.cfg.limits.max_height = 12;
                    f.configure(f.cfg);
                    if (careful) f.careful(6, ceiling);
                    dr_shot rocket = station(DR_AZ_FREE, large ? 14 : 5, large ? 2.5 : 1.5, kNaN);
                    rocket.height_rate = 5;
                    f.set_shot(rocket);
                    while (-f.pos.z < ceiling - before && f.t < 60) f.tick();
                    CHECK(f.vel.z < 0);
                    if (change == 0) dr_core_set_mode(f.core, DR_MODE_HOLD);
                    if (change == 1) f.set_shot(tripod());
                    if (change == 2) {
                        REQUIRE(f.plan({path_item(1, 0, 1, 3)}, {{0, -30, -40}}) == 0);
                        f.start();
                    }
                    if (change == 3) f.agl = 0.3;               // a parasol
                    if (change == 4) {                          // it takes over from the pilot in a fast climb
                        f.guided = 0;
                        f.run(0.1);
                        f.guided = 1;
                        f.pos.z = before - ceiling;
                        f.vel.z = -fastest;
                    }
                    double top = 0;
                    for (int i = 0; i < 1000; ++i) {
                        f.tick();
                        if (change == 3 && i == 150) f.agl = kNaN;
                        top = std::max(top, -f.pos.z);
                    }
                    CHECK(top < ceiling + 0.1 + (change == 3 ? 0.7 * f.cfg.limits.min_agl : change == 4 ? std::max(0.4 * fastest - before, 0.0) : 0.0));
                }
            }
        }
    }
}

TEST_CASE("a path stays below the same heights as a shot") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (bool person : {true, false}) {
            struct Case { int careful; double ceiling, most; };
            for (const Case& c : {Case{1, 20, 8}, Case{1, 5, 8}, Case{0, 3, 8}}) {
                CAPTURE(vehicle);
                CAPTURE(person);
                CAPTURE(c.careful);
                CAPTURE(c.ceiling);
                Loop f({0, 0, -4}, vehicle);
                f.cfg.limits.max_height = c.most;
                f.configure(f.cfg);
                if (c.careful) f.careful(6, c.ceiling);
                f.depth = true;
                f.add({{15, 0, 0}});
                f.face(0);
                if (person) REQUIRE(f.lock(0));
                f.run(0.5);
                const std::vector<Vec3> way{{0, 12, -30}, {-6, 12, -30}};
                const dr_plan_item i = path_item(1, 0, 2, 2);
                REQUIRE(dr_core_set_plan(f.core, &i, 1, way.data(), 2) == 0);
                dr_core_plan_start(f.core, f.t);
                double top = 0;
                uint32_t flags = 0;
                for (int k = 0; k < 4000; ++k) {
                    f.tick();
                    top = std::max(top, -f.pos.z);
                    flags |= f.cmd.limit_flags;
                }
                const double most = c.careful ? std::min(c.ceiling, c.most) : c.most;
                CHECK(top == doctest::Approx(most).epsilon(0.03));
                CHECK((flags & DR_LIM_HEIGHT) != 0);
                CHECK(((flags & DR_LIM_CAREFUL_CEILING) != 0) == (most < c.most));      // more height helps only there
                CHECK(f.count(DR_EVT_PLAN_DONE) == 1);
            }
        }
    }
}

TEST_CASE("waiting in front of a wall, or on its way over it, the vehicle comes down when the owner lowers the ceiling") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO("vehicle ", vehicle);
        const double low = vehicle ? 5 : 3;
        for (double top : {40.0, low + 4}) {        // cannot be flown over; can be until then
            INFO("top ", top);
            Flight f(vehicle, {0, 0, -low}, {vehicle ? 24.0 : 18.0, 0, 0});
            for (double y = -30; y <= 30; y += 0.5) f.trunks.push_back({10, y, 0.3, top});
            f.careful(6, low + (top > 20 ? 4 : 10));
            dr_core_set_mode(f.core, DR_MODE_RETURN);
            if (top > 20) REQUIRE(f.until(DR_EVT_BLOCKED, 60));
            else for (const double end = f.t + 60; -f.pos.z < low + 3 && f.t < end;) f.tick();
            REQUIRE(-f.pos.z > low + 2.9);
            f.careful(6, low);
            f.run(40);          // it sinks slowly, and not while it flies sideways
            CHECK(-f.pos.z < low + 0.3);
        }
    }
}

TEST_CASE("the second half of a move that the ceiling has cut short comes back to where it began") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO("vehicle ", vehicle);
        const bool large = vehicle == DR_VEHICLE_L;
        const double d = large ? 10 : 4, h = large ? 4 : 2, usual = large ? 5 : 3;
        Flight f(vehicle, {0, 0, -h}, {d, 0, 0});
        f.careful(6, usual);
        dr_shot out = station(DR_AZ_FREE, d, h, kNaN), back = station(DR_AZ_FREE, kNaN, kNaN, kNaN);
        out.distance_rate = large ? 2 : 0.9, out.height_rate = large ? 2 : 0.65, out.duration = 8;
        back.distance_rate = -out.distance_rate, back.height_rate = -out.height_rate, back.duration = 8;
        REQUIRE(f.plan({shot_item(1, 11, out), shot_item(2, 17, back)}) == 0);     // with the scanner alone it goes down at the end of its way
        f.start();
        double top = 0, far = 0;
        while (f.count(DR_EVT_PLAN_DONE) == 0 && f.t < 60) {
            f.tick();
            top = std::max(top, -f.pos.z), far = std::max(far, f.distance());
        }
        CHECK(top == doctest::Approx(usual).epsilon(0.03));
        CHECK(far > d + 0.9 * 8 * out.distance_rate);
        CHECK(f.distance() == doctest::Approx(d).epsilon(0.12));    // at the very end it still moves, and may be in the middle of a nod
        CHECK(-f.pos.z < h + 0.3);
        CHECK(-f.pos.z > f.cfg.limits.min_height - 0.05);
        CHECK(f.count(DR_EVT_BLOCKED) == 0);
    }
}

TEST_CASE("way-points that cannot be reached are approached and passed over") {
    SUBCASE("above the ceiling, beyond the geofence, too close to the person") {
        Flight f;
        f.cfg.limits.max_alt_above_home = 6;
        f.cfg.limits.max_radius_from_home = 15;
        f.configure(f.cfg);
        REQUIRE(f.plan({path_item(1, 0, 4, 3)}, {{0, 0, -20}, {0, 40, -4}, {6, 0.5, -4}, {0, 0, -3}}) == 0);
        f.start();
        double top = 0, far = 0, close = kInf;
        while (f.count(DR_EVT_PLAN_DONE) == 0 && f.t < 120) {
            f.tick();
            top = std::max(top, -f.pos.z);
            far = std::max(far, std::hypot(f.pos.x, f.pos.y));
            close = std::min(close, f.distance());
        }
        CHECK(f.count(DR_EVT_PLAN_DONE) == 1);
        CHECK(top > 5);
        CHECK(top < 6.05);
        CHECK(far > 13);
        CHECK(far < 15.05);
        CHECK(close > f.cfg.limits.min_distance - 0.05);
        CHECK(close < f.cfg.limits.min_distance + 1);
        CHECK(norm(f.pos - Vec3{0, 0, -3}) < 0.7);
    }
    SUBCASE("inside a tower") {
        Flight f;
        f.careful(6);
        for (int i = 0; i < 24; ++i) f.trunks.push_back({2 * std::cos(i * kPi / 12), 14 + 2 * std::sin(i * kPi / 12), 0.3, 100});
        REQUIRE(f.plan({path_item(1, 0, 3, 3)}, {{0, 6, -3}, {0, 14, -3}, {0, 24, -3}}) == 0);
        f.start();
        REQUIRE(f.until(DR_EVT_PLAN_DONE, 120));
        CHECK(norm(f.pos - Vec3{0, 24, -3}) < 0.7);
        CHECK(f.clearance > f.cfg.vehicle_radius + 0.8);
        CHECK(f.count(DR_EVT_BLOCKED) == 1);
    }
}

TEST_CASE("over a fence that is too long to go round, and news when there is no way at all") {
    const auto fence = [](Flight& f, double top) {
        for (int i = -40; i <= 40; ++i) f.trunks.push_back({0.4 * i, 8, 0.05, top});
        for (int side : {-1, 1})
            for (int i = 0; i <= 60; ++i) f.trunks.push_back({16.0 * side, 8 - 0.4 * i, 0.05, top});
        for (int i = -40; i <= 40; ++i) f.trunks.push_back({0.4 * i, -16, 0.05, top});
    };
    SUBCASE("low") {
        Flight f;
        f.careful(6);
        fence(f, 4);
        REQUIRE(f.plan({path_item(1, 0, 1, 3)}, {{0, 16, -3}}) == 0);
        f.start();
        REQUIRE(f.until(DR_EVT_PLAN_DONE, 120));
        CHECK(norm(f.pos - Vec3{0, 16, -3}) < 0.7);
        CHECK(f.clearance > f.cfg.vehicle_radius + 0.5);
        CHECK(f.count(DR_EVT_BLOCKED) == 0);
    }
    SUBCASE("high") {
        Flight f;
        f.careful(6, 6.0);
        fence(f, 100);
        REQUIRE(f.plan({path_item(1, 0, 1, 3)}, {{0, 16, -3}}) == 0);
        f.start();
        CHECK(f.until(DR_EVT_BLOCKED, 180));
        CHECK((f.cmd.limit_flags & DR_LIM_CAREFUL_CEILING) != 0);       // farther up there might be a way
        f.run(3);
        CHECK(norm(f.vel) < 0.1);
        CHECK(f.pos.y < 7);
        CHECK(f.count(DR_EVT_PLAN_DONE) == 0);
        CHECK(f.until(DR_EVT_PLAN_DONE, 30));   // nothing is left to do but to hold
        f.run(3);
        CHECK(f.mission.mode == DR_MODE_HOLD);
        CHECK(norm(f.vel) < 0.1);
        CHECK(f.count(DR_EVT_BLOCKED) == 1);
        CHECK(f.clearance > f.cfg.vehicle_radius + 0.5);
        CHECK(-f.pos.z < 6.3);
    }
}

TEST_CASE("coming back over a fence right beside the person") {
    // The way over it takes longer than things are remembered elsewhere, and the shortest return would end too close to it.
    for (bool bushes : {false, true}) {
        INFO("bushes ", bushes);
        Flight f(DR_VEHICLE_S, {0, 0, -2.5}, {bushes ? 12.7 : 12.0, 0, 0});     // its place is not near enough to this side of the fence
        f.careful(6);
        for (int i = -40; i <= 40; ++i) f.trunks.push_back({6.5, 0.4 * i, 0.05, 4});
        for (int i = -12; bushes && i <= 12; ++i)       // nowhere to come down on the other side either
            for (int k = 1; k < 6; ++k) f.trunks.push_back({6.5 + 0.5 * k, 0.5 * i, 0.2, 3});
        dr_core_set_mode(f.core, DR_MODE_RETURN);
        double top = 0;
        const auto fly = [&] {
            const bool over = bushes && f.pos.x > 6.7 && f.pos.x < 9.3 && std::fabs(f.pos.y) < 6.3;
            f.agl = -f.pos.z - (over ? 3 : 0);      // nothing but the rangefinder sees them from above
            f.tick();
            top = std::max(top, -f.pos.z);
        };
        while (f.count(DR_EVT_ARRIVED) == 0 && f.t < 90) fly();
        CHECK(f.count(DR_EVT_ARRIVED) == 1);
        CHECK(top > 4.5);
        CHECK(f.clearance > (bushes ? 0.9 : 1.2));      // min_agl
        CHECK(f.distance() > f.cfg.limits.min_distance);
        CHECK(f.distance() < f.cfg.return_distance + 0.6);
        if (bushes) CHECK(-f.pos.z > 3 + 0.75 * 1.3);
        else CHECK(-f.pos.z == doctest::Approx(f.cfg.return_height).epsilon(0.2));
        // It does not forget the fence while it waits there, although above the bushes the ground seems to be higher than the person's.
        for (const double end = f.t + 60; f.t < end;) fly();
        CHECK(f.clearance > (bushes ? 0.9 : 1.2));
        CHECK(f.pos.x > 6.5 + 1.2);
    }
}

TEST_CASE("a jump of the autopilot's position moves the trail and the path around the person along") {
    Flight f;
    f.people[0].vel = {1.4, 0, 0};
    f.run(10);
    f.hidden[0] = true;
    const Vec3 last = f.people[0].pos;
    f.people[0].vel = {0, 0, 0};
    f.run(f.cfg.coast_time + 0.2);
    const Vec3 jump{25, -14, 2};                // the world as the autopilot sees it: everything is there now
    f.pos = f.pos + jump;
    dr_core_set_mode(f.core, DR_MODE_RETURN);
    double t0 = f.t;
    while (f.mission.return_phase != DR_RET_SEARCH && f.t < t0 + 60) f.tick();
    REQUIRE(f.mission.return_phase == DR_RET_SEARCH);
    CHECK(std::hypot(f.pos.x - last.x - jump.x, f.pos.y - last.y - jump.y) < 1.5);
}

TEST_CASE("a clock that starts again ends everything that runs") {
    Flight f;
    REQUIRE(f.plan({wait_item(1, 50)}) == 0);
    f.start();
    f.run(1);
    CHECK(f.mission.mode == DR_MODE_PLAN);
    f.t = 0;
    f.run(1);
    CHECK(f.mission.mode == DR_MODE_HOLD);
    CHECK(f.mission.item == -1);
    CHECK(f.subject.status == DR_TRACK_IDLE);
    CHECK(norm(f.cmd.vel) == 0);
}

TEST_CASE("somebody right below: the yaw stands still, and their feet stay on the ground") {
    // The bodies here are not those that the core reckons with, and the picture cuts them off, as it is with a real camera.
    enum { kGround, kHead, kNothing };      // what the rangefinder sees: the ground, the head of whoever stands in its beam, or nothing
    for (const int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L})
        for (const int sees : {kGround, kHead, kNothing})
            for (const double beside : {0.1, 0.5, 1.0})
                for (int side = 0; side < 4; ++side) {
                    CAPTURE(vehicle);
                    CAPTURE(sees);
                    CAPTURE(beside);
                    CAPTURE(side);          // to which side of the nose they stand
                    const bool large = vehicle == DR_VEHICLE_L;
                    const double high = large ? 10 : 5, far = large ? 14 : 6;
                    const Vec3 place{beside * std::cos(side * kPi / 2), beside * std::sin(side * kPi / 2), 0};
                    Loop f({0, 0, -high}, vehicle);
                    f.framed = true;
                    f.noise = 0.02;
                    f.add({{far, 0, 0}});
                    f.face(0);
                    f.set_shot(tripod());
                    REQUIRE(f.lock(0));
                    f.careful(6);
                    f.silent = true;
                    const double speed = 1.2, way = norm(Vec2{place.x - far, place.y});
                    f.people[0].vel = {speed * (place.x - far) / way, speed * place.y / way, 0};
                    double turned = 0, height = 0, wrong = 0, aside = 0, lowest = 100;
                    const double there = 1 + way / speed, leaves = there + 45, gone = leaves + 5;
                    for (bool standing = false, walking = false, stopped = false; f.t < gone + 3;) {
                        f.drift = 0.06 * Vec2{std::cos(0.3 * f.t), std::sin(0.3 * f.t)};
                        const bool near = f.distance() < 0.25;
                        f.agl = sees == kNothing ? kNaN : -f.pos.z - (sees == kHead && near ? f.people[0].height : 0.0);
                        if (!standing && f.t > way / speed) f.people[0].vel = {0, 0, 0}, standing = true;
                        if (!walking && f.t > leaves) f.people[0].vel = {-1.2 * std::sin(side * kPi / 2 + 0.6), 1.2 * std::cos(side * kPi / 2 + 0.6), 0}, walking = true;
                        if (!stopped && f.t > gone) f.people[0].vel = {0, 0, 0}, stopped = true;
                        f.tick();
                        lowest = std::min(lowest, -f.pos.z);
                        const double off = std::hypot(f.subject.pos.x - f.people[0].pos.x, f.subject.pos.y - f.people[0].pos.y);
                        if (f.t > there && f.t < leaves) {
                            turned += 0.01 * std::fabs(f.cmd.yaw_rate);
                            height = std::max(height, std::fabs(f.subject.pos.z));
                            if (f.subject.status == DR_TRACK_TRACKING) wrong = std::max(wrong, off);
                        }
                        if (f.t > leaves) aside = std::max(aside, off);
                    }
                    CHECK(turned < deg(90));                    // in 45 s
                    CHECK(height < (large ? 2.0 : 1.0));
                    CHECK(wrong < 0.5);
                    CHECK(aside < 3.5);                         // it may have to turn round first to see them again
                    CHECK(f.subject.status == DR_TRACK_TRACKING);
                    CHECK(std::hypot(f.subject.pos.x - f.people[0].pos.x, f.subject.pos.y - f.people[0].pos.y) < 1.0);
                    CHECK(lowest > high - 0.3);
                }
}

TEST_CASE("the edge of a car or of a hedge below is no slope") {
    for (const int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        CAPTURE(vehicle);
        const bool large = vehicle == DR_VEHICLE_L;
        const double high = large ? 4.8 : 2.7, roof = large ? 2.5 : 1.5;
        Loop f({0, 0, -high}, vehicle);
        f.add({{large ? 14.0 : 6.0, 0, 0}});
        f.face(0);
        f.set_shot(tripod());
        REQUIRE(f.lock(0));
        f.careful(6, high + 0.3);
        double top = 0;
        for (int i = 0; i < 4000; ++i) {
            const bool over = f.t > 5 && std::fmod(f.t, 8.0) < 4;       // it wavers over the edge
            f.agl = -f.pos.z - (over ? roof : 0.0);
            f.tick();
            top = std::max(top, -f.pos.z);
        }
        CHECK(top < high + 0.2);
    }
}

TEST_CASE("somebody right below does not raise the ceiling") {
    for (const int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L})
        for (const bool walls : {true, false})      // on three sides, the only way out is over them; or the scanner has failed and the shot asks for more height
            for (const bool head : {true, false}) { // in the beam of the rangefinder, or it is too high up for that
                CAPTURE(vehicle);
                CAPTURE(walls);
                CAPTURE(head);
                const bool large = vehicle == DR_VEHICLE_L;
                const double high = large ? 10 : 5, ceiling = walls ? (large ? 15 : 8) : high + 0.3, far = large ? 14 : 6, side = large ? 3.6 : 2.4;
                Loop f({0, 0, -high}, vehicle);
                f.framed = true;
                f.noise = 0.02;
                f.add({{far, 0, 0}});
                f.face(0);
                f.set_shot(station(DR_AZ_FREE, large ? 14 : 5, walls ? (large ? 5 : 2.5) : 2 * high, 0));
                REQUIRE(f.lock(0));
                f.careful(6, ceiling);
                if (walls)
                    for (double s = -side; s <= side; s += 0.4) {
                        f.trunks.push_back({-side, s, 0.2, 100});
                        for (double y : {-side, side}) f.trunks.push_back({s, y, 0.2, 100});
                    }
                f.people[0].vel = {-1.2, 0, 0};
                double top = 0;
                bool there = false;
                for (int i = 0; i < 6000; ++i) {
                    if (!there && f.people[0].pos.x < f.pos.x + 0.1) f.people[0].vel = {0, 0, 0}, there = true;
                    f.silent = !walls && f.t > 1;
                    f.agl = head ? -f.pos.z - (f.distance() < 0.25 ? f.people[0].height : 0.0) : kNaN;
                    f.tick();
                    top = std::max(top, -f.pos.z);
                }
                CHECK(there);
                CHECK(top < ceiling + 0.3);
                CHECK(f.clearance > (large ? 1.3 : 0.8));
            }
}

// The pillar stands where the way back would end, and hides the person when the drone is near it.  Its place beside the pillar was the end of
// that way, not of the one to where the person was seen last.
TEST_CASE("a pillar that hides the person at the end of the way back does not stop it there") {
    for (const int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const bool large = vehicle == DR_VEHICLE_L;
        const double home = large ? 9 : 5, start = home + (large ? 14 : 9);
        int flights = 0, failed = 0;
        for (double before = home - 1; before <= home + 1; before += 0.25)      // m from the person to the pillar
            for (double aside = -1; aside <= 1; aside += 0.25)
                for (double close : {1.5, 2.0, 2.5}) {
                    Loop f({0, 0, large ? -5.0 : -2.5}, vehicle);
                    f.framed = true;
                    f.noise = 0.02;
                    f.add({{start, 0, 0}});
                    f.face(0);
                    f.set_shot(tripod());
                    REQUIRE(f.lock(0));
                    f.careful(6);
                    f.depth = true;
                    f.trunks.push_back({start - before, aside, 0.5, 10});
                    f.run(2);
                    dr_core_set_mode(f.core, DR_MODE_RETURN);
                    double gone = kFar;
                    while (f.count(DR_EVT_ARRIVED) + f.count(DR_EVT_RETURN_FAILED) == 0 && f.t < 90) {
                        if (gone == kFar && std::hypot(start - before - f.pos.x, aside - f.pos.y) < close + (large ? 1.5 : 0)) gone = f.t;
                        const Vec3 to = f.people[0].pos - f.pos;
                        const double far = std::hypot(to.x, to.y), x = start - before - f.pos.x, y = aside - f.pos.y;
                        const bool behind = x * to.x + y * to.y > 0 && std::fabs(x * to.y - y * to.x) < 0.5 * far;
                        f.hidden[0] = f.t >= gone && (behind || f.t < gone + 4);
                        f.tick();
                    }
                    ++flights;
                    failed += f.count(DR_EVT_ARRIVED) == 0;
                }
        MESSAGE("vehicle ", vehicle, ": ", failed, " of ", flights, " did not arrive");
        CHECK(failed == 0);
    }
}
