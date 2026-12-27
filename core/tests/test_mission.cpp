// Modes, flight plans, the way back to the person, the wind limit.
#include "doctest.h"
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

    // Found again while it looks around.
    dr_core_set_mode(f.core, DR_MODE_RETURN);
    f.run(1);
    CHECK(f.mission.return_phase != DR_RET_FAILED);
    f.hidden[0] = false;
    f.people[0].pos = f.pos + Vec3{9, 3, -f.pos.z};
    CHECK(f.until(DR_EVT_ARRIVED, 60));
    CHECK(f.distance() == doctest::Approx(f.cfg.return_distance).epsilon(0.2));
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
        CHECK(d.x < 0);     // on the side of the vehicle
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
    f.people[0].pos = f.pos + Vec3{0, -8, -f.pos.z};
    f.face(0);
    f.t += 1;
    f.telemetry();
    REQUIRE(f.lock(0));                         // somebody else
    dr_core_mission(f.core, &f.mission);
    CHECK_FALSE(f.mission.home_valid);
    f.run(1);
    CHECK(f.mission.home_valid);
    CHECK(norm(f.mission.home_point - f.people[0].pos) < 5);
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

TEST_CASE("holding because nothing can be seen is not being stuck") {
    Flight f;
    f.reach = 2.5;
    REQUIRE(f.plan({path_item(1, 0, 3, 3)}, {{0, 8, -3}, {0, 16, -3}, {0, 24, -3}}) == 0);
    f.start();
    f.run(3);
    const double y = f.pos.y;
    CHECK(y > 2);
    f.silent = true;
    f.run(2);
    const Vec3 held = f.pos;
    f.run(60);
    CHECK((f.cmd.limit_flags & DR_LIM_OBSTACLE) != 0);
    CHECK(norm(f.cmd.vel) < 1e-9);
    CHECK(norm(f.pos - held) < 0.05);
    CHECK(f.count(DR_EVT_BLOCKED) == 0);
    CHECK(f.mission.item == 0);
    f.silent = false;
    std::vector<double> nearest(3, kInf);
    while (f.count(DR_EVT_PLAN_DONE) == 0 && f.t < 200) {
        f.tick();
        for (int i = 0; i < 3; ++i) nearest[static_cast<size_t>(i)] = std::min(nearest[static_cast<size_t>(i)], norm(f.pos - Vec3{0, 8.0 * (i + 1), -3}));
    }
    CHECK(f.count(DR_EVT_PLAN_DONE) == 1);
    for (double d : nearest) CHECK(d < 0.8);    // it has not left out any way-point
    CHECK(f.count(DR_EVT_BLOCKED) == 0);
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
        f.reach = 3.5;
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
        f.reach = 2.5;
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
        f.reach = 2.5;
        f.cfg.limits.max_height = 6;
        f.configure(f.cfg);
        fence(f, 100);
        REQUIRE(f.plan({path_item(1, 0, 1, 3)}, {{0, 16, -3}}) == 0);
        f.start();
        CHECK(f.until(DR_EVT_BLOCKED, 180));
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
