// What the core makes of inputs that are wrong although they look right: a dirty rangefinder, a wrong time, a stranger, a careless plan.
#include "doctest.h"
#include "planner.hpp"
#include "rig.hpp"

using namespace dragon;

namespace {

int fly_path(Loop& f, const std::vector<Vec3>& points, double speed, int aim = DR_AIM_SUBJECT, Vec3 aim_point = {0, 0, 0}) {
    dr_plan_item i{};
    i.kind = DR_ITEM_PATH, i.path_count = static_cast<int>(points.size()), i.speed = speed, i.aim = aim, i.aim_point = aim_point;
    const int result = dr_core_set_plan(f.core, &i, 1, points.data(), i.path_count);
    dr_core_plan_start(f.core, f.t);
    return result;
}

const char* const kNames[] = {"Dragon-S", "Dragon-L"};

// One tick with a rangefinder that says this; the largest height so far.
void tick(Loop& f, double agl, double& top) {
    f.agl = agl;
    f.tick();
    top = std::max(top, -f.pos.z);
}

}  // namespace

// ------------------------------------------------------------------------------------- the rangefinder

TEST_CASE("a dirty, stuck or blocked rangefinder does not carry the vehicle away") {
    // Mud on its window, a leaf that sways in front of it, a value that never changes, and none at all.
    const auto wrong = [](int kind, double t, double least) {
        switch (kind) {
            case 0: return 0.0;
            case 1: return 0.35 * least;
            case 2: return 0.35 * least + 0.14 * std::sin(3 * t);
            default: return 0.02;
        }
    };
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const bool large = vehicle == DR_VEHICLE_L;
        for (int careful : {1, 0}) {
            for (int kind = 0; kind < 4; ++kind) {
                for (int mode : {DR_MODE_SHOT, DR_MODE_HOLD}) {
                    INFO(kNames[vehicle]);
                    CAPTURE(careful);
                    CAPTURE(kind);
                    CAPTURE(mode);
                    const double height = large ? 4 : 2.5, d = large ? 14 : 6;
                    Loop f({-d, 0, -height}, vehicle);
                    const double least = f.cfg.limits.min_agl, released = careful ? (large ? 5 : 3) : f.cfg.limits.max_height;
                    if (careful) f.careful(6, released);
                    f.add({{0, 0, 0}});
                    f.face(0);
                    REQUIRE(f.lock(0));
                    f.set_shot(station(DR_AZ_FREE, d, height, kNaN));
                    double top = 0;
                    for (int i = 0; i < 500; ++i) tick(f, -f.pos.z + f.rng.gauss(0.03), top);
                    CHECK(top < height + 0.1);
                    dr_core_set_mode(f.core, mode);
                    for (int i = 0; i < 6000; ++i) tick(f, wrong(kind, f.t, least), top);
                    CHECK(top < (kind == 1 || kind == 2 ? std::max(released, height) + 0.7 * least : height) + 0.1);
                    CHECK(f.count(DR_EVT_RANGEFINDER) == (kind == 1 || kind == 2 ? 1 : 0));
                    CHECK((f.cmd.limit_flags & DR_LIM_GROUND) == 0);        // it is not used any more ...
                    // ... until it follows again.  Then the vehicle keeps its clearance as before, over a car for example.
                    dr_core_set_mode(f.core, DR_MODE_SHOT);
                    for (double h : {height - 0.7, height}) {
                        f.set_shot(station(DR_AZ_FREE, d, h, kNaN));
                        for (int i = 0; i < 1200; ++i) tick(f, -f.pos.z + f.rng.gauss(0.03), top);
                        CHECK(-f.pos.z == doctest::Approx(h).epsilon(0.05));
                    }
                    for (int i = 0; i < 600; ++i) tick(f, -f.pos.z - (large ? 3.0 : 2.0), top);
                    CHECK(-f.pos.z > (large ? 4.9 : 2.9));
                    CHECK(f.count(DR_EVT_RANGEFINDER) == (kind == 1 || kind == 2 ? 1 : 0));
                }
            }
        }
    }
}

TEST_CASE("whatever the rangefinder says, nothing goes above max_alt_above_home") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (double reading : {0.0, 0.3, 0.8}) {
            INFO(kNames[vehicle]);
            CAPTURE(reading);
            const double d = vehicle == DR_VEHICLE_L ? 14 : 6;
            Loop f({-d, 0, -5.6}, vehicle);
            f.cfg.limits.max_alt_above_home = 6;
            f.configure(f.cfg);
            f.add({{0, 0, -4}});            // on a hill, so that the height that is released is no limit
            f.face(0);
            REQUIRE(f.lock(0));
            double top = 0;
            for (int i = 0; i < 6000; ++i) tick(f, reading, top);
            CHECK(top < 6.05);
        }
    }
}

TEST_CASE("a rangefinder that reads too little does not hide a wall") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const bool large = vehicle == DR_VEHICLE_L;
        const double height = large ? 4 : 2.5;
        for (int careful : {1, 0}) {
            for (double reading : {-1.0, kNaN, 0.0, 0.2, 0.5}) {       // the first: as it is
                INFO(kNames[vehicle]);
                CAPTURE(careful);
                CAPTURE(reading);
                Loop f({0, 0, -height}, vehicle);
                f.reach = 6;
                if (careful) f.careful(6, 10);
                for (int i = -40; i <= 40; ++i) f.trunks.push_back({12.5, 0.5 * i, 0.5, 20});
                f.agl = reading == -1.0 ? height : reading;
                f.run(0.5);
                REQUIRE(fly_path(f, {{40, 0, -height}}, 3, DR_AIM_AHEAD) == 0);
                f.run(20);
                CHECK(f.pos.x > 4);                                    // it does fly
                CHECK(f.clearance > f.cfg.vehicle_radius + 0.8 * f.cfg.obstacle_margin);
            }
        }
    }
}

// ------------------------------------------------------------------------------------- the ground without a rangefinder

TEST_CASE("no way-point takes the vehicle down on to the ground, whether that can be seen or not") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const bool large = vehicle == DR_VEHICLE_L;
        for (int careful : {1, 0}) {
            for (bool person : {true, false}) {
                for (bool sees : {true, false}) {
                    for (double z : {-0.3, 3.0}) {
                        INFO(kNames[vehicle]);
                        CAPTURE(careful);
                        CAPTURE(person);
                        CAPTURE(sees);
                        CAPTURE(z);
                        Loop f({0, 0, -3}, vehicle);
                        if (careful) f.careful(6, large ? 5 : 3);
                        f.depth = true;
                        f.add({{16, 0, 0}});
                        f.face(0);
                        if (person) REQUIRE(f.lock(0));
                        f.agl = sees ? 3 : kNaN;
                        f.run(1);
                        REQUIRE(fly_path(f, {{0, 12, z}, {-12, 12, z}, {-12, 0, z}}, 2) == 0);
                        double low = kInf;
                        for (int i = 0; i < 6000; ++i) {
                            f.agl = sees ? -f.pos.z : kNaN;
                            f.tick();
                            low = std::min(low, -f.pos.z);
                        }
                        CHECK(low > f.cfg.limits.min_height - 0.05);
                        CHECK(low < f.cfg.limits.min_height + (careful ? 0.8 : 0.4));      // but as low as that it does go
                        CHECK(f.count(DR_EVT_PLAN_DONE) == 1);
                    }
                }
            }
        }
    }
}

// ------------------------------------------------------------------------------------- somebody else

TEST_CASE("while the camera looks elsewhere nobody there is taken for the person") {
    // The camera turns to a place where somebody else stands, 9 to 24 m from the person, and back again.
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const double d = vehicle == DR_VEHICLE_L ? 12 : 8;
        for (double turn : {70.0, 90.0, 120.0, 180.0}) {
            for (double looks : {kNaN, 0.5, 0.8}) {
                INFO(kNames[vehicle]);
                CAPTURE(turn);
                CAPTURE(looks);
                Loop f({0, 0, -3}, vehicle);
                f.framed = true;
                const Vec3 other{d * std::cos(deg(turn)), d * std::sin(deg(turn)), 0};
                f.add({{d, 0, 0}});
                f.add({other});
                f.people[0].appearance = looks;
                f.people[1].appearance = looks > 0.6 ? 0.3 : looks;
                f.face(0);
                REQUIRE(f.lock(0));
                f.run(2);
                REQUIRE(fly_path(f, {f.pos - Vec3{3, 0, 0}}, 0.2, DR_AIM_POINT, other + Vec3{0, 0, -1}) == 0);
                bool stranger = false, searched = false;
                for (int i = 0; i < 900; ++i) {
                    f.tick();
                    stranger |= f.seen == 1;
                    searched |= f.subject.status == DR_TRACK_SEARCHING;
                }
                CHECK_FALSE(stranger);
                CHECK(searched);
                CHECK(std::hypot(f.subject.pos.x - d, f.subject.pos.y) < 1);
                // The camera turns back: there they are, and that they look a little different to it does not matter.
                dr_core_set_mode(f.core, DR_MODE_SHOT);
                f.run(8);
                CHECK(f.seen == 0);
                CHECK(f.subject.status == DR_TRACK_TRACKING);
            }
        }
    }
}

TEST_CASE("who comes back into the picture is judged by looks and place together") {
    // They walk out of sight.  Somebody appears `far` metres from where they should be by then, and nobody else.
    struct Case { double looks, far; bool taken; };
    for (const Case& c : {Case{0.8, 0.0, true}, Case{0.8, 9.0, true}, Case{0.5, 0.0, true}, Case{0.5, 3.0, true}, Case{0.5, 9.0, false}, Case{0.5, 15.0, false},
                          Case{0.5, 21.0, false}, Case{0.45, 1.0, true}, Case{0.3, 0.0, false}, Case{kNaN, 2.0, true}, Case{kNaN, 9.0, false}, Case{kNaN, 21.0, false}}) {
        for (double unseen : {1.2, 5.0}) {
            CAPTURE(c.looks);
            CAPTURE(c.far);
            CAPTURE(unseen);
            Loop f({-16, 0, -6}, DR_VEHICLE_L);
            f.add({{0, 0, 0}, {0, 1.2, 0}});
            f.people[0].appearance = 0.8;
            f.face(0);
            REQUIRE(f.lock(0));
            f.set_shot(station(DR_AZ_WORLD, 16, 6, kPi));
            f.run(6);
            f.hidden[0] = true;
            f.run(unseen);
            f.hidden[0] = false;
            const double error = 1 + 0.15 * std::hypot(16, c.far), way = 2.5 * unseen;       // how far they can have come, and how wrong the place may be
            f.people[0].pos = f.people[0].pos + Vec3{0, c.far, 0};
            f.people[0].vel = {0, 0, 0};
            f.people[0].appearance = c.looks;
            f.run(0.8);
            CHECK((f.seen == 0) == (c.taken && (unseen > 2 || c.far < way + error)));
        }
    }
    // Two of them, and nothing tells them apart: neither.  With a good score: that one.
    for (double looks : {0.5, 0.75}) {
        CAPTURE(looks);
        Loop f({-8, 0, -3});
        f.add({{0, 0, 0}});
        f.people[0].appearance = 0.8;
        f.face(0);
        REQUIRE(f.lock(0));
        f.run(2);
        f.hidden[0] = true;
        f.run(3);
        f.add({{0, 2.5, 0}});
        f.hidden[0] = false;
        f.people[0].appearance = looks;
        f.people[1].appearance = 0.5;
        f.run(1);
        CHECK(f.seen == (looks > 0.6 ? 0 : -1));
    }
}

// ------------------------------------------------------------------------------------- time

namespace {

// A vehicle that stands while somebody else turns its camera, and what the core makes of the pictures.
struct Watch {
    Loop f;
    double yaw = 0, el = -0.2;
    Watch(Vec3 at, int vehicle, double tilt) : f(at, vehicle), el(tilt) { f.framed = true, f.guided = 0; }
    void tick() { f.yaw = yaw, f.el = el; f.tick(); }
    void look(double seconds) { for (int i = 0; i < static_cast<int>(seconds * 100 + 0.5); ++i) tick(); }
    bool shows(int person) const {
        dr_detection d;
        return !f.hidden[static_cast<size_t>(person)] && look_framed(f.camera(), f.people[static_cast<size_t>(person)], d);
    }
    // How far the place where the core takes the person to be is from where that one is.
    double error(int person) const {
        const Vec3 d = f.subject.pos - f.people[static_cast<size_t>(person)].pos;
        return std::hypot(d.x, d.y);
    }
};

}  // namespace

TEST_CASE("the pictures of somebody who has left the picture do not count for the next one") {
    // The camera watches a stranger for a while and turns back.  At the edge of the picture the person comes into it.
    struct Looks { double person, stranger; };
    struct Walk { double at_first, then, before_the_turn; };         // m/s to the left as seen from the vehicle, and s
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (double between : {90.0, 120.0, 135.0, 150.0, 170.0}) {
            for (double rate : {45.0, 90.0}) {
                for (const Walk& walk : {Walk{0, 0, 1}, Walk{1.2, 1.2, 1}, Walk{-1.2, -1.2, 1}, Walk{0, -3, 0.6}, Walk{1.2, -3, 0.2}, Walk{1.2, -1.5, 1.5}, Walk{-1.2, -1.5, 1.5}}) {
                    for (const Looks& looks : {Looks{0.97, 0.0}, Looks{0.97, 0.3}, Looks{0.5, 0.5}, Looks{kNaN, kNaN}}) {
                        INFO(kNames[vehicle]);
                        CAPTURE(between);
                        CAPTURE(rate);
                        CAPTURE(walk.at_first);
                        CAPTURE(walk.then);
                        CAPTURE(looks.person);
                        CAPTURE(looks.stranger);
                        const Vec3 along{-std::sin(deg(between)), std::cos(deg(between)), 0};
                        const double stay = 5;
                        Watch w({0, 0, -3}, vehicle, deg(-10));
                        w.f.add({{12, 0, 0}});
                        w.f.add({Vec3{12 * std::cos(deg(between)), 12 * std::sin(deg(between)), 0} - (walk.at_first * (between / rate + 0.5 * stay)) * along});
                        w.f.people[0].appearance = looks.person;
                        w.f.people[1].appearance = looks.stranger;
                        w.look(0.1);
                        REQUIRE(w.f.lock(0));
                        w.look(3);
                        w.f.people[1].vel = walk.at_first * along;
                        for (; w.yaw < deg(between); w.yaw += 0.01 * deg(rate)) w.tick();
                        w.look(stay - walk.before_the_turn);
                        w.f.people[1].vel = walk.then * along;
                        w.look(walk.before_the_turn);
                        CHECK(w.f.seen == -1);
                        double shown = 0, seen = 0, wrong = 0;          // s from the first picture that shows the person, and m
                        bool stranger = false;
                        for (int i = 0; i < 500; ++i) {
                            w.yaw = std::max(w.yaw - 0.01 * deg(rate), 0.0);
                            w.tick();
                            shown += shown > 0 || w.shows(0) ? 0.01 : 0;
                            stranger |= w.f.seen == 1;
                            if (w.f.seen == 0 && seen == 0) seen = shown;
                            if (seen > 0) wrong = std::max(wrong, w.error(0));
                        }
                        CHECK_FALSE(stranger);
                        CHECK(wrong < 2.5);
                        CHECK(seen > 0.09);                 // the third picture
                        CHECK(seen < (looks.person == 0.5 ? 0.65 : 0.3));
                        CHECK(w.f.seen == 0);
                    }
                }
            }
        }
    }
}

TEST_CASE("somebody found again where nobody is, or who looks wrong at the second look, is given up") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        INFO(kNames[vehicle]);
        SUBCASE("a mistake of the detector, and then the person elsewhere in the picture") {
            Watch w({0, 0, -3}, vehicle, deg(-12));
            w.f.add({{10, 0, 0}});
            w.f.add({{9, -5, 0}});          // nobody: a reflection in a window
            w.f.people[0].appearance = 0.95;
            w.f.people[1].appearance = 0.8;
            w.f.hidden[1] = true;
            w.look(0.1);
            REQUIRE(w.f.lock(0));
            w.look(3);
            w.f.hidden[0] = true;
            w.look(4);
            w.f.hidden[1] = false;
            w.look(0.3);
            CHECK(w.f.seen == 1);
            w.f.hidden[1] = true;
            w.f.hidden[0] = false;
            w.look(0.75);
            CHECK(w.f.seen == 0);
            CHECK(w.error(0) < 1.5);
        }
        SUBCASE("a stranger where the person should be, of whom the first comparison says nothing") {
            Watch w({0, 0, -3}, vehicle, deg(-12));
            w.f.add({{10, 0, 0}});
            w.f.add({{10, 2, 0}});
            w.f.people[0].appearance = 0.9;
            w.f.hidden[1] = true;
            w.look(0.1);
            REQUIRE(w.f.lock(0));
            w.look(3);
            for (double unseen : {1.0, 5.0}) {
                CAPTURE(unseen);
                w.f.people[1].appearance = 0.5;
                w.f.hidden[0] = true;
                w.look(unseen);
                w.f.hidden[1] = false;
                w.look(0.8);
                CHECK(w.f.seen == 1);
                w.f.people[1].appearance = 0.3;
                w.look(0.6);
                CHECK(w.f.seen == -1);
                // Nor later, whatever a single comparison says, as long as they do not look right.
                for (int i = 0; i < 20; ++i) {
                    w.f.people[1].appearance = i % 4 == 0 ? 0.5 : 0.3;
                    w.look(0.2);
                    CHECK(w.f.seen != 1);
                }
                w.f.hidden[0] = false;
                w.look(0.5);
                CHECK(w.f.seen == 0);
                CHECK(w.error(0) < 1);
                w.f.hidden[1] = true;
                w.look(4);
            }
        }
        SUBCASE("somebody who crosses their way and hides them") {
            for (double gap : {0.0, 0.05, 0.15, 0.3, 0.45}) {       // s without a box of either of them
                CAPTURE(gap);
                Watch w({0, 0, -3}, vehicle, deg(-12));
                w.f.add({{10, 0, 0}});
                w.f.add({{9.7, -3.0, 0}, {0, 1.0, 0}});
                w.f.people[0].appearance = 0.85;
                w.f.people[1].appearance = 0.33;        // not low enough for one picture to do
                w.look(0.1);
                REQUIRE(w.f.lock(0));
                w.look(2.8);
                CHECK(w.f.seen == 0);
                w.f.hidden[0] = w.f.hidden[1] = true;
                w.look(gap);
                w.f.hidden[1] = false;
                double followed = 0;
                for (int i = 0; i < 80; ++i) w.look(0.05), followed += 0.05 * (w.f.seen == 1);
                CHECK(followed < 1.5);
                CHECK(w.f.seen == -1);
                w.f.hidden[0] = false;
                w.look(0.5);
                CHECK(w.f.seen == 0);
                CHECK(w.error(0) < 1);
            }
        }
    }
}

TEST_CASE("a bad comparison or two after a short gap do not cost the person") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (double gap : {0.15, 0.3, 0.45}) {
            for (double bad : {0.2, 0.4}) {
                INFO(kNames[vehicle], " gap ", gap, " bad for ", bad);
                Watch w({0, 0, -3}, vehicle, deg(-12));
                w.f.add({{10, 0, 0}});
                w.f.people[0].appearance = 0.8;
                w.look(0.1);
                REQUIRE(w.f.lock(0));
                w.look(3);
                for (int i = 0; i < 6; ++i) {
                    w.f.hidden[0] = true;
                    w.look(gap);
                    w.f.hidden[0] = false;
                    w.f.people[0].appearance = 0.3;
                    w.look(bad);
                    CHECK(w.f.seen == 0);
                    w.f.people[0].appearance = 0.8;
                    w.look(0.7);
                    CHECK(w.f.seen == 0);
                }
            }
        }
    }
}

TEST_CASE("missed pictures alone do not put the person in doubt, at any picture rate") {
    // 60 s in view.  The app has lost its certainty about them and hands over what the comparison gives.
    for (double fps : {10.0, 15.0, 30.0}) {
        for (double missed : {0.05, 0.2}) {
            for (double looks : {0.35, 0.5}) {
                for (double beside : {3.5, 1.0}) {              // m from them to somebody else
                    if (looks < 0.4 && beside < 2) continue;    // then the one who looks so wrong may be the other one
                    INFO(fps, " pictures a second, ", missed, " missed, looks ", looks, ", somebody else at ", beside);
                    Watch w({0, 0, -3}, DR_VEHICLE_S, deg(-12));
                    w.f.add({{10, 0, 0}});
                    w.f.add({{10, beside, 0}});
                    w.f.people[0].appearance = 0.85;
                    w.f.people[1].appearance = 0.3;
                    w.f.fps = fps;
                    w.look(0.2);
                    REQUIRE(w.f.lock(0));
                    w.look(3);
                    w.f.missed = missed;
                    w.f.people[0].appearance = looks;
                    double unseen = 0;
                    for (int i = 0; i < 6000; ++i) {
                        w.tick();
                        unseen = w.f.seen == 0 ? 0 : unseen + 0.01;
                        if (unseen > 0.3) w.f.missed = 0;       // this is about short gaps
                        if (unseen == 0) w.f.missed = missed;
                        REQUIRE(unseen < 0.5);
                        CHECK(w.f.seen != 1);
                    }
                }
            }
        }
    }
}

TEST_CASE("the person turns round while somebody behind them overlaps their box") {
    // The app knows the person from the front only.  From behind the comparison gives next to nothing for a while, then more and more.
    struct Turn { double looks, lasts; };
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        const double far = vehicle == DR_VEHICLE_S ? 5 : 14, up = vehicle == DR_VEHICLE_S ? 1.7 : 3.0;
        for (double behind : {12.0, 8.0, 1.0}) {
            for (const Turn& turn : {Turn{0.3, 1}, Turn{0.3, 4}, Turn{0, 1}}) {
                INFO(kNames[vehicle], ", somebody ", behind, " m behind them, looks ", turn.looks, " for ", turn.lasts, " s");
                Watch w({0, 0, -up}, vehicle, -std::atan2(up - 0.9, far));
                w.f.fps = 15;
                w.f.add({{far, 0, 0}});
                const double pace = 1.4 * (far + behind) / 17;
                w.f.add({{far + behind, -3 * pace, 0}});
                w.f.people[0].appearance = 0.9, w.f.people[1].appearance = 0.3;
                w.look(0.2);
                REQUIRE(w.f.lock(0));
                w.look(3);
                w.f.people[1].vel.y = pace;         // walks through behind them
                double since = -1, right = -1, again = -1;      // s since the two boxes overlap, until the comparison gives 0.4 and 0.6, and until they are followed again
                bool lost = false, given_up = false;
                int wrong = 0;                                  // ticks for which somebody else is followed
                for (int i = 0; i < 1200; ++i) {
                    dr_detection a, b;
                    if (since < 0 && look_framed(w.f.camera(), w.f.people[0], a) && look_framed(w.f.camera(), w.f.people[1], b) && a.xn_min < b.xn_max && b.xn_min < a.xn_max) {
                        REQUIRE((a.yn_min < b.yn_max && b.yn_min < a.yn_max));
                        since = 0;
                    }
                    if (since >= 0) {
                        since += 0.01;
                        w.f.people[0].appearance = since < turn.lasts ? turn.looks : std::min(0.9, turn.looks + 0.9 * (since - turn.lasts));
                    }
                    if (right < 0 && since > turn.lasts && w.f.people[0].appearance >= (behind > 5 ? 0.4 : 0.6)) right = since;
                    w.tick();
                    wrong += w.f.seen == 1;
                    lost |= w.f.subject.status > DR_TRACK_COASTING;
                    given_up |= w.f.seen != 0;
                    if (w.f.seen != 0) again = -1;
                    else if (again < 0) again = since;
                }
                REQUIRE(since > 0);
                CHECK(w.f.seen == 0);
                CHECK(w.error(0) < 0.5);
                if (behind > 5) {       // nobody else can be meant: they are followed on, but less than appearance_min is refused at any time
                    CHECK(given_up == (turn.looks < 0.25));
                    CHECK(!lost);
                    CHECK(wrong == 0);
                    if (given_up) CHECK(again < right + 0.15);
                } else {                // whoever is so near may have changed places with them
                    CHECK(given_up);
                    CHECK(wrong < 100);
                    CHECK(again < right + 1);
                }
            }
        }
    }
}

TEST_CASE("how soon somebody whose looks are in doubt after a gap is followed again") {
    // The bare result of the comparison after the gap: right, neither right nor wrong, or wrong for a second.
    struct Looks { double at_first, then, within; };
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (double fps : {10.0, 15.0, 30.0}) {
            for (double gap : {0.3, 1.0, 4.0, 8.0}) {
                for (const Looks& looks : {Looks{0.8, 0.8, 0.45}, Looks{0.5, 0.5, 0.8}, Looks{0.35, 0.75, 2.6}}) {
                    for (bool stranger : {false, true}) {
                        INFO(kNames[vehicle], ", ", fps, " pictures a second, gap ", gap, ", looks ", looks.at_first, ", with a stranger ", stranger);
                        Watch w({0, 0, -3}, vehicle, deg(-12));
                        w.f.add({{10, 0, 0}});
                        w.f.add({{10.5, 2.5, 0}});
                        w.f.people[0].appearance = 0.8;
                        w.f.people[1].appearance = 0.32;
                        w.f.hidden[1] = !stranger;
                        w.f.fps = fps;
                        w.look(0.2);
                        REQUIRE(w.f.lock(0));
                        w.look(3);
                        w.f.hidden[0] = true;
                        w.look(gap);
                        w.f.hidden[0] = false;
                        w.f.people[0].appearance = looks.at_first;
                        double after = 0;       // the last moment without them
                        for (int i = 0; i < 600; ++i) {
                            if (i == 100) w.f.people[0].appearance = looks.then;
                            w.tick();
                            if (w.f.seen != 0) after = 0.01 * (i + 1);
                            CHECK(w.f.seen != 1);
                        }
                        CHECK(after < looks.within);
                    }
                }
            }
        }
    }
}

TEST_CASE("whoever was taken for the person without looking right gives way to somebody who does, for 12 s") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (double looks : {0.5, 0.7, kNaN}) {         // of the one who was taken: neither right nor wrong, right, or not compared
            for (double later : {1.0, 5.0, 10.0, 14.0}) {       // s after that the person comes back into the picture
                INFO(kNames[vehicle], ", looks ", looks, ", the person is back after ", later);
                Watch w({0, 0, -3}, vehicle, deg(-12));
                w.f.add({{10, 0, 0}});
                w.f.add({{10.5, 2.0, 0}});
                w.f.people[0].appearance = 0.9;
                w.f.hidden[1] = true;
                w.look(0.2);
                REQUIRE(w.f.lock(0));
                w.look(3);
                w.f.hidden[0] = true;
                w.look(1);
                w.f.hidden[1] = false;
                w.f.people[1].appearance = looks;
                w.look(later);
                REQUIRE(w.f.seen == 1);
                w.f.hidden[0] = false;
                w.look(0.8);
                const bool in_doubt = (!(looks >= 0.6) && later < 11) || later < 2;
                CHECK(w.f.seen == (in_doubt ? 0 : 1));
                if (in_doubt) CHECK(w.error(0) < 1);
            }
        }
    }
}

TEST_CASE("the person who comes into view again just where somebody walks past is found again") {
    // For one picture, or from then on, they hide the passer-by, whose track goes on with their box.
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (double pace : {0.7, 1.4}) {
            for (double beside : {-0.4, 0.0, 0.4}) {
                for (double hidden : {0.05, 3.0}) {
                    INFO(kNames[vehicle], ", ", beside, " m beside somebody who walks ", pace, " m/s and is hidden for ", hidden, " s");
                    Watch w({0, 0, -3}, vehicle, deg(-10));
                    w.f.add({{10, 0, 0}});
                    w.f.add({{9.5, beside - 6 * pace, 0}, {0, pace, 0}});
                    w.f.people[0].appearance = 0.92, w.f.people[1].appearance = 0.3;
                    w.look(0.2);
                    REQUIRE(w.f.lock(0));
                    w.look(1.8);
                    w.f.hidden[0] = true;
                    w.look(4);
                    CHECK(w.f.seen == -1);
                    w.f.hidden[0] = false, w.f.hidden[1] = true;
                    w.look(hidden);
                    w.f.hidden[1] = false;
                    w.look(3.05 - hidden);
                    CHECK(w.f.seen == 0);
                    CHECK(w.error(0) < 1);
                }
            }
        }
    }
}

TEST_CASE("a box without a score in which somebody goes on who looked wrong is not the person's") {
    // Two people whom the picture hardly keeps apart, and only every fourth picture is compared.
    int strangers = 0, pictures = 0;
    for (int seed = 1; seed <= 40; ++seed) {
        Watch w({0, 0, -3}, seed % 2 ? DR_VEHICLE_S : DR_VEHICLE_L, deg(-12));
        w.f.rng = Rng(static_cast<unsigned long>(seed));
        w.f.noise = 0.04;
        w.f.add({{10, 0, 0}});
        w.f.add({{10.1, 0.1, 0}});
        w.f.people[0].appearance = 0.9;
        w.look(0.05);
        REQUIRE(w.f.lock(0));
        for (int k = 0; k < 120; ++k, ++pictures) {
            w.f.people[0].appearance = k % 4 ? kNaN : 0.9, w.f.people[1].appearance = k % 4 ? kNaN : 0.1;
            w.look(0.05);
            strangers += w.f.seen == 1;
        }
    }
    MESSAGE("somebody else followed in " << strangers << " of " << pictures << " pictures");
    CHECK(strangers < 0.16 * pictures);
}

TEST_CASE("the person given up by mistake is followed again as soon as they look right, whoever was taken for them meanwhile") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (double beside : {0.7, 1.5}) {
            for (double away : {0.0, 1.0}) {            // m nearer to the camera
                for (double wrong : {0.4, 0.8, 1.6}) {  // s for which the comparison is wrong about the person, and then for as long about the other one
                    INFO(kNames[vehicle], ", ", beside, " m beside, ", away, " m nearer, ", wrong, " s");
                    Watch w({0, 0, -3}, vehicle, deg(-12));
                    w.f.add({{10, 0, 0}});
                    w.f.add({{10 - away, beside, 0}});
                    w.f.people[0].appearance = 0.9, w.f.people[1].appearance = 0.2;
                    w.f.hidden[1] = true;       // comes later
                    w.look(0.2);
                    REQUIRE(w.f.lock(0));
                    w.look(3);
                    w.f.hidden[1] = false;
                    w.look(1);
                    w.f.hidden[0] = true;       // one of them covers the other for a moment: from now on they may have changed places
                    w.look(0.3);
                    w.f.hidden[0] = false;
                    w.f.people[0].appearance = 0.3, w.f.people[1].appearance = 0.5;
                    w.look(wrong);
                    w.f.people[1].appearance = 0.2;
                    w.look(wrong);
                    w.f.people[0].appearance = 0.9;
                    w.look(3.0);
                    CHECK(w.f.seen == 0);
                    CHECK(w.error(0) < 1);
                }
            }
        }
    }
}

TEST_CASE("the person gets out of the picture below the vehicle, and nobody far away is taken for them") {
    // In the picture of a wide lens somebody expected right below the vehicle is near everybody.  In metres they are not.
    int cases = 0;
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (double high : {2.3, 2.9, 3.6, 5.0}) {
            for (double near : {0.4, 0.8, 1.3, 1.8}) {
                for (double far : {7.5, 9.0, 12.0, 15.0}) {
                    for (double aside : {0.0, 20.0, 45.0}) {
                        for (double tilt : {-35.0, -45.0, -60.0}) {
                            INFO(kNames[vehicle]);
                            CAPTURE(high);
                            CAPTURE(near);
                            CAPTURE(far);
                            CAPTURE(aside);
                            CAPTURE(tilt);
                            Watch w({0, 0, -high}, vehicle, deg(tilt));
                            w.f.framed = false;
                            w.f.add({{near, 0, 0}});
                            w.f.add({{far * std::cos(deg(aside)), far * std::sin(deg(aside)), 0}});
                            w.f.hidden[1] = true;
                            w.look(0.1);
                            if (!w.f.lock(0)) continue;
                            w.look(1.5);
                            w.f.hidden[0] = true;
                            w.look(0.2);
                            w.f.hidden[1] = false;
                            ++cases;
                            w.tick();
                            for (int i = 0; i < 300; ++i) {
                                w.tick();
                                CHECK(w.f.seen != 1);
                            }
                        }
                    }
                }
            }
        }
    }
    CHECK(cases > 500);
}

TEST_CASE("one step with a wrong time costs neither the person nor what the memory holds") {
    for (double ahead : {0.6, 1.5, 4.0, 3600.0, -3.0, -3600.0}) {
        CAPTURE(ahead);
        Loop f({-6, 0, -2.5});
        f.careful(6, 3);
        for (int i = 0; i < 5; ++i) f.trunks.push_back({-8.5, i - 2.0, 0.3, 9});
        f.add({{0, 0, 0}});
        f.face(0);
        REQUIRE(f.lock(0));
        f.run(3);
        const int known = f.mission.obstacle_count;
        REQUIRE(known > 0);
        CHECK(dr_core_step(f.core, f.t + ahead).valid == 0);
        f.run(0.05);
        CHECK(f.cmd.valid == 1);
        CHECK(f.subject.status == DR_TRACK_TRACKING);
        CHECK(f.mission.obstacle_count >= known);
        f.run(1);
        CHECK(f.seen == 0);
        CHECK(f.cmd.valid == 1);
    }
}

TEST_CASE("after a pause of the caller the flight goes on") {
    for (double pause : {0.45, 0.7, 2.0, 8.0}) {
        CAPTURE(pause);
        Loop f({-6, 0, -2.5});
        f.add({{0, 0, 0}});
        f.face(0);
        REQUIRE(f.lock(0));
        f.run(3);
        f.t += pause;
        f.run(0.3);
        CHECK(f.cmd.valid == 1);
        CHECK(f.cmd.t == doctest::Approx(f.t));
        f.run(6);
        CHECK(f.subject.status == DR_TRACK_TRACKING);
        CHECK(f.seen == 0);
    }
}

TEST_CASE("a stamp ahead of the time does not keep out what comes after it, nor a dead scanner alive") {
    {
        Loop f({-6, 0, -2.5});
        f.add({{0, 0, 0}});
        f.face(0);
        REQUIRE(f.lock(0));
        f.run(3);
        const dr_vehicle_state s{f.t + 0.45, f.pos, f.vel, 0, 0, f.yaw, kNaN, 1, 1};
        dr_core_set_vehicle(f.core, &s);
        f.guided = 0;                       // the pilot takes over
        f.run(0.1);
        CHECK(f.cmd.valid == 0);
    }
    for (double ahead : {0.3, 0.45, 2.0, 4.9}) {
        CAPTURE(ahead);
        Loop f({0, 0, -2.5});
        f.careful(6, 3);
        REQUIRE(fly_path(f, {{200, 0, -2.5}}, 3) == 0);
        f.run(8);
        CHECK(std::hypot(f.vel.x, f.vel.y) > 1);
        f.silent = true;
        dr_core_obstacles(f.core, 3, DR_FRAME_NED, f.t + ahead, nullptr, 0);
        const double x = f.pos.x;
        f.run(0.65);
        const double slower = f.cmd.vel.x;
        CHECK(slower < 1.2);
        f.run(3);
        CHECK(f.pos.x - x < 3);
    }
}

TEST_CASE("with a clock at or below zero and nobody in any picture the vehicle stays where it is") {
    for (int vehicle : {DR_VEHICLE_S, DR_VEHICLE_L}) {
        for (bool careful : {false, true}) {
            for (double start : {100.0, 0.0, -1000.0}) {
                for (Vec3 at : {Vec3{1, 0.5, -2.5}, Vec3{0, 0, -2.5}}) {
                    INFO(kNames[vehicle], careful ? ", careful" : "", ", clock from ", start, ", ", at.x, " m from home");
                    Loop f(at, vehicle);
                    if (careful) f.careful(6);
                    f.t = start;
                    uint32_t flags = 0;
                    for (int i = 0; i < 1000; ++i) f.tick(), flags |= f.cmd.limit_flags;
                    CHECK(f.cmd.valid == 1);
                    CHECK((flags & DR_LIM_BYSTANDER) == 0);
                    CHECK(std::hypot(f.pos.x - at.x, f.pos.y - at.y) < 0.02);
                }
            }
        }
    }
}

TEST_CASE("after a restart of the clock, or with one that began below zero, a careful orbit goes on like at the first start") {
    double turned[3] = {};
    for (int again : {0, 1, 2}) {
        Loop f({-6, 0, -2.5});
        if (again == 2) f.t = -1000;
        f.careful(6, 3);
        f.add({{0, 0, 0}});
        f.face(0);
        REQUIRE(f.lock(0));
        dr_shot orbit = station(DR_AZ_WORLD, 6, 2.5, kNaN);
        orbit.azimuth_rate = 0.3;
        if (again == 1) {
            f.t = 500;
            f.set_shot(orbit);
            f.run(10);
            f.t = 3;
            f.run(0.3);
            REQUIRE(f.lock(0));
        }
        f.set_shot(orbit);
        double last = std::atan2(f.pos.y, f.pos.x);
        for (int i = 0; i < 2000; ++i) {
            f.tick();
            const double a = std::atan2(f.pos.y, f.pos.x);
            turned[again] += wrap(a - last);
            last = a;
        }
    }
    CHECK(turned[0] > 3);
    CHECK(turned[1] == doctest::Approx(turned[0]).epsilon(0.1));
    CHECK(turned[2] == doctest::Approx(turned[0]).epsilon(0.1));
}

// ------------------------------------------------------------------------------------- settings and plans

TEST_CASE("absurd numbers in a plan are refused") {
    Loop f({0, 0, -3});
    f.run(0.1);
    CHECK(fly_path(f, {{2e4, 0, -3}}, 2) == -3);
    CHECK(fly_path(f, {{5e3, 0, -3}}, 2) == 0);
    CHECK(fly_path(f, {{5, 0, -3}}, 2, DR_AIM_POINT, {0, 1e6, 0}) == -10);
    dr_plan_item i{};
    i.kind = DR_ITEM_SHOT, i.duration = 1;
    const auto plan = [&](const dr_shot& s) { i.shot = s; return dr_core_set_plan(f.core, &i, 1, nullptr, 0); };
    CHECK(plan(tripod()) == 0);
    CHECK(plan(station(DR_AZ_FREE, 1e5, 3, 0)) == -6);
    CHECK(plan(station(DR_AZ_FREE, 5, -1e5, 0)) == -6);
    CHECK(plan(station(DR_AZ_WORLD, 5, 3, 1e300)) == -6);
    CHECK(plan(station(3, 5, 3, 0)) == -6);
    CHECK(plan(station(-1, 5, 3, 0)) == -6);
    dr_shot s = tripod();
    s.frame_y = 50;
    CHECK(plan(s) == -6);
}

TEST_CASE("a vehicle wider than the memory of its way can hold is not believed") {
    for (double radius : {2.5, 3.3, 5.0}) {     // instead of 0.2: with that the gap between the trunks is wide enough
        CAPTURE(radius);
        Loop f({-10, 0, -2.5});
        f.cfg.vehicle_radius = radius;
        f.careful(6, 3);
        for (double side : {-2.2, 2.2}) f.trunks.push_back({-7, side, 0.3, 9});
        f.add({{0, 0, 0}});
        f.face(0);
        REQUIRE(f.lock(0));
        f.set_shot(station(DR_AZ_FREE, 5, 2.5, kNaN));
        f.run(15);
        CHECK(f.distance() == doctest::Approx(5).epsilon(0.1));
    }
}
