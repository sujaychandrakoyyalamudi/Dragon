// Extended Kalman filter for the subject, data association with other people, and the lock status.
#pragma once

#include "history.hpp"

namespace dragon {

constexpr int kStates = 7;           // feet position (3), velocity (3), log of the apparent-height scale
constexpr int kMaxDetections = 64;   // per frame
constexpr int kProven = 5;           // frames next to the subject after which a person cannot be the subject
constexpr double kHeadRadius = 0.11;    // m
constexpr double kFootReach = 0.12;     // m from the body axis to toes or heel; makes a person seen from above look taller
constexpr double kBodyDepth = 0.12;     // m from the body axis to the surface a range sensor sees
constexpr double kTrackingTime = 0.5;   // s without a detection that still count as tracking
constexpr double kForever = 1e18;

// What the box height of a person did lately, as log(measured / expected).
struct Posture {
    static constexpr int kPast = 8;
    double now, mid;       // averaged over 0.15 s and 0.6 s
    double past[kPast];    // mid during the last 2 s, newest first; stands still during a change of posture
    Vec3 view[kPast];      // how it depended on the person's place at that time, 1/m
    bool begun;
    double seen;           // time of the last one
    double age;            // s since past[0]; negative in the first second
    double changing;       // s since a sudden change, 0 = none
    double learning;       // s left to average the height in the new posture
    double before() const { return past[kPast - 1]; }
    bool busy() const { return changing > 0 || learning > 0; }
};

struct Track {
    double x[kStates];
    double P[kStates][kStates];
    double t;              // time of the estimate
    double last_seen = kNever;
    double upright, upright_var;     // height scale of this person when standing; 0 unless a measured range has shown it
    Posture posture;
    double size;           // of their last box against the expected one, as a logarithm: half hidden, or somebody else?
    Vec2 pace;             // m/s, velocity averaged over a second: does the person walk?
    double trend_u, trend_v, trend;  // averaged normalised innovations; trend is about 1 for a good motion model
    double like;           // to the subject, averaged; NaN = unknown
    int hits;              // frames matched
    int run;               // of them in a row, without a gap, and none in which they looked wrong ...
    double came = kNever;  // ... and when that began
    int together;          // frames matched while the subject was matched to somebody else
    double other_since = kForever;   // when that was enough to know that this is not the subject
    double proven = kNever;          // when it was enough for the last time
    double guarded = kNever;         // until when the vehicle keeps clear of them, whoever they are; never = a first look, nothing yet
    double far;            // m to the side of the camera when last seen
    bool guess;            // that this is still the same person, after a gap, or after a part of them or of the subject was covered by the other
    double beside = kNever;          // when last seen beside the subject: from then on it may be the other way round
    bool used;

    bool other() const { return other_since < kForever; }
    Vec3 pos() const { return {x[0], x[1], x[2]}; }
    Vec3 vel() const { return {x[3], x[4], x[5]}; }
};

// One usable detection.  An edge that the frame cut off is not a measurement.
struct Measurement {
    bool ok;
    bool has_top, has_bottom;
    double u, top, bottom;    // centre column, head edge, feet edge
    double u_var;             // extra variance of u when a side is cut off
    double width;             // 0 = unknown
    double confidence;
    double appearance;        // NaN = unknown
    double range, range_var;  // range NaN = unknown
};

// Where a person should appear in the image.
struct Outline {
    Vec3 feet, head, mid;     // relative to the camera
    Vec3 skull, toes;         // centre of the head; the point of the shoes that is lowest in the image
    double range;             // to the middle of the body
    double u, top, bottom;    // body axis, upper and lower edge of the box, tangent coordinates
};

// Measurement minus prediction with its Jacobian for the states x, y, z and scale.
struct Innovation {
    int n;
    double nu[4], var[4], H[4][4];
    double row_var[4];               // variance of each innovation
    double test_nu[4], test_var[4];  // the same without errors that persist, to judge whether the detection fits
    double m2;     // squared Mahalanobis distance, including a penalty for a dropped edge
    double cost;   // -2 log likelihood
    int use;            // edges used: bit 0 head, bit 1 feet
    double size;        // log(measured / expected box height)
    double size_error;  // the same, NaN if it says nothing about the posture
    Vec3 view;          // its derivative for the person's place
    double step_limit;  // change of size_error in 2 s that neither noise nor a wrong place can explain
    bool ranged;   // the last row is a measured range
    bool level;    // seen from above: says nothing about the height of the ground they stand on
    bool across;   // the bearing (first row) moves them across the line of sight only
};

class Tracker {
public:
    void configure(const dr_config& c) { cfg_ = c; }

    int lock(double t, const CameraPose& cam, double ground_z, const dr_detection* det, int n, int index);
    void release();             // the subject is somebody like everybody else
    void forget();              // everybody: the caller's clock has jumped
    int frame(double t, const CameraPose& cam, double ground_z, const dr_detection* det, int n);

    // Status at time t.  LOST is remembered until the next lock, or until the subject is found when it is still looked for.
    int update_status(double t);
    void look_for_lost(bool on) { looking_ = on; }
    void update_course(const Track& now, bool tracking, double dt);
    Track predicted(double t) const { Track k = subject_; predict(k, t); return k; }
    int bystanders(double t, Bystander out[kMaxOthers]) const;     // everybody else, as far as they are known: how many
    void rebase(Vec3 pivot, Vec3 shift, double turn);

    bool locked() const { return locked_; }
    // NED z of the ground at the subject's feet, for the heights of the flight and the ceiling.  It follows the estimate no faster than
    // people climb, and not at all while they stand right below.
    double level() const { return level_; }
    static constexpr double kSlope = 0.5;     // m that people climb at most per m that they walk
    double course() const { return course_; }
    bool course_valid() const { return course_valid_; }
    double body_height(const Track& k) const { return cfg_.subject_height * std::exp(k.x[6]); }

    // Building blocks, public for the unit tests.
    static Measurement measure(const dr_detection& d);
    void predict(Track& k, double t) const;
    bool outline(const Track& k, const CameraPose& cam, Outline& o) const;
    bool innovate(const Track& k, const Measurement& z, const CameraPose& cam, Innovation& best) const;
    static void update(Track& k, const Innovation& in);
    bool start(Track& k, const Measurement& z, const CameraPose& cam, double t, double ground_z) const;
    bool within_reach(const Track& k, const Measurement& z, const CameraPose& cam) const;
    // `before`: seen from where they were before somebody was last taken for them.
    bool may_be(Vec3 place, double like, double t, Vec3 eye, bool before = false) const;

private:
    void propagate(Track& k, double dt, bool coasting) const;
    void watch_posture(Track& k, const Innovation& in, double dt) const;
    void stand_on(Track& k, const CameraPose& cam, double ground_z, double dt) const;
    void follow_level(const CameraPose& cam, double dt);
    void assign(int n, bool known_people);
    void settle_hidden(double t, const CameraPose& cam);
    int reacquire(double t, const CameraPose& cam, int n);
    void remember(double t, bool away);
    void guard(Track& k, double t, Vec3 eye) const;
    double fit(const Track& k, const Measurement& z, const CameraPose& cam) const;
    void keep(const Track& k, int det, double t, Vec3 eye);
    bool mistaken(double t, int n, Vec3 eye) const;
    double own_looks() const { return compared_ >= look_t_ ? subject_.like : NAN; }     // since somebody else may have taken their place

    dr_config cfg_{};
    Track subject_{};
    Track others_[kMaxOthers]{};
    bool locked_ = false, lost_ = false, looking_ = false;
    double locked_t_ = kNever, frame_t_ = kNever;
    double course_ = 0, level_ = 0;
    Vec3 seen_from_{}, own_{};  // of the camera: last place, and velocity averaged over a second
    Vec3 last_{};               // where the subject was last seen ...
    Vec2 went_{};               // ... and how they walked, m/s
    Track before_{};            // the same three before somebody was last taken for the subject, whom nobody had seen for a while
    Vec3 last_before_{};
    Vec2 went_before_{};
    double found_t_ = kNever;   // when that was
    double look_t_ = kNever, stored_t_ = kNever;  // the same whenever somebody else may have taken their place; when these were kept
    bool sure_ = true;          // that it was no mistake
    double compared_ = kNever;  // when whoever is followed last had a score
    double beside_t_ = kNever;  // when somebody else was last seen beside them in the picture
    int missed_ = 0;            // pictures since the last one with the subject, the newest one included
    bool course_valid_ = false;
    int turn_dir_ = 0;

    // Scratch memory of frame(); row 0 is the subject, row i + 1 is others_[i].
    Measurement z_[kMaxDetections]{};
    double cost_[kMaxOthers + 1][kMaxDetections]{};
    int det_of_[kMaxOthers + 1]{};
    int row_of_[kMaxDetections]{};
};

}  // namespace dragon
