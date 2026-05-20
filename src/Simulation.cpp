#include "Simulation.h"
#include <random>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <cmath>

// ─────────────────────────────────────────────────────────────────────────────
//  Layout constants  (pixels)
// ─────────────────────────────────────────────────────────────────────────────

static constexpr float WIN_W   = 1280.f;
static constexpr float WIN_H   = 720.f;
static constexpr float WORLD_W = 960.f;
static constexpr float PANEL_X = 960.f;
static constexpr float PANEL_W = 320.f;

static constexpr float CX = 480.f;
static constexpr float CY = 360.f;
static constexpr float ROAD_W = 100.f;

static constexpr float IX_L = CX - ROAD_W / 2;   // 430
static constexpr float IX_R = CX + ROAD_W / 2;   // 530
static constexpr float IX_T = CY - ROAD_W / 2;   // 310
static constexpr float IX_B = CY + ROAD_W / 2;   // 410

static constexpr float BW = 12.f;    // car body half-width
static constexpr float BH = 20.f;    // car body half-height
static constexpr float SLOT_GAP = 48.f;

static constexpr float TL_W = 24.f;  // traffic light housing
static constexpr float TL_H = 56.f;
static constexpr float TL_R = 7.f;

static constexpr float ROUND_OUTER_R   = 122.f;
static constexpr float ROUND_ISLAND_R  = 74.f;
static constexpr float ROUND_PATH_R    = 94.f;
static constexpr float ROUND_APPROACH_R = 142.f;

static constexpr float PM = PANEL_X + 10.f;  // panel left margin
static constexpr float CENTER_SCALE = 1.25f; // scale factor to make intersection center larger for smoother turns
static constexpr float MIN_GAP_FRACTION = 0.08f; // minimal progress gap between leader and follower

// ─────────────────────────────────────────────────────────────────────────────
//  Colours
// ─────────────────────────────────────────────────────────────────────────────

static const sf::Color COL_GRASS    ( 34, 100,  34);
static const sf::Color COL_ROAD     ( 50,  52,  58);
static const sf::Color COL_ISECT    ( 62,  64,  70);
static const sf::Color COL_LANE_DIV (255, 220,   0);
static const sf::Color COL_STOP     (255, 255, 255);

static const sf::Color COL_TL_BOX   ( 22,  22,  22);
static const sf::Color COL_TL_POLE  ( 80,  80,  80);
static const sf::Color COL_RED_ON   (220,  35,  35);
static const sf::Color COL_RED_OFF  ( 80,  15,  15);
static const sf::Color COL_YLW_ON   (240, 200,   0);
static const sf::Color COL_YLW_OFF  ( 80,  65,   0);
static const sf::Color COL_GRN_ON   ( 30, 210,  55);
static const sf::Color COL_GRN_OFF  ( 10,  70,  20);

static const sf::Color COL_PANEL_BG ( 20,  25,  35);
static const sf::Color COL_PANEL_DIV( 60,  70,  90);
static const sf::Color COL_TXT_HEAD ( 80, 200, 220);
static const sf::Color COL_TXT_BODY (220, 220, 220);
static const sf::Color COL_TXT_DIM  (120, 120, 120);
static const sf::Color COL_TXT_KEY  (240, 200,  60);
static const sf::Color COL_TXT_RED  (220,  60,  60);
static const sf::Color COL_TXT_GRN  ( 60, 200,  80);
static const sf::Color COL_TXT_YLW  (240, 200,  60);

// ─────────────────────────────────────────────────────────────────────────────
//  RNG
// ─────────────────────────────────────────────────────────────────────────────

static std::mt19937 rng(std::random_device{}());

static float clamp01(float value) {
    return std::max(0.f, std::min(value, 1.f));
}

static sf::Vector2f lerp(const sf::Vector2f& a, const sf::Vector2f& b, float t) {
    return { a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t };
}

static sf::Vector2f inboundTravelVector(Direction d) {
    switch (d) {
        case Direction::NORTH: return { 0.f, 1.f };
        case Direction::SOUTH: return { 0.f, -1.f };
        case Direction::EAST:  return { -1.f, 0.f };
        case Direction::WEST:  return { 1.f, 0.f };
    }
    return { 0.f, 1.f };
}

static sf::Vector2f turnVector(Direction d, RouteKind route) {
    switch (d) {
        case Direction::NORTH:
            switch (route) {
                case RouteKind::STRAIGHT:       return { 0.f, 1.f };
                case RouteKind::QUARTER:        return { -1.f, 0.f };
                case RouteKind::HALF:           return { 0.f, -1.f };
                case RouteKind::THREE_QUARTER:  return { 1.f, 0.f };
                case RouteKind::FULL:           return { 0.f, 1.f };
            }
            break;
        case Direction::SOUTH:
            switch (route) {
                case RouteKind::STRAIGHT:       return { 0.f, -1.f };
                case RouteKind::QUARTER:        return { 1.f, 0.f };
                case RouteKind::HALF:           return { 0.f, 1.f };
                case RouteKind::THREE_QUARTER:  return { -1.f, 0.f };
                case RouteKind::FULL:           return { 0.f, -1.f };
            }
            break;
        case Direction::EAST:
            switch (route) {
                case RouteKind::STRAIGHT:       return { -1.f, 0.f };
                case RouteKind::QUARTER:        return { 0.f, 1.f };
                case RouteKind::HALF:           return { 1.f, 0.f };
                case RouteKind::THREE_QUARTER:  return { 0.f, -1.f };
                case RouteKind::FULL:           return { -1.f, 0.f };
            }
            break;
        case Direction::WEST:
            switch (route) {
                case RouteKind::STRAIGHT:       return { 1.f, 0.f };
                case RouteKind::QUARTER:        return { 0.f, 1.f };
                case RouteKind::HALF:           return { -1.f, 0.f };
                case RouteKind::THREE_QUARTER:  return { 0.f, -1.f };
                case RouteKind::FULL:           return { 1.f, 0.f };
            }
            break;
    }
    return { 0.f, 1.f };
}

static sf::Vector2f routeExitPoint(Direction d, RouteKind route) {
    switch (d) {
        case Direction::NORTH:
            switch (route) {
                case RouteKind::STRAIGHT:       return { 455.f, WIN_H + 70.f };
                case RouteKind::QUARTER:        return { -70.f, 335.f };          // westbound lane
                case RouteKind::HALF:           return { 505.f, -70.f };          // northbound lane (U-turn)
                case RouteKind::THREE_QUARTER:  return { WORLD_W + 70.f, 385.f }; // eastbound lane
                case RouteKind::FULL:           return { 505.f, -70.f };
            }
            break;
        case Direction::SOUTH:
            switch (route) {
                case RouteKind::STRAIGHT:       return { 505.f, -70.f };
                case RouteKind::QUARTER:        return { WORLD_W + 70.f, 385.f }; // eastbound lane
                case RouteKind::HALF:           return { 455.f, WIN_H + 70.f };   // southbound lane (U-turn)
                case RouteKind::THREE_QUARTER:  return { -70.f, 335.f };          // westbound lane
                case RouteKind::FULL:           return { 455.f, WIN_H + 70.f };
            }
            break;
        case Direction::EAST:
            switch (route) {
                case RouteKind::STRAIGHT:       return { -70.f, 335.f };
                case RouteKind::QUARTER:        return { 455.f, WIN_H + 70.f };   // southbound lane (RIGHT TURN)
                case RouteKind::HALF:           return { WORLD_W + 70.f, 385.f }; // eastbound lane (U-turn)
                case RouteKind::THREE_QUARTER:  return { 505.f, -70.f };          // northbound lane (LEFT TURN)
                case RouteKind::FULL:           return { WORLD_W + 70.f, 385.f };
            }
            break;
        case Direction::WEST:
            switch (route) {
                case RouteKind::STRAIGHT:       return { WORLD_W + 70.f, 385.f };
                case RouteKind::QUARTER:        return { 455.f, WIN_H + 70.f };   // southbound lane (RIGHT TURN)
                case RouteKind::HALF:           return { -70.f, 335.f };          // westbound lane (U-turn)
                case RouteKind::THREE_QUARTER:  return { 505.f, -70.f };          // northbound lane (LEFT TURN)
                case RouteKind::FULL:           return { -70.f, 335.f };
            }
            break;
    }
    return { CX, CY };
}

static sf::Vector2f bezierPoint(const sf::Vector2f& p0, const sf::Vector2f& p1,
                                const sf::Vector2f& p2, const sf::Vector2f& p3, float t) {
    float u = 1.f - t;
    float uu = u * u;
    float tt = t * t;
    float uuu = uu * u;
    float ttt = tt * t;
    return {
        uuu * p0.x + 3.f * uu * t * p1.x + 3.f * u * tt * p2.x + ttt * p3.x,
        uuu * p0.y + 3.f * uu * t * p1.y + 3.f * u * tt * p2.y + ttt * p3.y
    };
}

static RouteKind chooseRouteKind(VehicleType type) {
    int roll = std::uniform_int_distribution<>(0, 99)(rng);
    if (type == VehicleType::EMERGENCY) {
        if (roll < 70) return RouteKind::STRAIGHT;
        if (roll < 85) return RouteKind::QUARTER;
        return RouteKind::THREE_QUARTER;
    }
    if (roll < 60) return RouteKind::STRAIGHT;
    if (roll < 80) return RouteKind::QUARTER;
    return RouteKind::THREE_QUARTER;
}

static float routeDurationFor(RouteKind route, VehicleType type) {
    std::uniform_real_distribution<float> jitter(-0.10f, 0.10f);
    float base = 1.7f;
    switch (route) {
        case RouteKind::STRAIGHT:       base = 2.90f; break;
        case RouteKind::QUARTER:        base = 3.60f; break;
        case RouteKind::HALF:           base = 4.40f; break;
        case RouteKind::THREE_QUARTER:  base = 4.30f; break; // wider arc = longer travel
        case RouteKind::FULL:           base = 5.10f; break;
    }
    switch (type) {
        case VehicleType::CAR:       break;
        case VehicleType::BUS:       base *= 1.10f; break;
        case VehicleType::TRUCK:     base *= 1.18f; break;
        case VehicleType::EMERGENCY: base *= 0.88f; break;
    }
    return std::max(0.85f, base + jitter(rng));
}

static std::vector<sf::Vector2f> buildRoutePath(Direction d, RouteKind route,
                                               const sf::Vector2f& startPos) {
    std::vector<sf::Vector2f> path;
    sf::Vector2f p0 = startPos;
    sf::Vector2f p3 = routeExitPoint(d, route);
    sf::Vector2f travel = inboundTravelVector(d);
    sf::Vector2f exitVec = turnVector(d, route);

    // THREE_QUARTER (left turn) needs a wider arc: deeper into the intersection
    // (inLen=100 reaches the far edge, ~IX_B/IX_T) and a long exit tangent
    // (outLen=300 lands p2 well inside the destination road) so the car
    // stays in its lane and never clips through the cross-traffic queue.
    // QUARTER (right turn) also needs wider arcs to avoid cross-traffic queues.
    float inLen  = (route == RouteKind::STRAIGHT)     ? 78.f
                 : (route == RouteKind::QUARTER)      ? 85.f
                 : (route == RouteKind::THREE_QUARTER) ? 100.f
                 :                                       62.f;
    float outLen = (route == RouteKind::STRAIGHT)     ? 78.f
                 : (route == RouteKind::QUARTER)      ? 110.f
                 : (route == RouteKind::THREE_QUARTER) ? 300.f
                 :                                       62.f;

    // Enlarge the effective intersection center to give vehicles more room
    inLen  *= CENTER_SCALE;
    outLen *= CENTER_SCALE;

    sf::Vector2f p1 = { p0.x + travel.x * inLen, p0.y + travel.y * inLen };
    sf::Vector2f p2 = { p3.x - exitVec.x * outLen, p3.y - exitVec.y * outLen };

    int samples = (route == RouteKind::STRAIGHT) ? 18 : (route == RouteKind::THREE_QUARTER ? 40 : 30);
    for (int i = 0; i <= samples; i++) {
        float t = static_cast<float>(i) / static_cast<float>(samples);
        float eased = t * t * (3.f - 2.f * t);
        path.push_back(bezierPoint(p0, p1, p2, p3, eased));
    }
    return path;
}

static sf::Vector2f samplePath(const std::vector<sf::Vector2f>& path, float t) {
    if (path.empty()) return { CX, CY };
    if (path.size() == 1) return path.front();

    std::vector<float> lengths;
    lengths.reserve(path.size() - 1);
    float total = 0.f;
    for (size_t i = 1; i < path.size(); i++) {
        float len = std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
        lengths.push_back(len);
        total += len;
    }
    if (total <= 0.f) return path.back();

    float target = clamp01(t) * total;
    float acc = 0.f;
    for (size_t i = 1; i < path.size(); i++) {
        float len = lengths[i - 1];
        if (acc + len >= target) {
            float local = (len > 0.f) ? (target - acc) / len : 0.f;
            return lerp(path[i - 1], path[i], local);
        }
        acc += len;
    }
    return path.back();
}

static sf::Vector2f pathTangent(const std::vector<sf::Vector2f>& path, float t) {
    if (path.size() < 2) return { 1.f, 0.f };
    float clamped = clamp01(t);
    std::vector<float> lengths;
    lengths.reserve(path.size() - 1);
    float total = 0.f;
    for (size_t i = 1; i < path.size(); i++) {
        float len = std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
        lengths.push_back(len);
        total += len;
    }
    if (total <= 0.f) return { 1.f, 0.f };

    float target = clamped * total;
    float acc = 0.f;
    for (size_t i = 1; i < path.size(); i++) {
        float len = lengths[i - 1];
        if (acc + len >= target) {
            sf::Vector2f delta = { path[i].x - path[i - 1].x, path[i].y - path[i - 1].y };
            float mag = std::hypot(delta.x, delta.y);
            if (mag <= 0.f) return { 1.f, 0.f };
            return { delta.x / mag, delta.y / mag };
        }
        acc += len;
    }
    sf::Vector2f delta = { path.back().x - path[path.size() - 2].x, path.back().y - path[path.size() - 2].y };
    float mag = std::hypot(delta.x, delta.y);
    if (mag <= 0.f) return { 1.f, 0.f };
    return { delta.x / mag, delta.y / mag };
}

static float headingFromTangent(const sf::Vector2f& tangent) {
    float deg = std::atan2(tangent.y, tangent.x) * 180.f / 3.1415926535f;
    float adjusted = deg - 90.f;
    while (adjusted < 0.f) adjusted += 360.f;
    while (adjusted >= 360.f) adjusted -= 360.f;
    return adjusted;
}

static float headingForDirection(Direction d) {
    switch (d) {
        case Direction::NORTH: return 180.f;
        case Direction::SOUTH: return   0.f;
        case Direction::EAST:  return 270.f;
        case Direction::WEST:  return  90.f;
    }
    return 0.f;
}

static float spawnDurationFor(VehicleType type) {
    std::uniform_real_distribution<float> jitter(-0.06f, 0.06f);
    float base = 0.65f;
    switch (type) {
        case VehicleType::CAR:       base = 0.72f; break;
        case VehicleType::BUS:       base = 0.88f; break;
        case VehicleType::TRUCK:     base = 0.98f; break;
        case VehicleType::EMERGENCY: base = 0.62f; break;
    }
    return std::max(0.40f, base + jitter(rng));
}

static int clearanceFor(VehicleType type) {
    switch (type) {
        case VehicleType::CAR:
            return std::uniform_int_distribution<>(3, 4)(rng);
        case VehicleType::BUS:
            return std::uniform_int_distribution<>(4, 5)(rng);
        case VehicleType::TRUCK:
            return std::uniform_int_distribution<>(5, 6)(rng);
        case VehicleType::EMERGENCY:
            return 2;
    }
    return 1;
}

static sf::Vector2f spawnEntryPos(Direction d) {
    switch (d) {
        case Direction::NORTH: return { 455.f, -70.f };
        case Direction::SOUTH: return { 505.f, WIN_H + 70.f };
        case Direction::EAST:  return { WORLD_W + 70.f, 335.f };
        case Direction::WEST:  return { -70.f, 385.f };
    }
    return { CX, CY };
}

// ─────────────────────────────────────────────────────────────────────────────
//  Constructor
// ─────────────────────────────────────────────────────────────────────────────

Simulation::Simulation() {
    // Start with a heavy jam so queues are immediately populated.
    spawnRandom(28);
}

// ─────────────────────────────────────────────────────────────────────────────
//  run()
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::run() {
    // SFML 3: VideoMode takes sf::Vector2u, no style enum
    mWindow.create(sf::VideoMode({(unsigned)WIN_W, (unsigned)WIN_H}),
                   "Smart Traffic Control");
    mWindow.setFramerateLimit(60);

    if (!mFont.openFromFile("C:\\Windows\\Fonts\\arial.ttf"))
        if (!mFont.openFromFile("arial.ttf")) { /* text will render blank */ }

    mLogicClock.restart();
    mBlinkClock.restart();
    mFrameClock.restart();

    while (mWindow.isOpen() && mRunning) {

        // SFML 3 event loop: pollEvent() returns std::optional<sf::Event>
        while (const auto event = mWindow.pollEvent()) {
            if (event->is<sf::Event::Closed>())
                mRunning = false;
            if (event->is<sf::Event::KeyPressed>())
                handleInput(*event);
        }

        if (mLogicClock.getElapsedTime().asSeconds() >= 0.65f) {
            mLogicClock.restart();
            if (!mPaused) update();
        }

        float dt = mFrameClock.restart().asSeconds();
        for (auto& a : mAnimCars) a.elapsed += dt;

        // Enforce leader-follower gap per direction so followers cannot overtake leaders
        for (int di = 0; di < 4; ++di) {
            // collect pointers to anims in this direction
            std::vector<AnimCar*> dirAnims;
            dirAnims.reserve(mAnimCars.size());
            for (auto& a : mAnimCars) {
                if ((int)a.dir == di && a.duration > 0.f) dirAnims.push_back(&a);
            }
            if (dirAnims.size() <= 1) continue;

            // sort by progress (leader first = highest progress)
            std::sort(dirAnims.begin(), dirAnims.end(), [](const AnimCar* A, const AnimCar* B){
                float pA = clamp01(A->elapsed / A->duration);
                float pB = clamp01(B->elapsed / B->duration);
                return pA > pB;
            });

            for (size_t i = 1; i < dirAnims.size(); ++i) {
                AnimCar* leader = dirAnims[i-1];
                AnimCar* follower = dirAnims[i];
                float leaderProg = clamp01(leader->elapsed / leader->duration);
                float maxFollowerProg = std::max(0.f, leaderProg - MIN_GAP_FRACTION);
                float followerProg = clamp01(follower->elapsed / follower->duration);
                if (followerProg > maxFollowerProg) {
                    follower->elapsed = maxFollowerProg * follower->duration;
                }
            }
        }
        mAnimCars.erase(
            std::remove_if(mAnimCars.begin(), mAnimCars.end(),
                [](const AnimCar& a){ return a.elapsed >= a.duration; }),
            mAnimCars.end());

        for (auto& a : mSpawnCars) a.elapsed += dt;
        mSpawnCars.erase(
            std::remove_if(mSpawnCars.begin(), mSpawnCars.end(),
                [](const SpawnCar& a){ return a.elapsed >= a.duration; }),
            mSpawnCars.end());

        mWindow.clear(COL_GRASS);
        drawWorld();
        drawStatsPanel();
        mWindow.display();
    }

    mWindow.close();
}

// ─────────────────────────────────────────────────────────────────────────────
//  Input
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::handleInput(const sf::Event& event) {
    // SFML 3: key data accessed via getIf<>
    const auto* kp = event.getIf<sf::Event::KeyPressed>();
    if (!kp) return;
    switch (kp->code) {
        case sf::Keyboard::Key::Q: mRunning = false;        break;
        case sf::Keyboard::Key::P: mPaused  = !mPaused;     break;
        case sf::Keyboard::Key::E: queueEmergencySpawn();    break; // one-by-one from edge
        case sf::Keyboard::Key::T: queueDeterministicScenario(); break; // deterministic test
        case sf::Keyboard::Key::A: queueRandomSpawns(5);    break; // one-by-one from edge
        default: break;
    }
}

void Simulation::queueDeterministicScenario() {
    // Heavy platoon from EAST
    for (int i = 0; i < 8; ++i) mPendingSpawns.push_back({VehicleType::CAR, Direction::EAST, false});
    // Some opposing vehicles
    for (int i = 0; i < 3; ++i) mPendingSpawns.push_back({VehicleType::CAR, Direction::WEST, false});
    // Small burst from NORTH
    for (int i = 0; i < 2; ++i) mPendingSpawns.push_back({VehicleType::CAR, Direction::NORTH, false});
    // Emergency from SOUTH near the middle of the sequence
    mPendingSpawns.push_back({VehicleType::EMERGENCY, Direction::SOUTH, true});
    mPendingSpawnCooldown = 0;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Spawn helpers
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::spawnRandom(int count) {
    std::uniform_int_distribution<> dDir(0, 3), dType(0, 9);
    for (int i = 0; i < count; i++) {
        Direction d = static_cast<Direction>(dDir(rng));
        int t = dType(rng);
        VehicleType type = (t <= 5) ? VehicleType::CAR
                         : (t <= 7) ? VehicleType::BUS
                                    : VehicleType::TRUCK;
        Vehicle* v = (type == VehicleType::CAR) ? static_cast<Vehicle*>(new Car(d, clearanceFor(type)))
                   : (type == VehicleType::BUS) ? static_cast<Vehicle*>(new Bus(d, clearanceFor(type)))
                                                : static_cast<Vehicle*>(new Truck(d, clearanceFor(type)));
        if (!mIntersection.enqueue(v)) {
            delete v;
        } else {
            mVehicles.emplace_back(v);
            int slot = (int)mIntersection.lane(v->direction()).queue.size() - 1;
            mSpawnCars.push_back({
                v->id(), v->type(), v->direction(),
                spawnEntryPos(v->direction()),
                queueSlotPos(v->direction(), slot),
                0.f, spawnDurationFor(v->type())
            });
        }
    }
}

void Simulation::spawnEmergency() {
    Direction d = static_cast<Direction>(std::uniform_int_distribution<>(0, 3)(rng));
    auto* v = new EmergencyVehicle(d, clearanceFor(VehicleType::EMERGENCY));
    if (!mIntersection.enqueue(v)) {
        delete v;
    } else {
        mVehicles.emplace_back(v);
        int slot = (int)mIntersection.lane(v->direction()).queue.size() - 1;
        mSpawnCars.push_back({
            v->id(), v->type(), v->direction(),
            spawnEntryPos(v->direction()),
            queueSlotPos(v->direction(), slot),
            0.f, spawnDurationFor(v->type())
        });
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Pending spawn queue  (one-by-one edge spawning for 'A' and 'E' keys)
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::queueRandomSpawns(int count) {
    std::uniform_int_distribution<> dDir(0, 3), dType(0, 9);
    for (int i = 0; i < count; i++) {
        Direction d = static_cast<Direction>(dDir(rng));
        int t = dType(rng);
        VehicleType type = (t <= 5) ? VehicleType::CAR
                         : (t <= 7) ? VehicleType::BUS
                                    : VehicleType::TRUCK;
        mPendingSpawns.push_back({type, d, false});
    }
}

void Simulation::queueEmergencySpawn() {
    Direction d = static_cast<Direction>(std::uniform_int_distribution<>(0, 3)(rng));
    // Push to front so the emergency vehicle bypasses any queued regular vehicles
    mPendingSpawns.push_front({VehicleType::EMERGENCY, d, true});
}

void Simulation::processNextPendingSpawn() {
    if (mPendingSpawns.empty()) return;
    const auto ps = mPendingSpawns.front();
    mPendingSpawns.pop_front();

    Vehicle* v = nullptr;
    if (ps.isEmergency) {
        v = new EmergencyVehicle(ps.dir, clearanceFor(VehicleType::EMERGENCY));
    } else {
        v = (ps.type == VehicleType::CAR)
              ? static_cast<Vehicle*>(new Car(ps.dir, clearanceFor(ps.type)))
              : (ps.type == VehicleType::BUS)
                  ? static_cast<Vehicle*>(new Bus(ps.dir, clearanceFor(ps.type)))
                  : static_cast<Vehicle*>(new Truck(ps.dir, clearanceFor(ps.type)));
    }
    if (!mIntersection.enqueue(v)) { delete v; return; }
    mVehicles.emplace_back(v);
    int slot = (int)mIntersection.lane(v->direction()).queue.size() - 1;
    mSpawnCars.push_back({
        v->id(), v->type(), v->direction(),
        spawnEntryPos(v->direction()),
        queueSlotPos(v->direction(), slot),
        0.f, spawnDurationFor(v->type())
    });
}

// ─────────────────────────────────────────────────────────────────────────────
//  update()
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::update() {
    mTick++;

    if (mSpawnCooldown <= 0) {
        spawnRandom(std::uniform_int_distribution<>(1, 1)(rng));
        mSpawnCooldown = std::uniform_int_distribution<>(6, 14)(rng);
    } else {
        mSpawnCooldown--;
    }

    // Drain the user-triggered spawn queue one vehicle at a time (~800 ms apart)
    if (mPendingSpawnCooldown > 0) {
        --mPendingSpawnCooldown;
    } else if (!mPendingSpawns.empty()) {
        processNextPendingSpawn();
        mPendingSpawnCooldown = 2; // 2 ticks × 400 ms = ~800 ms between spawns
    }

    mIntersection.update();

    for (auto* v : mIntersection.drainPassed()) {
        mSpawnCars.erase(
            std::remove_if(mSpawnCars.begin(), mSpawnCars.end(),
                [v](const SpawnCar& a){ return a.vehicleId == v->id(); }),
            mSpawnCars.end());

        RouteKind route = chooseRouteKind(v->type());
        std::vector<sf::Vector2f> path = buildRoutePath(v->direction(), route, queueSlotPos(v->direction(), 0));
        
        // Smart collision avoidance: only animate if path is clear of other vehicles
        if (!pathClear(path, v->direction())) {
            // Path is blocked; re-queue the vehicle to try again next tick
            if (!mIntersection.enqueue(v)) {
                delete v;
            } else {
                // Vehicle stays in intersection queue
            }
            continue;  // Skip animation for this vehicle
        }

        AnimCar anim;
        anim.vehicleId = v->id();
        anim.type      = v->type();
        anim.dir       = v->direction();
        anim.route     = route;
        anim.path      = path;
        anim.elapsed   = 0.f;
        anim.duration  = routeDurationFor(route, v->type());

        // Keep same-direction followers from moving faster than vehicles already ahead of them.
        for (const auto& active : mAnimCars) {
            if (active.dir == anim.dir) {
                anim.duration = std::max(anim.duration, active.duration);
            }
        }

        mAnimCars.push_back(anim);

        mTotalPassed++;
        mVehicles.erase(
            std::remove_if(mVehicles.begin(), mVehicles.end(),
                [v](const auto& u){ return u.get() == v; }),
            mVehicles.end());
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Position helpers
// ─────────────────────────────────────────────────────────────────────────────

sf::Vector2f Simulation::queueSlotPos(Direction d, int slot) const {
    switch (d) {
        case Direction::NORTH: return { 455.f, IX_T - 4.f - BH - slot * SLOT_GAP };
        case Direction::SOUTH: return { 505.f, IX_B + 4.f + BH + slot * SLOT_GAP };
        case Direction::EAST:  return { IX_R + 4.f + BH + slot * SLOT_GAP, 335.f };
        case Direction::WEST:  return { IX_L - 4.f - BH - slot * SLOT_GAP, 385.f };
    }
    return { CX, CY };
}

sf::Vector2f Simulation::crossExitPos(Direction d) const {
    switch (d) {
        case Direction::NORTH: return { 455.f, IX_B + 90.f };
        case Direction::SOUTH: return { 505.f, IX_T - 90.f };
        case Direction::EAST:  return { IX_L - 90.f, 335.f };
        case Direction::WEST:  return { IX_R + 90.f, 385.f };
    }
    return { CX, CY };
}

float Simulation::routeHeading(const AnimCar& car, float t) const {
    sf::Vector2f tangent = pathTangent(car.path, t);
    return headingFromTangent(tangent);
}

sf::Color Simulation::vehicleColor(VehicleType t) const {
    switch (t) {
        case VehicleType::CAR:       return sf::Color( 70, 130, 200);
        case VehicleType::BUS:       return sf::Color(230, 160,  30);
        case VehicleType::TRUCK:     return sf::Color( 90,  90, 140);
        case VehicleType::EMERGENCY: return sf::Color(220,  40,  40);
    }
    return sf::Color::White;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Primitive helpers
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::drawRect(float x, float y, float w, float h, sf::Color col) {
    sf::RectangleShape r({w, h});
    r.setPosition({x, y});
    r.setFillColor(col);
    mWindow.draw(r);
}

void Simulation::drawText(const std::string& str, float x, float y,
                           unsigned size, sf::Color col, bool bold) {
    // SFML 3: font passed to constructor, not setFont()
    sf::Text text(mFont);
    text.setString(str);
    text.setCharacterSize(size);
    text.setFillColor(col);
    if (bold) text.setStyle(sf::Text::Style::Bold);
    text.setPosition({x, y});
    mWindow.draw(text);
}

// ─────────────────────────────────────────────────────────────────────────────
//  drawWorld()
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::drawWorld() {
    drawRoads();
    drawLaneMarkings();
    drawStopLines();
    drawIntersectionMarkings();

    for (int d = 0; d < 4; d++)
        drawQueue(static_cast<Direction>(d));

    for (const auto& a : mAnimCars) {
        float t = clamp01(a.elapsed / a.duration);
        sf::Vector2f pos = samplePath(a.path, t);
        float x = pos.x;
        float y = pos.y;
        drawCar(x, y, a.dir, a.type, "", routeHeading(a, t));
    }

    for (const auto& a : mSpawnCars) {
        float t = clamp01(a.elapsed / a.duration);
        float eased = 1.f - (1.f - t) * (1.f - t);  // ease-out: decelerates near target
        float x = a.startPos.x + (a.endPos.x - a.startPos.x) * eased;
        float y = a.startPos.y + (a.endPos.y - a.startPos.y) * eased;
        drawCar(x, y, a.dir, a.type, "", headingFromTangent({a.endPos.x - a.startPos.x, a.endPos.y - a.startPos.y}));
    }

    drawTrafficLight(IX_L - TL_W - 4.f, IX_T - TL_H - 4.f,
        mIntersection.light(Direction::NORTH));
    drawTrafficLight(IX_R + 4.f,        IX_T - TL_H - 4.f,
        mIntersection.light(Direction::EAST));
    drawTrafficLight(IX_L - TL_W - 4.f, IX_B + 4.f,
        mIntersection.light(Direction::WEST));
    drawTrafficLight(IX_R + 4.f,        IX_B + 4.f,
        mIntersection.light(Direction::SOUTH));
}

// ─────────────────────────────────────────────────────────────────────────────
//  Road geometry
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::drawRoads() {
    drawRect(IX_L, 0.f,   ROAD_W,          IX_T,          COL_ROAD);
    drawRect(IX_L, IX_B,  ROAD_W,          WIN_H - IX_B,  COL_ROAD);
    drawRect(0.f,  IX_T,  IX_L,            ROAD_W,        COL_ROAD);
    drawRect(IX_R, IX_T,  WORLD_W - IX_R,  ROAD_W,        COL_ROAD);

    drawRect(IX_L, IX_T, ROAD_W, ROAD_W, COL_ISECT);
}

void Simulation::drawLaneMarkings() {
    const float ON = 12.f, OFF = 8.f, PER = ON + OFF, LW = 2.f;

    for (float y = 0.f;  y < IX_T;   y += PER) {
        float len = std::min(ON, IX_T - y);
        if (len > 0.f) drawRect(CX - LW/2.f, y, LW, len, COL_LANE_DIV);
    }
    for (float y = IX_B; y < WIN_H;  y += PER) {
        float len = std::min(ON, WIN_H - y);
        if (len > 0.f) drawRect(CX - LW/2.f, y, LW, len, COL_LANE_DIV);
    }
    for (float x = 0.f;  x < IX_L;   x += PER) {
        float len = std::min(ON, IX_L - x);
        if (len > 0.f) drawRect(x, CY - LW/2.f, len, LW, COL_LANE_DIV);
    }
    for (float x = IX_R; x < WORLD_W; x += PER) {
        float len = std::min(ON, WORLD_W - x);
        if (len > 0.f) drawRect(x, CY - LW/2.f, len, LW, COL_LANE_DIV);
    }

}

void Simulation::drawStopLines() {
    const float SW = 3.f;
    drawRect(IX_L,      IX_T - SW, ROAD_W, SW,     COL_STOP);
    drawRect(IX_L,      IX_B,      ROAD_W, SW,     COL_STOP);
    drawRect(IX_L - SW, IX_T,      SW,     ROAD_W, COL_STOP);
    drawRect(IX_R,      IX_T,      SW,     ROAD_W, COL_STOP);
}

void Simulation::drawIntersectionMarkings() {
    // Road edge lines — white 2px borders along outer road edges
    const float EW = 2.f;
    const sf::Color COL_EDGE(200, 200, 200);
    // North arm edges
    drawRect(IX_L - EW, 0.f,  EW, IX_T, COL_EDGE);
    drawRect(IX_R,      0.f,  EW, IX_T, COL_EDGE);
    // South arm edges
    drawRect(IX_L - EW, IX_B, EW, WIN_H - IX_B, COL_EDGE);
    drawRect(IX_R,      IX_B, EW, WIN_H - IX_B, COL_EDGE);
    // West arm edges
    drawRect(0.f,  IX_T - EW, IX_L, EW, COL_EDGE);
    drawRect(0.f,  IX_B,      IX_L, EW, COL_EDGE);
    // East arm edges
    drawRect(IX_R, IX_T - EW, WORLD_W - IX_R, EW, COL_EDGE);
    drawRect(IX_R, IX_B,      WORLD_W - IX_R, EW, COL_EDGE);

    // Crosswalk stripes — 5 white stripes per arm, 8px outside stop line
    const float CS = 6.f;   // stripe height/width
    const float CG = 4.f;   // gap between stripes
    const int   CN = 5;     // stripe count
    const sf::Color COL_CW(240, 240, 240);
    for (int i = 0; i < CN; i++) {
        float off = 10.f + i * (CS + CG);
        // North crosswalk (above stop line, full road width)
        drawRect(IX_L, IX_T - off - CS, ROAD_W, CS, COL_CW);
        // South crosswalk (below stop line)
        drawRect(IX_L, IX_B + off, ROAD_W, CS, COL_CW);
        // West crosswalk (left of stop line)
        drawRect(IX_L - off - CS, IX_T, CS, ROAD_W, COL_CW);
        // East crosswalk (right of stop line)
        drawRect(IX_R + off, IX_T, CS, ROAD_W, COL_CW);
    }

    // Lane guide lines through intersection — dashed yellow continuing center dividers
    const float ON = 12.f, OFF = 8.f, PER = ON + OFF, LW = 2.f;
    for (float y = IX_T; y < IX_B; y += PER) {
        float len = std::min(ON, IX_B - y);
        if (len > 0.f) drawRect(CX - LW / 2.f, y, LW, len, COL_LANE_DIV);
    }
    for (float x = IX_L; x < IX_R; x += PER) {
        float len = std::min(ON, IX_R - x);
        if (len > 0.f) drawRect(x, CY - LW / 2.f, len, LW, COL_LANE_DIV);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  drawQueue()
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::drawQueue(Direction d) {
    const auto& q = mIntersection.lane(d).queue;
    int count = std::min((int)q.size(), 6);
    for (int i = 0; i < count; i++) {
        Vehicle* v  = q[i];
        bool spawning = std::any_of(mSpawnCars.begin(), mSpawnCars.end(),
            [v](const SpawnCar& a){ return a.vehicleId == v->id(); });
        if (spawning) continue;
        auto     pos = queueSlotPos(d, i);
        drawCar(pos.x, pos.y, d, v->type(), v->label());
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  drawTrafficLight()
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::drawTrafficLight(float bx, float by, LightState state) {
    drawRect(bx + TL_W/2.f - 2.f, by + TL_H, 4.f, 20.f, COL_TL_POLE);

    sf::RectangleShape box({TL_W, TL_H});
    box.setPosition({bx, by});
    box.setFillColor(COL_TL_BOX);
    box.setOutlineColor(sf::Color(50, 50, 50));
    box.setOutlineThickness(1.f);
    mWindow.draw(box);

    float spacing = TL_H / 4.f;
    float centerX = bx + TL_W / 2.f;

    struct Signal { float cy; sf::Color on; sf::Color off; LightState match; };
    Signal sigs[3] = {
        { by + spacing,        COL_RED_ON, COL_RED_OFF, LightState::RED },
        { by + spacing * 2.f,  COL_YLW_ON, COL_YLW_OFF, LightState::YELLOW },
        { by + spacing * 3.f,  COL_GRN_ON, COL_GRN_OFF, LightState::GREEN },
    };

    for (const auto& s : sigs) {
        sf::CircleShape c(TL_R);
        c.setOrigin({TL_R, TL_R});
        c.setFillColor(state == s.match ? s.on : s.off);
        c.setPosition({centerX, s.cy});
        mWindow.draw(c);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  drawCar()  — top-down procedural shape, rotated by travel direction
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::drawCar(float cx, float cy, Direction dir,
                          VehicleType type, const std::string& label,
                          float headingDeg) {
    float angle = std::isnan(headingDeg) ? headingForDirection(dir) : headingDeg;

    // SFML 3: translate takes Vector2f, rotate takes sf::Angle
    sf::Transform tf;
    tf.translate({cx, cy}).rotate(sf::degrees(angle));
    sf::RenderStates rs(tf);

    sf::Color body = vehicleColor(type);

    // Body
    {
        sf::RectangleShape r({BW * 2.f, BH * 2.f});
        r.setOrigin({BW, BH});
        r.setPosition({0.f, 0.f});
        r.setFillColor(body);
        mWindow.draw(r, rs);
    }

    // Truck: darker cargo block over rear portion
    if (type == VehicleType::TRUCK) {
        sf::RectangleShape cargo({BW * 1.8f, BH * 1.3f});
        cargo.setOrigin({BW * 0.9f, 0.f});
        cargo.setFillColor(sf::Color(60, 60, 105));
        cargo.setPosition({0.f, BH * 0.15f});
        mWindow.draw(cargo, rs);
    }

    // Windshield (front, light blue)
    {
        sf::RectangleShape ws({BW * 1.5f, BH * 0.38f});
        ws.setOrigin({BW * 0.75f, BH * 0.19f});
        ws.setFillColor(sf::Color(180, 220, 255, 210));
        ws.setPosition({0.f, -BH * 0.48f});
        mWindow.draw(ws, rs);
    }

    // Rear window
    {
        sf::RectangleShape rw({BW * 1.5f, BH * 0.30f});
        rw.setOrigin({BW * 0.75f, BH * 0.15f});
        rw.setFillColor(sf::Color(140, 180, 225, 190));
        rw.setPosition({0.f, BH * 0.52f});
        mWindow.draw(rw, rs);
    }

    // Wheels (four circles)
    {
        sf::CircleShape wheel(3.5f);
        wheel.setOrigin({3.5f, 3.5f});
        wheel.setFillColor(sf::Color(18, 18, 18));
        const float wx[2] = { -BW * 0.82f, BW * 0.82f };
        const float wy[2] = { -BH * 0.70f, BH * 0.70f };
        for (float dx : wx) {
            for (float dy : wy) {
                wheel.setPosition({dx, dy});
                mWindow.draw(wheel, rs);
            }
        }
    }

    // Headlights (front)
    {
        sf::CircleShape hl(2.5f);
        hl.setOrigin({2.5f, 2.5f});
        hl.setFillColor(sf::Color(255, 240, 150));
        const float hx[2] = { -BW * 0.55f, BW * 0.55f };
        for (float dx : hx) {
            hl.setPosition({dx, -BH + 2.5f});
            mWindow.draw(hl, rs);
        }
    }

    // Tail lights (rear)
    {
        sf::CircleShape tl(2.f);
        tl.setOrigin({2.f, 2.f});
        tl.setFillColor(sf::Color(200, 30, 30));
        const float tx[2] = { -BW * 0.55f, BW * 0.55f };
        for (float dx : tx) {
            tl.setPosition({dx, BH - 2.f});
            mWindow.draw(tl, rs);
        }
    }

    // Emergency light bar (flashes red / blue)
    if (type == VehicleType::EMERGENCY) {
        float t = mBlinkClock.getElapsedTime().asSeconds();
        bool  blue = (std::fmod(t, 0.5f) < 0.25f);
        sf::RectangleShape bar({BW * 1.6f, 4.f});
        bar.setOrigin({BW * 0.8f, 2.f});
        bar.setFillColor(blue ? sf::Color(50, 50, 255) : sf::Color(255, 60, 60));
        bar.setPosition({0.f, -BH * 0.12f});
        mWindow.draw(bar, rs);
    }

    // Label (drawn unrotated in world space)
    if (!label.empty()) {
        sf::Vector2f pos = tf.transformPoint({0.f, 0.f});
        sf::Text txt(mFont);
        txt.setString(label);
        txt.setCharacterSize(9);
        txt.setFillColor(sf::Color(255, 255, 255, 230));
        sf::FloatRect b = txt.getLocalBounds();
        txt.setOrigin({b.position.x + b.size.x / 2.f,
                       b.position.y + b.size.y / 2.f});
        txt.setPosition(pos);
        mWindow.draw(txt);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  drawStatsPanel()
// ─────────────────────────────────────────────────────────────────────────────

void Simulation::drawStatsPanel() {
    drawRect(PANEL_X, 0.f, PANEL_W, WIN_H, COL_PANEL_BG);
    drawRect(PANEL_X, 0.f, 2.f,     WIN_H, COL_PANEL_DIV);

    auto divLine = [&](float y) {
        drawRect(PM, y, PANEL_W - 20.f, 1.f, COL_PANEL_DIV);
    };

    float y = 12.f;

    drawText("SMART TRAFFIC CONTROL", PM, y, 13, COL_TXT_BODY, true);  y += 20.f;
    drawText("Intersection Simulation",  PM, y, 10, COL_TXT_DIM);       y += 20.f;
    divLine(y); y += 10.f;

    // Signal state
    drawText("SIGNAL STATE", PM, y, 12, COL_TXT_HEAD, true); y += 18.f;

    Phase       ph    = mIntersection.phase();
    std::string phStr;
    sf::Color   phCol = COL_TXT_GRN;
    switch (ph) {
        case Phase::NS_GREEN:  phStr = "NS_GREEN";  phCol = COL_TXT_GRN; break;
        case Phase::NS_YELLOW: phStr = "NS_YELLOW"; phCol = COL_TXT_YLW; break;
        case Phase::EW_GREEN:  phStr = "EW_GREEN";  phCol = COL_TXT_GRN; break;
        case Phase::EW_YELLOW: phStr = "EW_YELLOW"; phCol = COL_TXT_YLW; break;
        case Phase::EMERGENCY: phStr = "EMERGENCY"; phCol = COL_TXT_RED; break;
    }
    drawText("Phase: " + phStr, PM, y, 12, phCol); y += 16.f;

    {
        bool  isYel = (ph == Phase::NS_YELLOW || ph == Phase::EW_YELLOW);
        int   maxT  = isYel ? Intersection::YELLOW_DUR : mIntersection.greenDur();
        int   cur   = mIntersection.timer();
        float barW  = 170.f;
        float fill  = (maxT > 0) ? std::min((float)cur / maxT * barW, barW) : 0.f;
        drawRect(PM,        y + 2.f, fill,       12.f, phCol);
        drawRect(PM + fill, y + 2.f, barW - fill, 12.f, sf::Color(40, 45, 58));
        drawText(std::to_string(cur) + "/" + std::to_string(maxT),
                 PM + barW + 6.f, y, 11, COL_TXT_DIM);
        y += 20.f;
    }
    {
        std::ostringstream ts;
        ts << "Tick: " << std::setw(4) << std::setfill('0') << mTick;
        drawText(ts.str(), PM, y, 11, COL_TXT_DIM);
        y += 20.f;
    }
    divLine(y); y += 10.f;

    // Traffic lights
    drawText("TRAFFIC LIGHTS", PM, y, 12, COL_TXT_HEAD, true); y += 18.f;
    const char* dnames[] = { "N", "S", "E", "W" };
    for (int i = 0; i < 4; i++) {
        Direction  d  = static_cast<Direction>(i);
        LightState st = mIntersection.light(d);
        sf::Color dotCol = (st == LightState::GREEN)  ? COL_GRN_ON :
                           (st == LightState::YELLOW) ? COL_YLW_ON : COL_RED_ON;
        sf::Color lblCol = (st == LightState::GREEN)  ? COL_TXT_GRN :
                           (st == LightState::YELLOW) ? COL_TXT_YLW : COL_TXT_RED;
        drawText(std::string(dnames[i]) + ":", PM, y, 12, COL_TXT_BODY);
        sf::CircleShape dot(6.f);
        dot.setOrigin({6.f, 6.f});
        dot.setFillColor(dotCol);
        dot.setPosition({PM + 26.f, y + 7.f});
        mWindow.draw(dot);
        std::string stStr = (st == LightState::GREEN)  ? "GREEN" :
                            (st == LightState::YELLOW) ? "YELLOW" : "RED";
        drawText(stStr, PM + 42.f, y, 12, lblCol);
        y += 18.f;
    }
    y += 4.f;
    divLine(y); y += 10.f;

    // Congestion
    drawText("CONGESTION", PM, y, 12, COL_TXT_HEAD, true); y += 18.f;
    for (int i = 0; i < 4; i++) {
        Direction       d   = static_cast<Direction>(i);
        int             sz  = (int)mIntersection.lane(d).queue.size();
        CongestionLevel lvl = mIntersection.congestion(d);
        sf::Color barCol = (lvl == CongestionLevel::HIGH)   ? COL_TXT_RED :
                           (lvl == CongestionLevel::MEDIUM) ? COL_TXT_YLW : COL_TXT_GRN;
        drawText(std::string(dnames[i]) + ":", PM, y, 12, COL_TXT_BODY);
        float barW = 100.f;
        float fill = std::min((float)sz / Intersection::MAX_QUEUE * barW, barW);
        drawRect(PM + 20.f,        y + 2.f, fill,        12.f, barCol);
        drawRect(PM + 20.f + fill, y + 2.f, barW - fill, 12.f, sf::Color(40, 45, 58));
        drawText(std::to_string(sz) + "v", PM + 126.f, y, 11, COL_TXT_DIM);
        y += 17.f;
    }
    y += 5.f;
    divLine(y); y += 10.f;

    // Arrival / departure rates (EWMA)
    drawText("ARR RATES (v/tick)", PM, y, 12, COL_TXT_HEAD, true); y += 18.f;
    for (int i = 0; i < 4; ++i) {
        Direction d = static_cast<Direction>(i);
        float ar = mIntersection.arrivalRate(d);
        float dr = mIntersection.departureRate(d);
        std::ostringstream ss; ss << (char)('N' + i) << ": " << std::fixed << std::setprecision(2) << ar << "/" << dr;
        drawText(ss.str(), PM, y, 11, COL_TXT_DIM);
        y += 14.f;
    }
    y += 6.f;
    divLine(y); y += 10.f;

    // Vehicle list
    drawText("VEHICLES (" + std::to_string(mVehicles.size()) + ")",
             PM, y, 12, COL_TXT_HEAD, true);
    y += 18.f;
    int shown = 0;
    for (auto& up : mVehicles) {
        if (shown >= 7) break;
        auto* v     = up.get();
        bool  emerg = v->hasPriority();
        bool  green = mIntersection.light(v->direction()) == LightState::GREEN;
        sf::Color vCol = emerg ? COL_TXT_RED : green ? COL_TXT_GRN : COL_TXT_BODY;
        std::string pfx;
        switch (v->type()) {
            case VehicleType::CAR:       pfx = "[C]"; break;
            case VehicleType::BUS:       pfx = "[B]"; break;
            case VehicleType::TRUCK:     pfx = "[T]"; break;
            case VehicleType::EMERGENCY: pfx = "[E]"; break;
        }
        std::string dirS(dirToStr(v->direction()));
        std::string line = pfx + " " + v->label()
                         + "  " + dirS.substr(0, 1)
                         + "  W:" + std::to_string(v->waitTime()) + "s";
        drawText(line, PM, y, 11, vCol);
        y += 16.f;
        shown++;
    }
    if (mVehicles.empty()) { drawText("(none)", PM, y, 11, COL_TXT_DIM); y += 16.f; }
    y += 4.f;
    divLine(y); y += 10.f;

    // Statistics
    drawText("STATISTICS", PM, y, 12, COL_TXT_HEAD, true); y += 18.f;
    drawText("Total Passed: " + std::to_string(mTotalPassed), PM, y, 11, COL_TXT_BODY);
    y += 16.f;
    drawText("Emergency Events: " + std::to_string(mIntersection.emergCount()),
             PM, y, 11, COL_TXT_BODY);
    y += 16.f;
    {
        std::ostringstream ps;
        ps << "N:" << mIntersection.passed(Direction::NORTH)
           << "  S:" << mIntersection.passed(Direction::SOUTH)
           << "  E:" << mIntersection.passed(Direction::EAST)
           << "  W:" << mIntersection.passed(Direction::WEST);
        drawText(ps.str(), PM, y, 11, COL_TXT_DIM);
        y += 20.f;
    }
    divLine(y); y += 10.f;

    // Key hints
    drawText("[E] Spawn Emergency", PM, y, 11, COL_TXT_KEY); y += 15.f;
    drawText("[A] Add 5 Vehicles",  PM, y, 11, COL_TXT_KEY); y += 15.f;
    drawText("[P] Pause / Resume",  PM, y, 11, COL_TXT_KEY); y += 15.f;
    drawText("[Q] Quit",            PM, y, 11, COL_TXT_KEY); y += 20.f;

    if (mPaused) {
        drawRect(PM, y, PANEL_W - 20.f, 26.f, sf::Color(80, 20, 20));
        drawText("**  PAUSED  **", PM + 30.f, y + 5.f, 13, sf::Color(255, 80, 80), true);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Collision detection
// ─────────────────────────────────────────────────────────────────────────────

bool Simulation::pathClear(const std::vector<sf::Vector2f>& newPath, Direction incomingDir) const {
    if (newPath.empty()) return true;

    const float MIN_DIST = BW * 2.5f;  // Safety margin between vehicles
    const float MIN_DIST_SQ = MIN_DIST * MIN_DIST;
    const float CORE_PAD = 22.f;
    const float CORE_L = IX_L - CORE_PAD;
    const float CORE_R = IX_R + CORE_PAD;
    const float CORE_T = IX_T - CORE_PAD;
    const float CORE_B = IX_B + CORE_PAD;

    auto inCore = [&](const sf::Vector2f& p) {
        return p.x >= CORE_L && p.x <= CORE_R && p.y >= CORE_T && p.y <= CORE_B;
    };

    // Only check against already-animated vehicles currently in the intersection
    for (const auto& anim : mAnimCars) {
        if (anim.dir == incomingDir) {
            continue;
        }

        // Sample key points along the animated vehicle's path
        for (size_t i = 0; i < anim.path.size(); i += std::max(size_t(1), anim.path.size() / 15)) {
            sf::Vector2f existingPos = anim.path[i];
            if (!inCore(existingPos)) continue;

            // derive tangent for the animated path at this sample
            sf::Vector2f tA;
            if (i + 1 < anim.path.size()) tA = { anim.path[i+1].x - anim.path[i].x, anim.path[i+1].y - anim.path[i].y };
            else if (i > 0) tA = { anim.path[i].x - anim.path[i-1].x, anim.path[i].y - anim.path[i-1].y };
            float magA = std::hypot(tA.x, tA.y);

            // Check if new vehicle's path comes too close
            for (size_t j = 0; j < newPath.size(); ++j) {
                const auto& newPos = newPath[j];
                if (!inCore(newPos)) continue;

                float dx = newPos.x - existingPos.x;
                float dy = newPos.y - existingPos.y;
                float distSq = dx * dx + dy * dy;

                // compute tangent for new path at j
                sf::Vector2f tB;
                if (j + 1 < newPath.size()) tB = { newPath[j+1].x - newPath[j].x, newPath[j+1].y - newPath[j].y };
                else if (j > 0) tB = { newPath[j].x - newPath[j-1].x, newPath[j].y - newPath[j-1].y };
                float magB = std::hypot(tB.x, tB.y);

                // If both tangents are valid, check their alignment. If they are nearly parallel
                // in the same direction (dot > 0.92), allow — this is likely a following/fleet movement.
                if (magA > 0.f && magB > 0.f) {
                    float dot = (tA.x * tB.x + tA.y * tB.y) / (magA * magB);
                    if (dot > 0.92f) {
                        continue; // moving nearly parallel in the same direction — not a conflict
                    }
                }

                if (distSq < MIN_DIST_SQ) {
                    return false;  // Collision with animated vehicle
                }
            }
        }
    }

    return true;  // Path is clear
}
