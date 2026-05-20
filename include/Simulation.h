#pragma once
#include "Intersection.h"
#include <SFML/Graphics.hpp>
#include <vector>
#include <deque>
#include <memory>
#include <string>
#include <limits>

// A vehicle that is currently animating across the intersection
enum class RouteKind { STRAIGHT, QUARTER, HALF, THREE_QUARTER, FULL };

struct AnimCar {
    int          vehicleId;
    VehicleType  type;
    Direction    dir;
    RouteKind    route    = RouteKind::STRAIGHT;
    std::vector<sf::Vector2f> path;
    float        elapsed  = 0.f;
    float        duration  = 0.8f;
};

struct SpawnCar {
    int          vehicleId;
    VehicleType  type;
    Direction    dir;
    sf::Vector2f startPos;
    sf::Vector2f endPos;
    float        elapsed  = 0.f;
    float        duration  = 0.65f;
};

// A vehicle waiting to be spawned one-by-one from the screen edge
struct PendingSpawn {
    VehicleType type;
    Direction   dir;
    bool        isEmergency = false;
};

class Simulation {
    // ── Simulation state ───────────────────────────────────────────────────
    Intersection mIntersection;
    std::vector<std::unique_ptr<Vehicle>> mVehicles;
    int  mTick          = 0;
    bool mRunning       = true;
    bool mPaused        = false;
    int  mTotalPassed   = 0;
    int  mSpawnCooldown = 0;

    // ── SFML objects ───────────────────────────────────────────────────────
    sf::RenderWindow  mWindow;
    sf::Font          mFont;
    sf::Clock         mLogicClock;   // time since last 400ms logic tick
    sf::Clock         mFrameClock;   // per-frame delta for animations
    sf::Clock         mBlinkClock;   // drives emergency vehicle blink

    // ── Active crossing animations ─────────────────────────────────────────
    std::vector<AnimCar> mAnimCars;
    std::vector<SpawnCar> mSpawnCars;

    // ── Pending spawn queue (one-by-one edge spawning) ─────────────────────
    std::deque<PendingSpawn> mPendingSpawns;
    int                      mPendingSpawnCooldown = 0; // ticks between queued spawns

public:
    Simulation();
    void run();

private:
    // ── Logic ──────────────────────────────────────────────────────────────
    void update();
    void handleInput(const sf::Event& event);
    void spawnRandom(int count = 1);
    void spawnEmergency();
    void queueRandomSpawns(int count);
    void queueEmergencySpawn();
    void processNextPendingSpawn();
    void queueDeterministicScenario();

    // ── Rendering (world view) ─────────────────────────────────────────────
    void drawWorld();
    void drawRoads();
    void drawLaneMarkings();
    void drawStopLines();
    void drawIntersectionMarkings();
    void drawQueue(Direction d);
    void drawTrafficLight(float bx, float by, LightState state);
    void drawCar(float cx, float cy, Direction dir,
                 VehicleType type, const std::string& label,
                 float headingDeg = std::numeric_limits<float>::quiet_NaN());

    // ── Rendering (stats panel) ────────────────────────────────────────────
    void drawStatsPanel();

    // ── Primitive helpers ──────────────────────────────────────────────────
    void drawRect(float x, float y, float w, float h, sf::Color col);
    void drawText(const std::string& str, float x, float y,
                  unsigned size, sf::Color col, bool bold = false);

    // ── Position helpers ───────────────────────────────────────────────────
    sf::Vector2f queueSlotPos(Direction d, int slot) const;
    sf::Vector2f crossExitPos(Direction d) const;
    float        routeHeading(const AnimCar& car, float t) const;
    sf::Color    vehicleColor(VehicleType t) const;

    // ── Collision detection ────────────────────────────────────────────────
    bool pathClear(const std::vector<sf::Vector2f>& newPath, Direction incomingDir) const;
};
