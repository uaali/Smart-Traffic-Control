#pragma once
#include "Vehicle.h"
#include <deque>
#include <vector>

enum class LightState    { RED, YELLOW, GREEN };
enum class Phase         { NS_GREEN, NS_YELLOW, EW_GREEN, EW_YELLOW, EMERGENCY };
enum class CongestionLevel { LOW, MEDIUM, HIGH };

class Intersection {
public:
    static constexpr int GREEN_BASE  = 15;
    static constexpr int YELLOW_DUR  = 3;
    // Smart timing bounds
    static constexpr int MIN_GREEN_TICKS = 6;
    static constexpr int MAX_GREEN_TICKS = 30;
    static constexpr int EXTEND_BY_TICKS = 2;
    static constexpr int MAX_QUEUE   = 10;

    struct Lane {
        std::deque<Vehicle*> queue;
        LightState light     = LightState::RED;
        int clearTimer       = 0;
        // Last tick when a vehicle was released from this lane
        int lastReleaseTick  = -1000000;
        // Minimal headway (ticks) between releases on this lane
        int headwayTicks     = 1;
    };

private:
    Lane  mLanes[4];
    Phase mPhase      = Phase::EW_GREEN;
    int   mTimer      = GREEN_BASE;
    int   mGreenDur   = GREEN_BASE;
    // Local tick counter to reason about release timing within the intersection
    int   mLocalTick  = 0;
    // Elapsed ticks in the current phase (used for gap-out/max-green)
    int   mPhaseElapsed = 0;

    bool      mEmergActive = false;
    Direction mEmergDir    = Direction::NORTH;

    int mPassed[4]    = {};
    int mEmergCount   = 0;

    std::vector<Vehicle*> mPassedThisTick;
    // Demand sensing: recent arrival/departure counts and EWMA rates per direction
    int   mRecentArrivals[4]   = {};
    int   mRecentDepartures[4] = {};
    float mArrivalEwma[4]      = {};
    float mDepartureEwma[4]    = {};
    static constexpr float EWMA_ALPHA = 0.4f;
    static constexpr float EXTEND_ARRIVAL_THRESHOLD = 0.25f; // vehicles per tick

public:
    Intersection();

    void update();
    bool enqueue(Vehicle* v);
    std::vector<Vehicle*> drainPassed();

    const Lane& lane(Direction d) const { return mLanes[(int)d]; }
    LightState  light(Direction d) const { return mLanes[(int)d].light; }
    Phase       phase()       const { return mPhase; }
    int         timer()       const { return mTimer; }
    int         phaseElapsed() const { return mPhaseElapsed; }
    int         greenDur()    const { return mGreenDur; }
    int         passed(Direction d) const { return mPassed[(int)d]; }
    int         emergCount()  const { return mEmergCount; }
    bool        emergActive() const { return mEmergActive; }
    Direction   emergDir()    const { return mEmergDir; }
    CongestionLevel congestion(Direction d) const;
    float arrivalRate(Direction d) const { return mArrivalEwma[(int)d]; }
    float departureRate(Direction d) const { return mDepartureEwma[(int)d]; }

private:
    void applyPhase(Phase p, int dur = -1);
    void processLane(Direction d);
    void detectEmergency();
    void adaptTiming();
};
