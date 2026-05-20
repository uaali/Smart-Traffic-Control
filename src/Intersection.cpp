#include "Intersection.h"
#include <algorithm>

Intersection::Intersection() {
    applyPhase(Phase::EW_GREEN);
}

void Intersection::applyPhase(Phase p, int dur) {
    mPhase = p;
    for(auto& l : mLanes) l.light = LightState::RED;

    switch(p) {
        case Phase::NS_GREEN:
            mLanes[(int)Direction::NORTH].light = LightState::GREEN;
            mLanes[(int)Direction::SOUTH].light = LightState::GREEN;
            // Start green with a safe minimum; extension handled in update()
            mTimer = (dur < 0) ? MIN_GREEN_TICKS : dur;
            mPhaseElapsed = 0;
            break;
        case Phase::NS_YELLOW:
            mLanes[(int)Direction::NORTH].light = LightState::YELLOW;
            mLanes[(int)Direction::SOUTH].light = LightState::YELLOW;
            mTimer = YELLOW_DUR;
            break;
        case Phase::EW_GREEN:
            mLanes[(int)Direction::EAST].light = LightState::GREEN;
            mLanes[(int)Direction::WEST].light = LightState::GREEN;
            // Start green with a safe minimum; extension handled in update()
            mTimer = (dur < 0) ? MIN_GREEN_TICKS : dur;
            mPhaseElapsed = 0;
            break;
        case Phase::EW_YELLOW:
            mLanes[(int)Direction::EAST].light = LightState::YELLOW;
            mLanes[(int)Direction::WEST].light = LightState::YELLOW;
            mTimer = YELLOW_DUR;
            break;
        case Phase::EMERGENCY:
            mLanes[(int)mEmergDir].light = LightState::GREEN;
            mTimer = 8;
            break;
    }
}

void Intersection::detectEmergency() {
    if(mEmergActive) return;
    for(int i = 0; i < 4; i++) {
        for(auto* v : mLanes[i].queue) {
            if(v->hasPriority()) {
                mEmergActive = true;
                mEmergDir    = static_cast<Direction>(i);
                mEmergCount++;
                applyPhase(Phase::EMERGENCY);
                return;
            }
        }
    }
}

void Intersection::processLane(Direction d) {
    auto& ln = mLanes[(int)d];
    if(ln.queue.empty())                      return;
    if(ln.light != LightState::GREEN)         return;
    // Enforce minimal headway between releases on this lane
    if(mLocalTick - ln.lastReleaseTick < ln.headwayTicks) return;
    if(ln.clearTimer > 0)                     return;

    Vehicle* v = ln.queue.front();
    ln.queue.pop_front();
    mPassed[(int)d]++;
    ln.clearTimer = 1;
    ln.lastReleaseTick = mLocalTick;
        // track departure for demand sensing
        ++mRecentDepartures[(int)d];
    mPassedThisTick.push_back(v);
}

void Intersection::adaptTiming() {
    bool isNS = (mPhase == Phase::NS_GREEN);
    int curQ = (int)mLanes[(int)(isNS ? Direction::NORTH : Direction::EAST)].queue.size()
             + (int)mLanes[(int)(isNS ? Direction::SOUTH : Direction::WEST)].queue.size();
    int othQ = (int)mLanes[(int)(isNS ? Direction::EAST  : Direction::NORTH)].queue.size()
             + (int)mLanes[(int)(isNS ? Direction::WEST  : Direction::SOUTH)].queue.size();

    if(curQ > 8)
        mGreenDur = std::min(GREEN_BASE + 8, 23);
    else if(othQ > curQ + 4)
        mGreenDur = std::max(GREEN_BASE - 5, 8);
    else
        mGreenDur = GREEN_BASE;
}

void Intersection::update() {
    mPassedThisTick.clear();
    // Advance local tick (one tick per simulation update call)
    ++mLocalTick;

    // Decrement clear timers; tick wait for red/yellow lanes
    for(int i = 0; i < 4; i++) {
        if(mLanes[i].clearTimer > 0) mLanes[i].clearTimer--;
        if(mLanes[i].light != LightState::GREEN)
            for(auto* v : mLanes[i].queue) v->tickWait();
    }

    // Emergency detection (overrides current phase)
    detectEmergency();

    // Process all green lanes
    for(int i = 0; i < 4; i++) {
        if(mLanes[i].light == LightState::GREEN)
            processLane(static_cast<Direction>(i));
    }

    // Track elapsed for gap-out / max-green decisions
    if(mPhase == Phase::NS_GREEN || mPhase == Phase::EW_GREEN) {
        ++mPhaseElapsed;
    }

    // Update EWMA arrival/departure rates per direction (per tick)
    for (int i = 0; i < 4; ++i) {
        float a = static_cast<float>(mRecentArrivals[i]);
        float d = static_cast<float>(mRecentDepartures[i]);
        mArrivalEwma[i]   = EWMA_ALPHA * a + (1.f - EWMA_ALPHA) * mArrivalEwma[i];
        mDepartureEwma[i] = EWMA_ALPHA * d + (1.f - EWMA_ALPHA) * mDepartureEwma[i];
        mRecentArrivals[i] = 0;
        mRecentDepartures[i] = 0;
    }

    // If in emergency override, end it once the emergency vehicle has cleared
    if(mEmergActive && mPhase == Phase::EMERGENCY) {
        bool still = false;
        for(auto* v : mLanes[(int)mEmergDir].queue)
            if(v->hasPriority()) { still = true; break; }
        if(!still) {
            mEmergActive = false;
            applyPhase(Phase::EW_GREEN);
            return;
        }
    }

    // Phase timer countdown and gap-out/extension logic
    if(--mTimer <= 0) {
        if(mPhase == Phase::NS_GREEN || mPhase == Phase::EW_GREEN) {
            bool isNS = (mPhase == Phase::NS_GREEN);
            int curQ = (int)mLanes[(int)(isNS ? Direction::NORTH : Direction::EAST)].queue.size()
                     + (int)mLanes[(int)(isNS ? Direction::SOUTH : Direction::WEST)].queue.size();

            // Consider EWMA arrival rates as well as queue length when deciding to extend
            float arrivalRate = 0.f;
            if (isNS) {
                arrivalRate = mArrivalEwma[(int)Direction::NORTH] + mArrivalEwma[(int)Direction::SOUTH];
            } else {
                arrivalRate = mArrivalEwma[(int)Direction::EAST] + mArrivalEwma[(int)Direction::WEST];
            }

            // If there is still traffic arriving or queued and we haven't exceeded MAX_GREEN_TICKS, extend
            if((curQ > 0 || arrivalRate > EXTEND_ARRIVAL_THRESHOLD) && mPhaseElapsed < MAX_GREEN_TICKS) {
                mTimer = EXTEND_BY_TICKS;
            } else {
                // End this green phase
                if(mPhase != Phase::EMERGENCY) adaptTiming();
                switch(mPhase) {
                    case Phase::NS_GREEN:  applyPhase(Phase::NS_YELLOW); break;
                    case Phase::EW_GREEN:  applyPhase(Phase::EW_YELLOW); break;
                    default: break;
                }
            }
        } else {
            // Non-green timers behave as before
            if(mPhase != Phase::EMERGENCY) adaptTiming();
            switch(mPhase) {
                case Phase::NS_YELLOW: applyPhase(Phase::EW_GREEN);  break;
                case Phase::EW_YELLOW: applyPhase(Phase::NS_GREEN);  break;
                case Phase::EMERGENCY:
                    mEmergActive = false;
                    applyPhase(Phase::EW_GREEN);
                    break;
                default: break;
            }
        }
    }
}

bool Intersection::enqueue(Vehicle* v) {
    int idx = (int)v->direction();
    if((int)mLanes[idx].queue.size() >= MAX_QUEUE) return false;
    if(v->hasPriority())
        mLanes[idx].queue.push_front(v);  // jump to front
    else
        mLanes[idx].queue.push_back(v);
    // track recent arrival for demand sensing
    ++mRecentArrivals[idx];
    return true;
}

std::vector<Vehicle*> Intersection::drainPassed() {
    return std::move(mPassedThisTick);
}

CongestionLevel Intersection::congestion(Direction d) const {
    int sz = (int)mLanes[(int)d].queue.size();
    if(sz >= 6) return CongestionLevel::HIGH;
    if(sz >= 3) return CongestionLevel::MEDIUM;
    return CongestionLevel::LOW;
}
