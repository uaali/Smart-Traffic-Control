#include "Vehicle.h"

int Vehicle::sNextId = 1;

Vehicle::Vehicle(VehicleType t, int clearance, Direction dir)
    : mId(sNextId++), mType(t), mClearanceTicks(clearance),
      mDirection(dir), mWaitTime(0) {}

std::string Vehicle::label() const {
    char prefix = (mType == VehicleType::CAR)       ? 'C' :
                  (mType == VehicleType::BUS)       ? 'B' :
                  (mType == VehicleType::TRUCK)     ? 'T' : 'E';
    return std::string(1, prefix) + std::to_string(mId);
}

const char* dirToStr(Direction d) {
    switch(d) {
        case Direction::NORTH: return "NORTH";
        case Direction::SOUTH: return "SOUTH";
        case Direction::EAST:  return "EAST ";
        case Direction::WEST:  return "WEST ";
    }
    return "?????";
}
