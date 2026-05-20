#pragma once
#include <string>

enum class Direction { NORTH = 0, SOUTH = 1, EAST = 2, WEST = 3 };
const char* dirToStr(Direction d);

enum class VehicleType { CAR, BUS, TRUCK, EMERGENCY };

class Vehicle {
    static int sNextId;
protected:
    int mId;
    VehicleType mType;
    int mClearanceTicks;
    Direction mDirection;
    int mWaitTime;
public:
    Vehicle(VehicleType t, int clearance, Direction dir);
    virtual ~Vehicle() = default;
    virtual bool hasPriority() const = 0;
    virtual std::string typeStr() const = 0;

    int id() const { return mId; }
    VehicleType type() const { return mType; }
    int clearanceTicks() const { return mClearanceTicks; }
    Direction direction() const { return mDirection; }
    int waitTime() const { return mWaitTime; }
    void tickWait() { mWaitTime++; }
    std::string label() const;
};

class Car : public Vehicle {
public:
    explicit Car(Direction d, int clearance = 1) : Vehicle(VehicleType::CAR, clearance, d) {}
    bool hasPriority() const override { return false; }
    std::string typeStr() const override { return "Car      "; }
};

class Bus : public Vehicle {
public:
    explicit Bus(Direction d, int clearance = 2) : Vehicle(VehicleType::BUS, clearance, d) {}
    bool hasPriority() const override { return false; }
    std::string typeStr() const override { return "Bus      "; }
};

class Truck : public Vehicle {
public:
    explicit Truck(Direction d, int clearance = 3) : Vehicle(VehicleType::TRUCK, clearance, d) {}
    bool hasPriority() const override { return false; }
    std::string typeStr() const override { return "Truck    "; }
};

class EmergencyVehicle : public Vehicle {
public:
    explicit EmergencyVehicle(Direction d, int clearance = 1) : Vehicle(VehicleType::EMERGENCY, clearance, d) {}
    bool hasPriority() const override { return true; }
    std::string typeStr() const override { return "Emergency"; }
};
