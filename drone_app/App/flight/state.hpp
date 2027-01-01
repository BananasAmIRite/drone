#pragma once

#include <cstdint>

#include "drone_data.hpp"
#include "drone_io.hpp"

enum class StateId : uint8_t {
    DISARMED, // on the ground, motors off
    ARMED,    // on the ground, ready to take off
    FLYING,
    FAILSAFE, // radio lost while flying
    FAULT     // something needed to fly is broken, motors off
};

// What the states can use
struct FlightContext {
    DroneIO& io;
    DroneData& data;
    StateId next; // set through State::change_to()
};

// Base class for the states in states.hpp. Override the methods a state needs.
// They all run in the flight thread every 2 ms, so they must not wait: no HAL_Delay(), osDelay()
// or printf().
class State {
    public:
        explicit State(FlightContext& context) : io(context.io), data(context.data), context(context) {}

        virtual void start() {} // once, when entering the state
        virtual void loop() {}  // every pass while in the state, beginning with the one that entered it
        virtual void stop() {}  // once, when leaving the state

    protected:
        ~State() = default; // states are never deleted through a State pointer

        // Asks for another state. The current method still runs to its end. The change happens at the
        // beginning of the next pass: this state's stop(), then the new state's start() and loop().
        // If called more than once in a pass, the last call wins.
        void change_to(StateId id) { context.next = id; }

        DroneIO& io;
        DroneData& data;

    private:
        FlightContext& context;
};
