#pragma once

#include "state.hpp"
#include "states.hpp"

// Runs one state at a time. Used by the flight thread only, except current_id().
class StateMachine {
    public:
        StateMachine(DroneIO& io, DroneData& data) : context{io, data, StateId::DISARMED} {}

        // Enters the first state. Call once, before loop().
        void start(StateId first) {
            context.next = first;
            current = first;
            state(first).start();
        }

        // Changes state if a change was asked for, then runs the current state's loop()
        void loop() {
            const StateId next = context.next;
            if (next != current) {
                state(current).stop();
                current = next;
                state(next).start();
            }
            state(current).loop();
        }

        // Asks for a state from outside the states, for things that apply in all of them (such as a
        // disarm command). Works like State::change_to().
        void change_to(StateId id) { context.next = id; }

        // One byte, so other threads can read it safely
        StateId current_id() const { return current; }

        static const char* name(StateId id) {
            switch (id) {
                case StateId::DISARMED: return "disarmed";
                case StateId::ARMED:    return "armed";
                case StateId::FLYING:   return "flying";
                case StateId::FAILSAFE: return "failsafe";
                case StateId::FAULT:    return "fault";
            }
            return "?";
        }

    private:
        State& state(StateId id) {
            switch (id) {
                case StateId::DISARMED: return disarmed;
                case StateId::ARMED:    return armed;
                case StateId::FLYING:   return flying;
                case StateId::FAILSAFE: return failsafe;
                case StateId::FAULT:    return fault;
            }
            return fault;
        }

        FlightContext context;
        StateId current = StateId::DISARMED;

        DisarmedState disarmed{context};
        ArmedState armed{context};
        FlyingState flying{context};
        FailsafeState failsafe{context};
        FaultState fault{context};
};
