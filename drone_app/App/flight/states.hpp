#pragma once

#include "state.hpp"

// The code for each state. Variables a state needs go in its class; reset them in start(), because
// the same object is used every time the state is entered.
//
// To add a state:
//   1. add it to StateId in state.hpp
//   2. add its class here
//   3. add it to StateMachine in state_machine.hpp. The compiler warns if a switch there misses it.

class DisarmedState : public State {
    public:
        using State::State;

        void start() override {
            // TODO: motors off
        }

        void loop() override {
            // TODO: on an arm command, change_to(StateId::ARMED)
        }

        void stop() override {}
};

class ArmedState : public State {
    public:
        using State::State;

        void start() override {
            // TODO: motors idle
        }

        void loop() override {
            // TODO: on throttle up, change_to(StateId::FLYING)
            // TODO: on a disarm command or lost radio, change_to(StateId::DISARMED)
        }

        void stop() override {}
};

class FlyingState : public State {
    public:
        using State::State;

        void start() override {
            // TODO: reset the controllers
        }

        void loop() override {
            // TODO: control loop
            // TODO: on lost radio, change_to(StateId::FAILSAFE)
            // TODO: on landing or a disarm command, change_to(StateId::DISARMED)
        }

        void stop() override {}
};

class FailsafeState : public State {
    public:
        using State::State;

        void start() override {}

        void loop() override {
            // TODO: controlled descent, then change_to(StateId::DISARMED) on the ground
        }

        void stop() override {}
};

class FaultState : public State {
    public:
        using State::State;

        void start() override {
            // TODO: motors off
        }

        void loop() override {} // stays here until the board is reset

        void stop() override {}
};
