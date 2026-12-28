/// test_core.cc'nin ve test_components.cc'nin karta taktığı komponentler.

#include "pins.hpp"

#include "halzebo/component.hpp"

extern "C" __attribute__((visibility("default"))) Record record;
Record record;

namespace {

using halzebo::board::Change;
using halzebo::board::Pin;

class Recorder : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        step_.connect(halzebo::required<int>(sdf, "step"));
        pwm_.connect(halzebo::required<int>(sdf, "pwm"));
        step_.on_change([](const Change& change) { record.steps.push_back(change); });
        pwm_.on_change([](const Change& change) { record.pwm.push_back(change); });
    }

    void update(gz::sim::EntityComponentManager&) override
    {
        record.duty = pwm_.duty();
        record.time_us = halzebo::board::time_us();
    }

private:
    Pin step_, pwm_;
};

class SecondReader : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        step_.connect(halzebo::required<int>(sdf, "step"));
        step_.on_change([](const Change&) { ++record.second_reader; });
    }

private:
    Pin step_;
};

class Encoder : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        a_.connect(halzebo::required<int>(sdf, "a"));
        b_.connect(halzebo::required<int>(sdf, "b"));
        a_.write(false);
        b_.write(false);
    }

    void update(gz::sim::EntityComponentManager&) override
    {
        for (; record.ticks_to_send != 0; record.ticks_to_send += forward() ? -1 : 1) {
            Pin& pin = (a_.level() == b_.level()) == forward() ? a_ : b_;
            pin.write(!pin.level());
        }
    }

private:
    static bool forward() { return record.ticks_to_send > 0; }

    Pin a_, b_;
};

class Switch : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        pin_.connect(halzebo::required<int>(sdf, "pin"));
        pin_.write(true);
    }

private:
    Pin pin_;
};

class Button : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        pin_.connect(halzebo::required<int>(sdf, "pin"));
        pin_.write(false);
    }

    void update(gz::sim::EntityComponentManager&) override { pin_.write(record.button); }

private:
    Pin pin_;
};

class Sensor : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        pin_.connect(halzebo::required<int>(sdf, "pin"));
        pin_.write_analog(0.75);
    }

    void update(gz::sim::EntityComponentManager&) override { pin_.write_analog(record.analog); }

private:
    Pin pin_;
};

HALZEBO_COMPONENT(Sensor)
HALZEBO_COMPONENT(Recorder)
HALZEBO_COMPONENT(SecondReader)
HALZEBO_COMPONENT(Encoder)
HALZEBO_COMPONENT(Switch)
HALZEBO_COMPONENT(Button)

}  // namespace
