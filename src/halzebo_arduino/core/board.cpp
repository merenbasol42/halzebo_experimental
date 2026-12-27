/// @file board.cpp
/// @brief Komponentlerin listesi ve onlara takılı pinlerin durumu.

#include "halzebo/board.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "halzebo/component_port.hpp"

namespace {

using halzebo::ComponentPort;
using halzebo::board::Pin;

struct Type {
    std::string name;
    std::unique_ptr<ComponentPort> (*create)();
};

struct Edge {
    std::uint8_t pin;
    bool level;
};

struct Timed {
    std::uint64_t time_us;
    Pin* pin;
    bool level;
};

struct State {
    std::vector<Type> types;
    std::vector<Pin*> pins;  ///< Takılı olanlar
    double duties[256] = {};
    const Pin* writers[256] = {};
    std::vector<Edge> edges;  ///< Komponentlerin yazıp kodun henüz görmediği değişiklikler
    std::vector<Timed> timed;  ///< write_at ile verilenler, zaman sırasıyla
    bool finished = false;
    std::exception_ptr callback_error;
    /// Sonda durur ki önce yıkılsın: pinler yıkılırken yukarıdaki listelerden çıkar
    std::vector<std::unique_ptr<ComponentPort>> components;
};

/// Türler genel nesneler kurulurken eklenir ve sıraları belli değildir; bu, ilk kullananla kurulur
State& state()
{
    static State instance;
    return instance;
}

[[noreturn]] void fail(int pin, const std::string& message)
{
    throw std::runtime_error("pin " + std::to_string(pin) + ": " + message);
}

Type find_type(const std::string& name)
{
    const Type* found = nullptr;
    std::string names;
    for (const Type& type : state().types) {
        names += (names.empty() ? "" : ", ") + type.name;
        if (type.name != name) {
            continue;
        }
        if (found) {
            throw std::runtime_error("'" + name + "' adında iki komponent türü tanımlı");
        }
        found = &type;
    }
    if (!found) {
        throw std::runtime_error("'" + name + "' adında bir komponent türü yok. Tanımlı olanlar: " +
                                 (names.empty() ? "yok" : names));
    }
    return *found;
}

}  // namespace

namespace halzebo {

void register_component(const char* type, std::unique_ptr<ComponentPort> (*create)())
{
    state().types.push_back({type, create});
}

void add_component(const char* type, const void* sdf, std::uint64_t model, void* ecm)
{
    const Type found = find_type(type);
    try {
        auto component = found.create();
        component->configure_from(sdf, model, ecm);
        state().components.push_back(std::move(component));
    } catch (const std::exception& error) {
        throw std::runtime_error(found.name + ": " + error.what());
    }
}

void finish_components() { state().finished = true; }
bool components_finished() { return state().finished; }

void keep_error(std::exception_ptr error)
{
    if (!state().callback_error) {
        state().callback_error = std::move(error);
    }
}

void update_components(void* ecm)
{
    if (state().callback_error) {
        std::rethrow_exception(std::exchange(state().callback_error, nullptr));
    }
    for (const auto& component : state().components) {
        component->update_from(ecm);
    }
}

namespace board {

void Pin::connect(int number)
{
    if (number < 0 || number > 255) {
        fail(number, "olamaz; 0 ile 255 arasındadır");
    }
    if (number_ != -1) {
        fail(number, "bu uç zaten " + std::to_string(number_) + " numaralı pine takılı");
    }
    if (state().finished) {
        fail(number, "pinler configure() içinde takılmalı");
    }
    number_ = number;
    state().pins.push_back(this);
}

Pin::~Pin()
{
    if (number_ == -1) {
        return;
    }
    auto& all = state().pins;
    all.erase(std::remove(all.begin(), all.end(), this), all.end());
    auto& timed = state().timed;
    timed.erase(std::remove_if(timed.begin(), timed.end(),
                               [this](const Timed& t) { return t.pin == this; }),
                timed.end());
    if (state().writers[number_] == this) {
        state().writers[number_] = nullptr;
    }
}

std::uint8_t Pin::connected_number() const
{
    if (number_ == -1) {
        throw std::logic_error("takılmamış bir pin kullanıldı; configure() içinde connect() çağırın");
    }
    return static_cast<std::uint8_t>(number_);
}

double Pin::duty() const { return state().duties[connected_number()]; }

void Pin::write(bool level) { write_analog(level ? 1.0 : 0.0); }

void Pin::write_at(std::uint64_t time_us, bool level)
{
    become_writer();
    auto& timed = state().timed;
    const auto later = std::upper_bound(
        timed.begin(), timed.end(), time_us,
        [](std::uint64_t time, const Timed& other) { return time < other.time_us; });
    timed.insert(later, {time_us, this, level});
}

/// Pine yazan tek komponent olur; olamıyorsa hata
void Pin::become_writer()
{
    const std::uint8_t number = connected_number();
    const Pin*& writer = state().writers[number];
    if (writer != this) {
        if (writer) {
            fail(number, "iki komponent birden yazıyor");
        }
        if (state().finished) {
            fail(number, "komponent ilk seviyeyi configure() içinde yazmalı");
        }
        writer = this;
    }
}

void Pin::write_analog(double ratio)
{
    const std::uint8_t number = connected_number();
    if (std::isnan(ratio)) {
        fail(number, "komponentin yazdığı oran bir sayı değil (NaN)");
    }
    become_writer();
    const bool before = level();
    set(number, std::clamp(ratio, 0.0, 1.0));
    if (level() != before) {
        state().edges.push_back({number, level()});
    }
}

bool connected(std::uint8_t pin)
{
    const auto& all = state().pins;
    return std::any_of(all.begin(), all.end(), [&](const Pin* p) { return p->number() == pin; });
}

bool driven(std::uint8_t pin) { return state().writers[pin]; }
bool level(std::uint8_t pin) { return state().duties[pin] >= 0.5; }
double voltage(std::uint8_t pin) { return driven(pin) ? state().duties[pin] : level(pin); }

void set(std::uint8_t number, double duty)
{
    if (state().duties[number] == duty) {
        return;
    }
    state().duties[number] = duty;
    const Change change{time_us(), duty};
    for (const Pin* pin : state().pins) {
        if (pin->number_ != number || !pin->on_change_ || pin == state().writers[number]) {
            continue;
        }
        guarded([&] { pin->on_change_(change); });
    }
}

void deliver(void (*edge)(std::uint8_t pin, bool level))
{
    for (const Edge& e : std::exchange(state().edges, {})) {
        edge(e.pin, e.level);
    }
}

std::uint64_t next_timed()
{
    return state().timed.empty() ? UINT64_MAX : state().timed.front().time_us;
}

void apply_next_timed()
{
    const Timed next = state().timed.front();
    state().timed.erase(state().timed.begin());
    next.pin->write(next.level);
}

}  // namespace board
}  // namespace halzebo
