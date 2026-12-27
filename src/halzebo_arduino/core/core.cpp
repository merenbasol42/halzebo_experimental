/// @file core.cpp
/// @brief Arduino işlevlerinin Gazebo karşılığı. Her sketch'le birlikte derlenir.
///
/// Sketch, Gazebo ile aynı iş parçacığında ama kendi yığınında (ucontext) çalışır. Eklenti her
/// period_us'de bir step() çağırır, sketch kaldığı yerden sürer. Zamanı ilerleyen her işlev
/// spend() çağırır; o adımın süresi dolunca denetim Gazebo'ya döner. Bu yüzden delay() ve
/// `while (millis() < t)` gibi beklemeler Gazebo'yu dondurmaz ve her çalıştırma aynıdır.
/// Hiçbir Arduino işlevi çağırmadan dönen bir döngü ise dondurur.

#include <ucontext.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "Arduino.h"
#include "halzebo/board.hpp"
#include "halzebo/component_port.hpp"
#include "halzebo/host.h"

halzebo::SerialPort Serial;

namespace {

// Saat okumak, pin okumak ya da loop()'un bir turu bu kadar sürmüş sayılır; aradaki hesabın
// süresi yoktur. Gerçek kartların hiçbirine eşit değildir, Uno'ya yakındır.
constexpr std::uint32_t kCallUs = 10;
// Uno'da 0,11 ms sürer
constexpr std::uint32_t kAnalogReadUs = 100;
constexpr std::size_t kStackSize = 1024 * 1024;
constexpr std::size_t kSerialBuffer = 64;

halzebo_host_t host{};
bool running = false;  // Genel nesnelerin kurucuları çalışırken henüz kart yoktur

ucontext_t gazebo;
ucontext_t sketch;
alignas(16) char stack[kStackSize];

std::uint64_t step_us = 0;     // İçinde bulunulan adımın başladığı an
std::uint32_t host_us = 0;     // Eklentinin saati; 71 dakikada bir başa sarar
std::uint32_t spent_us = 0;    // Sketch'in o adımda harcadığı
bool in_sketch = false;        // Şu an sketch'in yığınında mıyız
bool in_interrupt = false;
bool interrupts_on = true;

struct Interrupt {
    voidFuncPtr function = nullptr;
    voidFuncPtrParam function_with_param = nullptr;
    void* param = nullptr;
    PinStatus mode = CHANGE;
};

Interrupt handlers[256];
// Kesme işlevi pinleri buradan, kendi kenarının anındaki hâliyle okur
bool levels[256];

void change(std::uint8_t pin, bool level)
{
    if (levels[pin] == level) {
        return;
    }
    levels[pin] = level;
    const Interrupt& handler = handlers[pin];
    if (handler.mode != CHANGE && handler.mode != (level ? RISING : FALLING)) {
        return;
    }
    if (handler.function) {
        handler.function();
    } else if (handler.function_with_param) {
        handler.function_with_param(handler.param);
    }
}

/// Komponentlerin son adımdan beri yazdığı kenarları sırasıyla verir.
void deliver_interrupts()
{
    in_interrupt = true;
    halzebo::board::deliver(change);
    in_interrupt = false;
}

/// Denetimi Gazebo'ya bırakır, sonraki step()'te buradan sürer.
void wait_for_next_step()
{
    swapcontext(&sketch, &gazebo);
    const std::uint32_t now = host.time_us(host.context);
    const std::uint32_t elapsed = now - host_us;
    host_us = now;
    step_us += elapsed;
    spent_us -= elapsed < spent_us ? elapsed : spent_us;
    if (interrupts_on) {
        deliver_interrupts();
    }
}

void spend(std::uint32_t us)
{
    spent_us += us;
    // Kesme işlevi beklemez; harcadığı süre sketch'in sonraki çağrısında ödenir
    while (running && !in_interrupt && spent_us >= host.period_us) {
        wait_for_next_step();
    }
}

std::uint64_t now_us() { return step_us + spent_us; }

void run_sketch()
{
    setup();
    for (;;) {
        loop();
        spend(kCallUs);
    }
}

void resume_sketch()
{
    in_sketch = true;
    swapcontext(&gazebo, &sketch);
    in_sketch = false;
}

void init_board()
{
    host_us = host.time_us(host.context);
    // Açılıştaki seviyeler kenar sayılmaz
    halzebo::board::deliver([](std::uint8_t pin, bool level) { levels[pin] = level; });
    running = true;
    getcontext(&sketch);
    sketch.uc_stack.ss_sp = stack;
    sketch.uc_stack.ss_size = sizeof(stack);
    sketch.uc_link = nullptr;
    makecontext(&sketch, run_sketch, 0);
    resume_sketch();
}

}  // namespace

extern "C" __attribute__((visibility("default"))) halzebo_app_t HALZEBO_BIND(
    const halzebo_host_t* table)
{
    host = *table;
    return {init_board, resume_sketch, halzebo::add_component, halzebo::finish_components,
            halzebo::update_components};
}

std::uint64_t halzebo::board::time_us()
{
    // Kod çalışmıyorken step_us son adımda kalmıştır, aradaki fizik adımları eklenir
    return in_sketch ? now_us() : step_us + (host.time_us(host.context) - host_us);
}

// Zaman

// Linux'ta unsigned long 64 bittir, saat başa sarmaz: `millis() - start` yine doğrudur
unsigned long micros()
{
    spend(kCallUs);
    return now_us();
}

unsigned long millis() { return micros() / 1000; }

void delay(unsigned long ms)
{
    for (; ms > 0; --ms) {
        spend(1000);
    }
}

void delayMicroseconds(unsigned int us) { spend(us); }
void yield() { spend(kCallUs); }

// Pinler

void pinMode(pin_size_t, PinMode) {}  // Pinin yönünü ona takılı komponent belirler

/// Bir komponente takılı mı? Değilse pin başına bir kez uyarır: yanlış numara sessiz kalmasın
static bool connected(pin_size_t pin)
{
    if (halzebo::board::connected(pin)) {
        return true;
    }
    static bool reported[256];
    if (!reported[pin]) {
        reported[pin] = true;
        std::fprintf(stderr, "[halzebo] pin %d: kod kullanıyor, ama pine takılı bir komponent yok; "
                     "model dosyasına <component> ekleyin.\n", pin);
    }
    return false;
}

/// Kodun, komponente takılı pine yazması
static void drive(pin_size_t pin, double duty)
{
    levels[pin] = duty >= 0.5;
    halzebo::board::set(pin, duty);
}

void digitalWrite(pin_size_t pin, PinStatus status)
{
    // Girişe yazmak AVR'de iç direnci açar; simülasyonda direnç yoktur
    if (running && connected(pin) && !halzebo::board::driven(pin)) {
        drive(pin, status != LOW ? 1.0 : 0.0);
    }
}

PinStatus digitalRead(pin_size_t pin)
{
    if (!running) {
        return LOW;
    }
    spend(kCallUs);
    if (!connected(pin)) {
        return LOW;
    }
    return (in_interrupt ? levels[pin] : halzebo::board::level(pin)) ? HIGH : LOW;
}

static int analog_bits = 10;

void analogReadResolution(int bits) { analog_bits = constrain(bits, 1, 31); }

int analogRead(pin_size_t pin)
{
    if (!running) {
        return 0;
    }
    spend(kAnalogReadUs);
    if (!connected(pin)) {
        return 0;
    }
    // Aralık 2^bit eşit parçaya bölünür; tam gerilim son parçada kalır
    const double steps = static_cast<double>(1u << analog_bits);
    return static_cast<int>(std::min(halzebo::board::voltage(pin) * steps, steps - 1.0));
}

void analogWrite(pin_size_t pin, int value)
{
    if (!running || !connected(pin)) {
        return;
    }
    if (!halzebo::board::driven(pin)) {
        drive(pin, constrain(value, 0, 255) / 255.0);
        return;
    }
    static bool reported[256];
    if (!reported[pin]) {
        reported[pin] = true;
        std::fprintf(stderr, "[halzebo] pin %d: kod analogWrite çağırdı, ama bu pini bir "
                     "komponent sürüyor.\n", pin);
    }
}

// Kesmeler

void interrupts() { interrupts_on = true; }
void noInterrupts() { interrupts_on = false; }  // O sırada olanlar kaybolmaz, sonra gelir

void attachInterrupt(pin_size_t pin, voidFuncPtr function, PinStatus mode)
{
    handlers[pin] = {function, nullptr, nullptr, mode};
}

void attachInterruptParam(
    pin_size_t pin, voidFuncPtrParam function, PinStatus mode, void* param)
{
    attachInterrupt(pin, nullptr, mode);
    handlers[pin] = {nullptr, function, param, mode};
}

void detachInterrupt(pin_size_t pin) { handlers[pin] = {}; }

// Rastgele sayılar: tohum verilmezse her çalıştırmada aynıdır

static std::uint32_t random_state = 1;

void randomSeed(unsigned long seed)
{
    if (seed != 0) {
        random_state = static_cast<std::uint32_t>(seed);
    }
}

long random(long high)
{
    if (high <= 0) {
        return 0;
    }
    // Park-Miller; avr-libc de bunu kullanır
    random_state = static_cast<std::uint32_t>(random_state % 2147483647ull * 16807 % 2147483647);
    return static_cast<long>(random_state) % high;
}

long random(long low, long high) { return low >= high ? low : low + random(high - low); }

// Seri port

namespace halzebo {

/// Henüz hattan çıkmamış bayt sayısı
unsigned long SerialPort::unsent() const
{
    const std::uint64_t now_ns = now_us() * 1000;
    // Bir bayt hatta 10 bittir
    return baud_ && sent_at_ns_ > now_ns ? (sent_at_ns_ - now_ns) * baud_ / 10000000000ull : 0;
}

void SerialPort::begin(unsigned long baud)
{
    flush();  // Yoldakiler eski hızla çıkar
    baud_ = baud;
}

size_t SerialPort::write(const uint8_t* data, size_t size)
{
    if (!running || !baud_) {
        return size;  // begin() çağrılmamışsa gerçek kartta da bir şey gitmez
    }
    host.serial_write(host.context, data, size);
    const std::uint64_t now_ns = now_us() * 1000;
    if (sent_at_ns_ < now_ns) {
        sent_at_ns_ = now_ns;
    }
    sent_at_ns_ += size * 10000000000ull / baud_;
    const unsigned long waiting = unsent();
    if (waiting > kSerialBuffer) {
        spend(static_cast<std::uint32_t>((waiting - kSerialBuffer) * 10000000ull / baud_));
    }
    return size;
}

int SerialPort::availableForWrite()
{
    spend(kCallUs);
    const unsigned long waiting = unsent();
    return waiting < kSerialBuffer ? static_cast<int>(kSerialBuffer - waiting) : 0;
}

void SerialPort::flush()
{
    while (unsent() > 0) {
        spend(kCallUs);
    }
}

int SerialPort::available()
{
    spend(kCallUs);
    if (running && baud_) {
        received_count_ += host.serial_read(
            host.context, received_ + received_count_, sizeof(received_) - received_count_);
    }
    return static_cast<int>(received_count_);
}

int SerialPort::peek() { return available() > 0 ? received_[0] : -1; }

int SerialPort::read()
{
    const int byte = peek();
    if (byte >= 0) {
        std::memmove(received_, received_ + 1, --received_count_);
    }
    return byte;
}

}  // namespace halzebo

// API'nin karttan beklediği, Linux'ta olmayan C işlevleri

#include "api/deprecated-avr-comp/avr/dtostrf.h"
#include "api/itoa.h"

namespace {

char* to_text(unsigned long value, bool negative, char* text, int radix)
{
    char digits[65];
    int count = 0;
    do {
        const int digit = static_cast<int>(value % static_cast<unsigned long>(radix));
        digits[count++] = static_cast<char>(digit < 10 ? '0' + digit : 'a' + digit - 10);
        value /= static_cast<unsigned long>(radix);
    } while (value > 0);
    char* out = text;
    if (negative) {
        *out++ = '-';
    }
    while (count > 0) {
        *out++ = digits[--count];
    }
    *out = '\0';
    return text;
}

}  // namespace

char* ltoa(long value, char* text, int radix)
{
    // avr-libc gibi: eksi işareti yalnızca onluk tabanda
    const bool negative = value < 0 && radix == 10;
    const auto bits = static_cast<unsigned long>(value);
    return to_text(negative ? 0ul - bits : bits, negative, text, radix);
}

char* itoa(int value, char* text, int radix)
{
    return radix == 10 ? ltoa(value, text, radix)
                       : to_text(static_cast<unsigned>(value), false, text, radix);
}

char* ultoa(unsigned long value, char* text, int radix) { return to_text(value, false, text, radix); }
char* utoa(unsigned value, char* text, int radix) { return to_text(value, false, text, radix); }

char* dtostrf(double value, signed char width, unsigned char precision, char* text)
{
    std::sprintf(text, "%*.*f", width, precision, value);
    return text;
}
