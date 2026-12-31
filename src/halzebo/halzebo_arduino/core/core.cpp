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
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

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

std::uint64_t now_us() { return step_us + spent_us; }

/// Kodun, komponente takılı pine yazması
void drive(pin_size_t pin, double duty)
{
    levels[pin] = duty >= 0.5;
    halzebo::board::set(pin, duty);
}

/// tone() ve Servo'nun pinde ürettiği darbeler
struct Pulses {
    std::uint8_t pin;
    double period_us;
    double high_us;    ///< Sonraki darbenin eni
    double start_us;   ///< Süren ya da sıradaki darbenin başı
    double end_us;     ///< Bundan sonra yeni darbe başlamaz
    bool high = false;
    double fall_us = 0.0;  ///< Süren darbenin sonu

    /// Sıradaki değişimin anı
    std::uint64_t next_us() const
    {
        return static_cast<std::uint64_t>(std::llround(high ? fall_us : start_us));
    }
};

std::vector<Pulses> pulses;

std::vector<Pulses>::iterator find_pulses(std::uint8_t pin)
{
    return std::find_if(pulses.begin(), pulses.end(),
                        [pin](const Pulses& p) { return p.pin == pin; });
}

/// Sıradaki değişimi yapar
void advance(std::vector<Pulses>::iterator p)
{
    if (!p->high && p->start_us >= p->end_us) {
        pulses.erase(p);
        return;
    }
    p->high = !p->high;
    if (p->high) {
        p->fall_us = p->start_us + p->high_us;
    } else {
        p->start_us += p->period_us;
    }
    drive(p->pin, p->high ? 1.0 : 0.0);
}

/// Zamanı gelen pin değişikliklerini sırasıyla yapar; en yakın sonrakinin anını döndürür.
/// Komponentin yazdıkları kesme olarak da o anda ulaşır, adımın sonunu beklemez.
std::uint64_t run_due()
{
    for (;;) {
        const std::uint64_t timed = halzebo::board::next_timed();
        const auto p = std::min_element(pulses.begin(), pulses.end(),
            [](const Pulses& a, const Pulses& b) { return a.next_us() < b.next_us(); });
        const std::uint64_t pulse = p == pulses.end() ? UINT64_MAX : p->next_us();
        const std::uint64_t next = std::min(timed, pulse);
        if (next > now_us()) {
            return next;
        }
        if (pulse < timed) {
            advance(p);
            continue;
        }
        halzebo::board::apply_next_timed();
        if (interrupts_on) {
            deliver_interrupts();
        }
    }
}

/// Sketch'in saatini ilerletir. Adımın süresi dolunca Gazebo'yu bekler, yolda zamanı gelen pin
/// değişikliklerini tam anında yapar.
void spend(std::uint32_t us)
{
    // Kesme işlevi beklemez; harcadığı süre sketch'in sonraki çağrısında ödenir
    if (!running || in_interrupt) {
        spent_us += us;
        return;
    }
    for (;;) {
        const std::uint64_t next = run_due();
        if (spent_us >= host.period_us) {
            wait_for_next_step();
            continue;
        }
        if (us == 0) {
            return;
        }
        const auto part = static_cast<std::uint32_t>(std::min<std::uint64_t>(
            next - now_us(), std::min(us, host.period_us - spent_us)));
        spent_us += part;
        us -= part;
    }
}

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

/// Pinin yönünü ona takılı komponent belirler. İç direnç yoktur: pini süren bir komponent varsa
/// eksikliği görülmez, yoksa gerçek kartta HIGH okunacak pin burada LOW okunur.
void pinMode(pin_size_t pin, PinMode mode)
{
    if (!running || mode != INPUT_PULLUP || !connected(pin) || halzebo::board::driven(pin)) {
        return;
    }
    static bool reported[256];
    if (!reported[pin]) {
        reported[pin] = true;
        std::fprintf(stderr, "[halzebo] pin %d: kod INPUT_PULLUP istedi, ama iç direnç taklit edilmez ve "
                     "pini süren bir komponent yok; LOW okunur.\n", pin);
    }
}

/// Kod bu pini sürebilir mi? Pini bir komponent sürüyorsa bir kez uyarır.
static bool drivable(pin_size_t pin, const char* function)
{
    if (!running || !connected(pin)) {
        return false;
    }
    if (!halzebo::board::driven(pin)) {
        return true;
    }
    static bool reported[256];
    if (!reported[pin]) {
        reported[pin] = true;
        std::fprintf(stderr, "[halzebo] pin %d: kod %s çağırdı, ama bu pini bir "
                     "komponent sürüyor.\n", pin, function);
    }
    return false;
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
    if (drivable(pin, "analogWrite")) {
        drive(pin, constrain(value, 0, 255) / 255.0);
    }
}

// Darbeler

/// Uno'daki gibi: süren darbenin bitmesini, sonra yenisini bekler. `timeout` üçünün toplamıdır.
unsigned long pulseIn(pin_size_t pin, uint8_t state, unsigned long timeout)
{
    if (!running) {
        return 0;
    }
    connected(pin);
    const std::uint64_t start = now_us();
    const auto wait_while = [&](bool level) {
        while (halzebo::board::level(pin) == level) {
            if (now_us() - start >= timeout) {
                return false;
            }
            spend(1);
        }
        return true;
    };
    const bool level = state != LOW;
    if (!wait_while(level) || !wait_while(!level)) {
        return 0;
    }
    const std::uint64_t began = now_us();
    return wait_while(level) ? now_us() - began : 0;
}

unsigned long pulseInLong(pin_size_t pin, uint8_t state, unsigned long timeout)
{
    return pulseIn(pin, state, timeout);
}

void halzebo::start_pulses(std::uint8_t pin, double period_us, double high_us, const char* function)
{
    const auto p = find_pulses(pin);
    if (p != pulses.end()) {
        p->period_us = period_us;
        p->high_us = high_us;
        p->end_us = HUGE_VAL;
    } else if (drivable(pin, function)) {
        pulses.push_back({pin, period_us, high_us, static_cast<double>(now_us()), HUGE_VAL});
    }
}

void halzebo::finish_pulses(std::uint8_t pin)
{
    const auto p = find_pulses(pin);
    if (p != pulses.end()) {
        p->end_us = static_cast<double>(now_us());
    }
}

static int tone_pin = -1;

void tone(uint8_t pin, unsigned int frequency, unsigned long duration)
{
    if (tone_pin != -1 && find_pulses(static_cast<std::uint8_t>(tone_pin)) == pulses.end()) {
        tone_pin = -1;  // Süresi doldu
    }
    if (tone_pin != -1 && tone_pin != pin) {
        return;  // Kart bir seferde tek ses çıkarır; Uno'da da böyledir
    }
    if (frequency == 0) {
        noTone(pin);
        return;
    }
    const double period_us = 1e6 / std::min(frequency, 65535u);  // Uno'da unsigned int 16 bittir
    halzebo::start_pulses(pin, period_us, period_us / 2.0, "tone");
    const auto p = find_pulses(pin);
    if (p != pulses.end()) {
        tone_pin = pin;
        p->end_us = duration ? now_us() + duration * 1000.0 : HUGE_VAL;
    }
}

void noTone(uint8_t pin)
{
    if (tone_pin != pin) {
        return;
    }
    tone_pin = -1;
    const auto p = find_pulses(pin);
    if (p != pulses.end()) {
        pulses.erase(p);
        drive(pin, 0.0);
    }
}

// Saatli kaydırma: veri, saat pininin her darbesinde bir bit ilerler

uint8_t shiftIn(pin_size_t data, pin_size_t clock, BitOrder order)
{
    uint8_t value = 0;
    for (int i = 0; i < 8; ++i) {
        digitalWrite(clock, HIGH);
        value |= digitalRead(data) << (order == LSBFIRST ? i : 7 - i);
        digitalWrite(clock, LOW);
    }
    return value;
}

void shiftOut(pin_size_t data, pin_size_t clock, BitOrder order, uint8_t value)
{
    for (int i = 0; i < 8; ++i) {
        digitalWrite(data, value >> (order == LSBFIRST ? i : 7 - i) & 1 ? HIGH : LOW);
        digitalWrite(clock, HIGH);
        digitalWrite(clock, LOW);
    }
}

// Kesmeler

void interrupts() { interrupts_on = true; }
void noInterrupts() { interrupts_on = false; }  // O sırada olanlar kaybolmaz, sonra gelir

void attachInterrupt(pin_size_t pin, voidFuncPtr function, PinStatus mode)
{
    static bool reported[256];
    if ((mode == LOW || mode == HIGH) && !reported[pin]) {
        reported[pin] = true;
        std::fprintf(stderr, "[halzebo] pin %d: %s seviyesine bağlanan kesme simülasyonda hiç gelmez; "
                     "CHANGE, RISING ya da FALLING kullanın.\n", pin, mode == LOW ? "LOW" : "HIGH");
    }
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
