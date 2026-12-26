/// @file mcu_state.hpp
/// @brief MCU'nun başa saran sayaçlarını kesintisiz değerlere çevirir: saat ve enkoderler.

#pragma once

#include <array>
#include <cstdint>
#include <cstdlib>

namespace tamr_base {

/// MCU saatini ROS saatine çevirir (nanosaniye).
///
/// İletinin geldiği anı damga yapmak, seri hattın ve işletim sisteminin gecikme
/// oynamalarını ölçüme taşırdı. Bunun yerine iki saatin farkı yavaşça süzülür; damgaların
/// aralığı MCU'nun ölçüm aralığıdır.
class McuClock {
public:
    /// `now`: iletinin geldiği an. MCU yeniden başladıysa reset true olur.
    std::int64_t stamp(std::uint32_t time_us, std::int64_t now, bool& reset)
    {
        const std::uint32_t elapsed = time_us - last_us_;  // 71 dakikada bir başa sarar
        last_us_ = time_us;
        // Geri giden saat, işaretsiz farkta çok büyük bir ileri sıçrama olarak görünür
        reset = !started_ || elapsed > kMaxGapUs;
        mcu_ns_ = reset ? 0 : mcu_ns_ + std::int64_t{elapsed} * 1000;

        const std::int64_t offset = now - mcu_ns_;
        const std::int64_t error = offset - offset_ns_;
        if (reset || std::abs(error) > kMaxErrorNs) {
            offset_ns_ = offset;  // yeni bağlantı ya da simülasyon baştan başladı
        } else {
            offset_ns_ += error / kFilter;
        }
        started_ = true;
        return mcu_ns_ + offset_ns_;
    }

private:
    static constexpr std::uint32_t kMaxGapUs = 60'000'000;
    static constexpr std::int64_t kMaxErrorNs = 200'000'000;
    static constexpr std::int64_t kFilter = 200;  // 50 Hz'de 4 saniyelik zaman sabiti

    bool started_ = false;
    std::uint32_t last_us_ = 0;
    std::int64_t mcu_ns_ = 0;
    std::int64_t offset_ns_ = 0;
};

/// Enkoderlerin int32'de başa saran sayaçlarından kesintisiz toplam tik.
class TickCounter {
public:
    /// `reset`: MCU yeniden başladı, sayaçları sıfırdan sayıyor; toplam olduğu yerde kalır.
    const std::array<std::int64_t, 2>& update(const std::int32_t (&ticks)[2], bool reset)
    {
        for (std::size_t i = 0; i < 2; ++i) {
            if (!reset) {
                total_[i] += static_cast<std::int32_t>(
                    static_cast<std::uint32_t>(ticks[i]) - static_cast<std::uint32_t>(last_[i]));
            }
            last_[i] = ticks[i];
        }
        return total_;
    }

private:
    std::array<std::int64_t, 2> total_{};
    std::array<std::int32_t, 2> last_{};
};

}  // namespace tamr_base
