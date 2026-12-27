/// Eklentinin hangi işlevi ne zaman çağırdığını stderr'e birer harfle yazar. 200. fizik adımında
/// komponent hata verir.

#include <cstdint>
#include <cstdio>
#include <exception>

#include "halzebo/host.h"

namespace {

struct Failure : std::exception {
    const char* what() const noexcept override { return "komponent bozuldu"; }
};

int updates = 0;

}  // namespace

extern "C" __attribute__((visibility("default"))) halzebo_app_t HALZEBO_BIND(const halzebo_host_t*)
{
    return {[] { std::fputc('i', stderr); }, [] { std::fputc('s', stderr); },
            [](void*, std::uint64_t) {},
            [](const char* type, const void*, std::uint64_t, void*) { std::fputs(type, stderr); },
            [] { std::fputs("C ", stderr); },
            [](void*) {
                if (++updates == 200) {
                    throw Failure();
                }
                std::fputc('u', stderr);
            }};
}
