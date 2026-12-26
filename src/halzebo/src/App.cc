#include "App.hh"

#include <dlfcn.h>

#include <stdexcept>

namespace halzebo {

App::App(const std::string& library, const halzebo_host_t& host)
{
    // MCU kodu durumunu genel değişkenlerde tutar ve bir .so süreçte tek kez yüklenir.
    // İkinci robot aynı değişkenleri sessizce paylaşırdı.
    if (void* loaded = dlopen(library.c_str(), RTLD_LAZY | RTLD_NOLOAD)) {
        dlclose(loaded);
        throw std::runtime_error("'" + library + "' başka bir modelde zaten çalışıyor; "
                                 "bir uygulama aynı anda tek modelde kullanılabilir");
    }
    handle_ = dlopen(library.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!handle_) {
        throw std::runtime_error(std::string("uygulama yüklenemedi: ") + dlerror());
    }
    const auto bind = reinterpret_cast<halzebo_bind_t>(dlsym(handle_, HALZEBO_BIND_SYMBOL));
    if (!bind) {
        dlclose(handle_);
        throw std::runtime_error("'" + library + "' bu Halzebo sürümünün uygulaması değil; "
                                 "HALZEBO_APP içerdiğinden emin olup yeniden derleyin");
    }
    app_ = bind(&host);
}

App::~App()
{
    dlclose(handle_);
}

}  // namespace halzebo
