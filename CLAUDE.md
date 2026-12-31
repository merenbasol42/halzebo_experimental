# halzebo_experimental

Arduino kodunu Gazebo'da çalıştırır. Belgeler, yorumlar, hata iletileri ve commit mesajları Türkçe, koddaki adlar
İngilizcedir. Kullanıcı istemeden commit ya da push yapma.

## Nerede ne var?

Repoyu baştan taramak yerine işe göre şuraya bak:

| İş | Dosya |
|---|---|
| Hazır komponent eklemek, değiştirmek | `src/halzebo/halzebo_components/components/<ad>.cpp`, liste `cmake/halzebo_components.cmake`, test `test/test_components.cc` ile `test/bench/bench.ino`, belge `docs/komponentler.md` |
| Arduino işlevi, zaman, kesme, seri port | `src/halzebo/halzebo_arduino/core/core.cpp`; pinler `board.cpp`, I2C `wire.cpp`, SPI `spi.cpp`, servo `servo.cpp` |
| Komponent yazma arayüzü | `src/halzebo/halzebo_arduino/core/halzebo/*.hpp` |
| Sketch'in derlenmesi | `src/halzebo/halzebo_arduino/cmake/halzebo_add_sketch.cmake` |
| Gazebo eklentisi, `<plugin>` alanları | `src/halzebo/halzebo/src/System.cc` |
| Kopyalanan küçük proje | `src/halzebo/halzebo_example` |
| Robot | `src/tamr/README.md`; kart kodu `src/tamr/tamr_firmware/tamr`, kablolama `src/tamr/tamr_description/urdf/gazebo.xacro` |
| Mimari, bir kararın nedeni | `docs/tasarim.md`, robotunki `src/tamr/tasarim.md`; kararı `grep` ile ara. Kodun davranışı değişince ilgili karar da güncellenir |

- Uzun belgelerin (`docs/nasil-calisir.md`, `docs/komponentler.md`) önce başlıklarına bak (`grep -n '^#'`), gereken bölümü oku.
- Şunları okuma: `docs/arsiv` (eski sürüm), `third_party` ve `test/libraries` (başkasının kodu), `build`, `install`, `log`.
- README'deki kurulum ya da `docs/komponentler.md`'deki paket tarifi değişirse `.github/workflows/ci.yml` de değişir.

## Derlemek ve denemek

Çalışırken yalnızca değişen paketi dene, çıktıyı kısalt:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select halzebo_components 2>&1 | tail -20
source install/setup.bash
colcon test --packages-select halzebo_components >/dev/null 2>&1; colcon test-result --verbose | tail -30
```

Komponentler sketch'le birlikte derlenir: `halzebo_arduino` ya da `halzebo_components` değişince `halzebo_example` ve
`tamr_firmware` da yeniden derlenmelidir. İşin sonunda `--packages-select` olmadan hepsini dene.

## GitHub'a gönderme

Kullanıcı "GitHub'a gönder", "GitHub gönderme işi" ya da benzerini dediğinde, ayrıca onay
istemeden sırayla:

1. `git status` ve `git diff` ile değişikliklere bak. Yapılan işle ilgisiz ya da gizli
   bilgi içeren dosya varsa ekleme, kullanıcıya söyle.
2. İşi anlatan kısa adlı bir dal aç (zaten bir iş dalındaysan onu kullan) ve commit et.
   Mesaj Türkçe olsun: ilk satır sonucu anlatsın, gerekiyorsa gövde nedenini.
3. Dalı push et: `git push -u origin <dal>`.
4. `main`'e geç, dalı merge et ve push et: `git push origin main`.
5. Dalı hem yerelde hem GitHub'da sil: `git branch -d <dal>`, `git push origin --delete <dal>`.
6. Commit'in kısa hash'ini ve push'un sonucunu bildir.

Merge çakışırsa ya da push reddedilirse dur ve sor; force push yapma.

Kullanıcı yalnızca "commit et" derse doğrudan `main`'e commit et, push etme.
