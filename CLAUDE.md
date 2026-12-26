# halzebo_experimental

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
