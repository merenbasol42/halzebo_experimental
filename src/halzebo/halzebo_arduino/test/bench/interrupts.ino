// Arduino IDE'deki ikinci sekme: ana dosyayla birleştirilir
void onA() { ticks = ticks + (digitalRead(ENCODER_A) != digitalRead(ENCODER_B) ? 1 : -1); }
void onB() { ticks = ticks + (digitalRead(ENCODER_A) == digitalRead(ENCODER_B) ? 1 : -1); }

// Kesme içinde saat okumak olağandır; sketch'in yığınını bozmamalı
void onButton() { pressedAt = millis(); }
