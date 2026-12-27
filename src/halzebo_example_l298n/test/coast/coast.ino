// test_l298n.py'nin sketch'i: kolu döndürür, 0,3. saniyede ENA'yı kesip serbest bırakır,
// 0,6. saniyede ENA'yı açıp IN1 ile IN2'yi eşitleyerek frenler.
void setup() {
  digitalWrite(7, HIGH);
  analogWrite(5, 128);
  delay(300);
  digitalWrite(7, LOW);
  delay(300);
  digitalWrite(5, HIGH);
  digitalWrite(6, HIGH);
  digitalWrite(7, HIGH);
}

void loop() {}
