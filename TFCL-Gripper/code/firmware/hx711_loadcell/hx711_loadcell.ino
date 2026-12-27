// HX711 load cell reader for Arduino Nano / UNO.
// Wiring: HX711 SCK -> A0, HX711 DT (DOUT) -> A1.
// Output (115200 baud): one line per sample, "<side>,<millis>,<raw>\n", side is
// "left" or "right", raw is the signed 24-bit reading from channel A, gain 128.
// Tare/scale is done on host.
// Build with -DSIDE_LEFT or -DSIDE_RIGHT (tools/flash.sh sets it from devices.yaml).
#if defined(SIDE_LEFT)
const char SIDE[] = "left";
#elif defined(SIDE_RIGHT)
const char SIDE[] = "right";
#else
#error "define SIDE_LEFT or SIDE_RIGHT (use tools/flash.sh)"
#endif
const uint8_t PIN_SCK = A0;
const uint8_t PIN_DT  = A1;
const uint32_t BAUD   = 115200;

long read_hx711() {
  while (digitalRead(PIN_DT) == HIGH);  // wait for data ready
  uint32_t v = 0;
  noInterrupts();
  for (uint8_t i = 0; i < 24; ++i) {
    digitalWrite(PIN_SCK, HIGH);
    delayMicroseconds(1);
    v = (v << 1) | digitalRead(PIN_DT);
    digitalWrite(PIN_SCK, LOW);
    delayMicroseconds(1);
  }
  // 25th pulse: select channel A, gain 128 for the next conversion
  digitalWrite(PIN_SCK, HIGH);
  delayMicroseconds(1);
  digitalWrite(PIN_SCK, LOW);
  interrupts();
  if (v & 0x800000) v |= 0xFF000000;  // sign-extend 24 -> 32 bit
  return (long)v;
}

void setup() {
  pinMode(PIN_SCK, OUTPUT);
  pinMode(PIN_DT, INPUT);
  digitalWrite(PIN_SCK, LOW);
  Serial.begin(BAUD);
  Serial.print("# HX711 "); Serial.print(SIDE); Serial.println(" ready (SCK=A0, DT=A1)");
}

void loop() {
  long raw = read_hx711();
  Serial.print(SIDE);
  Serial.print(',');
  Serial.print(millis());
  Serial.print(',');
  Serial.println(raw);
}
