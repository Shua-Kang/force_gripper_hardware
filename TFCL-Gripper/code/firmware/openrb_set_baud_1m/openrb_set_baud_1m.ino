// Switch DYNAMIXEL IDs 1 and 2 from 57600 to 1 Mbps (BAUD_RATE value 3),
// then verify by pinging at 1 Mbps. Safe to rerun: motors already at 1 Mbps
// are just reported as OK.
#include <Dynamixel2Arduino.h>
using namespace ControlTableItem;

#define DXL_SERIAL Serial1
const int DXL_DIR_PIN = -1;
const uint8_t  IDS[]    = {1, 2};
const uint32_t OLD_BAUD = 57600;
const uint32_t NEW_BAUD = 1000000;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);

void report() {
  dxl.begin(NEW_BAUD);
  delay(100);
  for (uint8_t id : IDS) {
    Serial.print("verify @1Mbps id="); Serial.print(id);
    Serial.println(dxl.ping(id) ? " OK" : " FAIL");
  }
  Serial.println("=== done (send any key to rerun) ===");
}

void run() {
  Serial.println("=== set DXL baud 57600 -> 1M ===");
  dxl.setPortProtocolVersion(2.0);
  dxl.begin(OLD_BAUD);
  delay(100);
  for (uint8_t id : IDS) {
    Serial.print("id="); Serial.print(id);
    if (!dxl.ping(id)) { Serial.println(" not found @57600 (already 1M?)"); continue; }
    dxl.torqueOff(id);
    bool ok = dxl.writeControlTableItem((uint8_t)BAUD_RATE, id, (int32_t)3, (uint32_t)50);
    Serial.println(ok ? " baud write OK" : " baud write FAILED");
    delay(50);
  }
  report();
}

void setup() {
  Serial.begin(115200);
  while (!Serial);
  delay(500);
  run();
}

void loop() {
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    run();
  }
}
