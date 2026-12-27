// Scan the DYNAMIXEL bus on OpenRB-150 over all common baud rates and both
// protocols. Prints ID / model / firmware / baud for every motor found.
// Rescans whenever any character is received on USB serial.
#include <Dynamixel2Arduino.h>

#define DXL_SERIAL   Serial1
#define DEBUG_SERIAL Serial
const int DXL_DIR_PIN = -1;

const int32_t BAUDS[] = {57600, 1000000, 115200, 9600, 2000000, 3000000, 4000000};
const int N_BAUDS = sizeof(BAUDS) / sizeof(BAUDS[0]);

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

void scan() {
  int found = 0;
  DEBUG_SERIAL.println("=== DXL scan start ===");
  for (int proto = 2; proto >= 1; --proto) {
    dxl.setPortProtocolVersion((float)proto);
    for (int b = 0; b < N_BAUDS; ++b) {
      dxl.begin(BAUDS[b]);
      DEBUG_SERIAL.print("protocol "); DEBUG_SERIAL.print(proto);
      DEBUG_SERIAL.print(" baud "); DEBUG_SERIAL.println(BAUDS[b]);
      for (int id = 0; id < DXL_BROADCAST_ID; ++id) {
        if (dxl.ping(id)) {
          found++;
          DEBUG_SERIAL.print("  FOUND id="); DEBUG_SERIAL.print(id);
          DEBUG_SERIAL.print(" model="); DEBUG_SERIAL.print(dxl.getModelNumber(id));
          DEBUG_SERIAL.print(" fw="); DEBUG_SERIAL.print(dxl.readControlTableItem(FIRMWARE_VERSION, id));
          DEBUG_SERIAL.print(" pos="); DEBUG_SERIAL.println(dxl.getPresentPosition(id));
        }
      }
    }
  }
  DEBUG_SERIAL.print("=== total found: "); DEBUG_SERIAL.print(found);
  DEBUG_SERIAL.println(" (send any key to rescan) ===");
}

void setup() {
  DEBUG_SERIAL.begin(115200);
  while (!DEBUG_SERIAL);
  delay(500);
  scan();
}

void loop() {
  if (DEBUG_SERIAL.available()) {
    while (DEBUG_SERIAL.available()) DEBUG_SERIAL.read();
    scan();
  }
}
