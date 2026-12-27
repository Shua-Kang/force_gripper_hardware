// Print why the gripper motors might not move: torque enable, operating mode,
// hardware error flags, input voltage, temperature, PWM limit (IDs 1 and 2, 1 Mbps).
// Send 'r' over USB to reboot both motors (clears hardware errors), any other key to reprint.
#include <Dynamixel2Arduino.h>

#define DXL_SERIAL   Serial1
#define DEBUG_SERIAL Serial
const int DXL_DIR_PIN = -1;
const uint8_t IDS[] = {1, 2};

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

void report() {
  for (uint8_t id : IDS) {
    DEBUG_SERIAL.print("id="); DEBUG_SERIAL.print(id);
    if (!dxl.ping(id)) { DEBUG_SERIAL.println(" no response"); continue; }
    DEBUG_SERIAL.print(" torque=");   DEBUG_SERIAL.print(dxl.readControlTableItem(TORQUE_ENABLE, id));
    DEBUG_SERIAL.print(" mode=");     DEBUG_SERIAL.print(dxl.readControlTableItem(OPERATING_MODE, id));
    DEBUG_SERIAL.print(" hw_error=0x"); DEBUG_SERIAL.print(dxl.readControlTableItem(HARDWARE_ERROR_STATUS, id), HEX);
    DEBUG_SERIAL.print(" voltage=");  DEBUG_SERIAL.print(dxl.readControlTableItem(PRESENT_INPUT_VOLTAGE, id) / 10.0);
    DEBUG_SERIAL.print(" (limits ");  DEBUG_SERIAL.print(dxl.readControlTableItem(MIN_VOLTAGE_LIMIT, id) / 10.0);
    DEBUG_SERIAL.print("-");          DEBUG_SERIAL.print(dxl.readControlTableItem(MAX_VOLTAGE_LIMIT, id) / 10.0);
    DEBUG_SERIAL.print(") shutdown=0x"); DEBUG_SERIAL.print(dxl.readControlTableItem(SHUTDOWN, id), HEX);
    DEBUG_SERIAL.print(" temp=");     DEBUG_SERIAL.print(dxl.readControlTableItem(PRESENT_TEMPERATURE, id));
    DEBUG_SERIAL.print(" pwm_limit="); DEBUG_SERIAL.print(dxl.readControlTableItem(PWM_LIMIT, id));
    DEBUG_SERIAL.print(" goal_pwm=");  DEBUG_SERIAL.print((int16_t)dxl.readControlTableItem(GOAL_PWM, id));
    DEBUG_SERIAL.print(" pos=");      DEBUG_SERIAL.println(dxl.getPresentPosition(id));
  }
  DEBUG_SERIAL.println("--- ('r' = reboot motors) ---");
}

void setup() {
  DEBUG_SERIAL.begin(115200);
  while (!DEBUG_SERIAL);
  delay(300);
  dxl.begin(1000000);
  dxl.setPortProtocolVersion(2.0);
  report();
}

void loop() {
  if (DEBUG_SERIAL.available()) {
    char c = DEBUG_SERIAL.read();
    while (DEBUG_SERIAL.available()) DEBUG_SERIAL.read();
    if (c == 'r') {
      for (uint8_t id : IDS) { DEBUG_SERIAL.print("reboot id="); DEBUG_SERIAL.print(id); DEBUG_SERIAL.println(dxl.reboot(id) ? " ok" : " FAIL"); }
      delay(800);
    }
    report();
  }
}
