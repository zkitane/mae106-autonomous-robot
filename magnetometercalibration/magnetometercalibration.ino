#include <Wire.h>
#include <LIS3MDL.h>
#include <LSM6.h>

LIS3MDL mag;
LSM6 imu;

LIS3MDL::vector<int16_t> m_min = { 32767,  32767,  32767};
LIS3MDL::vector<int16_t> m_max = {-32768, -32768, -32768};

void setup() {
  Serial.begin(9600);
  Wire.begin();

  if (!mag.init()) { Serial.println("LIS3MDL not found"); while(1); }
  mag.enableDefault();
  if (!imu.init()) { Serial.println("LSM6 not found"); while(1); }
  imu.enableDefault();

  Serial.println("Rotate robot slowly through full 360 degrees");
  Serial.println("Keep it flat. Do several rotations.");
  Serial.println("Press any key when done to print final values.");
}

void loop() {
  mag.read();

  // Track min/max on each axis live
  m_min.x = min(m_min.x, mag.m.x);
  m_min.y = min(m_min.y, mag.m.y);
  m_min.z = min(m_min.z, mag.m.z);
  m_max.x = max(m_max.x, mag.m.x);
  m_max.y = max(m_max.y, mag.m.y);
  m_max.z = max(m_max.z, mag.m.z);

  // Print live so you can watch the values settle
  Serial.print("min: ");
  Serial.print(m_min.x); Serial.print(", ");
  Serial.print(m_min.y); Serial.print(", ");
  Serial.print(m_min.z);
  Serial.print("  |  max: ");
  Serial.print(m_max.x); Serial.print(", ");
  Serial.print(m_max.y); Serial.print(", ");
  Serial.println(m_max.z);

  // When user sends any character, print copy-pasteable result
  if (Serial.available()) {
    Serial.println("\n===== COPY THESE INTO YOUR MAIN SKETCH =====");
    Serial.print("LIS3MDL::vector<int16_t> m_min = {");
    Serial.print(m_min.x); Serial.print(", ");
    Serial.print(m_min.y); Serial.print(", ");
    Serial.print(m_min.z); Serial.println("};");
    Serial.print("LIS3MDL::vector<int16_t> m_max = {");
    Serial.print(m_max.x); Serial.print(", ");
    Serial.print(m_max.y); Serial.print(", ");
    Serial.print(m_max.z); Serial.println("};");
    while(1); // stop
  }

  delay(20);
}