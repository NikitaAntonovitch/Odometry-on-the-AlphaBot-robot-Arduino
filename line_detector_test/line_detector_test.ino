// front line detector read test - get data from the 5-channel strip and print it
// uses the existing TRSensors library (TLC1543 adc on D10-D13, pins set up by the constructor)
// black line on white background -> white_line = 0
// calibration is BY HAND like stage 1: rotate the robot so the strip sweeps line + background
// no motors here - sensor output only

#include <TRSensors.h>

static const unsigned long SERIAL_BAUD = 9600;    // same link as stage 1
static const uint8_t NUM_SENSORS = 5;

TRSensors trs = TRSensors();                      // library object, owns the adc pins
unsigned int rawValues[NUM_SENSORS];              // raw adc values 0..1023 (higher = darker)
unsigned int calValues[NUM_SENSORS];              // calibrated values 0..1000 (1000 = black)
unsigned int lineValues[NUM_SENSORS];             // scratch array for readLine (it rewrites it)
int linePos = 0;                                  // line position 0..4000, -1/4001 = line lost

void printValues(const char* label, unsigned int* v) {
  // one line, space separated, easy to read from the monitor
  Serial.print(label);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(v[i]);
    if (i < NUM_SENSORS - 1) Serial.print(' ');
  }
  Serial.println();
}

void setup() {
  Serial.begin(SERIAL_BAUD);

  Serial.println("front line detector test");
  Serial.println("CALIBRATING... rotate the robot so the strip crosses the line");

  // 400 calls x 10 reads each = ~10 s window to sweep line + background
  for (int i = 0; i < 400; i++) {
    trs.calibrate();
  }

  Serial.println("CALIBRATION DONE");
  printValues("MIN 0..4: ", trs.calibratedMin);
  printValues("MAX 0..4: ", trs.calibratedMax);
  Serial.println("send any character for one RAW+CAL+LINE reading");
}

void loop() {
  // print only once per received character - continuous spam is uncopiable
  if (Serial.available() > 0) {
    Serial.read();                      // drain the character, it only gates the reading

    trs.AnalogRead(rawValues);          // GET DATA 1: raw values straight from the adc
    trs.readCalibrated(calValues);      // GET DATA 2: rescaled 0..1000 by the calibration

    // readLine does its own readCalibrated inside, so feed it a scratch array
    // note: it also INVERTS the array in place (1000-v) for a black line
    linePos = trs.readLine(lineValues, 0);

    printValues("RAW  : ", rawValues);
    printValues("CAL  : ", calValues);
    printValues("STRIP: ", lineValues); // what readLine actually averaged (inverted cal)

    Serial.print("LINE : ");
    Serial.println(linePos);
    if (linePos == -1)   Serial.println("LINE LOST - last seen LEFT of centre");
    if (linePos == 4001) Serial.println("LINE LOST - last seen RIGHT of centre");
  }
}
