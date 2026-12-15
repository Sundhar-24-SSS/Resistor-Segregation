#include <LiquidCrystal.h>
#include <Servo.h>

// ---------------- PIN DEFINITIONS ----------------
// 16x2 LCD: RS, E, D4, D5, D6, D7
LiquidCrystal lcd(7, 6, 5, 4, 3, 2);

const int PROBE_PIN    = A0;  // Voltage divider midpoint
const int SERVO_PIN    = 9;   // Collector tray servo
const int CONVEYOR_PIN = 10;  // Gear motor driver/relay
const int VIBRATOR_PIN = 11;  // Vibration feeder motor driver/relay

Servo sorterServo;

// ---------------- CALIBRATION CONSTANTS ----------------
const float R_REF = 2200.0;        // Known reference resistor in Ohms (2.2 kOhm)
const int OPEN_CIRCUIT_ADC = 1010; // Threshold to detect if a resistor is touching probes
const int NUM_SAMPLES = 20;        // Averaging samples for stable reading

// Timing constants (adjust to match your conveyor speed)
const unsigned long SETTLE_TIME_MS   = 400;  // Pause for probe contact stabilization
const unsigned long DROP_OFF_TIME_MS = 1800; // Time for conveyor to drop resistor into bin

// Servo angles for circular collector tray compartments
const int ANGLE_1K     = 0;
const int ANGLE_2K     = 36;
const int ANGLE_3K     = 72;
const int ANGLE_4K     = 108;
const int ANGLE_5K     = 144;
const int ANGLE_REJECT = 180;

// Tolerance margin (+/- 10% around nominal values)
const float TOLERANCE = 0.10;

void setup() {
  Serial.begin(9600);

  // Initialize LCD
  lcd.begin(16, 2);
  lcd.print("Resistor Sorter");
  lcd.setCursor(0, 1);
  lcd.print("Initializing...");

  // Initialize Motor Control Pins
  pinMode(CONVEYOR_PIN, OUTPUT);
  pinMode(VIBRATOR_PIN, OUTPUT);
  digitalWrite(CONVEYOR_PIN, LOW);
  digitalWrite(VIBRATOR_PIN, LOW);

  // Initialize Servo to default position
  sorterServo.attach(SERVO_PIN);
  sorterServo.write(ANGLE_REJECT);
  delay(1000);

  lcd.clear();
  lcd.print("System Ready");
  delay(800);
}

void loop() {
  // 1. Run vibrator and conveyor to feed next resistor to the probes
  lcd.clear();
  lcd.print("Feeding...");
  digitalWrite(VIBRATOR_PIN, HIGH);
  digitalWrite(CONVEYOR_PIN, HIGH);

  // Wait until a resistor bridges the contact probes
  while (analogRead(PROBE_PIN) >= OPEN_CIRCUIT_ADC) {
    delay(20);
  }

  // 2. Stop conveyor and vibrator for stable measurement
  digitalWrite(CONVEYOR_PIN, LOW);
  digitalWrite(VIBRATOR_PIN, LOW);
  delay(SETTLE_TIME_MS);

  // 3. Measure resistance using averaged ADC readings
  float resistance = measureResistance();

  // Verify contact wasn't lost during settling
  if (resistance < 0) {
    lcd.clear();
    lcd.print("Read Error!");
    lcd.setCursor(0, 1);
    lcd.print("Retrying...");
    delay(500);
    return;
  }

  // 4. Determine target bin and servo angle
  int targetAngle = ANGLE_REJECT;
  String binLabel = "Reject";

  if (isWithinTolerance(resistance, 1000.0)) {
    targetAngle = ANGLE_1K;
    binLabel = "Bin: 1k Ohm";
  } else if (isWithinTolerance(resistance, 2000.0)) {
    targetAngle = ANGLE_2K;
    binLabel = "Bin: 2k Ohm";
  } else if (isWithinTolerance(resistance, 3000.0)) {
    targetAngle = ANGLE_3K;
    binLabel = "Bin: 3k Ohm";
  } else if (isWithinTolerance(resistance, 4000.0)) {
    targetAngle = ANGLE_4K;
    binLabel = "Bin: 4k Ohm";
  } else if (isWithinTolerance(resistance, 5000.0)) {
    targetAngle = ANGLE_5K;
    binLabel = "Bin: 5k Ohm";
  }

  // 5. Display measured value and target bin on LCD
  displayResult(resistance, binLabel);

  // 6. Rotate collector tray to aligned bin
  sorterServo.write(targetAngle);
  delay(600); // Wait for servo to reach position

  // 7. Advance conveyor to drop resistor into the aligned bin
  digitalWrite(CONVEYOR_PIN, HIGH);
  delay(DROP_OFF_TIME_MS);
  digitalWrite(CONVEYOR_PIN, LOW);
}

// ---------------- HELPER FUNCTIONS ----------------

float measureResistance() {
  long adcSum = 0;
  for (int i = 0; i < NUM_SAMPLES; i++) {
    adcSum += analogRead(PROBE_PIN);
    delay(5);
  }
  float avgADC = adcSum / (float)NUM_SAMPLES;

  // Guard against open circuit or division by zero
  if (avgADC >= OPEN_CIRCUIT_ADC || avgADC <= 0) {
    return -1.0;
  }

  // Voltage divider formula (R_ref on 5V side, R_x on GND side):
  // R_x = R_ref * (ADC / (1023 - ADC))
  float rx = R_REF * (avgADC / (1023.0 - avgADC));

  Serial.print("ADC: ");
  Serial.print(avgADC);
  Serial.print(" | Resistance: ");
  Serial.print(rx);
  Serial.println(" Ohms");

  return rx;
}

bool isWithinTolerance(float measured, float nominal) {
  float lower = nominal * (1.0 - TOLERANCE);
  float upper = nominal * (1.0 + TOLERANCE);
  return (measured >= lower && measured <= upper);
}

void displayResult(float resistance, String binLabel) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Val: ");
  if (resistance >= 1000.0) {
    lcd.print(resistance / 1000.0, 2);
    lcd.print(" kOhm");
  } else {
    lcd.print(resistance, 0);
    lcd.print(" Ohm");
  }

  lcd.setCursor(0, 1);
  lcd.print(binLabel);
}