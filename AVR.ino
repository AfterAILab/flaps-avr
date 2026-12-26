#include <Arduino.h>
#include <Wire.h>
#include <Stepper.h>
#include <EEPROM.h>
#include <avr/io.h>
#include <avr/sleep.h>
#include "env.h"

unsigned long lastRotation = 0;

// globals
int displayedLetter = 0;          // currently shown letter
int displayedAtStepperSpeed = 10; // stepper speed at which the letter was displayed
int letterNumber = 0;             // letter to show
int stepperSpeed = 10;            // current speed of stepper
const String letters[] = {" ", "A", "B", "C", "D", "E", "F", "G", "H", "I", "J", "K", "L", "M", "N", "O", "P", "Q", "R", "S", "T", "U", "V", "W", "X", "Y", "Z", "Ä", "Ö", "Ü", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", ":", ".", "-", "?", "!"};
Stepper stepper(STEPS, STEPPERPIN1, STEPPERPIN3, STEPPERPIN2, STEPPERPIN4); // stepper setup
bool lastInd1 = false;                                                      // store last status of phase
bool lastInd2 = false;                                                      // store last status of phase
bool lastInd3 = false;                                                      // store last status of phase
bool lastInd4 = false;                                                      // store last status of phase
bool rotating = false;                                                      // 1 = drum is currently rotating, 0 = drum is standing still
int position = 0;                                                           // drum position in steps since the magnet was reached
int stepsOffMagnet = 0;                                                     // steps since the sensor last saw the magnet
int offset;                                                              // Offset for calibration in steps, stored in EEPROM, gets read in setup
int i2cAddress;
bool offsetUpdatedFlag = false;

volatile uint8_t vHighByte;
volatile uint8_t vLowByte;
volatile uint8_t vMagneticZeroPositionLetterIndex;

// Latest command of each kind, written by the I2C interrupt. Kept apart so that a letter command cannot overwrite an offset update
// that is still waiting for the motor to stop.
volatile uint8_t receivedOffsetUpdate[3]; // offset higher byte, offset lower byte, magnetic zero position letter index
volatile bool offsetUpdateReceivedFlag = false;
volatile uint8_t receivedLetter[2]; // letter, speed
volatile bool letterReceivedFlag = false;

const unsigned long WAIT_TIME = 1000;
unsigned long previousMillis = 0;
// setup
void setup()
{
  // i2c adress switch
  pinMode(ADDR_BIT0, INPUT_PULLUP);
  pinMode(ADDR_BIT1, INPUT_PULLUP);
  pinMode(ADDR_BIT2, INPUT_PULLUP);
  pinMode(ADDR_BIT3, INPUT_PULLUP);
  pinMode(ADDR_BIT4, INPUT_PULLUP);
  pinMode(ADDR_BIT5, INPUT_PULLUP);
  pinMode(ADDR_BIT6, INPUT_PULLUP);
  pinMode(ADDR_BIT7, INPUT_PULLUP);

  // hall sensor
  pinMode(HALLPIN, INPUT);

  i2cAddress = getaddress(); // get I2C Address and save in variable
  // initialize serial
  Serial.begin(BAUDRATE);
  Serial.println("===== AfterAI Flaps AVR 1.1.0 =====");
  Serial.println("starting unit");
  Serial.print("I2CAddress: ");
  Serial.println(i2cAddress);

  uint8_t restartTimes = EEPROM.read(0);
  EEPROM.write(0, restartTimes + 1);
  int magneticZeroPositionLetterIndex = getMagneticZeroPositionLetterIndex();
  if (magneticZeroPositionLetterIndex < 0 || magneticZeroPositionLetterIndex >= NUM_FLAPS)
  {
    EEPROM.write(EEPROM_ADDR_MAGNETIC_ZERO_POSITION_LETTER_INDEX_BYTE, 0);
    magneticZeroPositionLetterIndex = 0;
  }
  getOffset();
  if (offset < 0 || offset >= STEPS)
  {
    EEPROM.write(EEPROM_ADDR_OFFSET_HIGHER_BYTE, 0);
    EEPROM.write(EEPROM_ADDR_OFFSET_LOWER_BYTE, 0);
    offset = 0;
  }
  // Set before I2C starts, so that the leader never reads zeros during the first calibration
  vHighByte = offset >> 8;
  vLowByte = offset & 0xFF;
  vMagneticZeroPositionLetterIndex = magneticZeroPositionLetterIndex;

  // I2C function assignment
  Wire.begin(i2cAddress);         // i2c address of this unit
  Wire.setWireTimeout(25000, true); // set timeout to 25ms
  Wire.onReceive(commandHandler); // call-function for transfered letter via i2c
  Wire.onRequest(requestHandler); // call-function if master requests unit state

  calibrate(true); // home stepper after startup
}

void loop()
{
  applyCommands();

  if (offsetUpdatedFlag)
  {
    offsetUpdatedFlag = false;
    calibrate(true);
  }

  // check if new letter was received through i2c
  if (displayedLetter != letterNumber || displayedAtStepperSpeed != stepperSpeed)
  {
    Serial.print("Value over serial received: ");
    Serial.print(letterNumber);
    Serial.print(" Letter: ");
    Serial.print(letters[letterNumber]);
    Serial.println();
    // rotate to new letter
    rotateToLetter(letterNumber, stepperSpeed);
  }
}

// rotate to letter
void rotateToLetter(int toLetter, int stepperSpeed)
{
  unsigned long currentMillis = millis();
  if (lastRotation != 0 && lastRotation < currentMillis && (currentMillis - lastRotation < OVERHEATING_TIMEOUT_MILLIS))
  {
    Serial.print("rotateToLetter: Overheating protection. currentMillis: ");
    Serial.print(currentMillis);
    Serial.print(" lastRotation: ");
    Serial.print(lastRotation);
    Serial.print(" diff: ");
    Serial.println(currentMillis - lastRotation);
    delay(OVERHEATING_TIMEOUT_MILLIS);
    return;
  }
  if (toLetter < 0)
  {
    Serial.print("rotateToLetter: Unknown letter received: ");
    Serial.println(toLetter);
    return;
  }
  lastRotation = currentMillis;
  Serial.print("rotateToLetter: go to letter: ");
  Serial.println(letters[toLetter]);
  int target = (offset + (long)toLetter * STEPS / NUM_FLAPS) % STEPS;
  int remaining = (target - position + STEPS) % STEPS;
  if (toLetter == displayedLetter && remaining < STEPS / 2)
  {
    remaining += STEPS; // same letter at a new speed, so make a full revolution
  }
  startMotor();
  stepper.setSpeed(stepperSpeed);
  while (remaining > 0)
  {
    remaining--;
    if (stepDrum())
    {
      // At the magnet the true position is 0. Correct any drift and adjust the remaining distance by the same amount.
      int drift = position < STEPS / 2 ? -position : STEPS - position;
      position = 0;
      remaining -= drift;
      if (remaining < -(STEPS / NUM_FLAPS / 2))
      {
        remaining += STEPS; // already past the letter, so go around again
      }
    }
  }
  // store new position
  displayedLetter = toLetter;
  displayedAtStepperSpeed = stepperSpeed;
  delay(100); // important to stop rotation before shutting off the motor to avoid rotation after switching off current
  stopMotor();
}

// Move the drum by one step. Returns true when it has just reached the magnet.
bool stepDrum()
{
  stepper.step(ROTATIONDIRECTION);
  position = (position + 1) % STEPS;
  bool magnetDetected = digitalRead(HALLPIN) == 0; // TCS40DPR outputs 0 when detected strong magnetic field
  if (!magnetDetected)
  {
    stepsOffMagnet++;
    if (stepsOffMagnet > STEPS)
    {
      stepsOffMagnet = STEPS; // avoid overflow if the sensor never sees the magnet
    }
    return false;
  }
  // Ignore flicker at the edges of the magnet: the drum must have been clear of it for a whole flap
  bool reached = stepsOffMagnet >= STEPS / NUM_FLAPS;
  stepsOffMagnet = 0;
  return reached;
}

// NOTE: It is advised not to use Serial in interrupt routines
void commandHandler(int numBytes)
{
  uint8_t bytes[4] = {0};
  for (int i = 0; i < numBytes; i++)
  {
    uint8_t value = Wire.read(); // read everything, as Wire drops the next message otherwise
    if (i < 4)
    {
      bytes[i] = value;
    }
  }

  if (numBytes == 4 && bytes[0] == COMMAND_UPDATE_OFFSET)
  {
    receivedOffsetUpdate[0] = bytes[1];
    receivedOffsetUpdate[1] = bytes[2];
    receivedOffsetUpdate[2] = bytes[3];
    offsetUpdateReceivedFlag = true;
  }
  else if (numBytes == 3 && bytes[0] == COMMAND_SHOW_LETTER)
  {
    receivedLetter[0] = bytes[1];
    receivedLetter[1] = bytes[2];
    letterReceivedFlag = true;
  }
}

void applyCommands()
{
  // Copy the commands with interrupts off, so that a new one cannot change them halfway
  noInterrupts();
  bool offsetUpdateReceived = offsetUpdateReceivedFlag;
  uint16_t newOffset = (uint16_t)receivedOffsetUpdate[0] << 8 | receivedOffsetUpdate[1];
  uint8_t newMagneticZeroPositionLetterIndex = receivedOffsetUpdate[2];
  offsetUpdateReceivedFlag = false;
  bool letterReceived = letterReceivedFlag;
  uint8_t newLetter = receivedLetter[0];
  uint8_t newSpeed = receivedLetter[1];
  letterReceivedFlag = false;
  interrupts();

  if (offsetUpdateReceived)
  {
    offset = newOffset % STEPS;
    EEPROM.update(EEPROM_ADDR_OFFSET_HIGHER_BYTE, offset >> 8);
    EEPROM.update(EEPROM_ADDR_OFFSET_LOWER_BYTE, offset & 0xFF);
    EEPROM.update(EEPROM_ADDR_MAGNETIC_ZERO_POSITION_LETTER_INDEX_BYTE, newMagneticZeroPositionLetterIndex);
    noInterrupts();
    vHighByte = offset >> 8;
    vLowByte = offset & 0xFF;
    vMagneticZeroPositionLetterIndex = newMagneticZeroPositionLetterIndex;
    interrupts();
    Serial.print("Offset received: ");
    Serial.println(offset);
    offsetUpdatedFlag = true;
  }

  // A speed of 0 would make the stepper library wait for over an hour per step
  if (letterReceived && newLetter < NUM_FLAPS && newSpeed > 0)
  {
    letterNumber = newLetter;
    stepperSpeed = newSpeed;
  }
}

// NOTE: It is advised not to use Serial in interrupt routines
void requestHandler()
{
  Wire.write(rotating);
  Wire.write(vHighByte);
  Wire.write(vLowByte);
  Wire.write(vMagneticZeroPositionLetterIndex);
  /*
  Serial.print("Unit info sent: ");
  Serial.print(highByte);
  Serial.print(" ");
  Serial.print(lowByte);
  Serial.print(" ");
  Serial.println(magneticZeroPositionLetterIndex);
  */
}

// returns the adress of the unit as int
int getaddress()
{
  int address = !digitalRead(ADDR_BIT0) + (!digitalRead(ADDR_BIT1) * 2) + (!digitalRead(ADDR_BIT2) * 4) + (!digitalRead(ADDR_BIT3) * 8) + (!digitalRead(ADDR_BIT4) * 16) + (!digitalRead(ADDR_BIT5) * 32) + (!digitalRead(ADDR_BIT6) * 64) + (!digitalRead(ADDR_BIT7) * 128);
  return address;
}

// gets magnet sensor offset from EEPROM in steps
void getOffset()
{
  int highByte = EEPROM.read(EEPROM_ADDR_OFFSET_HIGHER_BYTE);
  int lowByte = EEPROM.read(EEPROM_ADDR_OFFSET_LOWER_BYTE);
  offset = highByte << 8 | lowByte;
  Serial.print("offset: ");
  Serial.println(offset);
}

int getMagneticZeroPositionLetterIndex()
{
  return EEPROM.read(EEPROM_ADDR_MAGNETIC_ZERO_POSITION_LETTER_INDEX_BYTE);
}

// doing a calibration of the revolver using the hall sensor
int calibrate(bool initialCalibration)
{
  Serial.println("calibrate revolver");
  rotating = true;
  stepper.setSpeed(stepperSpeed);

  // Two revolutions, as the first pass is ignored if the drum starts on or just before the magnet
  for (int steps = 0; steps < STEPS * 2; steps++)
  {
    if (!stepDrum())
    {
      continue;
    }
    // reached marker, go to calibrated offset position
    position = 0;
    while (position < offset)
    {
      stepDrum();
    }
    displayedLetter = 0;
    Serial.println("revolver calibrated");
    // Only stop motor for initial calibration
    if (initialCalibration)
    {
      stopMotor();
    }
    return steps;
  }
  // seems that there is a problem with the marker or the sensor. turn of the motor to avoid overheating.
  displayedLetter = 0;
  position = offset;
  Serial.println("calibration revolver failed");
  stopMotor();
  return -1;
}

// switching off the motor driver
void stopMotor()
{
  lastInd1 = digitalRead(STEPPERPIN1);
  lastInd2 = digitalRead(STEPPERPIN2);
  lastInd3 = digitalRead(STEPPERPIN3);
  lastInd4 = digitalRead(STEPPERPIN4);

  digitalWrite(STEPPERPIN1, LOW);
  digitalWrite(STEPPERPIN2, LOW);
  digitalWrite(STEPPERPIN3, LOW);
  digitalWrite(STEPPERPIN4, LOW);
  Serial.println("Motor Stop");
  rotating = false;
  delay(100);
}

void startMotor()
{
  Serial.println("Motor Start");
  rotating = true;
  digitalWrite(STEPPERPIN1, lastInd1);
  digitalWrite(STEPPERPIN2, lastInd2);
  digitalWrite(STEPPERPIN3, lastInd3);
  digitalWrite(STEPPERPIN4, lastInd4);
}