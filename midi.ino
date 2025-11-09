#include <MIDIUSB.h>
#include <CapacitiveSensor.h>

// -------- Slider --------
const uint8_t MIDI_CHANNEL = 0;     // 0 = Channel 1, 1 = Channel 2, etc.
const uint8_t CC_NUMBER    = 7;     // 7 = Channel Volume
const uint8_t ANALOG_PIN   = A3;    // Slider wiper connected to A3
const int     SEND_HYST    = 1;     // Only send if value changes ≥ this much
const float   ALPHA        = 0.15;  // Smoothing (0..1) lower = smoother

// -------- Joystick Settings --------
const uint8_t JOYSTICK_X_PIN = A2;  // X coordinate on A2
const uint8_t JOYSTICK_Y_PIN = A1;  // Y coordinate on A1
const uint8_t CC_JOYSTICK_X  = 1;   // CC number for X axis (Modulation Wheel)
const uint8_t CC_JOYSTICK_Y  = 2;   // CC number for Y axis (Breath Controller)
const int     JOY_HYST       = 1;   // Hysteresis for joystick
const float   JOY_ALPHA      = 0.15; // Smoothing for joystick

// -------- Ultrasonic Settings --------
const uint8_t ULTRASONIC_TRIG = 5;   // Trigger pin (digital pin 2)
const uint8_t ULTRASONIC_ECHO = 4;   // Echo pin (digital pin 3)
const uint8_t CC_DISTANCE     = 3;   // CC number for distance
const float   MIN_DISTANCE    = 2.0;   // Minimum distance in cm (sensor dead zone)
const float   MAX_DISTANCE    = 10.0;  // Maximum distance in cm
const int     DIST_HYST       = 2;   // Hysteresis for distance
const float   DIST_ALPHA      = 0.2; // Smoothing for distance

// -------- Capacitive Touch Settings (Pluck Detection) --------
// Common settings for all wires
const long    PLUCK_THRESHOLD = 900; // Minimum change to detect a pluck (same for all)
const uint8_t TOUCH_SAMPLES = 30;    // Number of samples for capacitive reading
const unsigned long PLUCK_COOLDOWN = 100; // Min time between plucks (ms)

// Wire 1
const uint8_t TOUCH1_SEND_PIN = 10;   // Send pin for capacitive sensor 1
const uint8_t TOUCH1_RECV_PIN = 9;  // Receive pin for capacitive sensor 1
const uint8_t TOUCH1_NOTE = 64;      // MIDI note to play (E4)
const uint8_t CC_PLUCK1_STRENGTH = 4; // CC number for pluck strength

// Wire 2
const uint8_t TOUCH2_SEND_PIN = 16;   // Send pin for capacitive sensor 2
const uint8_t TOUCH2_RECV_PIN = 8;  // Receive pin for capacitive sensor 2
const uint8_t TOUCH2_NOTE = 65;      // MIDI note to play (F4)
const uint8_t CC_PLUCK2_STRENGTH = 5; // CC number for pluck strength

// Wire 3
const uint8_t TOUCH3_SEND_PIN = 14;   // Send pin for capacitive sensor 3
const uint8_t TOUCH3_RECV_PIN = 7;   // Receive pin for capacitive sensor 3
const uint8_t TOUCH3_NOTE = 67;      // MIDI note to play (G4)
const uint8_t CC_PLUCK3_STRENGTH = 6; // CC number for pluck strength

// Wire 4
const uint8_t TOUCH4_SEND_PIN = 15;   // Send pin for capacitive sensor 4
const uint8_t TOUCH4_RECV_PIN = 6;   // Receive pin for capacitive sensor 4
const uint8_t TOUCH4_NOTE = 69;      // MIDI note to play (A4)
const uint8_t CC_PLUCK4_STRENGTH = 8; // CC number for pluck strength
// -------------------------------------

int lastSent = -1;
float filt = 0;

// Joystick state variables
int lastSentX = -1;
int lastSentY = -1;
float filtX = 0;
float filtY = 0;

// Ultrasonic state variables
int lastSentDist = -1;
float filtDist = 0;
unsigned long lastDistRead = 0;
const unsigned long DIST_INTERVAL = 50; // Read distance every 50ms

// Capacitive touch state variables - Wire 1
long lastTouch1Val = 0;
long peakTouch1Val = 0;
unsigned long lastPluck1Time = 0;
CapacitiveSensor touchSensor1(TOUCH1_SEND_PIN, TOUCH1_RECV_PIN);

// Capacitive touch state variables - Wire 2
long lastTouch2Val = 0;
long peakTouch2Val = 0;
unsigned long lastPluck2Time = 0;
CapacitiveSensor touchSensor2(TOUCH2_SEND_PIN, TOUCH2_RECV_PIN);

// Capacitive touch state variables - Wire 3
long lastTouch3Val = 0;
long peakTouch3Val = 0;
unsigned long lastPluck3Time = 0;
CapacitiveSensor touchSensor3(TOUCH3_SEND_PIN, TOUCH3_RECV_PIN);

// Capacitive touch state variables - Wire 4
long lastTouch4Val = 0;
long peakTouch4Val = 0;
unsigned long lastPluck4Time = 0;
CapacitiveSensor touchSensor4(TOUCH4_SEND_PIN, TOUCH4_RECV_PIN);

void setup() {
  delay(1500);                      // Grace period for USB startup
  pinMode(ANALOG_PIN, INPUT);
  filt = analogRead(ANALOG_PIN);    // Initialize filter with current slider value
  
  // Initialize joystick pins and filters
  pinMode(JOYSTICK_X_PIN, INPUT);
  pinMode(JOYSTICK_Y_PIN, INPUT);
  filtX = analogRead(JOYSTICK_X_PIN);
  filtY = analogRead(JOYSTICK_Y_PIN);
  
  // Initialize ultrasonic sensor pins
  pinMode(ULTRASONIC_TRIG, OUTPUT);
  pinMode(ULTRASONIC_ECHO, INPUT);
  digitalWrite(ULTRASONIC_TRIG, LOW);
  filtDist = (MIN_DISTANCE + MAX_DISTANCE) / 2.0; // Initialize to mid-range
  
  // Initialize touch baselines
  lastTouch1Val = touchSensor1.capacitiveSensor(TOUCH_SAMPLES);
  lastTouch2Val = touchSensor2.capacitiveSensor(TOUCH_SAMPLES);
  lastTouch3Val = touchSensor3.capacitiveSensor(TOUCH_SAMPLES);
  lastTouch4Val = touchSensor4.capacitiveSensor(TOUCH_SAMPLES);
}

// Send a MIDI CC message
void sendCC(uint8_t channel, uint8_t control, uint8_t value) {
  midiEventPacket_t evt = {0x0B, (uint8_t)(0xB0 | (channel & 0x0F)), control, value};
  MidiUSB.sendMIDI(evt);
  MidiUSB.flush();
}

// MIDI Note On
void noteOn(byte channel, byte pitch, byte velocity) {
  midiEventPacket_t noteOn = {0x09, (uint8_t)(0x90 | channel), pitch, velocity};
  MidiUSB.sendMIDI(noteOn);
}

// MIDI Note Off
void noteOff(byte channel, byte pitch, byte velocity) {
  midiEventPacket_t noteOff = {0x08, (uint8_t)(0x80 | channel), pitch, velocity};
  MidiUSB.sendMIDI(noteOff);
}

// Read distance from ultrasonic sensor (in cm)
float readDistance() {
  // Send trigger pulse
  digitalWrite(ULTRASONIC_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG, LOW);
  
  // Read echo pulse
  long duration = pulseIn(ULTRASONIC_ECHO, HIGH, 30000); // 30ms timeout
  
  // Calculate distance in cm (speed of sound = 343 m/s)
  if (duration == 0) {
    return MAX_DISTANCE; // Timeout, return max distance
  }
  float distance = (duration * 0.0343) / 2.0;
  
  return distance;
}

void loop() {
  // -------- Process Slider --------
  int raw = analogRead(ANALOG_PIN);   // 10-bit value: 0..1023
  filt = (ALPHA * raw) + (1.0f - ALPHA) * filt;
  // Map to 7-bit MIDI (0..127)
  int midiVal = (int)((filt * 127.0f) / 1023.0f + 0.5f);
  // Clamp
  if (midiVal < 0) midiVal = 0;
  if (midiVal > 127) midiVal = 127;
  // Only send if changed enough
  if (lastSent < 0 || abs(midiVal - lastSent) >= SEND_HYST) {
    sendCC(MIDI_CHANNEL, CC_NUMBER, (uint8_t)midiVal);
    lastSent = midiVal;
  }
  
  // -------- Process Joystick X axis --------
  int rawX = analogRead(JOYSTICK_X_PIN);
  filtX = (JOY_ALPHA * rawX) + (1.0f - JOY_ALPHA) * filtX;
  int midiValX = (int)((filtX * 127.0f) / 1023.0f + 0.5f);
  // Clamp
  if (midiValX < 0) midiValX = 0;
  if (midiValX > 127) midiValX = 127;
  // Only send if changed enough
  if (lastSentX < 0 || abs(midiValX - lastSentX) >= JOY_HYST) {
    sendCC(MIDI_CHANNEL, CC_JOYSTICK_X, (uint8_t)midiValX);
    lastSentX = midiValX;
  }
  
  // -------- Process Joystick Y axis --------
  int rawY = analogRead(JOYSTICK_Y_PIN);
  filtY = (JOY_ALPHA * rawY) + (1.0f - JOY_ALPHA) * filtY;
  int midiValY = (int)((filtY * 127.0f) / 1023.0f + 0.5f);
  // Clamp
  if (midiValY < 0) midiValY = 0;
  if (midiValY > 127) midiValY = 127;
  // Only send if changed enough
  if (lastSentY < 0 || abs(midiValY - lastSentY) >= JOY_HYST) {
    sendCC(MIDI_CHANNEL, CC_JOYSTICK_Y, (uint8_t)midiValY);
    lastSentY = midiValY;
  }
  
  // -------- Process Ultrasonic Distance --------
  unsigned long currentMillis = millis();
  if (currentMillis - lastDistRead >= DIST_INTERVAL) {
    lastDistRead = currentMillis;
    
    float distance = readDistance();
    
    // Clamp distance to working range (2cm to 10cm)
    if (distance < MIN_DISTANCE) distance = MIN_DISTANCE;
    if (distance > MAX_DISTANCE) distance = MAX_DISTANCE;
    
    filtDist = (DIST_ALPHA * distance) + (1.0f - DIST_ALPHA) * filtDist;
    
    // Map distance (MIN_DISTANCE to MAX_DISTANCE) to MIDI (127 to 0)
    // Closer = higher value, farther = lower value
    int midiValDist = (int)(((MAX_DISTANCE - filtDist) * 127.0f) / (MAX_DISTANCE - MIN_DISTANCE) + 0.5f);
    
    // Clamp
    if (midiValDist < 0) midiValDist = 0;
    if (midiValDist > 127) midiValDist = 127;
    
    // Only send if changed enough
    if (lastSentDist < 0 || abs(midiValDist - lastSentDist) >= DIST_HYST) {
      sendCC(MIDI_CHANNEL, CC_DISTANCE, (uint8_t)midiValDist);
      lastSentDist = midiValDist;
    }
  }
  
  unsigned long currentTime = millis();
  
  // -------- Process Capacitive Touch Wire 1 (Pluck Detection) --------
  long touch1Val = touchSensor1.capacitiveSensor(TOUCH_SAMPLES);
  long delta1 = touch1Val - lastTouch1Val;
  
  if (delta1 > PLUCK_THRESHOLD && (currentTime - lastPluck1Time) > PLUCK_COOLDOWN) {
    if (delta1 > peakTouch1Val) {
      peakTouch1Val = delta1;
    }
    
    int velocity1 = constrain(map(delta1, PLUCK_THRESHOLD, PLUCK_THRESHOLD * 10, 40, 127), 1, 127);
    
    noteOn(MIDI_CHANNEL, TOUCH1_NOTE, velocity1);
    MidiUSB.flush();
    sendCC(MIDI_CHANNEL, CC_PLUCK1_STRENGTH, velocity1);
    
    lastPluck1Time = currentTime;
    
    delay(50);
    noteOff(MIDI_CHANNEL, TOUCH1_NOTE, 0);
    MidiUSB.flush();
    
    peakTouch1Val = 0;
  }
  lastTouch1Val = touch1Val;
  
  // -------- Process Capacitive Touch Wire 2 (Pluck Detection) --------
  long touch2Val = touchSensor2.capacitiveSensor(TOUCH_SAMPLES);
  long delta2 = touch2Val - lastTouch2Val;
  
  if (delta2 > PLUCK_THRESHOLD && (currentTime - lastPluck2Time) > PLUCK_COOLDOWN) {
    if (delta2 > peakTouch2Val) {
      peakTouch2Val = delta2;
    }
    
    int velocity2 = constrain(map(delta2, PLUCK_THRESHOLD, PLUCK_THRESHOLD * 10, 40, 127), 1, 127);
    
    noteOn(MIDI_CHANNEL, TOUCH2_NOTE, velocity2);
    MidiUSB.flush();
    sendCC(MIDI_CHANNEL, CC_PLUCK2_STRENGTH, velocity2);
    
    lastPluck2Time = currentTime;
    
    delay(50);
    noteOff(MIDI_CHANNEL, TOUCH2_NOTE, 0);
    MidiUSB.flush();
    
    peakTouch2Val = 0;
  }
  lastTouch2Val = touch2Val;
  
  // -------- Process Capacitive Touch Wire 3 (Pluck Detection) --------
  long touch3Val = touchSensor3.capacitiveSensor(TOUCH_SAMPLES);
  long delta3 = touch3Val - lastTouch3Val;
  
  if (delta3 > PLUCK_THRESHOLD && (currentTime - lastPluck3Time) > PLUCK_COOLDOWN) {
    if (delta3 > peakTouch3Val) {
      peakTouch3Val = delta3;
    }
    
    int velocity3 = constrain(map(delta3, PLUCK_THRESHOLD, PLUCK_THRESHOLD * 10, 40, 127), 1, 127);
    
    noteOn(MIDI_CHANNEL, TOUCH3_NOTE, velocity3);
    MidiUSB.flush();
    sendCC(MIDI_CHANNEL, CC_PLUCK3_STRENGTH, velocity3);
    
    lastPluck3Time = currentTime;
    
    delay(50);
    noteOff(MIDI_CHANNEL, TOUCH3_NOTE, 0);
    MidiUSB.flush();
    
    peakTouch3Val = 0;
  }
  lastTouch3Val = touch3Val;
  
  // -------- Process Capacitive Touch Wire 4 (Pluck Detection) --------
  long touch4Val = touchSensor4.capacitiveSensor(TOUCH_SAMPLES);
  long delta4 = touch4Val - lastTouch4Val;
  
  if (delta4 > PLUCK_THRESHOLD && (currentTime - lastPluck4Time) > PLUCK_COOLDOWN) {
    if (delta4 > peakTouch4Val) {
      peakTouch4Val = delta4;
    }
    
    int velocity4 = constrain(map(delta4, PLUCK_THRESHOLD, PLUCK_THRESHOLD * 10, 40, 127), 1, 127);
    
    noteOn(MIDI_CHANNEL, TOUCH4_NOTE, velocity4);
    MidiUSB.flush();
    sendCC(MIDI_CHANNEL, CC_PLUCK4_STRENGTH, velocity4);
    
    lastPluck4Time = currentTime;
    
    delay(50);
    noteOff(MIDI_CHANNEL, TOUCH4_NOTE, 0);
    MidiUSB.flush();
    
    peakTouch4Val = 0;
  }
  lastTouch4Val = touch4Val;
  
  delay(5); // Small pause to reduce USB traffic
}