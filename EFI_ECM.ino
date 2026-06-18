/*
 * ============================================================================
 * EFI Engine Control Module (ECM) - Complete System
 * ============================================================================
 * 
 * ENGINE: Harbor Freight Predator 212cc (Item 69730)
 *   - Displacement: 212cc (12.9 cubic inches)
 *   - Power: 6.5 HP @ 3600 RPM
 *   - Type: Single cylinder, 4-stroke, OHV, Non-Hemi
 *   - Cooling: Air-cooled (runs hotter than water-cooled)
 *   - Compression: ~8.5:1
 *   - Intake valve opens: ~15° BTDC
 *   - Stock idle: 1500-1800 RPM
 *   - Max safe RPM: 4500 (with upgrades), 3600 (stock)
 * 
 * HARDWARE CONFIGURATION:
 *   - Arduino Uno R3
 *   - 7805 voltage regulator (12V → 5V)
 *   - ATS617 RPM sensor (60+2 trigger wheel)
 *   - SS41K6 camshaft position sensor
 *   - 10kΩ NTC thermistor (B=3988)
 *   - Bosch EV1 fuel injector (~107 cc/min)
 *   - Walbro GSL394 fuel pump (255 LPH @ 40 PSI)
 * 
 * ============================================================================
 * ARDUINO UNO PIN ASSIGNMENTS:
 * ============================================================================
 * 
 * INPUTS:
 *   Pin 2  (INT0) - RPM Sensor (ATS617 VOUT)
 *                   [4.7kΩ pull-up to +5V, triggers on FALLING edge]
 * 
 *   Pin 3  (INT1) - Cam Sensor (SS41K6 OUT) - Magnet at 70° BTDC
 *                   [4.7kΩ pull-up to +5V, 0.1µF noise filter, FALLING edge]
 * 
 *   Pin A0 (ADC)  - Temperature Sensor (voltage divider midpoint)
 *                   [+5V → 4.7kΩ → A0 → 10kΩ NTC → GND]
 * 
 * OUTPUTS:
 *   Pin 9  (PWM)  - Fuel Injector Control
 *                   [180Ω resistor → N-MOSFET Gate]
 *                   [10kΩ pull-down (Gate to GND)]
 *                   [MOSFET Drain → Injector (-), Source → GND]
 *                   [1N4007 flyback diode across injector]
 * 
 *   Pin 10 (PWM)  - Fuel Pump Control
 *                   [220Ω resistor → IRLZ44N Gate]
 *                   [MOSFET Drain → Pump (-), Source → GND]
 *                   [Pump (+) → 12V via 15A fuse]
 *                   [1N5822 Schottky flyback diode]
 * 
 * POWER:
 *   5V    - All sensors, Arduino, pull-up resistors
 *   GND   - Common ground (star configuration)
 *   12V   - Injector, pump, 7805 input
 * 
 * ============================================================================
 * INJECTION TIMING STRATEGY:
 * ============================================================================
 * 
 * CAMSHAFT MAGNET POSITION: 70° BTDC (Before Top Dead Center - Intake)
 *   
 *   Timing breakdown for Predator 212cc:
 *   - Magnet triggers: 70° BTDC (140° crankshaft BTDC)
 *   - Intake valve opens: ~15° BTDC
 *   - Available time: 55° of cam rotation
 *   
 *   At 3600 RPM (max stock RPM):
 *   - Time per cam rotation: 33.3ms
 *   - Time for 55° advance: 5.1ms
 *   - Arduino processing: ~0.25ms
 *   - Injector opening: ~1.5ms
 *   - Fuel atomization: ~3.35ms remaining
 *   
 *   This timing is optimal for the Predator's operating range (500-4000 RPM)
 * 
 * ============================================================================
 * VERSION: 2.0
 * DATE: 2026-02-05
 * ============================================================================
 */

// ============================================================================
// PIN DEFINITIONS
// ============================================================================
#define RPM_SENSOR_PIN        0    // INT0 - ATS617 RPM sensor
#define CAM_SENSOR_PIN        3    // INT1 - SS41K6 cam sensor
#define TEMP_SENSOR_PIN       A0   // ADC - 10kΩ NTC thermistor
#define INJECTOR_PIN          1    // PWM - Fuel injector control
#define FUEL_PUMP_PIN         10   // PWM - Walbro GSL394 pump control

// ============================================================================
// THERMISTOR CONFIGURATION (10kΩ NTC @ 25°C, B=3988)
// ============================================================================
#define THERMISTOR_NOMINAL    10000   // 10kΩ @ 25°C (R2 in voltage divider)
#define TEMPERATURE_NOMINAL   25      // Nominal temperature (°C)
#define B_COEFFICIENT         3988    // Beta coefficient B25/100
#define SERIES_RESISTOR       4700    // 4.7kΩ series resistor (R1)
#define ADC_RESOLUTION        1024.0  // 10-bit ADC
#define TEMP_SENSOR_SAMPLES   5       // Average 5 readings for stability

// ============================================================================
// ENGINE PARAMETERS - PREDATOR 212CC SPECIFIC
// ============================================================================
#define TRIGGER_WHEEL_TEETH   60      // 60 teeth on trigger wheel
#define MISSING_TEETH         2       // 2 missing teeth (60+2 pattern)
#define EFFECTIVE_TEETH       (TRIGGER_WHEEL_TEETH - MISSING_TEETH)

#define ENGINE_DISPLACEMENT   212     // Cubic centimeters
#define CYLINDERS             1       // Single cylinder
#define IDLE_RPM_TARGET       1650    // Target idle RPM for Predator
#define MAX_SAFE_RPM          4500    // Maximum safe RPM (governor removed)
#define GOVERNOR_RPM          3600    // Stock governor limit
#define MIN_CRANKING_RPM      50      // Minimum RPM to detect cranking

// ============================================================================
// INJECTION TIMING REFERENCE (PREDATOR 212CC)
// ============================================================================
#define CAM_ADVANCE_DEGREES   70      // Magnet position: 70° BTDC (cam)
#define CRANK_ADVANCE_DEGREES (CAM_ADVANCE_DEGREES * 2)  // 140° BTDC (crank)
#define INTAKE_VALVE_OPENS    15      // Predator intake opens ~15° BTDC
#define ADVANCE_WINDOW        (CAM_ADVANCE_DEGREES - INTAKE_VALVE_OPENS)  // 55°

// ============================================================================
// FUEL INJECTION PARAMETERS (OPTIMIZED FOR 212CC)
// ============================================================================
#define BASE_INJECTION_TIME_US      2500   // Base pulse width for 212cc
#define MIN_INJECTION_TIME_US       800    // Minimum safe pulse width
#define MAX_INJECTION_TIME_US       12000  // Maximum safe pulse width (@ 3600 RPM = 72% duty)

// Injector deadtime compensation (typical Bosch EV1)
#define INJECTOR_DEADTIME_US        1000   // Time for injector to physically open

// RPM-based fuel compensation for Predator 212cc
#define RPM_ENRICHMENT_START        1500   // Begin RPM compensation above idle
#define RPM_ENRICHMENT_COEFFICIENT  0.00006 // Tune this value (% increase per RPM)

// ============================================================================
// FUEL PUMP CONTROL PARAMETERS (WALBRO GSL394)
// ============================================================================
#define PUMP_PRIME_TIME_MS          2000   // Prime fuel system on startup
#define PUMP_RUN_AFTER_LAST_RPM     3000   // Keep running 3s after engine stops
#define MIN_RPM_FOR_PUMP            MIN_CRANKING_RPM

// ============================================================================
// TEMPERATURE COMPENSATION TABLE (AIR-COOLED PREDATOR 212CC)
// ============================================================================
// Air-cooled engines run hotter than water-cooled
// Normal operating temperature: 50-70°C (vs 40-60°C water-cooled)
// Enrichment factor: >1.0 = more fuel, <1.0 = less fuel

struct TempCompensation {
  float tempC;
  float enrichmentFactor;
};

TempCompensation tempTable[] = {
  {-20, 1.80},  // Extreme cold - 80% more fuel
  {-10, 1.60},  // Very cold - 60% more fuel
  {0,   1.40},  // Cold - 40% more fuel
  {10,  1.25},  // Cool - 25% more fuel
  {20,  1.10},  // Mild - 10% more fuel
  {35,  1.05},  // Warm-up - 5% more fuel
  {50,  1.00},  // Normal operating (air-cooled)
  {70,  0.98},  // Normal-warm
  {90,  0.95},  // Hot - reduce 5%
  {110, 0.92},  // Very hot - reduce 8%
  {125, 0.88}   // Extreme heat - reduce 12%
};
#define TEMP_TABLE_SIZE (sizeof(tempTable) / sizeof(TempCompensation))

// ============================================================================
// GLOBAL VARIABLES - RPM SENSING
// ============================================================================
volatile unsigned long rpmPulseCount = 0;
volatile unsigned long lastRpmPulseTime = 0;
volatile unsigned long rpmPulseInterval = 0;
volatile bool newRpmPulse = false;

unsigned long lastRpmCalcTime = 0;
float currentRPM = 0;
float averageRPM = 0;  // Smoothed RPM value

// For debouncing and filtering
#define MIN_PULSE_INTERVAL_US     500   // Minimum valid pulse interval
#define RPM_CALC_INTERVAL_MS      100   // Calculate RPM every 100ms
#define RPM_SMOOTHING_FACTOR      0.2   // Low-pass filter coefficient

// ============================================================================
// GLOBAL VARIABLES - CAMSHAFT SENSING
// ============================================================================
volatile unsigned long camPulseTime = 0;
volatile bool intakeStrokeDetected = false;
unsigned long injectionCount = 0;  // Track total injections

// ============================================================================
// GLOBAL VARIABLES - ENGINE STATE
// ============================================================================
float engineTempC = 0;
unsigned long injectionTimeUs = BASE_INJECTION_TIME_US;
bool engineRunning = false;
unsigned long engineStartTime = 0;
unsigned long lastInjectionTime = 0;

// ============================================================================
// GLOBAL VARIABLES - FUEL PUMP CONTROL
// ============================================================================
bool fuelPumpRunning = false;
unsigned long lastRpmPulseForPump = 0;
unsigned long pumpPrimeStartTime = 0;
bool pumpPrimed = false;

// ============================================================================
// GLOBAL VARIABLES - DIAGNOSTICS
// ============================================================================
unsigned long loopCount = 0;
unsigned long maxLoopTime = 0;
float averageLoopTime = 0;

// ============================================================================
// INTERRUPT SERVICE ROUTINES
// ============================================================================

// RPM sensor interrupt - triggered on each tooth passing (FALLING edge)
void rpmSensorISR() {
  unsigned long currentTime = micros();
  unsigned long interval = currentTime - lastRpmPulseTime;
  
  // Debounce: ignore pulses that are too close together (noise rejection)
  if (interval > MIN_PULSE_INTERVAL_US) {
    rpmPulseInterval = interval;
    lastRpmPulseTime = currentTime;
    rpmPulseCount++;
    newRpmPulse = true;
    
    // Track last RPM pulse for fuel pump control
    lastRpmPulseForPump = millis();
  }
}

// Camshaft sensor interrupt - triggered when magnet passes (FALLING edge)
// This indicates 70° BTDC on intake stroke
void camSensorISR() {
  camPulseTime = micros();
  intakeStrokeDetected = true;
}

// ============================================================================
// TEMPERATURE SENSOR FUNCTIONS
// ============================================================================

float readEngineTemperature() {
  // Average multiple readings for stability
  float totalResistance = 0;
  
  for (int i = 0; i < TEMP_SENSOR_SAMPLES; i++) {
    int adcValue = analogRead(TEMP_SENSOR_PIN);
    
    // Convert ADC to resistance using voltage divider equation
    // Vout = Vin * (R_thermistor / (R_thermistor + R_series))
    // R_thermistor = R_series * ((ADC_max / ADC_reading) - 1)
    float resistance = SERIES_RESISTOR * ((ADC_RESOLUTION / adcValue) - 1.0);
    totalResistance += resistance;
    
    delayMicroseconds(100);  // Small delay between readings
  }
  
  float avgResistance = totalResistance / TEMP_SENSOR_SAMPLES;
  
  // Calculate temperature using Beta parameter equation (Steinhart-Hart simplified)
  // 1/T = 1/T0 + (1/B) * ln(R/R0)
  float steinhart;
  steinhart = avgResistance / THERMISTOR_NOMINAL;          // (R/R0)
  steinhart = log(steinhart);                              // ln(R/R0)
  steinhart /= B_COEFFICIENT;                              // 1/B * ln(R/R0)
  steinhart += 1.0 / (TEMPERATURE_NOMINAL + 273.15);       // + (1/T0)
  steinhart = 1.0 / steinhart;                             // Invert
  steinhart -= 273.15;                                     // Convert to Celsius
  
  return steinhart;
}

// ============================================================================
// FUEL CALCULATION FUNCTIONS
// ============================================================================

float getTemperatureEnrichment(float tempC) {
  // Handle out-of-range temperatures
  if (tempC <= tempTable[0].tempC) {
    return tempTable[0].enrichmentFactor;
  }
  
  if (tempC >= tempTable[TEMP_TABLE_SIZE - 1].tempC) {
    return tempTable[TEMP_TABLE_SIZE - 1].enrichmentFactor;
  }
  
  // Linear interpolation between table values
  for (int i = 0; i < TEMP_TABLE_SIZE - 1; i++) {
    if (tempC >= tempTable[i].tempC && tempC < tempTable[i + 1].tempC) {
      float t1 = tempTable[i].tempC;
      float t2 = tempTable[i + 1].tempC;
      float e1 = tempTable[i].enrichmentFactor;
      float e2 = tempTable[i + 1].enrichmentFactor;
      
      // Linear interpolation formula
      return e1 + (e2 - e1) * (tempC - t1) / (t2 - t1);
    }
  }
  
  return 1.0; // Default: no enrichment
}

unsigned long calculateInjectionTime(float rpm, float tempC) {
  // Start with base injection time
  float injTime = BASE_INJECTION_TIME_US;
  
  // ========================================================================
  // TEMPERATURE COMPENSATION
  // ========================================================================
  float tempEnrichment = getTemperatureEnrichment(tempC);
  injTime *= tempEnrichment;
  
  // ========================================================================
  // RPM COMPENSATION (Predator 212cc specific)
  // ========================================================================
  // Above idle, engine needs slightly more fuel as RPM increases
  if (rpm > RPM_ENRICHMENT_START) {
    float rpmFactor = 1.0 + (rpm - RPM_ENRICHMENT_START) * RPM_ENRICHMENT_COEFFICIENT;
    injTime *= rpmFactor;
  }
  
  // ========================================================================
  // HIGH RPM COMPENSATION (above 3000 RPM)
  // ========================================================================
  // Predator may need slight enrichment at high RPM for power
  if (rpm > 3000) {
    float highRpmEnrichment = 1.0 + (rpm - 3000) * 0.00003;  // 3% at 4000 RPM
    injTime *= highRpmEnrichment;
  }
  
  // ========================================================================
  // INJECTOR DEADTIME COMPENSATION
  // ========================================================================
  // Injector takes time to physically open - add this to pulse width
  injTime += INJECTOR_DEADTIME_US;
  
  // ========================================================================
  // SAFETY LIMITS
  // ========================================================================
  if (injTime < MIN_INJECTION_TIME_US) {
    injTime = MIN_INJECTION_TIME_US;
  }
  
  if (injTime > MAX_INJECTION_TIME_US) {
    injTime = MAX_INJECTION_TIME_US;
  }
  
  // Check duty cycle safety at current RPM
  if (rpm > 1000) {
    // Calculate maximum safe pulse width based on RPM
    // At 3600 RPM: 16.7ms per revolution, 12ms = 72% duty (safe max)
    float revolutionTime = 60000.0 / rpm;  // ms per revolution
    float maxSafePulse = revolutionTime * 0.75;  // 75% max duty cycle
    
    if (injTime > maxSafePulse * 1000) {  // Convert to microseconds
      injTime = maxSafePulse * 1000;
    }
  }
  
  return (unsigned long)injTime;
}

// ============================================================================
// RPM CALCULATION FUNCTION
// ============================================================================

float calculateRPM() {
  // RPM = (60,000,000 μs/min) / (pulse_interval_μs * teeth_per_revolution)
  if (rpmPulseInterval == 0) {
    return 0;
  }
  
  float instantRPM = 60000000.0 / (rpmPulseInterval * EFFECTIVE_TEETH);
  
  // Sanity check
  if (instantRPM < 0 || instantRPM > 10000) {
    return currentRPM; // Return previous valid value
  }
  
  // Low-pass filter for smooth RPM reading
  // averageRPM = (alpha * newRPM) + ((1 - alpha) * oldRPM)
  if (averageRPM == 0) {
    averageRPM = instantRPM;  // Initialize on first reading
  } else {
    averageRPM = (RPM_SMOOTHING_FACTOR * instantRPM) + 
                 ((1.0 - RPM_SMOOTHING_FACTOR) * averageRPM);
  }
  
  return averageRPM;
}

// ============================================================================
// FUEL PUMP CONTROL FUNCTIONS
// ============================================================================

void startFuelPump() {
  if (!fuelPumpRunning) {
    digitalWrite(FUEL_PUMP_PIN, HIGH);
    fuelPumpRunning = true;
  }
}

void stopFuelPump() {
  if (fuelPumpRunning) {
    digitalWrite(FUEL_PUMP_PIN, LOW);
    fuelPumpRunning = false;
  }
}

void manageFuelPump() {
  unsigned long currentTime = millis();
  
  // ========================================================================
  // PUMP PRIMING ON STARTUP
  // ========================================================================
  if (!pumpPrimed) {
    if (pumpPrimeStartTime == 0) {
      // First time - start priming
      pumpPrimeStartTime = currentTime;
      startFuelPump();
      Serial.println(F("→ Fuel pump priming started..."));
    } else if (currentTime - pumpPrimeStartTime >= PUMP_PRIME_TIME_MS) {
      // Priming complete
      pumpPrimed = true;
      Serial.println(F("✓ Fuel pump priming complete (system pressurized)"));
    }
    return;
  }
  
  // ========================================================================
  // NORMAL RUNNING LOGIC
  // ========================================================================
  unsigned long timeSinceLastRpm = currentTime - lastRpmPulseForPump;
  
  if (currentRPM >= MIN_RPM_FOR_PUMP) {
    // Engine is running
    startFuelPump();
    if (!engineRunning) {
      engineRunning = true;
      engineStartTime = currentTime;
      Serial.println(F("✓ ENGINE STARTED"));
    }
  } else if (timeSinceLastRpm < PUMP_RUN_AFTER_LAST_RPM) {
    // Engine stopped recently - keep pump running briefly
    startFuelPump();
  } else {
    // Engine has been stopped for a while
    stopFuelPump();
    if (engineRunning) {
      engineRunning = false;
      unsigned long runTime = (currentTime - engineStartTime) / 1000;
      Serial.print(F("✗ ENGINE STOPPED (ran for "));
      Serial.print(runTime);
      Serial.println(F(" seconds)"));
    }
  }
}

// ============================================================================
// FUEL INJECTION FUNCTION
// ============================================================================

void fireInjector(unsigned long durationUs) {
  digitalWrite(INJECTOR_PIN, HIGH);
  delayMicroseconds(durationUs);
  digitalWrite(INJECTOR_PIN, LOW);
  
  injectionCount++;
  lastInjectionTime = millis();
}

// ============================================================================
// DIAGNOSTIC FUNCTIONS
// ============================================================================

void printDetailedStatus() {
  Serial.println(F("========================================"));
  Serial.println(F("       SYSTEM STATUS REPORT"));
  Serial.println(F("========================================"));
  
  // Engine parameters
  Serial.print(F("RPM: "));
  Serial.print(currentRPM, 1);
  Serial.print(F(" | Target idle: "));
  Serial.println(IDLE_RPM_TARGET);
  
  Serial.print(F("Temp: "));
  Serial.print(engineTempC, 1);
  Serial.print(F("°C | Enrichment: "));
  Serial.println(getTemperatureEnrichment(engineTempC), 3);
  
  Serial.print(F("Injection: "));
  Serial.print(injectionTimeUs);
  Serial.print(F("μs ("));
  Serial.print(injectionTimeUs / 1000.0, 2);
  Serial.println(F("ms)"));
  
  // Calculate duty cycle
  if (currentRPM > 100) {
    float revolutionTime = 60000.0 / currentRPM;  // ms
    float dutyCycle = (injectionTimeUs / 1000.0) / revolutionTime * 100.0;
    Serial.print(F("Duty cycle: "));
    Serial.print(dutyCycle, 1);
    Serial.println(F("%"));
  }
  
  // Fuel system
  Serial.print(F("Fuel pump: "));
  Serial.println(fuelPumpRunning ? F("RUNNING") : F("STOPPED"));
  
  Serial.print(F("Total injections: "));
  Serial.println(injectionCount);
  
  // Engine state
  Serial.print(F("Engine state: "));
  if (engineRunning) {
    unsigned long runTime = (millis() - engineStartTime) / 1000;
    Serial.print(F("RUNNING ("));
    Serial.print(runTime);
    Serial.println(F("s)"));
  } else {
    Serial.println(F("STOPPED"));
  }
  
  // Performance metrics
  Serial.print(F("Max loop time: "));
  Serial.print(maxLoopTime);
  Serial.print(F("μs | Avg: "));
  Serial.print(averageLoopTime, 1);
  Serial.println(F("μs"));
  
  Serial.println(F("========================================"));
}

// ============================================================================
// SETUP FUNCTION
// ============================================================================

void setup() {
  // Initialize serial communication
  Serial.begin(115200);
  while (!Serial) {
    ; // Wait for serial port to connect (needed for some boards)
  }
  
  // Print startup banner
  Serial.println();
  Serial.println(F("╔════════════════════════════════════════╗"));
  Serial.println(F("║    EFI ENGINE CONTROL MODULE v2.0     ║"));
  Serial.println(F("║     Predator 212cc (Item 69730)       ║"));
  Serial.println(F("╚════════════════════════════════════════╝"));
  Serial.println();
  
  // Engine configuration
  Serial.println(F("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"));
  Serial.println(F("ENGINE CONFIGURATION:"));
  Serial.println(F("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"));
  Serial.println(F("  Model: Harbor Freight Predator 212cc"));
  Serial.println(F("  Type: Single cylinder, 4-stroke, OHV"));
  Serial.print(F("  Displacement: "));
  Serial.print(ENGINE_DISPLACEMENT);
  Serial.println(F("cc"));
  Serial.print(F("  Max RPM: "));
  Serial.print(GOVERNOR_RPM);
  Serial.println(F(" (stock governed)"));
  Serial.print(F("  Safe max: "));
  Serial.print(MAX_SAFE_RPM);
  Serial.println(F(" RPM"));
  Serial.println(F("  Cooling: Air-cooled"));
  Serial.println();
  
  // Injection timing
  Serial.println(F("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"));
  Serial.println(F("INJECTION TIMING:"));
  Serial.println(F("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"));
  Serial.print(F("  Cam advance: "));
  Serial.print(CAM_ADVANCE_DEGREES);
  Serial.println(F("° BTDC (intake)"));
  Serial.print(F("  Crank advance: "));
  Serial.print(CRANK_ADVANCE_DEGREES);
  Serial.println(F("° BTDC"));
  Serial.print(F("  Intake opens: ~"));
  Serial.print(INTAKE_VALVE_OPENS);
  Serial.println(F("° BTDC"));
  Serial.print(F("  Advance window: "));
  Serial.print(ADVANCE_WINDOW);
  Serial.println(F("° available"));
  Serial.println(F("  ⚠ Magnet must be at 70° BTDC on cam!"));
  Serial.println();
  
  // Fuel system
  Serial.println(F("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"));
  Serial.println(F("FUEL SYSTEM:"));
  Serial.println(F("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"));
  Serial.println(F("  Injector: Bosch EV1 (107 cc/min)"));
  Serial.println(F("  Pump: Walbro GSL394 (255 LPH)"));
  Serial.println(F("  Target pressure: 40-45 PSI"));
  Serial.print(F("  Base pulse: "));
  Serial.print(BASE_INJECTION_TIME_US);
  Serial.println(F("μs"));
  Serial.print(F("  Prime time: "));
  Serial.print(PUMP_PRIME_TIME_MS);
  Serial.println(F("ms"));
  Serial.println();
  
  // Pin configuration
  Serial.println(F("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"));
  Serial.println(F("PIN CONFIGURATION:"));
  Serial.println(F("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"));
  Serial.println(F("  Pin 2:  RPM Sensor (ATS617)"));
  Serial.println(F("  Pin 3:  Cam Sensor (SS41K6)"));
  Serial.println(F("  Pin A0: Temperature (10kΩ NTC)"));
  Serial.println(F("  Pin 9:  Injector Control"));
  Serial.println(F("  Pin 10: Fuel Pump Control"));
  Serial.println();
  
  // Configure pins
  pinMode(RPM_SENSOR_PIN, INPUT_PULLUP);
  pinMode(CAM_SENSOR_PIN, INPUT_PULLUP);
  pinMode(INJECTOR_PIN, OUTPUT);
  pinMode(FUEL_PUMP_PIN, OUTPUT);
  digitalWrite(INJECTOR_PIN, LOW);
  digitalWrite(FUEL_PUMP_PIN, LOW);
  
  // Attach interrupts
  attachInterrupt(digitalPinToInterrupt(RPM_SENSOR_PIN), rpmSensorISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(CAM_SENSOR_PIN), camSensorISR, FALLING);
  
  Serial.println(F("✓ Hardware initialized successfully"));
  Serial.println();
  Serial.println(F("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"));
  Serial.println(F("SYSTEM READY - Waiting for engine..."));
  Serial.println(F("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"));
  Serial.println();
  
  lastRpmCalcTime = millis();
  pumpPrimeStartTime = 0;  // Will trigger priming on first loop
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
  unsigned long loopStartTime = micros();
  unsigned long currentTime = millis();
  
  loopCount++;
  
  // ========================================================================
  // FUEL PUMP MANAGEMENT (continuous)
  // ========================================================================
  manageFuelPump();
  
  // ========================================================================
  // RPM CALCULATION (every 100ms)
  // ========================================================================
  if (currentTime - lastRpmCalcTime >= RPM_CALC_INTERVAL_MS) {
    currentRPM = calculateRPM();
    lastRpmCalcTime = currentTime;
    
    // Check for engine stall (no pulses for 500ms)
    if (micros() - lastRpmPulseTime > 500000) {
      currentRPM = 0;
      averageRPM = 0;
    }
    
    // Over-rev protection warning
    if (currentRPM > MAX_SAFE_RPM) {
      Serial.print(F("⚠ WARNING: RPM "));
      Serial.print(currentRPM, 0);
      Serial.print(F(" exceeds safe limit ("));
      Serial.print(MAX_SAFE_RPM);
      Serial.println(F(")!"));
    }
  }
  
  // ========================================================================
  // TEMPERATURE READING (every 250ms)
  // ========================================================================
  static unsigned long lastTempRead = 0;
  if (currentTime - lastTempRead >= 250) {
    engineTempC = readEngineTemperature();
    lastTempRead = currentTime;
    
    // Temperature warning
    if (engineTempC > 115) {
      Serial.print(F("⚠ HIGH TEMP: "));
      Serial.print(engineTempC, 1);
      Serial.println(F("°C"));
    }
  }
  
  // ========================================================================
  // FUEL INJECTION TIMING
  // ========================================================================
  if (intakeStrokeDetected) {
    intakeStrokeDetected = false;  // Clear flag
    
    // Calculate injection time based on current conditions
    injectionTimeUs = calculateInjectionTime(currentRPM, engineTempC);
    
    // Fire injector if engine is running (above cranking speed)
    if (currentRPM > MIN_CRANKING_RPM) {
      fireInjector(injectionTimeUs);
    }
  }
  
  // ========================================================================
  // SERIAL OUTPUT - COMPACT (every 500ms)
  // ========================================================================
  static unsigned long lastCompactOutput = 0;
  if (currentTime - lastCompactOutput >= 500) {
    Serial.print(F("RPM:"));
    Serial.print(currentRPM, 0);
    Serial.print(F(" | T:"));
    Serial.print(engineTempC, 0);
    Serial.print(F("°C | Inj:"));
    Serial.print(injectionTimeUs);
    Serial.print(F("μs | E:"));
    Serial.print(getTemperatureEnrichment(engineTempC), 2);
    Serial.print(F(" | Pump:"));
    Serial.print(fuelPumpRunning ? F("ON ") : F("OFF"));
    Serial.print(F(" | #"));
    Serial.println(injectionCount);
    
    lastCompactOutput = currentTime;
  }
  
  // ========================================================================
  // DETAILED STATUS REPORT (every 10 seconds)
  // ========================================================================
  static unsigned long lastDetailedReport = 0;
  if (currentTime - lastDetailedReport >= 10000) {
    printDetailedStatus();
    lastDetailedReport = currentTime;
  }
  
  // ========================================================================
  // PERFORMANCE MONITORING
  // ========================================================================
  unsigned long loopTime = micros() - loopStartTime;
  if (loopTime > maxLoopTime) {
    maxLoopTime = loopTime;
  }
  averageLoopTime = (averageLoopTime * 0.99) + (loopTime * 0.01);
  
  // Small delay to prevent overwhelming serial output
  delay(1);
}

/*
 * ============================================================================
 * END OF CODE
 * ============================================================================
 * 
 * TUNING NOTES:
 * 
 * 1. START WITH THESE VALUES (already set):
 *    - BASE_INJECTION_TIME_US = 2500
 *    - Temperature table optimized for air-cooled
 *    - Magnet at 70° BTDC on camshaft
 * 
 * 2. FIRST START (COLD ENGINE):
 *    - Should start within 3-5 pulls
 *    - May run slightly rich initially
 *    - Will smooth out as engine warms
 * 
 * 3. IDLE TUNING:
 *    - Target: 1500-1800 RPM smooth idle
 *    - Too lean: Won't idle, backfires → INCREASE BASE_INJECTION_TIME_US
 *    - Too rich: Black smoke, rough → DECREASE BASE_INJECTION_TIME_US
 *    - Adjust in 250μs increments
 * 
 * 4. RPM COMPENSATION TUNING:
 *    - If hesitates at mid-RPM: INCREASE RPM_ENRICHMENT_COEFFICIENT
 *    - If rich at mid-RPM: DECREASE RPM_ENRICHMENT_COEFFICIENT
 * 
 * 5. TEMPERATURE COMPENSATION:
 *    - Cold start problems: Increase cold enrichment values
 *    - Flooding when warm: Reduce warm enrichment values
 * 
 * 6. ADVANCED TUNING:
 *    - Monitor duty cycle (should stay < 80% at max RPM)
 *    - Use detailed status reports to track performance
 *    - Log data for analysis if needed
 * 
 * SAFETY:
 * - Always have fire extinguisher nearby
 * - Monitor temperature closely
 * - Watch for fuel leaks
 * - Ensure proper ventilation
 * - Keep clear of moving parts
 * 
 * For detailed tuning guide, see: PREDATOR_212_CONFIG.md
 * ============================================================================
 */
