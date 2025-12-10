// CODE FOR WEDNESDAY GROUP 2

#include "Particle.h"
SYSTEM_MODE(AUTOMATIC);

// --- Pin Configuration ---
const pin_t FLOW_SENSOR_PIN = D2;      // Flow meter pulse input
const pin_t TEMP_IN_PIN = A1;          // Temperature sensor - water in
const pin_t TEMP_OUT_PIN = A2;         // Temperature sensor - water out
const pin_t MASTER_RELAY_PIN = D3;     // Controls water flow on/off

// --- Thermistor Constants ---
#define TEMPERATURENOMINAL 25   
#define NUMSAMPLES 5
#define BCOEFFICIENT 3950
#define SERIESRESISTOR 10000  

// --- Control Constants ---
// Direct calibration: Volume = FLOW_CALIBRAT/ION * Pulse
// No time conversion needed - this is a direct pulses-to-liters conversion
// Calibrated from experimental data:
//   932 pulses = 2100 mL, 845 pulses = 1750 mL, 517 pulses = 1000 mL
//   Average: 2.0862 mL/pulse = 0.002086 L/pulse
const float FLOW_CALIBRATION = 0.002086;  // Liters per pulse
const unsigned long PUBLISH_INTERVAL_MS = 5000;  // Publish every 5 seconds
float SETPOINT_TEMP = 22.0;             // Target room temperature (°C) - made variable for cloud function
const float TEMP_DEADBAND = 2.0;        // Hysteresis to prevent cycling

// Master control for professor's system
bool enableProfessorControl = true;  // Set to true to actually control professor's pump (for testing safety)

// --- Variables ---
volatile int isrPulseCount = 0;
unsigned long grandTotalPulses = 0;
unsigned long lastPublishTime = 0;

// Temperature readings (double required for Particle.variable())
double tempIn = 0.0;
double tempOut = 0.0;

// Variables from existing system (professor's "rocky prototype")
double tankTempProf = 0.0;
double flowRate1Prof = 0.0;
double flowRate2Prof = 0.0;
double supplyTemp1Prof = 0.0;
double supplyTemp2Prof = 0.0;
double returnTemp1Prof = 0.0;
double returnTemp2Prof = 0.0;
double roomTempProf = 0.0;  // Room temp from professor's system (used for control)

// Control state
bool pumpOn = false;  // Track pump state (0 or 255)

// Energy tracking (double required for Particle.variable())
double totalEnergyKWh = 0.0;

// Flow tracking (double required for Particle.variable())
double currentFlowRate = 0.0;  // Flow rate in liters per second
double totalFlowLiters = 0.0;  // Cumulative total flow in liters since last reset

// --- Interrupt Service Routine ---
void increase() {
    isrPulseCount++;
}

// --- Single Subscription Handler for All Professor's Variables ---
void handleProfessorVariable(const char *event, const char *data) {
    double value = String(data).toFloat();

    roomTempProf = value;
}

// --- Thermistor Reading Function ---
double therm(int pin) {
    uint16_t samples[NUMSAMPLES];
    uint8_t i;
    float average;
    
    // take N samples in a row, with a slight delay
    for (i=0; i< NUMSAMPLES; i++) {
        samples[i] = analogRead(pin);
        delay(10);
    }
    
    // average all the samples out
    average = 0;
    for (i=0; i< NUMSAMPLES; i++) {
        average += samples[i];
    }
    average /= NUMSAMPLES;
    double reading = average;
    
    //convert the value to resistance
    // Photon 2 has 12-bit ADC (0-4095), but check for zero to avoid division by zero
    if (reading == 0) {
        reading = 0.001;  // Avoid division by zero
    }
    reading = (4095.0 / reading) - 1.0;     // (4095/ADC - 1) 
    reading = SERIESRESISTOR / reading;     // 10K / (4095/ADC - 1)
    
    // Steinhart-Hart equation
    float steinhart;
    steinhart = reading / SERIESRESISTOR;     // (R/Ro)
    steinhart = log(steinhart);                  // ln(R/Ro)
    steinhart /= BCOEFFICIENT;                   // 1/B * ln(R/Ro)
    steinhart += 1.0 / (TEMPERATURENOMINAL + 273.15); // + (1/To)
    steinhart = 1.0 / steinhart;                 // Invert
    steinhart -= 273.15;                         // convert to C
    
    return steinhart;
}

// --- Control Logic ---
// Controls pump based on RoomTemp from professor's system
void updateHeatingControl() {
    // Simple control with hysteresis - control pump (0 or 255)
    if (roomTempProf < SETPOINT_TEMP - TEMP_DEADBAND) {
        // Too cold - turn on pump (below setpoint - deadband)
        if (!pumpOn) {
            if (enableProfessorControl) {
                Particle.publish("PumpSpeed", "255", PRIVATE);
            }
            pumpOn = true;
        }
    } 
    else if (roomTempProf > SETPOINT_TEMP) {
        // Too hot - turn off pump (above setpoint + deadband)
        if (pumpOn) {
            if (enableProfessorControl) {
                Particle.publish("PumpSpeed", "0", PRIVATE);
            }
            pumpOn = false;
        }
    }
    // If within deadband, maintain current state
}

// --- Calculate Heat Delivery ---
float calculateHeatPower(float flowLiters, float deltaT, float timeSeconds) {
    // Q = m * Cp * ΔT
    // Where: m = mass flow rate (kg/s), Cp = 4.186 kJ/(kg·°C) for water
    
    float flowRate = flowLiters / timeSeconds;  // L/s
    float massFlowRate = flowRate * 1.0;  // kg/s (water density ≈ 1 kg/L)
    float heatPowerKW = massFlowRate * 4.186 * deltaT;  // kW
    
    return heatPowerKW;
}

void setup() {
    // Initialize all tracking variables to ensure clean start
    totalFlowLiters = 0.0;
    totalEnergyKWh = 0.0;
    grandTotalPulses = 0;
    
    // Pin setup
    pinMode(FLOW_SENSOR_PIN, INPUT_PULLUP);
    pinMode(MASTER_RELAY_PIN, OUTPUT);
    digitalWrite(MASTER_RELAY_PIN, LOW);  // Start with heating off
    
    // Attach flow meter interrupt
    attachInterrupt(FLOW_SENSOR_PIN, increase, RISING);
    
    // Subscribe to all variables from professor's existing system ("rocky prototype")
    Particle.subscribe("RoomTemp", handleProfessorVariable);
    
    // Cloud functions for remote control
    Particle.function("setSetpoint", setSetpoint);
    Particle.function("resetEnergy", resetEnergy);
    Particle.function("manualOverride", manualOverride);
    Particle.function("enableProfControl", enableProfControl);
    
    // To control pump: Particle.publish("PumpSpeed", "255", PRIVATE); // 0-255
    
    // Cloud variables for monitoring - our sensors
    Particle.variable("tempIn", tempIn);
    Particle.variable("tempOut", tempOut);
    Particle.variable("totalEnergy", totalEnergyKWh);
    Particle.variable("flowRate", currentFlowRate);
    Particle.variable("totalFlowLiters", totalFlowLiters);
    Particle.variable("pumpOn", pumpOn);
    Particle.variable("enableProfControl", enableProfessorControl);
    
    // Variables from existing system (professor's)
    Particle.variable("roomTempProf", roomTempProf);
    
    lastPublishTime = millis();
}

void loop() {
    // Read temperature sensors using proper thermistor function
    tempIn = therm(TEMP_IN_PIN);
    tempOut = therm(TEMP_OUT_PIN);
    
    // Update control logic
    updateHeatingControl();
    
    // Publish data every interval
    if (millis() - lastPublishTime >= PUBLISH_INTERVAL_MS) {
        
        // Get flow meter pulses
        noInterrupts();
        int pulsesThisInterval = isrPulseCount;
        isrPulseCount = 0;
        interrupts();
        
        grandTotalPulses += pulsesThisInterval;
        
        // Calculate flow rate: Volume = FLOW_CALIBRATION * Pulse
        float litersThisInterval = pulsesThisInterval * FLOW_CALIBRATION;
        // Ensure litersThisInterval is non-negative (should always be, but safety check)
        if (litersThisInterval < 0) {
            litersThisInterval = 0.0;
        }
        totalFlowLiters += litersThisInterval;  // Add to cumulative total
        // Ensure totalFlowLiters never goes negative (safety check)
        if (totalFlowLiters < 0) {
            totalFlowLiters = 0.0;
        }
        float timeSeconds = PUBLISH_INTERVAL_MS / 1000.0;
        currentFlowRate = (double)(litersThisInterval / timeSeconds);  // L/s for testing
        
        // Calculate heat power (using our sensor data)
        float deltaT = tempIn - tempOut;
        float heatPowerKW = calculateHeatPower(litersThisInterval, deltaT, timeSeconds);
        
        // Track total energy
        totalEnergyKWh += heatPowerKW * (timeSeconds / 3600.0);
        
        // Publish comprehensive data
        if (Particle.connected()) {
            // Publish to Google Sheets webhook - all our sensor data + professor's variables
            // Includes: our sensors, calculations, and all professor's variables
            // flowLiters = flow in current interval, totalFlowLiters = cumulative total
            String sheetData = String::format(
                "{\"tempIn\":%.2f,\"tempOut\":%.2f,\"roomTempProf\":%.2f,\"flowLiters\":%.3f,\"flowRate\":%.3f,\"totalFlowLiters\":%.3f,\"powerKW\":%.2f,\"energyKWh\":%.3f,\"pumpOn\":%d,\"tankTempProf\":%.2f,\"flowRate1Prof\":%.3f,\"flowRate2Prof\":%.3f,\"supplyTemp1Prof\":%.2f,\"supplyTemp2Prof\":%.2f,\"returnTemp1Prof\":%.2f,\"returnTemp2Prof\":%.2f}",
                tempIn, tempOut, roomTempProf, litersThisInterval, currentFlowRate, totalFlowLiters, heatPowerKW, totalEnergyKWh, pumpOn ? 1 : 0,
                tankTempProf, flowRate1Prof, flowRate2Prof, supplyTemp1Prof, supplyTemp2Prof, returnTemp1Prof, returnTemp2Prof
            );
            Particle.publish("log_to_sheets", sheetData, PRIVATE);
        }
        
        lastPublishTime = millis();
    }
}

// --- Cloud Functions ---
int setSetpoint(String command) {
    float newSetpoint = command.toFloat();
    if (newSetpoint >= 18.0 && newSetpoint <= 26.0) {
        SETPOINT_TEMP = newSetpoint;
        Particle.publish("setpoint_changed", String::format("%.1f", newSetpoint), PRIVATE);
        return 1;
    }
    return -1;
}

int resetEnergy(String command) {
    totalEnergyKWh = 0.0;
    grandTotalPulses = 0;
    totalFlowLiters = 0.0;  // Also reset cumulative flow
    return 1;
}

int manualOverride(String command) {
    // "ON" or "OFF" to manually control pump
    if (command == "ON") {
        if (enableProfessorControl) {
            Particle.publish("PumpSpeed", "255", PRIVATE);
        }
        pumpOn = true;
        return 1;
    } else if (command == "OFF") {
        if (enableProfessorControl) {
            Particle.publish("PumpSpeed", "0", PRIVATE);
        }
        pumpOn = false;
        return 1;
    }
    return -1;
}

int enableProfControl(String command) {
    // "1", "ON", "true" to enable; "0", "OFF", "false" to disable
    String cmd = command;
    cmd.toUpperCase();
    if (cmd == "1" || cmd == "ON" || cmd == "TRUE") {
        enableProfessorControl = true;
        Particle.publish("prof_control_status", "ENABLED", PRIVATE);
        return 1;
    } else if (cmd == "0" || cmd == "OFF" || cmd == "FALSE") {
        enableProfessorControl = false;
        Particle.publish("prof_control_status", "DISABLED", PRIVATE);
        return 1;
    }
    return -1;
}