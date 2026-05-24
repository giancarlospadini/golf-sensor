#include "LSM6DS3.h"
#include "Wire.h"

const float TRIGGER_THRESHOLD_G   = 2.0;
const int   CAPTURE_DURATION_MS   = 600;
const int   SAMPLE_RATE_HZ        = 416;
const int   PRE_TRIGGER_MS        = 100;
const int   COOLDOWN_MS           = 2000;

const int CAPTURE_SAMPLES     = (CAPTURE_DURATION_MS * SAMPLE_RATE_HZ) / 1000;
const int PRE_TRIGGER_SAMPLES = (PRE_TRIGGER_MS * SAMPLE_RATE_HZ) / 1000;
const int SAMPLE_INTERVAL_US  = 1000000 / SAMPLE_RATE_HZ;

struct Sample {
    uint32_t t_us;
    float ax, ay, az;
    float gx, gy, gz;
};

Sample buffer[CAPTURE_SAMPLES];
int bufferIndex = 0;

Sample preBuffer[256];
int preBufferIndex = 0;
int preBufferCount = 0;

LSM6DS3 myIMU(I2C_MODE, 0x6A);

void setRGB(int r, int g, int b) {
    analogWrite(LEDR, 255 - r);
    analogWrite(LEDG, 255 - g);
    analogWrite(LEDB, 255 - b);
}

enum State { STATE_IDLE, STATE_CAPTURE, STATE_DUMP };
State state = STATE_IDLE;

uint32_t captureStartUs = 0;
int swingCount = 0;

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000);
    
    pinMode(LEDR, OUTPUT);
    pinMode(LEDG, OUTPUT);
    pinMode(LEDB, OUTPUT);
    setRGB(0, 255, 0);
    
    Serial.println();
    Serial.println("====================================");
    Serial.println("Golf Swing Detector v2");
    Serial.println("====================================");
    
    if (myIMU.begin() != 0) {
        Serial.println("ERRORE: IMU non inizializzato!");
        while (1) {
            setRGB(255, 0, 0);
            delay(200);
            setRGB(0, 0, 0);
            delay(200);
        }
    }
    
    Serial.print("Sample rate: ");
    Serial.print(SAMPLE_RATE_HZ);
    Serial.println(" Hz");
    Serial.print("Capture duration: ");
    Serial.print(CAPTURE_DURATION_MS);
    Serial.println(" ms");
    Serial.print("Total samples per swing: ");
    Serial.println(CAPTURE_SAMPLES);
    Serial.print("Trigger threshold: ");
    Serial.print(TRIGGER_THRESHOLD_G);
    Serial.println(" g");
    Serial.println();
    Serial.println("STATO: IDLE (LED VERDE) - in attesa di swing...");
    Serial.println();
}

void loop() {
    if (state == STATE_IDLE) {
        Sample s;
        s.t_us = micros();
        s.ax = myIMU.readFloatAccelX();
        s.ay = myIMU.readFloatAccelY();
        s.az = myIMU.readFloatAccelZ();
        s.gx = myIMU.readFloatGyroX();
        s.gy = myIMU.readFloatGyroY();
        s.gz = myIMU.readFloatGyroZ();
        
        preBuffer[preBufferIndex] = s;
        preBufferIndex = (preBufferIndex + 1) % 256;
        if (preBufferCount < 256) preBufferCount++;
        
        float magnitude = sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
        
        if (magnitude > TRIGGER_THRESHOLD_G) {
            swingCount++;
            Serial.print(">>> TRIGGER #");
            Serial.print(swingCount);
            Serial.print(" (|a| = ");
            Serial.print(magnitude, 2);
            Serial.println(" g) - cattura in corso (LED ROSSO)...");
            
            setRGB(255, 0, 0);
            
            bufferIndex = 0;
            int preCount = min(PRE_TRIGGER_SAMPLES, preBufferCount);
            for (int i = 0; i < preCount; i++) {
                int idx = (preBufferIndex - preCount + i + 256) % 256;
                buffer[bufferIndex++] = preBuffer[idx];
            }
            
            captureStartUs = micros();
            state = STATE_CAPTURE;
        }
        
        delayMicroseconds(5000);
    }
    
    else if (state == STATE_CAPTURE) {
        uint32_t now = micros();
        uint32_t elapsed = now - captureStartUs;
        
        if (elapsed >= (uint32_t)CAPTURE_DURATION_MS * 1000 ||
            bufferIndex >= CAPTURE_SAMPLES) {
            state = STATE_DUMP;
            setRGB(0, 0, 255);
            return;
        }
        
        Sample& s = buffer[bufferIndex];
        s.t_us = elapsed;
        s.ax = myIMU.readFloatAccelX();
        s.ay = myIMU.readFloatAccelY();
        s.az = myIMU.readFloatAccelZ();
        s.gx = myIMU.readFloatGyroX();
        s.gy = myIMU.readFloatGyroY();
        s.gz = myIMU.readFloatGyroZ();
        bufferIndex++;
        
        delayMicroseconds(SAMPLE_INTERVAL_US);
    }
    
    else if (state == STATE_DUMP) {
        Serial.println();
        Serial.println("=== SWING DATA START ===");
        Serial.print("# swing_id=");
        Serial.print(swingCount);
        Serial.print(" samples=");
        Serial.print(bufferIndex);
        Serial.print(" rate=");
        Serial.print(SAMPLE_RATE_HZ);
        Serial.println("Hz");
        Serial.println("t_ms,ax,ay,az,gx,gy,gz");
        
        for (int i = 0; i < bufferIndex; i++) {
            Sample& s = buffer[i];
            Serial.print(s.t_us / 1000.0, 2); Serial.print(",");
            Serial.print(s.ax, 4); Serial.print(",");
            Serial.print(s.ay, 4); Serial.print(",");
            Serial.print(s.az, 4); Serial.print(",");
            Serial.print(s.gx, 2); Serial.print(",");
            Serial.print(s.gy, 2); Serial.print(",");
            Serial.println(s.gz, 2);
        }
        
        Serial.println("=== SWING DATA END ===");
        Serial.println();
        
        setRGB(0, 0, 0);
        delay(COOLDOWN_MS);
        
        preBufferIndex = 0;
        preBufferCount = 0;
        bufferIndex = 0;
        setRGB(0, 255, 0);
        Serial.println("STATO: IDLE (LED VERDE) - in attesa di nuovo swing...");
        Serial.println();
        state = STATE_IDLE;
    }
}