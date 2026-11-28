#include <Wire.h>

#define FR_IN1 26
#define FR_IN2 25
#define FL_IN1 19
#define FL_IN2 27
#define RR_IN1 23
#define RR_IN2 12
#define RL_IN1 0
#define RL_IN2 15

#define LIDAR_RX 16
#define SDA_PIN 21
#define SCL_PIN 22
#define MPU_ADDR 0x68

int motorPins[8] = {
    FR_IN1, FR_IN2,
    FL_IN1, FL_IN2,
    RR_IN1, RR_IN2,
    RL_IN1, RL_IN2
};

uint8_t packet[47];
uint16_t distances[360] = {0};
float previousAngle = -1.0;
bool scanStarted = false;

float yaw = 0.0;
bool isTurning = false;
bool imuOK = false;
unsigned long previousTime = 0;

// 모터 정지
void stop() {
    for (int i = 0; i < 8; i++) {
        digitalWrite(motorPins[i], LOW);
    }
}

// 직진
void forward() {
    for (int i = 0; i < 8; i += 2) {
        digitalWrite(motorPins[i], HIGH);
        digitalWrite(motorPins[i + 1], LOW);
    }
}

// 우회전
void turnRight() {
    int i = 0;
    digitalWrite(motorPins[i], LOW);
    digitalWrite(motorPins[i + 1], HIGH);
    digitalWrite(motorPins[i + 4], LOW);
    digitalWrite(motorPins[i + 5], HIGH);

    int j = 2;
    digitalWrite(motorPins[j], HIGH);
    digitalWrite(motorPins[j + 1], LOW);
    digitalWrite(motorPins[j + 4], HIGH);
    digitalWrite(motorPins[j + 5], LOW);
}

// 좌회전
void turnLeft() {
    int i = 0;
    digitalWrite(motorPins[i], HIGH);
    digitalWrite(motorPins[i + 1], LOW);
    digitalWrite(motorPins[i + 4], HIGH);
    digitalWrite(motorPins[i + 5], LOW);

    int j = 2;
    digitalWrite(motorPins[j], LOW);
    digitalWrite(motorPins[j + 1], HIGH);
    digitalWrite(motorPins[j + 4], LOW);
    digitalWrite(motorPins[j + 5], HIGH);
}

// 장애물 판단 및 주행 방향 결정
void printAllDistances() {
    if (imuOK == false) {
        stop();
        return;
    }

    if (isTurning == true) {
        return;
    }

    int front = 0;
    int left = 0;
    int right = 0;

    // 전방 165~195도 최솟값
    for (int i = 165; i <= 195; i++) {
        if (distances[i] > 0) {
            if (front == 0 || distances[i] < front) {
                front = distances[i];
            }
        }
    }

    // 좌측 75~105도 최솟값
    for (int i = 75; i <= 105; i++) {
        if (distances[i] > 0) {
            if (left == 0 || distances[i] < left) {
                left = distances[i];
            }
        }
    }

    // 우측 255~285도 최솟값
    for (int i = 255; i <= 285; i++) {
        if (distances[i] > 0) {
            if (right == 0 || distances[i] < right) {
                right = distances[i];
            }
        }
    }

    // 전방 장애물 감지
    if (front < 500 && front > 0) {
        stop();
        yaw = 0.0;
        previousTime = millis();
        isTurning = true;

        if (left > right) {
            Serial.println("Left");
            turnLeft();
        } else {
            Serial.println("Right");
            turnRight();
        }
    } else if (front >= 500) {
        Serial.println("Forward");
        forward();
    } else {
        stop();
    }
}

// 2바이트 데이터 결합
uint16_t readUInt16(uint8_t low, uint8_t high) {
    return low | (high << 8);
}

// LiDAR 데이터 수신 및 처리
void readLidar() {
    if (Serial2.available() < 47) {
        return;
    }
    if (Serial2.read() != 0x54) {
        return;
    }
    if (Serial2.read() != 0x2C) {
        return;
    }

    packet[0] = 0x54;
    packet[1] = 0x2C;

    for (int i = 2; i < 47; i++) {
        packet[i] = Serial2.read();
    }

    uint16_t startRaw = readUInt16(packet[4], packet[5]);
    uint16_t endRaw = readUInt16(packet[42], packet[43]);
    float startAngle = startRaw / 100.0;
    float endAngle = endRaw / 100.0;

    if (endAngle < startAngle) {
        endAngle += 360.0;
    }

    float angleStep = (endAngle - startAngle) / 11.0;

    for (int i = 0; i < 12; i++) {
        int index = 6 + i * 3;
        uint16_t distance = readUInt16(packet[index], packet[index + 1]);
        float angle = startAngle + angleStep * i;

        if (angle >= 360.0) {
            angle -= 360.0;
        }

        // LiDAR 한 바퀴 측정 완료
        if (previousAngle > 300.0 && angle < 60.0) {
            if (scanStarted) {
                printAllDistances();
            }
            scanStarted = true;
            for (int j = 0; j < 360; j++) {
                distances[j] = 0;
            }
        }

        int degree = (int)(angle + 0.5);
        if (degree >= 360) {
            degree = 0;
        }
        distances[degree] = distance;
        previousAngle = angle;
    }
}

// IMU 데이터 수신 및 회전각 계산
void readIMU() {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, 14);

    if (Wire.available() < 14) {
        stop();
        imuOK = false;
        isTurning = false;
        previousTime = millis();
        scanStarted = false;
        return;
    }

    imuOK = true;

    // Z축 자이로 이전 데이터 제외
    for (int i = 0; i < 12; i++) {
        Wire.read();
    }

    int high = Wire.read();
    int low = Wire.read();
    int16_t gz_raw = (high << 8) | low;
    float gz = gz_raw / 131.0;

    unsigned long currentTime = millis();
    float dt = (currentTime - previousTime) / 1000.0;
    previousTime = currentTime;

    // 회전 중에만 회전각 누적
    if (isTurning == true) {
        yaw += gz * dt;
        if (abs(yaw) >= 90) {
            stop();
            isTurning = false;
            scanStarted = false;
            Serial.println("Turn complete");
        }
    }
}

// 초기 설정
void setup() {
    Serial.begin(115200);

    // 모터 초기화
    for (int i = 0; i < 8; i++) {
        pinMode(motorPins[i], OUTPUT);
        digitalWrite(motorPins[i], LOW);
    }

    // LiDAR 초기화
    Serial2.begin(230400, SERIAL_8N1, LIDAR_RX, -1);

    // IMU 초기화
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x6B);
    Wire.write(0x00);
    Wire.endTransmission();
    previousTime = millis();
}

// 반복 실행
void loop() {
    readLidar();
    readIMU();
}
