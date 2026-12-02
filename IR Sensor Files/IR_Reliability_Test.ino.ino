
#define IR_TX 15
#define IR_RX 14

volatile bool detected = false;

unsigned long total = 0;
unsigned long successful = 0;

const int WINDOW_SIZE = 10;
bool history[WINDOW_SIZE] = {false};
int historyIndex = 0;
int sampleCount = 0;

void IRAM_ATTR detectIR() {
  detected = true;
}

void setup() {
  Serial.begin(115200);

  pinMode(IR_RX, INPUT);

  ledcAttach(IR_TX, 38000, 8);
  ledcWrite(IR_TX, 0);

  attachInterrupt(digitalPinToInterrupt(IR_RX),
                  detectIR, FALLING);

  Serial.println("IR Rolling Reliability Test");
}

void loop() {
  detected = false;

  ledcWrite(IR_TX, 128);
  delayMicroseconds(800);
  ledcWrite(IR_TX, 0);

  delay(5);

  bool received = detected;

  total++;

  if (received) {
    successful++;
  }

history[historyIndex] = received;
historyIndex = (historyIndex + 1) % WINDOW_SIZE;

  if (sampleCount < WINDOW_SIZE) {
    sampleCount++;
  }

  int recentSuccess = 0;

  for (int i = 0; i < sampleCount; i++) {
    if (history[i]) {
      recentSuccess++;
    }
  }

  float rollingRate = 100.0 * recentSuccess / sampleCount;
  float overallRate = 100.0 * successful / total;

  Serial.print(received ? "Detected" : "Missed");

  Serial.print(" | Recent rate: ");
  Serial.print(rollingRate, 1);
  Serial.print("%");

  Serial.print(" | Overall rate: ");
  Serial.print(overallRate, 2);
  Serial.println("%");

  delay(500);
}
