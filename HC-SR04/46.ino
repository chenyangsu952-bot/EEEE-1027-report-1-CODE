// HC-SR04 Ultrasonic Distance Sensor

const int trigPin = 2;
const int echoPin = 3;

float duration;
float distance;

const float obstacleLimit = 20.0;

void setup() {
  Serial.begin(9600);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  Serial.println("HC-SR04 Ready");
}

void loop() {

  // Send ultrasonic pulse
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  // Receive echo signal
  duration = pulseIn(echoPin, HIGH, 30000);

  // Calculate distance
  if (duration == 0) {
    Serial.println("No Echo Detected");
  }
  else {
    distance = (0.0343 * duration) / 2.0;

    Serial.print("Distance: ");
    Serial.print(distance, 2);
    Serial.println(" cm");

    // Obstacle detection
    if (distance < obstacleLimit) {
      Serial.println("WARNING: Obstacle Detected!");
    }
    else {
      Serial.println("Path Clear");
    }
  }

  delay(200);
}