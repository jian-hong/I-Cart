uint8_t buffer[4] = { 0 };
uint8_t data_counter = 0;
bool data_ready = false;
bool has_received_data = false;

int8_t left_wheel_speed = 0;
int8_t right_wheel_speed = 0;
   #define PWM_L1 6
   #define PWM_L2 7
   #define PWM_R1 8
   #define PWM_R2 9

int16_t LEFT_MOTION = 0;
int16_t RIGHT_MOTION = 0;

// Debug variables
unsigned long last_data_time = 0;
unsigned long led_blink_time = 0;
bool led_state = false;



void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);
  Serial1.begin(115200);
  pinMode(PWM_L1, OUTPUT);
  pinMode(PWM_L2, OUTPUT);
  pinMode(PWM_R1, OUTPUT);
  pinMode(PWM_R2, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  

  Serial.println("Arduino Motor Control Started");
  Serial.println("Waiting for data from Jetson...");

}
  

void loop() {
  // put your main code here, to run repeatedly:
  checkSerial();

if (data_ready) {
  processReceivedData();
    data_ready = false;
  }
  
  // Update motor speeds
  updateMotors();
  
  // Blink LED when receiving data
  if (has_received_data && (millis() - last_data_time > 1000)) {
    left_wheel_speed = 0;
    right_wheel_speed = 0;
    brakeAllMotors();
    Serial.println("Data timeout - motors braked");
    has_received_data = false;
  }
  
  delay(20);
}

void checkSerial(){
  // Manual serial checking as backup
  while (Serial1.available()) {
    serialEvent1();
  }
}

void processReceivedData() {
  if (buffer[0] == 0x59) { // Check header
    // Calculate checksum
    uint16_t calculated_sum = 0;
    for (int x = 0; x < 3; x++) {
      calculated_sum += buffer[x];
    }
    calculated_sum %= 256;
    

    
    if (calculated_sum == buffer[3]) {
      // Valid data received
      left_wheel_speed = (int8_t)buffer[1];   // Cast to signed
      right_wheel_speed = (int8_t)buffer[2];  // Cast to signed
      
      Sif (left_wheel_speed != 0 || right_wheel_speed != 0) {
        Serial.print("MOVING - Left: ");
        Serial.print(left_wheel_speed);
        Serial.print(", Right: ");
        Serial.println(right_wheel_speed);
      }
      
      last_data_time = millis();
      has_received_data = true;
      
    } else {
      Serial.println(" - CHECKSUM ERROR! Expected: ");
      Serial.println(calculated_sum);
      Serial.println("Received: ");
      Serial.println(buffer[3]);
    }
  }
}

void updateMotors() {
  // Convert wheel speeds to motion values
  LEFT_MOTION = left_wheel_speed * 2;
  RIGHT_MOTION = right_wheel_speed * 2;
  
  // Clamp values to valid PWM range
  LEFT_MOTION = constrain(LEFT_MOTION, -255, 255);
  RIGHT_MOTION = constrain(RIGHT_MOTION, -255, 255);
  
  // Control left motor
  if (LEFT_MOTION > 0) {
    analogWrite(PWM_L1, LEFT_MOTION);
    analogWrite(PWM_L2, 0);
  } else if (LEFT_MOTION < 0) {
    analogWrite(PWM_L1, 0);
    analogWrite(PWM_L2, -LEFT_MOTION);
  } else {
    // STOP - both pins LOW, not HIGH!
    analogWrite(PWM_L1, 255);
    analogWrite(PWM_L2, 255);
  }
  
  // Control right motor
  if (RIGHT_MOTION > 0) {
    analogWrite(PWM_R1, RIGHT_MOTION);
    analogWrite(PWM_R2, 0);
  } else if (RIGHT_MOTION < 0) {
    analogWrite(PWM_R1, 0);
    analogWrite(PWM_R2, -RIGHT_MOTION);
  } else {
    // STOP - both pins LOW, not HIGH!
    analogWrite(PWM_R1, 255);
    analogWrite(PWM_R2, 255);
  }
  
}

}void brakeAllMotors() {
  // Set all PWM pins HIGH for braking
  analogWrite(PWM_L1, 255);
  analogWrite(PWM_L2, 255);
  analogWrite(PWM_R1, 255);
  analogWrite(PWM_R2, 255);
}


void serialEvent1() {
  while (Serial1.available()) {
    buffer[data_counter] = (unsigned char)Serial1.read();
    
    // Debug: Print received bytes;
    
    // Check for valid header
    if (data_counter == 0 && buffer[0] != 0x59) {
      return;
    }
    
    data_counter++;
    
    if (data_counter == 4) { // All 4 bytes received
      data_counter = 0;
      data_ready = true;
    }
  }
}

