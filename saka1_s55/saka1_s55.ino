#include <Servo.h>
 
// ==========================================
// 1. モーターピン
// ==========================================
 
#define ENABLE_r 5
#define DIRA_r 3
#define DIRB_r 4
 
#define ENABLE_l 10
#define DIRA_l 8
#define DIRB_l 9
 
// ==========================================
// 3. センサー設定
// ==========================================
 
// 内側3つ：アナログ
int sensorPin_middle = A3;
int sensorPin_right  = A4;
int sensorPin_left   = A5;
 
// 外側2つ：デジタル
int sensorPin_leftside  = 2;
int sensorPin_rightside = 22;
 
// 外側センサー
// 黒：HIGH（1）
// 白：LOW（0）
 
// ==========================================
// 4. PID設定（安定版）
// ==========================================
 
#define K_P 25.0
#define K_I 0.0
#define K_D 0.10
 
#define D_FILTER 0.3
 
#define ini_speed 55
#define base 0.0
 
#define LOST_SPEED 55
#define ADJUST_SPEED 60  // 左旋回後〜登坂前の低速ライントレース
#define INTEGRAL_LIMIT 100.0
 
// ==========================================
// 5. 内側センサー補正値
// ==========================================
 
#define BLACK_LEFT   800
#define WHITE_LEFT   68
 
#define BLACK_MIDDLE 800
#define WHITE_MIDDLE 50
 
#define BLACK_RIGHT  800
#define WHITE_RIGHT  68
 
// ==========================================
// 6. 旋回設定
// ==========================================
 
// 右旋回：45度程度だったため3秒に変更
#define RIGHT_TURN_TIME 3000
 
// 左旋回：従来の設定
#define LEFT_TURN_TIME 3000
 
#define TURN_SPEED 60
 
// 旋回後の待機
#define TURN_COOLDOWN 300
 
// センサーが白になることを確認する時間
#define CLEAR_CONFIRM_TIME 50
 
// センサークリア待ちの低速前進
#define CLEAR_SPEED 80
 
// ==========================================
// 7. 坂展開後の動作設定
// ==========================================
 
#define SERVO_ANGLE 180
#define SERVO_WAIT 1000
 
#define BACK_SPEED 80
#define BACK_TIME 1000
#define BACK_TIME_SECOND 500
 
#define CLIMB_SPEED 90
#define CLIMB_TIME 4300
 \
// ==========================================
// 8. サーボ
// ==========================================
 
Servo myservo;
 
// 完了合図ブザー（D7）
#define BUZZER_PIN 7
 
// ==========================================
// 9. 状態管理
// ==========================================
 
enum RobotState {
 
  FOLLOW_TO_EXIT,
  EXIT_CLEAR,
 
  FOLLOW_TO_RIGHT,
  TURN_RIGHT_1,
  WAIT_AFTER_RIGHT,
  WAIT_RIGHT_CLEAR,
 
  FOLLOW_TO_LEFT,
  TURN_LEFT_1,
  WAIT_AFTER_LEFT,
  WAIT_LEFT_CLEAR,
 
  FOLLOW_TO_MARKER,
  FIRST_MARKER_BACK,
  FOLLOW_TO_SECOND_MARKER,
  MARKER_ACTION,
  CLIMB_LINE_TRACE,
 
  FINISHED
};
 
RobotState robotState = FOLLOW_TO_EXIT;
 
// ==========================================
// 10. センサー値
// ==========================================
 
int dValue_middle;
int dValue_right;
int dValue_left;
 
int dValue_leftside;
int dValue_rightside;
 
float value_middle;
float value_right;
float value_left;
 
// 外側センサーの前回値
bool previousLeft = false;
bool previousRight = false;
 
// ==========================================
// 11. PID変数
// ==========================================
 
float center_e = 0;
float error = 0;
float before_error = 0;
 
float PID_P = 0;
float PID_I = 0;
float PID_D = 0;
 
float Integral = 0;
float Deviation = 0;
 
float dFiltered = 0;
 
int turn = 0;
 
int right_speed = ini_speed;
int left_speed = ini_speed;
 
int lastLineDirection = 0;
 
unsigned long lastControlTime = 0;
 
// ==========================================
// 12. 時間管理
// ==========================================
 
unsigned long stateStartTime = 0;
unsigned long clearStartTime = 0;
 
// ==========================================
// 13. センサー正規化
// ==========================================
 
float sensorNormalize(
  int rawValue,
  int blackValue,
  int whiteValue
) {
 
  float value;
 
  if (blackValue > whiteValue) {
 
    value = (float)(rawValue - whiteValue)
            / (blackValue - whiteValue);
 
  } else {
 
    value = (float)(whiteValue - rawValue)
            / (whiteValue - blackValue);
 
  }
 
  value = constrain(value, 0.0, 1.0);
 
  return value;
}
 
// ==========================================
// 14. PIDリセット
// ==========================================
 
void resetPID() {
 
  Integral = 0;
  before_error = error;
  dFiltered = 0;
 
  lastControlTime = millis();
 
}
 
// ==========================================
// 15. センサー読み取り
// ==========================================
 
void readSensors() {
 
  dValue_middle = analogRead(sensorPin_middle);
  dValue_right  = analogRead(sensorPin_right);
  dValue_left   = analogRead(sensorPin_left);
 
  dValue_leftside =
    digitalRead(sensorPin_leftside);
 
  dValue_rightside =
    digitalRead(sensorPin_rightside);
 
  value_middle = sensorNormalize(
    dValue_middle,
    BLACK_MIDDLE,
    WHITE_MIDDLE
  );
 
  value_right = sensorNormalize(
    dValue_right,
    BLACK_RIGHT,
    WHITE_RIGHT
  );
 
  value_left = sensorNormalize(
    dValue_left,
    BLACK_LEFT,
    WHITE_LEFT
  );
 
}
 
// ==========================================
// 16. モーター制御
// ==========================================
 
void setMotor(int rightPWM, int leftPWM) {
 
  rightPWM = constrain(rightPWM, 0, 255);
  leftPWM = constrain(leftPWM, 0, 255);
 
  digitalWrite(DIRA_r, HIGH);
  digitalWrite(DIRB_r, LOW);
 
  digitalWrite(DIRA_l, HIGH);
  digitalWrite(DIRB_l, LOW);
 
  analogWrite(ENABLE_r, rightPWM);
  analogWrite(ENABLE_l, leftPWM);
 
}
 
// ==========================================
// 17. モーター停止
// ==========================================
 
void stopMotor() {
 
  analogWrite(ENABLE_r, 0);
  analogWrite(ENABLE_l, 0);
 
  digitalWrite(DIRA_r, HIGH);
  digitalWrite(DIRB_r, HIGH);
 
  digitalWrite(DIRA_l, HIGH);
  digitalWrite(DIRB_l, HIGH);
 
}
 
// ==========================================
// 18. 右旋回
// ==========================================
 
void turnRight() {
 
  // 右モーター停止
  digitalWrite(DIRA_r, HIGH);
  digitalWrite(DIRB_r, HIGH);
 
  // 左モーター前進
  digitalWrite(DIRA_l, HIGH);
  digitalWrite(DIRB_l, LOW);
 
  analogWrite(ENABLE_r, TURN_SPEED);
  analogWrite(ENABLE_l, TURN_SPEED);
 
}
 
// ==========================================
// 19. 左旋回
// ==========================================
 
void turnLeft() {
 
  // 左モーター停止
  digitalWrite(DIRA_l, HIGH);
  digitalWrite(DIRB_l, HIGH);
 
  // 右モーター前進
  digitalWrite(DIRA_r, HIGH);
  digitalWrite(DIRB_r, LOW);
 
  analogWrite(ENABLE_r, TURN_SPEED);
  analogWrite(ENABLE_l, TURN_SPEED);
 
}
 
// ==========================================
// 20. 後退
// ==========================================
 
void moveBackward(int speed) {
 
  digitalWrite(DIRA_r, LOW);
  digitalWrite(DIRB_r, HIGH);
 
  digitalWrite(DIRA_l, LOW);
  digitalWrite(DIRB_l, HIGH);
 
  analogWrite(ENABLE_r, speed);
  analogWrite(ENABLE_l, speed);
 
}
 
// ==========================================
// 21. PIDライントレース
// ==========================================
 
void lineTrace(int targetSpeed = ini_speed) {
 
  float sum =
    value_left + value_middle + value_right;
 
  if (sum > 0.01) {
 
    center_e = (
      -1.0 * value_left
      + 0.0 * value_middle
      + 1.0 * value_right
    ) / sum;
 
    if (center_e > 0.05) {
      lastLineDirection = 1;
    }
 
    else if (center_e < -0.05) {
      lastLineDirection = -1;
    }
 
  }
 
  error = base - center_e;
 
  unsigned long now = millis();
 
  float dt = (now - lastControlTime) / 1000.0;
 
  lastControlTime = now;
 
  if (dt <= 0.0 || dt > 0.1) {
 
    dt = 0.01;
    before_error = error;
    dFiltered = 0;
 
  }
 
  // ラインロスト対策
  if (sum <= 0.01) {
 
    Integral = 0;
    dFiltered = 0;
 
    before_error = error;
 
    if (lastLineDirection == 1) {
 
      left_speed = LOST_SPEED;
      right_speed = 0;
 
    }
 
    else if (lastLineDirection == -1) {
 
      left_speed = 0;
      right_speed = LOST_SPEED;
 
    }
 
    else {
 
      left_speed = 0;
      right_speed = 0;
 
    }
 
    turn = 0;
 
  }
 
  // 通常PID制御
  else {
 
    PID_P = K_P * error;
 
    Integral += error * dt;
 
    Integral = constrain(
      Integral,
      -INTEGRAL_LIMIT,
      INTEGRAL_LIMIT
    );
 
    PID_I = K_I * Integral;
 
    Deviation = (error - before_error) / dt;
 
    dFiltered =
      D_FILTER * Deviation
      + (1.0 - D_FILTER) * dFiltered;
 
    PID_D = K_D * dFiltered;
 
    turn = PID_P + PID_I + PID_D;
 
    right_speed = targetSpeed + turn;
    left_speed  = targetSpeed - turn;
 
  }
 
  right_speed = constrain(right_speed, 0, 255);
  left_speed = constrain(left_speed, 0, 255);
 
  setMotor(right_speed, left_speed);
 
  before_error = error;
 
}
 
// ==========================================
// 22. 外側センサー判定
// ==========================================
 
bool bothBlack() {
 
  return (
    dValue_leftside == HIGH &&
    dValue_rightside == HIGH
  );
 
}
 
bool bothWhite() {
 
  return (
    dValue_leftside == LOW &&
    dValue_rightside == LOW
  );
 
}
 
bool leftBlackOnly() {
 
  return (
    dValue_leftside == HIGH &&
    dValue_rightside == LOW
  );
 
}
 
bool eitherBlack() {
 
  return (
    dValue_leftside == HIGH ||
    dValue_rightside == HIGH
  );
 
}
 
// ==========================================
// 23. 立ち上がり検出
// ==========================================
 
// 左右どちらかが0→1
bool eitherRisingEdge() {
 
  bool leftRising =
    (dValue_leftside == HIGH && !previousLeft);
 
  bool rightRising =
    (dValue_rightside == HIGH && !previousRight);
 
  return leftRising || rightRising;
 
}
 
// 左だけ0→1、右は0
bool leftOnlyRisingEdge() {
 
  bool leftRising =
    (dValue_leftside == HIGH && !previousLeft);
 
  return (
    leftRising &&
    dValue_rightside == LOW
  );
 
}
 
// ==========================================
// 24. setup
// ==========================================
 
void setup() {
 
  pinMode(ENABLE_r, OUTPUT);
  pinMode(DIRA_r, OUTPUT);
  pinMode(DIRB_r, OUTPUT);
 
  pinMode(ENABLE_l, OUTPUT);
  pinMode(DIRA_l, OUTPUT);
  pinMode(DIRB_l, OUTPUT);
 
  pinMode(sensorPin_middle, INPUT);
  pinMode(sensorPin_right, INPUT);
  pinMode(sensorPin_left, INPUT);
 
  pinMode(sensorPin_leftside, INPUT);
  pinMode(sensorPin_rightside, INPUT);
 
  myservo.attach(6);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
 
  Serial.begin(9600);
 
  stopMotor();
 
  lastControlTime = millis();
 
  Serial.println("Robot Start");
 
}
 
// ==========================================
// 25. loop
// ==========================================
 
void loop() {
 
  readSensors();
 
  switch (robotState) {
 
    // --------------------------------------
    // 最初のライントレース
    // --------------------------------------
 
    case FOLLOW_TO_EXIT:
 
      lineTrace();
 
      if (bothBlack()) {
 
        robotState = EXIT_CLEAR;
        clearStartTime = 0;
 
        Serial.println("出口横線検出");
 
      }
 
      break;
 
    // --------------------------------------
    // 出口の横線を通過
    // --------------------------------------
 
    case EXIT_CLEAR:
 
      lineTrace();
 
      if (bothWhite()) {
 
        if (clearStartTime == 0) {
          clearStartTime = millis();
        }
 
        if (millis() - clearStartTime >=
            CLEAR_CONFIRM_TIME) {
 
          robotState = FOLLOW_TO_RIGHT;
 
          resetPID();
 
          Serial.println("出口通過：右分岐待ち");
 
        }
 
      } else {
 
        clearStartTime = 0;
 
      }
 
      break;
 
    // --------------------------------------
    // 1回目の分岐：右旋回を検出
    // --------------------------------------
 
    case FOLLOW_TO_RIGHT:
 
      lineTrace();
 
      // 左右どちらかが0→1
      if (eitherRisingEdge()) {
 
        stopMotor();
 
        robotState = TURN_RIGHT_1;
        stateStartTime = millis();
 
        resetPID();
 
        Serial.println("1回目：右旋回");
 
      }
 
      break;
 
    // --------------------------------------
    // 右旋回
    // --------------------------------------
 
    case TURN_RIGHT_1:
 
      turnRight();
 
      if (millis() - stateStartTime >=
          RIGHT_TURN_TIME) {
 
        stopMotor();
 
        robotState = WAIT_AFTER_RIGHT;
        stateStartTime = millis();
 
        Serial.println("右旋回終了");
 
      }
 
      break;
 
    // --------------------------------------
    // 右旋回後の待機
    // --------------------------------------
 
    case WAIT_AFTER_RIGHT:
 
      stopMotor();
 
      if (millis() - stateStartTime >=
          TURN_COOLDOWN) {
 
        robotState = WAIT_RIGHT_CLEAR;
        clearStartTime = 0;
 
        Serial.println("右旋回後：センサークリア待ち");
 
      }
 
      break;
 
    // --------------------------------------
    // 右旋回後、白になるまで低速前進
    // --------------------------------------
 
    case WAIT_RIGHT_CLEAR:
 
      setMotor(CLEAR_SPEED, CLEAR_SPEED);
 
      if (bothWhite()) {
 
        if (clearStartTime == 0) {
          clearStartTime = millis();
        }
 
        if (millis() - clearStartTime >=
            CLEAR_CONFIRM_TIME) {
 
          stopMotor();
 
          robotState = FOLLOW_TO_LEFT;
 
          resetPID();
 
          Serial.println("2回目：左分岐待ち");
 
        }
 
      } else {
 
        clearStartTime = 0;
 
      }
 
      break;
 
    // --------------------------------------
    // 2回目の分岐：左旋回を検出
    // --------------------------------------
 
    case FOLLOW_TO_LEFT:
 
      lineTrace();
 
      // 左だけ0→1、右は0
      if (leftOnlyRisingEdge()) {
 
        stopMotor();
 
        robotState = TURN_LEFT_1;
        stateStartTime = millis();
 
        resetPID();
 
        Serial.println("2回目：左旋回");
 
      }
 
      break;
 
    // --------------------------------------
    // 左旋回
    // --------------------------------------
 
    case TURN_LEFT_1:
 
      turnLeft();
 
      if (millis() - stateStartTime >=
          LEFT_TURN_TIME) {
 
        stopMotor();
 
        robotState = WAIT_AFTER_LEFT;
        stateStartTime = millis();
 
        Serial.println("左旋回終了");
 
      }
 
      break;
 
    // --------------------------------------
    // 左旋回後の待機
    // --------------------------------------
 
    case WAIT_AFTER_LEFT:
 
      stopMotor();
 
      if (millis() - stateStartTime >=
          TURN_COOLDOWN) {
 
        robotState = WAIT_LEFT_CLEAR;
        clearStartTime = 0;
 
        Serial.println("左旋回後：センサークリア待ち");
 
      }
 
      break;
 
    // --------------------------------------
    // 左旋回後、白になるまで低速前進
    // --------------------------------------
 
    case WAIT_LEFT_CLEAR:
 
  // 左旋回後は低速で姿勢を整える
  lineTrace(ADJUST_SPEED);
 
  if (bothWhite()) {
 
    if (clearStartTime == 0) {
      clearStartTime = millis();
    }
 
    if (millis() - clearStartTime >=
        CLEAR_CONFIRM_TIME) {
 
      stopMotor();
 
      robotState = FOLLOW_TO_MARKER;
 
      resetPID();
 
      Serial.println("左旋回後の姿勢調整完了");
 
    }
 
  } else {
 
    clearStartTime = 0;
 
  }
 
  break;
 
    // --------------------------------------
    // 1回目の坂マーカー：サーボは動かさず後退
    // --------------------------------------
 
    case FOLLOW_TO_MARKER:
 
      // 低速で1回目の坂マーカーまで進む
      lineTrace(ADJUST_SPEED);
 
      if (eitherRisingEdge()) {
 
        stopMotor();
 
        robotState = FIRST_MARKER_BACK;
 
        Serial.println("1回目の坂マーカー検出");
 
      }
 
      break;
 
    case FIRST_MARKER_BACK:
 
      stopMotor();
 
      moveBackward(BACK_SPEED);
 
      Serial.println("1回目：サーボなしで後退");
 
      delay(BACK_TIME);
 
      stopMotor();
 
      delay(300);
 
      resetPID();
 
      robotState = FOLLOW_TO_SECOND_MARKER;
 
      Serial.println("再前進：2回目の坂マーカー待ち");
 
      break;
 
    // --------------------------------------
    // 1回目の後退後、ライントレースして2回目を待つ
    // --------------------------------------
 
    case FOLLOW_TO_SECOND_MARKER:
 
      // 低速で2回目の坂マーカーまで進む
      lineTrace(ADJUST_SPEED);
 
      if (eitherRisingEdge()) {
 
        stopMotor();
 
        robotState = MARKER_ACTION;
 
        Serial.println("2回目の坂マーカー検出");
 
      }
 
      break;
 
    // --------------------------------------
    // 2回目の坂マーカー：サーボ往復→後退→登坂
    // --------------------------------------
 
    case MARKER_ACTION:
 
      stopMotor();
 
      // 2回目の坂マーカーでのみサーボを1往復させる
      Serial.println("2回目：サーボ1往復開始");
 
      for (int i = 0; i < 1; i++) {
 
        myservo.write(0);
        delay(1000);
 
        myservo.write(180);
        delay(1000);
 
      }
 
      Serial.println("サーボ1往復終了");
 
      // サーボ動作後、後退前に0.5秒前進
      setMotor(80, 80);
      Serial.println("後退前：0.5秒前進");
      delay(1000);
 
      // 前進後に停止してから後退
      stopMotor();
      delay(300);
 
      // 2回目の坂マーカー後に後退
      moveBackward(BACK_SPEED);
 
      Serial.println("2回目：後退開始");
 
      delay(BACK_TIME_SECOND);
 
      stopMotor();
 
      delay(1000);
 
      // 速度90でライントレースしながら6秒間登坂
      resetPID();
 
      unsigned long climbStartTime = millis();
 
      Serial.println("ライントレース開始・登坂（速度90・6秒）");
 
      while (millis() - climbStartTime < CLIMB_TIME) {
        readSensors();
        lineTrace(90);
      }
 
      // 登坂開始から6秒経過したら強制停止
      stopMotor();
      Serial.println("坂の走行完了：モーター停止");
 
      // 停止してから1秒待って終了ブザーを開始
      delay(1000);
 
      Serial.println("完了ブザー開始");
 
      // ここから先はブザーを鳴らし続ける
      while (true) {
        tone(BUZZER_PIN, 1000);
        delay(500);
        noTone(BUZZER_PIN);
        delay(500);
      }
 
      break;
 
    // --------------------------------------
    // 完全停止
    // --------------------------------------
 
    case FINISHED:
 
      stopMotor();
      Serial.println("FINISHED状態");
 
      tone(BUZZER_PIN, 1000);
      delay(500);
      noTone(BUZZER_PIN);
      delay(500);
 
      break;
 
  }
 
  // ========================================
  // 外側センサーの前回値を保存
  // ========================================
 
  previousLeft =
    (dValue_leftside == HIGH);
 
  previousRight =
    (dValue_rightside == HIGH);
 
  // ========================================
  // シリアルモニタ
  // ========================================
 
  Serial.print("State:");
  Serial.print(robotState);
 
  Serial.print(" OuterL:");
  Serial.print(dValue_leftside);
 
  Serial.print(" OuterR:");
  Serial.print(dValue_rightside);
 
  Serial.print(" LineL:");
  Serial.print(value_left);
 
  Serial.print(" LineM:");
  Serial.print(value_middle);
 
  Serial.print(" LineR:");
  Serial.print(value_right);
 
  Serial.print(" Turn:");
  Serial.println(turn);
 
  delay(10);
}