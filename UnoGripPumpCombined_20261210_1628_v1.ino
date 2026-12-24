/*
  UNO R3 气压传感器 / 蜂鸣器 / 水泵合并固件
  版本：20261210_1628_v1
  保存时间：2026-12-10 16:28（北京时间，UTC+8）
  接线状态：用户已确认当前接线无误；此记录不表示已完成全部硬件功能验收。

  【接线记录】
  Seeed Grove MPX5700AP 模块：
    红线 VCC -> UNO 5V
    黑线 GND -> UNO GND
    黄线模拟输出 -> UNO A0
    白线 -> 不接
  当前两脚蜂鸣器：
    正极 + -> UNO D8（数字8）
    负极 - -> UNO GND
    两脚插入面包板不同的导通组，不能放在同一组相通的孔内。
    这是当前实物接线记录；蜂鸣器型号、额定电压和电流尚未记录。
  IDM42 水泵驱动器：
    PUL+ -> UNO D3（保留原接线，不使用D9）
    DIR+ -> UNO D4
    PUL-、DIR- -> UNO GND
    ENA+、ENA- -> 分别悬空并绝缘
    驱动器由原24-36V电源供电，不得接到UNO信号脚或5V脚。
  三档 ON-OFF-ON 开关：
    公共端 COM -> UNO GND
    侧端1 -> UNO D2；侧端2 -> UNO D5
    按实际触点确认COM；若两侧方向相反，可交换D2/D5两根线。
  移除旧 ESP32 -> UNO D0/RX 的串口线；本版传感器由UNO直接读取。

  【工作方式】
  D2接地档：850Hz持续转；D5接地档：200Hz持续转；ON档上电自动转。
  中间OFF档：A0 raw严格大于200，连续至少1500ms，触发一次配对事件：
    蜂鸣器4000Hz响500ms，同时水泵800Hz转500ms。
  读数回落到200或以下后重新计时；持续高值不重复触发。
  两侧ON档不触发传感器事件；水泵忙时不排队补发。
  改变开关档位会中止当前蜂鸣和水泵脉冲，再执行新档位。
  中间档仍兼容USB串口 open pump 指令（仅开泵半秒）及 get status。
  串口115200；每秒约5条raw及估算电压输出；阈值200是ADC读数，不是kPa。

  【实现与来源】
  水泵D3使用Timer2 tone()；蜂鸣器D8使用Timer1中断；Timer0计时保留。
  不要同时使用Servo或其他Timer1功能；D9/D10的普通PWM不可同时使用。
  停止脉冲后电机仍可能保持锁轴电流。
  基于UnoIDM42_2speed_261102及sketch_beeping_sensor_20261203，
  合并后按当前用户要求调整阈值、时长与档位逻辑。
  本次只更新注释及文件版本名，运行代码与保存前版本相同。
*/
#include <Arduino.h>
#include <string.h>
#include <util/atomic.h>
#include <avr/interrupt.h>
#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error "Use UNO R3 ATmega328P at 16 MHz"
#endif

const byte FAST_SWITCH_PIN = 2;
const byte SLOW_SWITCH_PIN = 5;
const byte PULSE_PIN = 3; // Original pump wiring, Timer2 tone().
const byte SENSOR_PIN = A0;
const byte BUZZER_PIN = 8; // PB0, Timer1 toggles only this pin.
const int SENSOR_THRESHOLD = 200; // User-selected UNO raw ADC threshold.
const unsigned long HOLD_MS = 1500UL;
const unsigned long SENSOR_SAMPLE_MS = 10UL;
const unsigned long BUZZER_MS = 500UL;
unsigned long aboveSince = 0, lastSensorSample = 0, lastSensorPrint = 0;
bool above = false, alarmTriggered = false;
const byte DIRECTION_PIN = 4;
const unsigned int FAST_HZ = 850;
const unsigned int SLOW_HZ = 200;
const unsigned int SERIAL_HZ = 800;
const unsigned long RUN_MS = 500UL;
const unsigned long DEBOUNCE_MS = 30UL;

enum Mode : byte { CENTER, FAST, SLOW, INVALID };
Mode rawMode = INVALID;
Mode stableMode = INVALID;
bool quarantine = true;
bool blocked = false, invalidCommand = false;
char command[32]; byte used = 0;
unsigned long quietAt = 0, lastByteAt = 0;
void clearCommand() { used=0; blocked=false; invalidCommand=false; }
bool running = false;
bool timed = false;
unsigned long changedAt = 0;
unsigned long startedAt = 0;

// D8 is PB0 on UNO R3. A write to PINB toggles only PB0.
// 16MHz / 8 / (249+1) = 8000 interrupts/s => 4000Hz square wave.
volatile uint16_t buzzerEdgesLeft = 0;
ISR(TIMER1_COMPA_vect) {
  if (buzzerEdgesLeft > 0) {
    PINB = _BV(PB0);
    if (--buzzerEdgesLeft == 0) {
      TCCR1B = 0;
      TIMSK1 = 0;
      PORTB &= ~_BV(PB0);
    }
  }
}
void stopBuzzer() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TIMSK1=0; TCCR1B=0; buzzerEdgesLeft=0; PORTB &= ~_BV(PB0);
  }
}
void startBuzzer() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TCCR1A=0; TCCR1B=0; TIMSK1=0; TCNT1=0;
    PORTB &= ~_BV(PB0);
    OCR1A=249;
    buzzerEdgesLeft=8UL*BUZZER_MS;
    TIFR1=_BV(OCF1A);
    TIMSK1=_BV(OCIE1A);
    TCCR1B=_BV(WGM12)|_BV(CS11);
  }
}

Mode readMode() {
  const bool fast = digitalRead(FAST_SWITCH_PIN) == LOW;
  const bool slow = digitalRead(SLOW_SWITCH_PIN) == LOW;
  if (fast && slow) return INVALID;
  if (fast) return FAST;
  if (slow) return SLOW;
  return CENTER;
}

void stopPump() {
  noTone(PULSE_PIN);
  digitalWrite(PULSE_PIN, LOW);
  running = false;
  timed = false;
}

void startPump(unsigned int hz, bool singleShot) {
  digitalWrite(DIRECTION_PIN, LOW);
  delayMicroseconds(20);
  startedAt = millis();
  if (singleShot) tone(PULSE_PIN,hz,RUN_MS);
  else tone(PULSE_PIN,hz);
  running = true;
  timed = singleShot;
}

void setup() {
  digitalWrite(PULSE_PIN, LOW);
  digitalWrite(DIRECTION_PIN, LOW);
  pinMode(PULSE_PIN, OUTPUT);
  pinMode(DIRECTION_PIN, OUTPUT);
  pinMode(FAST_SWITCH_PIN, INPUT_PULLUP);
  pinMode(SLOW_SWITCH_PIN, INPUT_PULLUP);
  pinMode(SENSOR_PIN, INPUT);
  analogReference(DEFAULT); // nominal 5V AVcc, 10-bit ADC
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);
  stopPump();
  rawMode = readMode();
  changedAt = millis();
  Serial.begin(115200);
  Serial.println(F("READY: UNO combined sensor+buzzer+pump; PUL=D3. 850/800/200 Hz."));
}

void reportStatus() {
  Serial.print(F("SPEED: "));
  Serial.println(stableMode == FAST ? FAST_HZ : stableMode == SLOW ? SLOW_HZ : SERIAL_HZ);
  if (quarantine || rawMode != stableMode || stableMode == INVALID) Serial.println(F("MODE: WAIT"));
  else if (stableMode == CENTER) Serial.println(F("MODE: SERIAL"));
  else Serial.println(F("MODE: MANUAL"));
}
void finishCommand() {
  if (!used && !invalidCommand) { clearCommand(); return; }
  command[used]='\0';
  if (invalidCommand) Serial.println(F("ERROR: invalid command."));
  else if (!strcmp(command,"get status")) reportStatus();
  else if (!strcmp(command,"open pump")) {
    if (blocked || timed || stableMode != CENTER)
      Serial.println(F("BUSY: command ignored."));
    else { startPump(SERIAL_HZ,true); Serial.println(F("RUN: pump 500 ms at 800 Hz.")); }
  } else Serial.println(F("ERROR: fixed switch speeds; use open pump or get status."));
  clearCommand();
}
void updateSensor(unsigned long now) {
  if (now-lastSensorSample < SENSOR_SAMPLE_MS) return;
  lastSensorSample=now;
  const int raw=analogRead(SENSOR_PIN);
  // At most 5 telemetry lines/s, and skip rather than block on serial output.
  if (now-lastSensorPrint >= 200 && Serial.availableForWrite() >= 48) {
    lastSensorPrint=now;
    Serial.print(F("raw: ")); Serial.print(raw);
    Serial.print(F("  voltage: ")); Serial.print(raw*(5.0/1023.0),3);
    Serial.println(F(" V"));
  }
  if (stableMode!=CENTER || rawMode!=CENTER || quarantine) {
    above=false; alarmTriggered=false; return;
  }
  if (raw <= SENSOR_THRESHOLD) { above=false; alarmTriggered=false; return; }
  if (!above) { above=true; aboveSince=now; }
  if (!alarmTriggered && now-aboveSince >= HOLD_MS) {
    alarmTriggered=true;
    // One paired event per squeeze, no deferred event while busy.
    if (stableMode==CENTER && rawMode==CENTER && !quarantine && !running) {
      startBuzzer();
      startPump(SERIAL_HZ,true);
      Serial.println(F("RUN: sensor, pump 500 ms at 800 Hz."));
    } else Serial.println(F("SENSOR: paired event ignored while pump busy."));
  }
}

void loop() {
  const unsigned long now=millis();
  const Mode reading=readMode();
  if (reading != rawMode) {
    rawMode=reading; changedAt=now; quietAt=now;
    stopPump(); stopBuzzer(); clearCommand(); quarantine=true;
    Serial.println(F("MODE: WAIT"));
  }
  const bool stable = now-changedAt >= DEBOUNCE_MS;
  if (stable) {
    if (stableMode != rawMode) {
      stableMode=rawMode; stopPump(); clearCommand();
      quarantine=true; quietAt=now;
    }
    if (stableMode == INVALID) stopPump();
    else if (stableMode != CENTER && !running)
      startPump(stableMode == FAST ? FAST_HZ : SLOW_HZ,false);
  }
  if (timed && now-startedAt >= RUN_MS) {
    stopPump(); Serial.println(F("STOP: 500 ms complete."));
  }
  if (Serial.available()>0) {
    char c=Serial.read(); lastByteAt=now;
    if (quarantine || !stable) { clearCommand(); quietAt=now; }
    else {
      if (timed || stableMode != CENTER) blocked=true;
      if (c=='\n' || c=='\r') finishCommand();
      else if (c<32 || c>126 || used>=sizeof(command)-1) invalidCommand=true;
      else if (!invalidCommand) command[used++]=c;
    }
  } else {
    if (quarantine && stable && now-quietAt>=100) {
      quarantine=false; clearCommand(); reportStatus();
    }
    if (!quarantine && (used || invalidCommand) && now-lastByteAt>=100) finishCommand();
  }
  updateSensor(millis());
}
