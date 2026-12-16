#include <Arduino.h>
#include <esp_arduino_version.h>
#include "config.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
// Motor driver and sensor wiring
// L298N Motor A = LEFT wheel
const int IN1 = 4;
const int IN2 = 5;
const int ENA = 6;
// L298N Motor B = RIGHT wheel
const int IN3 = 7;
const int IN4 = 15;
const int ENB = 16;
// PWM channels for Arduino-ESP32 2.x; 3.x uses pin-based PWM.
const int PWM_CHANNEL_LEFT  = 0;
const int PWM_CHANNEL_RIGHT = 1;
const int PWM_FREQUENCY = 5000;
const int PWM_RESOLUTION = 8;
const bool INVERT_LEFT  = false;
const bool INVERT_RIGHT = false;
// LC-102 UART
const int SENSOR_RX_PIN = 8;  // ESP32 RX <- LC-102 TX
const int SENSOR_TX_PIN = 9;  // ESP32 TX -> LC-102 RX
const uint32_t SENSOR_BAUD = 38400;
const int SENSOR_COUNT = 8;
// false: S0 is physically LEFT, S7 is RIGHT.
// true:  S0 is physically RIGHT, S7 is LEFT.
const bool REVERSE_SENSOR_ORDER = false;
// LC-102 binary UART characters:
// '0' = black tape, '1' = reflective background.
const char BLACK_VALUE = '0';
// Binary-mode PD baseline
const float KP = 35.0f;
const float KD = 0.40f;
const int BASE_PWM = 190;
const int MIN_BASE = 188;
const int MAX_PWM  = 255;
const float SLOWDOWN = 0.0f;
const float D_ALPHA = 0.15f;
// Forward-arc recovery
// Both wheels move FORWARD during recovery.
const int RECOVER_OUTER_PWM = 220;
const int RECOVER_INNER_PWM = 184;
// Control timing (microseconds for PD, milliseconds for watchdogs)
// Control requires a new binary UART frame and at least this interval.
const uint32_t SAMPLE_US = 5000;
const uint32_t STARTUP_DELAY_MS = 3000;
const uint32_t LOSS_GRACE_MS = 25;
const uint32_t RECOVERY_TIMEOUT_MS = 7000;
// Missing UART data is a communication fault, not line loss.
const uint32_t SENSOR_TIMEOUT_MS = 150;
const int REACQUIRE_SAMPLES = 3;
const float REACQUIRE_ERROR = 0.5f;
// Controller state
enum Mode { STOPPED, TRACK, RECOVER, PAD_HOLD, ALIGN, TURN, STRAIGHT, FAULT, ARRIVED, ANNOUNCE, HANDOFF_AUDIO, HANDOFF_TIMER, WAIT_MARKER, UTURN };
Mode mode = STOPPED;
// Branch detection uses the physical black[] mask, not the UART bits.
const int JUNCTION_MIN_ACTIVE = 4;
const int JUNCTION_CONFIRM_FRAMES = PAD_CONFIRM_FRAMES;
const int JUNCTION_CLEAR_FRAMES = CLEAR_FRAMES;
enum JunctionType : uint8_t { JUNCTION_NONE=0, JUNCTION_LEFT=1, JUNCTION_RIGHT=2, JUNCTION_BOTH=3 };
int junctionCandidateFrames=0, junctionClearFrames=0;
uint8_t junctionCandidateMask=JUNCTION_NONE;
bool junctionLatched=false;
JunctionType lastJunction=JUNCTION_NONE;

bool ready = false;
bool autoStartPending = false;
bool haveSensorFrame = false;
bool lossPending = false;
bool resetDerivative = true;
int lastDirection = 0;
int recoveryDirection = 0;
int reacquireCount = 0;
float previousError = 0.0f;
float filteredDerivative = 0.0f;
char sensorBits[SENSOR_COUNT + 1] = "11111111";
// Physical LEFT -> RIGHT, true means black tape.
bool black[SENSOR_COUNT] = {};
uint32_t frameSequence = 0;
uint32_t processedSequence = 0;
uint32_t lastFrameMs = 0;
uint32_t startupStartedMs = 0;
uint32_t previousSampleUs = 0;
uint32_t lossStartedMs = 0;
uint32_t recoveryStartedMs = 0;
uint32_t lastPrintMs = 0;
// Eight binary characters plus terminator.
char frameBuffer[SENSOR_COUNT + 1];
size_t frameLength = 0;
bool collectingFrame = false;
// Signed wheel commands
// Core 2.x writes by channel; Core 3.x writes by GPIO pin.
static void writeMotorPWM(int channel, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  const int pin = channel == PWM_CHANNEL_LEFT ? ENA : ENB;
  ledcWrite(pin, duty);
#else
  ledcWrite(channel, duty);
#endif
}
static bool setupMotorPWM() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcAttach(ENA, PWM_FREQUENCY, PWM_RESOLUTION)) return false;
  ledcWrite(ENA, 0);
  if (!ledcAttach(ENB, PWM_FREQUENCY, PWM_RESOLUTION)) return false;
  ledcWrite(ENB, 0);
#else
  if (ledcSetup(PWM_CHANNEL_LEFT, PWM_FREQUENCY, PWM_RESOLUTION) == 0) return false;
  if (ledcSetup(PWM_CHANNEL_RIGHT, PWM_FREQUENCY, PWM_RESOLUTION) == 0) return false;
  ledcAttachPin(ENA, PWM_CHANNEL_LEFT);
  ledcAttachPin(ENB, PWM_CHANNEL_RIGHT);
  ledcWrite(PWM_CHANNEL_LEFT, 0);
  ledcWrite(PWM_CHANNEL_RIGHT, 0);
#endif
  return true;
}
void setMotor(int inA, int inB, int pwmChannel,
              int command, bool inverted) {
  command = constrain(command, -MAX_PWM, MAX_PWM);
  if (inverted) {
    command = -command;
  }
  // Disable PWM before changing direction.
  writeMotorPWM(pwmChannel, 0);
  digitalWrite(inA, command > 0 ? HIGH : LOW);
  digitalWrite(inB, command < 0 ? HIGH : LOW);
  writeMotorPWM(pwmChannel, abs(command));
}
void drive(int left, int right) {
  if (!ENABLE_MOTORS) { left = 0; right = 0; }
  setMotor(
    IN1, IN2, PWM_CHANNEL_LEFT,
    left, INVERT_LEFT
  );
  setMotor(
    IN3, IN4, PWM_CHANNEL_RIGHT,
    right, INVERT_RIGHT
  );
}
// LC-102 frame parser
bool parseBinaryFrame() {
  if (frameLength != SENSOR_COUNT) {
    return false;
  }
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (frameBuffer[i] != '0' && frameBuffer[i] != '1') {
      return false;
    }
  }
  // Publish only after the complete frame is validated.
  for (int i = 0; i < SENSOR_COUNT; i++) {
    sensorBits[i] = frameBuffer[i];
  }
  sensorBits[SENSOR_COUNT] = '\0';
  haveSensorFrame = true;
  lastFrameMs = millis();
  frameSequence++;
  return true;
}
void pollSensorUART() {
  // Read available bytes without waiting for more.
  int budget = 256;
  while (budget-- > 0 && Serial1.available() > 0) {
    char c = (char)Serial1.read();
    if (c == '[') {
      collectingFrame = true;
      frameLength = 0;
    } else if (collectingFrame && c == ']') {
      frameBuffer[frameLength] = '\0';
      parseBinaryFrame();
      collectingFrame = false;
      frameLength = 0;
    } else if (collectingFrame) {
      if (frameLength < SENSOR_COUNT) {
        frameBuffer[frameLength++] = c;
      } else {
        // Reject oversized/raw frames.
        // The next '[' starts a new frame.
        collectingFrame = false;
        frameLength = 0;
      }
    }
  }
}
bool sensorFresh() {
  return haveSensorFrame &&
         (uint32_t)(millis() - lastFrameMs) <
           SENSOR_TIMEOUT_MS;
}
// Recovery drive
void recoveryTurn() {
  if (recoveryDirection < 0) {
    drive(RECOVER_INNER_PWM, RECOVER_OUTER_PWM);
  } else if (recoveryDirection > 0) {
    drive(RECOVER_OUTER_PWM, RECOVER_INNER_PWM);
  } else {
    drive(0, 0);
  }
}
// Line position
int readLine(float &error) {
  int active = 0;
  float weightedSum = 0.0f;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    int channel = REVERSE_SENSOR_ORDER
                    ? SENSOR_COUNT - 1 - i
                    : i;
    black[i] = sensorBits[channel] == BLACK_VALUE;
    if (black[i]) {
      active++;
      // Eight equally spaced positions from -2 to +2.
      // Same overall error range as your previous code.
      float position =
        -2.0f + (4.0f * i) / (SENSOR_COUNT - 1);
      weightedSum += position;
    }
  }
  if (active > 0) {
    error = weightedSum / active;
  }
  // If active == 0, error is not a valid line position.
  return active;
}
// Junction debounce and latch
// A T-junction need not cover all eight sensors. Require center tape,
// an outer sensor and at least four active channels.
JunctionType detectJunctionPattern(int active) {
  if (active < JUNCTION_MIN_ACTIVE) {
    return JUNCTION_NONE;
  }
  bool centerSeen =
    black[3] || black[4];
  bool leftEdgeSeen =
    black[0] || black[1];
  bool rightEdgeSeen =
    black[6] || black[7];
  if (!centerSeen) {
    return JUNCTION_NONE;
  }
  uint8_t result = JUNCTION_NONE;
  if (leftEdgeSeen) {
    result |= JUNCTION_LEFT;
  }
  if (rightEdgeSeen) {
    result |= JUNCTION_RIGHT;
  }
  return (JunctionType)result;
}
const char* junctionName(JunctionType junction) {
  switch (junction) {
    case JUNCTION_LEFT:
      return "LEFT_BRANCH";
    case JUNCTION_RIGHT:
      return "RIGHT_BRANCH";
    case JUNCTION_BOTH:
      return "BOTH_BRANCHES";
    default:
      return "NONE";
  }
}
// Merge branch bits across the confirmation window; one junction can
// appear as LEFT, then BOTH, as the array travels across it.
bool updateJunctionDetector(
  int active,
  JunctionType &confirmedJunction
) {
  confirmedJunction = JUNCTION_NONE;
  JunctionType rawJunction =
    detectJunctionPattern(active);
  // Re-arm only after several narrow-line frames clear the previous pad.
  if (junctionLatched) {
    bool normalNarrowLine =
      rawJunction == JUNCTION_NONE &&
      active > 0 &&
      active <= 3 &&
      (black[2] || black[3] || black[4] || black[5]);
    if (normalNarrowLine) {
      junctionClearFrames++;
      if (junctionClearFrames >= JUNCTION_CLEAR_FRAMES) {
        junctionLatched = false;
        junctionClearFrames = 0;
        junctionCandidateFrames = 0;
        junctionCandidateMask = JUNCTION_NONE;
        Serial.println("JUNCTION: detector re-armed");
      }
    } else {
      junctionClearFrames = 0;
    }
    return false;
  }
  if (rawJunction == JUNCTION_NONE) {
    junctionCandidateFrames = 0;
    junctionCandidateMask = JUNCTION_NONE;
    return false;
  }
  junctionCandidateFrames++;
  junctionCandidateMask |=
    (uint8_t)rawJunction;
  if (junctionCandidateFrames < JUNCTION_CONFIRM_FRAMES) {
    return false;
  }
  junctionLatched = true;
  junctionClearFrames = 0;
  confirmedJunction =
    (JunctionType)junctionCandidateMask;
  lastJunction = confirmedJunction;
  junctionCandidateFrames = 0;
  junctionCandidateMask = JUNCTION_NONE;
  return true;
}
void printJunctionEvent(
  JunctionType junction,
  int active
) {
  Serial.println();
  Serial.println("========================================");
  Serial.print("JUNCTION DETECTED: ");
  Serial.println(junctionName(junction));
  Serial.print("BLACK L-R: ");
  for (int i = 0; i < SENSOR_COUNT; i++) {
    Serial.print(black[i] ? '1' : '0');
  }
  Serial.print("  ACTIVE: ");
  Serial.println(active);
  Serial.println("========================================");
  Serial.println();
}
void rememberDirection(float error) {
  if (error < -0.25f) {
    lastDirection = -1;
  } else if (error > 0.25f) {
    lastDirection = +1;
  }
  // Centered readings retain the last definite side.
}
// Mission executor; motors stay stopped until START.
HardwareSerial AudioSerial(2);
WiFiUDP udp;
IPAddress hubIP;
bool udpReady=false, hubKnown=false, audioReady=false;
uint32_t lastHub=0,lastHello=0,lastStatus=0,lastRetry=0,lastAudioPoll=0;
uint32_t stateSince=0, edgeSince=0, voiceSeq=0;
String route="", mission="", fault="", payload="FRAGILE";
int routeIndex=0, expectedMarker=-1;
bool departed=false;
char maneuver='S';
String audioBuffer;
String lastMission="";
String prepPayload="", lastPrepId="", lastPrepReply="", legKind="DELIVERY";
uint32_t handoffMs=0, waitingVoice=0, doneVoice=0, voiceDeadline=0, handoffSince=0;
String pendingPrepId="", pendingPrepWhat="", pendingPrepValue="";
uint32_t pendingPrepVoice=0,pendingPrepDeadline=0;
float lastError=0;
int lastActive=0;
const char* stateName(){switch(mode){case STOPPED:return "IDLE";case TRACK:return "TRACK";case RECOVER:return "RECOVER";case PAD_HOLD:return "PAD_HOLD";case ALIGN:return "ALIGN";case TURN:return "TURN";case STRAIGHT:return "STRAIGHT";case FAULT:return "FAULT";case ARRIVED:return "ARRIVED";case ANNOUNCE:return "ANNOUNCE";case HANDOFF_AUDIO:return "HANDOFF_AUDIO";case HANDOFF_TIMER:return "HANDOFF_TIMER";case WAIT_MARKER:return "WAIT_MARKER";case UTURN:return "UTURN";}return "FAULT";}
// Includes stationary announcement and handoff states for the gateway watchdog.
bool moving(){return mode!=STOPPED && mode!=FAULT && mode!=ARRIVED;}
uint32_t voice(const char* name){ if(!audioReady)return 0; AudioSerial.println(String("VOICE|")+name+"|"+String(++voiceSeq)); return voiceSeq; }
void waitVoice(const char* name, uint32_t timeout){waitingVoice=voice(name);voiceDeadline=millis()+timeout;}
void transition(Mode next){mode=next;stateSince=millis();}
void fail(const char* why){pendingPrepVoice=0;pendingPrepId="";prepPayload="";handoffMs=0;waitingVoice=0;drive(0,0);fault=why;transition(FAULT);Serial.println(fault);AudioSerial.println("AUDIO_STOP");}
void halt(){pendingPrepVoice=0;pendingPrepId="";prepPayload="";handoffMs=0;waitingVoice=0;drive(0,0);fault="STOPPED_BY_OPERATOR";transition(STOPPED);AudioSerial.println("AUDIO_STOP");}
void sendPacket(const String& message, IPAddress ip){if(!udpReady)return;udp.beginPacket(ip,HUB_PORT);udp.print(String(LINK_KEY)+"|"+message);udp.endPacket();}
void sendHub(const String& message){if(hubKnown)sendPacket(message,hubIP);}
String field(const String& s,int idx){int a=0;for(int i=0;i<idx;i++){a=s.indexOf('|',a);if(a<0)return "";a++;}int b=s.indexOf('|',a);return b<0?s.substring(a):s.substring(a,b);}
void status(){String mask;for(int i=0;i<8;i++)mask+=black[i]?'1':'0';String raw;for(int i=0;i<8;i++){if(i)raw+=",";raw+=sensorBits[i];}sendHub(String("STATUS|CUBENAV-NAV-01|")+stateName()+"|"+mission+"|"+String(routeIndex)+"|"+String(route.length())+"|"+mask+"|"+String(lastError,3)+"|"+String(sensorFresh()?1:0)+"|"+String(audioReady?1:0)+"|"+fault+"|"+raw+"|"+String(ENABLE_MOTORS?1:0)+"|"+String(CALIBRATION_CONFIRMED?1:0)+"|"+prepPayload+"|"+String(handoffMs/1000)+"|"+String(mode==HANDOFF_TIMER ? max(0L,(long)handoffMs-(long)(millis()-handoffSince)) : 0L));}
bool narrow(int n,float e){return n>0 && n<=NARROW_MAX && (black[3]||black[4]) && fabsf(e)<=REACQUIRE_ERROR;}
void resetPD(){resetDerivative=true;filteredDerivative=0;lossPending=false;lastDirection=0;recoveryDirection=0;reacquireCount=0;}
// A repeated mission ID is acknowledged without restarting the motors.
void startMission(const String& msg){
  String id=field(msg,1), seq=field(msg,2), marker=field(msg,3), profile=field(msg,4), kind=field(msg,5);
  if(id==lastMission && id.length()){sendHub("ACK|"+id+"|DUPLICATE");return;}
  if(moving() || id.length()==0 || id.length()>40 || seq.length()>32 || !ENABLE_MOTORS || !CALIBRATION_CONFIRMED || !sensorFresh()){sendHub("NACK|"+id+"|NOT_READY");return;}
  for(size_t i=0;i<seq.length();i++)if(seq[i]!='L'&&seq[i]!='R'&&seq[i]!='S'){sendHub("NACK|"+id+"|BAD_ROUTE");return;}
  if(marker.length()==0 || marker.length()>3){sendHub("NACK|"+id+"|BAD_MARKER");return;}
  for(size_t i=0;i<marker.length();i++)if(!isDigit(marker[i])){sendHub("NACK|"+id+"|BAD_MARKER");return;}
  if(pendingPrepVoice || (profile!="FRAGILE"&&profile!="URGENT") || profile!=prepPayload || handoffMs==0 || !audioReady || (kind!="DELIVERY"&&kind!="NEXT"&&kind!="RETURN")){sendHub("NACK|"+id+"|PREPARATION_NOT_READY");return;}
  if(kind!="DELIVERY" && (mode!=ARRIVED||legKind=="RETURN")){sendHub("NACK|"+id+"|CONTINUATION_NOT_READY");return;}
  if(marker!="0"&&marker!="1"&&marker!="2"&&marker!="4"){sendHub("NACK|"+id+"|BAD_MARKER");return;}
  float e = 0;
int n = readLine(e);
if (n == 0 && kind == "DELIVERY") {
    sendHub("NACK|" + id + "|START_NO_LINE");
    return;
}
  mission=id;lastMission=id;route=seq;expectedMarker=marker.toInt();payload=profile;routeIndex=0;fault="";junctionLatched=true;junctionCandidateFrames=0;junctionClearFrames=0;junctionCandidateMask=JUNCTION_NONE;lastJunction=JUNCTION_NONE;resetPD();edgeSince=millis();previousSampleUs=micros();processedSequence=frameSequence;legKind=kind;drive(0,0);transition(ANNOUNCE);waitVoice(kind=="RETURN"?"RETURN_HOME":kind=="NEXT"?"NEXT_DESTINATION":"DISPATCH",20000);sendHub("ACK|"+id+"|ACCEPTED");
}
void replyPrep(const String& id,const String& reason){lastPrepId=id;lastPrepReply=String(reason.length()?"NACK|":"ACK|")+id+"|"+(reason.length()?reason:"PREP_ACCEPTED");sendHub(lastPrepReply);status();}
// Preparation commits only after the audio board accepts the voice job.
void settlePrep(bool accepted,const char* reason){if(!pendingPrepVoice)return;String id=pendingPrepId;pendingPrepId="";pendingPrepVoice=0;if(accepted){if(pendingPrepWhat=="PAYLOAD")prepPayload=pendingPrepValue;else if(pendingPrepWhat=="HANDOFF")handoffMs=pendingPrepValue.toInt()*1000UL;replyPrep(id,"");}else replyPrep(id,reason);}
void onPacket(String p, IPAddress source){String prefix=String(LINK_KEY)+"|";if(!p.startsWith(prefix))return;p.remove(0,prefix.length());String cmd=field(p,0);
 if(cmd=="DISCOVER"){sendPacket("HELLO|CUBENAV-NAV-01",source);return;}
 if(cmd=="PING"){if(moving()&&hubKnown&&source!=hubIP)return;hubIP=source;hubKnown=true;lastHub=millis();status();return;}
 if(!hubKnown || source!=hubIP || millis()-lastHub>=LINK_TIMEOUT_MS)return;
 if(cmd=="STOP"){halt();status();return;}
 if(cmd=="PREP"){
   String id=field(p,1),what=field(p,2),value=field(p,3);
   if(id==lastPrepId && id.length()){sendHub(lastPrepReply);return;}
   if(id==pendingPrepId && pendingPrepVoice)return;
   if(pendingPrepVoice||moving()||!audioReady||id.length()==0||id.length()>40){sendHub("NACK|"+id+"|NOT_READY");return;}
   const char* clip=nullptr;
   if(what=="PAYLOAD"&&(value=="FRAGILE"||value=="URGENT"))clip=value=="URGENT"?"PRIORITY":"FRAGILE";
   else if(what=="HANDOFF"&&prepPayload.length()&&(value=="4"||value=="5"||value=="7"||value=="10"||value=="15"||value=="20"||value=="30"))clip="HANDOFF_CONFIRMED";
   else if(what=="RESET"){prepPayload="";handoffMs=0;replyPrep(id,"");return;}
   else {replyPrep(id,"BAD_PREPARATION");return;}
   pendingPrepId=id;pendingPrepWhat=what;pendingPrepValue=value;pendingPrepVoice=voice(clip);pendingPrepDeadline=millis()+1200;
   if(!pendingPrepVoice)replyPrep(id,"AUDIO_OFFLINE");return;
 }
 if(cmd=="START"){startMission(p);status();return;}
 // Arrival requires the expected marker and a completed route. TRACK permits early visual arrival; WAIT_MARKER handles a terminal pad.
 if(cmd=="MARKER" && (mode==TRACK||mode==WAIT_MARKER) && routeIndex==(int)route.length() && field(p,1)==mission && field(p,2)==String(expectedMarker)){
   drive(0,0);transition(HANDOFF_AUDIO);waitVoice(legKind=="RETURN"?"MISSION_COMPLETE":"HANDOFF",25000);status();return;
 }
 // Audio diagnostics must not interrupt an active leg.
 if(cmd=="AUDIO_TEST"&&!moving()){voice("STARTUP");status();}
}
void network(){uint32_t now=millis();if(WiFi.status()!=WL_CONNECTED){if(moving())fail("WIFI_LOST");if(udpReady){udp.stop();udpReady=false;}hubKnown=false;if(now-lastRetry>5000){lastRetry=now;WiFi.reconnect();}return;}
 if(!udpReady){udpReady=udp.begin(NAV_PORT);hubKnown=false;lastHello=now-1000;}
 if(!udpReady)return;
 if(now-lastHello>=1000){lastHello=now;IPAddress ip=WiFi.localIP(), mask=WiFi.subnetMask();IPAddress b;for(int i=0;i<4;i++)b[i]=ip[i]|(~mask[i]);sendPacket("HELLO|CUBENAV-NAV-01",b);}
 for(int i=0;i<4;i++){int n=udp.parsePacket();if(n<=0)break;char buf[256];IPAddress src=udp.remoteIP();int got=udp.read(buf,sizeof(buf)-1);if(got>0){buf[got]=0;if(n<256)onPacket(String(buf),src);}}
 now=millis(); // PING may update lastHub inside onPacket(); avoid unsigned underflow.
 if(moving()&&(!hubKnown||now-lastHub>=LINK_TIMEOUT_MS))fail("GATEWAY_TIMEOUT");
 if(hubKnown&&now-lastStatus>=250){lastStatus=now;status();}
}
void audio(){while(AudioSerial.available()){char c=AudioSerial.read();if(c=='\n'){audioBuffer.trim();if(audioBuffer=="AUDIO_READY"){audioReady=true;lastAudioPoll=millis();AudioSerial.println("AUDIO_SYNC");}else if(audioBuffer.startsWith("VOICE_DONE|")){doneVoice=(uint32_t)field(audioBuffer,2).toInt();}else if(audioBuffer.startsWith("VOICE_QUEUED|")){uint32_t id=(uint32_t)field(audioBuffer,1).toInt();if(id==pendingPrepVoice)settlePrep(true,"");}else if(audioBuffer.startsWith("VOICE_REJECTED|")){uint32_t id=(uint32_t)field(audioBuffer,1).toInt();if(id==pendingPrepVoice)settlePrep(false,"AUDIO_REJECTED");else if(id==waitingVoice&&moving())fail("AUDIO_REJECTED");}else if(audioBuffer=="AUDIO_PONG"){if(!audioReady)AudioSerial.println("AUDIO_SYNC");audioReady=true;lastAudioPoll=millis();}audioBuffer="";}else if(audioBuffer.length()<95)audioBuffer+=c;else audioBuffer="";}static uint32_t ping=0;if(millis()-ping>1000){ping=millis();AudioSerial.println("AUDIO_PING");}if(millis()-lastAudioPoll>3500)audioReady=false;}
// Consume the route instruction only after reacquisition. Keep the latch set until the pad clears.
void finishManeuver(){drive(0,0);routeIndex++;resetPD();junctionCandidateFrames=0;junctionClearFrames=0;junctionCandidateMask=JUNCTION_NONE;junctionLatched=true;edgeSince=millis();transition(TRACK);status();}
void setup(){Serial.begin(115200);const int pins[]={IN1,IN2,ENA,IN3,IN4,ENB};for(int p:pins){digitalWrite(p,LOW);pinMode(p,OUTPUT);}if(!setupMotorPWM()){Serial.println("PWM init failed");return;}drive(0,0);Serial1.begin(SENSOR_BAUD,SERIAL_8N1,SENSOR_RX_PIN,SENSOR_TX_PIN);AudioSerial.begin(115200,SERIAL_8N1,17,18);delay(1000);Serial1.print("[SERMODE=0]\r\n");WiFi.mode(WIFI_STA);WiFi.setAutoReconnect(true);WiFi.setHostname("cubenav-nav");WiFi.begin(WIFI_SSID,WIFI_PASS);ready=true;transition(STOPPED);}
void loop(){if(!ready)return;pollSensorUART();audio();while(Serial.available()){if(Serial.read()=='x')halt();}network();uint32_t now=millis();if(pendingPrepVoice&&(!audioReady||(int32_t)(now-pendingPrepDeadline)>=0))settlePrep(false,"AUDIO_ACK_TIMEOUT");if(moving()&&!sensorFresh()){fail("SENSOR_TIMEOUT");return;}
 // Voice completion gates motion and starts the handoff clock. Return completion has no collection timer.
 if(mode==ANNOUNCE||mode==HANDOFF_AUDIO){
   drive(0,0);if(!audioReady||!waitingVoice||(int32_t)(now-voiceDeadline)>=0){fail("VOICE_TIMEOUT");return;}
   if(doneVoice==waitingVoice){waitingVoice=0;if(mode==ANNOUNCE){float e=0;int n=readLine(e);edgeSince=now;resetPD();previousSampleUs=micros();processedSequence=frameSequence;if(legKind!="DELIVERY"){departed=false;junctionLatched=true;transition(UTURN);drive(-UTURN_PWM,UTURN_PWM);}else{if(n==0){fail("START_NO_LINE");return;}rememberDirection(e);previousError=e;transition(TRACK);}}else if(legKind=="RETURN"){transition(ARRIVED);prepPayload="";handoffMs=0;}else{handoffSince=now;transition(HANDOFF_TIMER);}status();}return;
 }
 if(mode==HANDOFF_TIMER){drive(0,0);if(now-handoffSince>=handoffMs){transition(ARRIVED);status();}return;}
 if(mode==WAIT_MARKER){drive(0,0);if(sensorFresh()){float e=0;lastActive=readLine(e);lastError=e;}if(now-stateSince>=MARKER_WAIT_MS)fail("MARKER_TIMEOUT");return;}
 if(mode==UTURN&&now-stateSince>=UTURN_MAX_MS){fail("UTURN_TIMEOUT");return;}
 if(moving()&&now-edgeSince>EDGE_TIMEOUT_MS){fail("EDGE_TIMEOUT");return;}
 if(mode==RECOVER&&now-recoveryStartedMs>=RECOVERY_TIMEOUT_MS){fail("RECOVERY_TIMEOUT");return;}
 if(mode==TURN&&now-stateSince>=TURN_MAX_MS){fail("TURN_TIMEOUT");return;}
 if(mode==STRAIGHT&&now-stateSince>=STRAIGHT_MAX_MS){fail("STRAIGHT_TIMEOUT");return;}
 // The sensor is ahead of the axle; advance before pivoting. Timing is calibrated in config.h.
 if(mode==PAD_HOLD&&now-stateSince>=PAD_PAUSE_MS){transition(ALIGN);drive(ALIGN_PWM,ALIGN_PWM);}
 if(mode==ALIGN&&millis()-stateSince>=ALIGN_MS){departed=false;reacquireCount=0;if(maneuver=='S'){transition(STRAIGHT);drive(STRAIGHT_PWM,STRAIGHT_PWM);}else{transition(TURN);drive(maneuver=='L'?-TURN_PWM:TURN_PWM,maneuver=='L'?TURN_PWM:-TURN_PWM);}}
 // Run PD and debounce at most once per received frame.
 if(!sensorFresh()||processedSequence==frameSequence)return;
 uint32_t us=micros(), elapsed=us-previousSampleUs;if(elapsed<SAMPLE_US)return;previousSampleUs=us;processedSequence=frameSequence;float dt=elapsed*0.000001f,e=0;int active=readLine(e);lastActive=active;lastError=e;
 bool centered=narrow(active,e);
 if(!moving())return;
 if(mode==PAD_HOLD||mode==ALIGN)return;
 if(mode==UTURN){
   // Require leaving the original narrow line before accepting a new one.
   if(!centered)departed=true;
   if(departed&&centered&&now-stateSince>=UTURN_MIN_MS)reacquireCount++;else reacquireCount=0;
   if(reacquireCount>=REACQUIRE_SAMPLES){drive(0,0);resetPD();junctionLatched=true;junctionCandidateFrames=0;junctionClearFrames=0;junctionCandidateMask=JUNCTION_NONE;edgeSince=millis();transition(TRACK);status();}
   return;
 }
 // Turns must leave the previous line; straight crossings only require narrow tape near the center.
 if(mode==TURN||mode==STRAIGHT){
   if(!centered)departed=true;
   uint32_t actionElapsed=millis()-stateSince;
   bool eligible=mode==STRAIGHT ? actionElapsed>=STRAIGHT_MIN_MS : (departed&&actionElapsed>=TURN_MIN_MS);
   bool reacquired=mode==STRAIGHT ? (active>0&&active<=NARROW_MAX&&(black[3]||black[4])) : centered;
   if(reacquired&&eligible)reacquireCount++;else reacquireCount=0;
   if(reacquireCount>=REACQUIRE_SAMPLES)finishManeuver();return;
 }
 // Maneuvers and recovery cannot consume route instructions.
 if(mode==TRACK){
   JunctionType confirmed=JUNCTION_NONE;
   if(updateJunctionDetector(active,confirmed)){
     printJunctionEvent(confirmed,active);
     // No junction instructions remain. Stop for terminal verification, not another turn.
     if(routeIndex>=(int)route.length()){drive(0,0);transition(WAIT_MARKER);status();return;}
     maneuver=route[routeIndex];
     Serial.print("A* instruction: ");Serial.println(maneuver);
     drive(0,0);transition(PAD_HOLD);status();return;
   }
 }
 if(mode==RECOVER){bool nearCenter=active>0 && fabsf(e)<=REACQUIRE_ERROR && (black[3]||black[4]);if(nearCenter)reacquireCount++;else reacquireCount=0;if(reacquireCount>=REACQUIRE_SAMPLES){transition(TRACK);resetPD();}else{recoveryTurn();return;}}
 // A short gap is tolerated; sustained loss on the final edge is handled as a possible terminal.
 if(active==0){resetDerivative=true;if(!lossPending){lossPending=true;lossStartedMs=now;}if(now-lossStartedMs<LOSS_GRACE_MS)return;if(mode==TRACK&&routeIndex==(int)route.length()){drive(0,0);transition(WAIT_MARKER);status();return;}if(!lastDirection){fail("LOST_NO_DIRECTION");return;}transition(RECOVER);recoveryDirection=lastDirection;recoveryStartedMs=now;reacquireCount=0;recoveryTurn();return;}
 // Reset the derivative after a state transition to avoid a steering kick.
 lossPending=false;rememberDirection(e);if(resetDerivative){previousError=e;filteredDerivative=0;resetDerivative=false;}float derivative=(e-previousError)/dt;filteredDerivative+=D_ALPHA*(derivative-filteredDerivative);previousError=e;float correction=KP*e+KD*filteredDerivative;int base=constrain((int)(BASE_PWM-SLOWDOWN*fabsf(e)),MIN_BASE,BASE_PWM);drive((int)lroundf(base+correction),(int)lroundf(base-correction));
}
