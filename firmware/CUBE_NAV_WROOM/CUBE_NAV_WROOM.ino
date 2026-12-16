#include <Arduino.h>
#include <pgmspace.h>
#include "driver/i2s.h"
#include "voice_data.h"

// Dedicated UART audio node; no Wi-Fi.
// Arduino-ESP32 Core 3.x, Huge APP (3MB No OTA) for typical 4 MB module.
// WROOM GPIO26 -> MAX98357A BCLK, 25 -> WS/LRC, 22 -> DIN.
// Amp VIN -> regulated 5V; SPK+ and SPK- -> 8 ohm speaker.
// WROOM GPIO16 RX <- S3 GPIO18 TX; WROOM GPIO17 TX -> S3 GPIO17 RX.
// Common GND required even with two separate 5V buck converters.

#define I2S_PORT I2S_NUM_0
#define I2S_BCLK 26
#define I2S_LRC 25
#define I2S_DOUT 22
const int NAV_RX_PIN = 16;
const int NAV_TX_PIN = 17;
const uint32_t NAV_BAUD = 115200;
HardwareSerial NavSerial(2);

struct AudioJob { uint8_t index; uint32_t eventId; };
QueueHandle_t audioQueue;
volatile bool cancelAudio = false;
volatile bool audioPlaying = false;
struct AudioDone { uint8_t index; uint32_t eventId; };
QueueHandle_t doneQueue;
uint32_t lastEventId = 0;
char rxLine[96];
size_t rxLen = 0;

int voiceIndex(const String &code) {
  for (int i=0; i<VOICE_COUNT; ++i) {
    if (code.equals(VOICE_CLIPS[i].code)) return i;
  }
  return -1;
}
void initI2S() {
  // Keep the PCM playback format compatible with the recorded clips.
  i2s_config_t cfg = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = VOICE_SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 256,
    .use_apll = false,
    .tx_desc_auto_clear = true,
    .fixed_mclk = 0
  };
  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = I2S_BCLK; pins.ws_io_num = I2S_LRC;
  pins.data_out_num = I2S_DOUT; pins.data_in_num = I2S_PIN_NO_CHANGE;
  ESP_ERROR_CHECK(i2s_driver_install(I2S_PORT, &cfg, 0, nullptr));
  ESP_ERROR_CHECK(i2s_set_pin(I2S_PORT, &pins));
  i2s_zero_dma_buffer(I2S_PORT);
}

bool playJob(const AudioJob &job) {
  // Duplicate mono samples for the stereo I2S configuration.
  const VoiceClip &clip=VOICE_CLIPS[job.index];
  const size_t BLOCK=256;
  int16_t stereo[BLOCK*2];
  bool interrupted=false;
  audioPlaying=true;
  for(uint32_t pos=0;pos<clip.count;pos+=BLOCK) {
    if(cancelAudio) { interrupted=true; break; }
    size_t n=min((size_t)BLOCK,(size_t)(clip.count-pos));
    for(size_t i=0;i<n;++i) {
      int16_t sample=(int16_t)pgm_read_word(&VOICE_PCM[clip.offset+pos+i]);
      stereo[2*i]=sample;
      stereo[2*i+1]=sample;
    }
    size_t written=0;
    esp_err_t err=i2s_write(I2S_PORT,stereo,n*2*sizeof(int16_t),&written,portMAX_DELAY);
    if(err!=ESP_OK || written!=n*2*sizeof(int16_t)) {
      interrupted=true;break;
    }
  }
  // Allow the DMA tail to drain before reporting completion.
  if(!interrupted) vTaskDelay(pdMS_TO_TICKS(220));
  i2s_zero_dma_buffer(I2S_PORT);
  audioPlaying=false;
  cancelAudio=false;
  if(!interrupted && job.eventId>0) { AudioDone d={job.index,job.eventId}; xQueueSend(doneQueue,&d,0); }
  return !interrupted;
}

void audioTask(void*) {
  AudioJob job;
  for(;;) {
    if(xQueueReceive(audioQueue,&job,portMAX_DELAY)==pdTRUE) playJob(job);
  }
}
void queueVoice(const String &code,uint32_t eventId) {
  int index=voiceIndex(code);
  if(index<0) { if(eventId) NavSerial.println("VOICE_REJECTED|"+String(eventId)); return; }
  // Suppress duplicate jobs until the navigation board sends AUDIO_SYNC.
  if(eventId>0 && eventId<=lastEventId) return;
  AudioJob job={(uint8_t)index,eventId};
  if(xQueueSend(audioQueue,&job,0)==pdTRUE) {
    if(eventId) { lastEventId=eventId; NavSerial.println("VOICE_QUEUED|"+String(eventId)); }
  } else if(eventId) NavSerial.println("VOICE_REJECTED|"+String(eventId));
}
void handleNavLine(String message) {
  message.trim();
  if(message=="AUDIO_PING") { NavSerial.println("AUDIO_PONG"); return; }
  if(message=="AUDIO_SYNC") {
    lastEventId=0;
    return;
  }
  // Cancel the current clip and discard queued announcements.
  if(message=="AUDIO_STOP") {
    cancelAudio=audioPlaying;
    xQueueReset(audioQueue);
    return;
  }
  if(!message.startsWith("VOICE|"))return;
  int last=message.lastIndexOf('|');
  if(last<=6)return;
  String name=message.substring(6,last);
  uint32_t id=(uint32_t)message.substring(last+1).toInt();
  queueVoice(name,id);
}
void pollNavUART() {
  int budget=256;
  while(budget-- && NavSerial.available()>0) {
    char c=(char)NavSerial.read();
    if(c=='\n') {
      rxLine[rxLen]='\0';
      handleNavLine(String(rxLine));
      rxLen=0;
    } else if(c!='\r') {
      if(rxLen+1<sizeof(rxLine)) rxLine[rxLen++]=c;
      else rxLen=0;
    }
  }
}
void setup() {
  Serial.begin(115200);
  NavSerial.setRxBufferSize(2048);
  NavSerial.begin(NAV_BAUD,SERIAL_8N1,NAV_RX_PIN,NAV_TX_PIN);
  audioQueue=xQueueCreate(12,sizeof(AudioJob));
  doneQueue=xQueueCreate(12,sizeof(AudioDone));
  if (!audioQueue || !doneQueue) { Serial.println("Audio queue allocation failed"); return; }
  initI2S();
  // The audio task owns I2S; UART polling stays non-blocking on the main loop.
  xTaskCreatePinnedToCore(audioTask,"VoicePCM",8192,nullptr,2,nullptr,1);
  queueVoice("STARTUP",0);
  NavSerial.println("AUDIO_READY");
  Serial.println("CUBE-NAV WROOM: UART + LOUD audio, Wi-Fi fully disabled");
}
void loop() {
  pollNavUART();
  AudioDone d; while(xQueueReceive(doneQueue,&d,0)==pdTRUE) NavSerial.println(String("VOICE_DONE|")+VOICE_CLIPS[d.index].code+"|"+String(d.eventId));
  delay(2);
}
