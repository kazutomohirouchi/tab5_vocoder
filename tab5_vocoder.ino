// Tab5 VOCODER 完成版
// 素通しr5で同時使用OK。FFT方式(オフライン確認済み)をU089入力でリアルタイム化。
// キャリアは固定110Hz(A2)、画面下のPITCH-/+で半音ずつ変更。MIDI鍵盤は次段階。
#include <M5Unified.h>
#include <driver/i2s_pdm.h>
#include <math.h>
#include "EspUsbHost.h"
static const uint32_t SR = 16000;
static const int FFTN = 1024;
static const int HOP = 256;
struct Cpx { float re, im; };
static Cpx g_fft[FFTN];
static Cpx g_cfft[FFTN];
static float g_win[FFTN];
static float g_env[FFTN / 2 + 1];
static float g_cenv[FFTN / 2 + 1];
static float g_inHist[FFTN];
static float g_ola[FFTN];
static float g_olaNorm[FFTN];
static volatile float g_carrierHz = 110.0f;
static volatile int g_note = 45;  // A2
static float g_phase = 0.0f;
static float g_phase2 = 0.0f, g_phase3 = 0.0f, g_phase4 = 0.0f;
static volatile int g_mode = 1; // 0 SINGLE 1 MACHINE VOICE 2 NORMAL
static volatile int g_octave = 0; // -1,0,+1 トグル
static const char* MODE_NAMES[] = {"SINGLE","MACHINE VOICE","NORMAL","OCT DOWN","OCT UP"};
static float saw(float ph){ return ph*2.0f-1.0f; }

static void fft(Cpx *a, bool inverse) {
  for (int i = 1, j = 0; i < FFTN; i++) {
    int bit = FFTN >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { Cpx t = a[i]; a[i] = a[j]; a[j] = t; }
  }
  for (int len = 2; len <= FFTN; len <<= 1) {
    float ang = 2.0f * (float)M_PI / len * (inverse ? 1.0f : -1.0f);
    Cpx wl = {cosf(ang), sinf(ang)};
    for (int i = 0; i < FFTN; i += len) {
      Cpx w = {1.0f, 0.0f};
      for (int k = 0; k < len / 2; k++) {
        Cpx u = a[i + k];
        Cpx v = {a[i + k + len / 2].re * w.re - a[i + k + len / 2].im * w.im,
                 a[i + k + len / 2].re * w.im + a[i + k + len / 2].im * w.re};
        a[i + k] = {u.re + v.re, u.im + v.im};
        a[i + k + len / 2] = {u.re - v.re, u.im - v.im};
        Cpx nw = {w.re * wl.re - w.im * wl.im, w.re * wl.im + w.im * wl.re};
        w = nw;
      }
    }
  }
  if (inverse) for (int i = 0; i < FFTN; i++) { a[i].re /= FFTN; a[i].im /= FFTN; }
}

// 256サンプル入力 -> 256サンプル出力
static void processHop(const int16_t *in, int16_t *out) {
  float rms = 0; for (int i = 0; i < HOP; i++) rms += (float)in[i] * in[i];
  rms = sqrtf(rms / HOP);
  // なめらかなゲート: 小さい声で途切れないよう閾値を下げ、ゲインを徐々に変化させる
  static float gateGain = 0.0f;
  float gateTarget = (rms < 250.0f) ? 0.0f : (rms > 600.0f ? 1.0f : (rms - 250.0f) / 350.0f);
  gateGain += (gateTarget - gateGain) * (gateTarget > gateGain ? 0.5f : 0.08f);
  if (gateGain < 0.01f && rms < 250.0f) { for (int i = 0; i < HOP; i++) out[i] = 0; return; }
  memmove(g_inHist, g_inHist + HOP, (FFTN - HOP) * sizeof(float));
  for (int i = 0; i < HOP; i++) g_inHist[FFTN - HOP + i] = in[i] / 32768.0f;
  float hz = g_carrierHz * (g_octave==1?2.0f:(g_octave==-1?0.5f:1.0f));
  // プリセットごとの和音構成 (半音オフセットと音量)
  float offs[4] = {0,0,0,0}; float amps[4] = {1,0,0,0};
  if (g_mode==1) { // SOUNDWAVE: マイナーコード (ルート/短3度/5度/オクターブ)
    offs[1]=3; offs[2]=7; offs[3]=12; amps[0]=1.0f; amps[1]=0.7f; amps[2]=0.7f; amps[3]=0.5f;
  } else if (g_mode==2) { // BEHIND MASK: メジャーコード明るめ
    offs[1]=4; offs[2]=7; offs[3]=12; amps[0]=1.0f; amps[1]=0.6f; amps[2]=0.6f; amps[3]=0.6f;
  }
  float* phases[4] = {&g_phase,&g_phase2,&g_phase3,&g_phase4};
  for (int i = 0; i < FFTN; i++) {
    g_fft[i] = {g_inHist[i] * g_win[i], 0.0f};
    float c = 0;
    for (int v=0; v<4; v++) {
      if (amps[v]==0) continue;
      float f = hz * powf(2.0f, offs[v]/12.0f);
      *phases[v] += f / (float)SR;
      if (*phases[v] >= 1.0f) *phases[v] -= 1.0f;
      c += saw(*phases[v]) * amps[v];
    }
    g_cfft[i] = {c * 0.5f * g_win[i], 0.0f};
  }
  fft(g_fft, false);
  fft(g_cfft, false);
  const int W = 15;
  for (int k = 0; k <= FFTN / 2; k++) {
    float sv = 0, sc = 0; int cnt = 0;
    for (int d = -W / 2; d <= W / 2; d++) {
      int kk = k + d;
      if (kk < 0 || kk > FFTN / 2) continue;
      sv += sqrtf(g_fft[kk].re * g_fft[kk].re + g_fft[kk].im * g_fft[kk].im);
      sc += sqrtf(g_cfft[kk].re * g_cfft[kk].re + g_cfft[kk].im * g_cfft[kk].im);
      cnt++;
    }
    g_env[k] = sv / cnt;
    g_cenv[k] = sc / cnt + 1e-6f;
  }
  for (int k = 0; k < FFTN; k++) {
    int kk = (k <= FFTN / 2) ? k : FFTN - k;
    float g = g_env[kk] / g_cenv[kk];
    if (g > 4.0f) g = 4.0f;
    g_cfft[k].re *= g;
    g_cfft[k].im *= g;
  }
  fft(g_cfft, true);
  for (int i = 0; i < FFTN; i++) {
    g_ola[i] += g_cfft[i].re * g_win[i];
    g_olaNorm[i] += g_win[i] * g_win[i];
  }
  for (int i = 0; i < HOP; i++) {
    float v = g_ola[i] / (g_olaNorm[i] > 1e-6f ? g_olaNorm[i] : 1e-6f);
    v = tanhf(v * 2.4f) * gateGain;
    if (v > 1.0f) v = 1.0f; if (v < -1.0f) v = -1.0f;
    out[i] = (int16_t)(v * 32767.0f);
  }
  memmove(g_ola, g_ola + HOP, (FFTN - HOP) * sizeof(float));
  memmove(g_olaNorm, g_olaNorm + HOP, (FFTN - HOP) * sizeof(float));
  for (int i = FFTN - HOP; i < FFTN; i++) { g_ola[i] = 0; g_olaNorm[i] = 0; }
}


static i2s_chan_handle_t rx_handle=nullptr;
static int16_t g_micBuf[HOP];
static int16_t g_outBuf[4][HOP];
static uint8_t g_volume=96;
static uint32_t g_chunks=0,g_errors=0;
static int32_t g_peakHold=0;
static EspUsbHost usb;
static volatile bool g_usbOk=false;
static void onUsbMidiMessage(const EspUsbHostMidiMessage &msg){
  if(msg.status==0) return;
  uint8_t type=msg.status&0xF0;
  if(type==0x90&&msg.data2>0){
    g_note=msg.data1;
    g_carrierHz=440.0f*powf(2.0f,(msg.data1-69)/12.0f);
  }
}
static volatile bool g_chorus=false, g_reverb=false;
static volatile int g_chLevel=2, g_rvLevel=2; // 1..3
// 簡易コーラス (変調ディレイ) + 簡易リバーブ (コムフィルタ4本)
static float g_chBuf[1024]; static int g_chPos=0; static float g_chPhase=0;
static float g_comb[4][2048]; static int g_combPos[4]={0,0,0,0};
static const int COMB_LEN[4]={1557,1617,1491,1422};
static void applyFx(int16_t* buf,int n){
  for(int i=0;i<n;i++){
    float x=buf[i]/32768.0f;
    float y=x;
    if(g_chorus){
      g_chBuf[g_chPos]=x;
      g_chPhase+=0.8f/16000.0f; if(g_chPhase>=1)g_chPhase-=1;
      float mod=0.5f+0.5f*sinf(2.0f*3.14159265f*g_chPhase);
      int delay=160+(int)(mod*160);
      int rp=(g_chPos-delay+1024)&1023;
      y=x*0.7f+g_chBuf[rp]*(0.25f*g_chLevel);
      g_chPos=(g_chPos+1)&1023;
    }
    if(g_reverb){
      float wet=0;
      for(int c=0;c<4;c++){
        int pos=g_combPos[c];
        float out=g_comb[c][pos];
        g_comb[c][pos]=y+out*(0.55f+0.09f*g_rvLevel);
        g_combPos[c]=(pos+1)%COMB_LEN[c];
        wet+=out;
      }
      y=y*0.75f+wet*(0.09f*g_rvLevel);
    }
    if(y>1)y=1; if(y<-1)y=-1;
    buf[i]=(int16_t)(y*32767.0f);
  }
}
static void drawStatic(){
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextColor(TFT_WHITE,TFT_BLACK);
  // ノコギリ波を背景に
  for(int x=0;x<600;x+=4){
    float ph=(x%120)/120.0f;
    int y=(int)(85-ph*65);
    M5.Display.fillRect(x,y,4,4,TFT_DARKGREEN);
  }
  M5.Display.setFont(&fonts::FreeSansBoldOblique24pt7b);
  M5.Display.setTextSize(1.2f);
  M5.Display.setCursor(40,58);M5.Display.print("Tab5 VOCODER");
  M5.Display.setTextSize(1);
  M5.Display.setFont(&fonts::Font0);
  // 下半分はボタン
  // FX行 y=360
  M5.Display.drawRect(40,350,260,70,TFT_WHITE);
  M5.Display.drawRect(320,350,100,70,TFT_WHITE);
  M5.Display.drawRect(440,350,100,70,TFT_WHITE);
  M5.Display.drawRect(580,350,260,70,TFT_WHITE);
  M5.Display.drawRect(860,350,100,70,TFT_WHITE);
  M5.Display.drawRect(980,350,100,70,TFT_WHITE);
  M5.Display.setTextSize(3);
  M5.Display.setCursor(365,372);M5.Display.print("-");
  M5.Display.setCursor(485,372);M5.Display.print("+");
  M5.Display.setCursor(905,372);M5.Display.print("-");
  M5.Display.setCursor(1025,372);M5.Display.print("+");
  // プリセット行 y=450
  for(int i=0;i<5;i++){
    int x=40+i*240;
    M5.Display.drawRect(x,440,200,70,TFT_WHITE);
  }
  // VOL/PITCH行 y=540
  M5.Display.drawRect(40,530,240,90,TFT_WHITE);
  M5.Display.drawRect(340,530,240,90,TFT_WHITE);
  M5.Display.drawRect(640,530,240,90,TFT_WHITE);
  M5.Display.drawRect(940,530,240,90,TFT_WHITE);
  M5.Display.setTextSize(3);
  M5.Display.setCursor(70,562);M5.Display.print("VOL -");
  M5.Display.setCursor(370,562);M5.Display.print("VOL +");
  M5.Display.setCursor(660,562);M5.Display.print("PITCH-");
  M5.Display.setCursor(960,562);M5.Display.print("PITCH+");
}
void setup(){
  Serial.begin(115200);
  auto cfg=M5.config(); cfg.internal_mic=false; cfg.internal_spk=true;
  M5.begin(cfg);
  M5.Display.setRotation(1);
  M5.Power.setExtOutput(true);
  usb.onMidiMessage(onUsbMidiMessage);
  { EspUsbHostConfig usbCfg; usbCfg.port=ESP_USB_HOST_PORT_HIGH_SPEED; g_usbOk=usb.begin(usbCfg); }
  for(int i=0;i<FFTN;i++) g_win[i]=0.5f-0.5f*cosf(2.0f*(float)M_PI*i/(FFTN-1));
  auto spk_cfg=M5.Speaker.config();
  spk_cfg.i2s_port=i2s_port_t::I2S_NUM_1;
  M5.Speaker.config(spk_cfg);
  M5.Speaker.begin();
  M5.Speaker.setVolume(g_volume);
  i2s_chan_config_t chan_cfg=I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0,I2S_ROLE_MASTER);
  esp_err_t r1=i2s_new_channel(&chan_cfg,NULL,&rx_handle);
  i2s_pdm_rx_config_t pdm_cfg={
    .clk_cfg=I2S_PDM_RX_CLK_DEFAULT_CONFIG(SR),
    .slot_cfg=I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,I2S_SLOT_MODE_MONO),
    .gpio_cfg={.clk=(gpio_num_t)54,.din=(gpio_num_t)53,.invert_flags={.clk_inv=false}}
  };
  esp_err_t r2=(r1==ESP_OK)?i2s_channel_init_pdm_rx_mode(rx_handle,&pdm_cfg):r1;
  esp_err_t r3=(r2==ESP_OK)?i2s_channel_enable(rx_handle):r2;
  drawStatic();
  M5.Display.setTextSize(2);
  M5.Display.setCursor(620,30);
  M5.Display.printf("INIT %d %d %d MIC(U089) %s USB %s",(int)r1,(int)r2,(int)r3,(r1==0&&r2==0&&r3==0)?"OK":"NG",g_usbOk?"ON":"OFF");
}
void loop(){
  M5.update();
  if(M5.Touch.getCount()>0){
    auto t=M5.Touch.getDetail(0);
    if(t.wasPressed()&&t.y>=350&&t.y<420){
      if(t.x>=40&&t.x<320)g_chorus=!g_chorus;
      else if(t.x>=330&&t.x<440){if(g_chLevel>1)g_chLevel--;}
      else if(t.x>=450&&t.x<560){if(g_chLevel<3)g_chLevel++;}
      else if(t.x>=580&&t.x<860)g_reverb=!g_reverb;
      else if(t.x>=870&&t.x<980){if(g_rvLevel>1)g_rvLevel--;}
      else if(t.x>=990&&t.x<1100){if(g_rvLevel<3)g_rvLevel++;}
    }
    else if(t.wasPressed()&&t.y>=440&&t.y<510&&t.x>=40&&t.x<1240){int i=(t.x-40)/240; if(i>=0&&i<3)g_mode=i; else if(i==3)g_octave=(g_octave==-1)?0:-1; else if(i==4)g_octave=(g_octave==1)?0:1;}
    else if(t.wasPressed()&&t.y>=530&&t.y<625){
      if(t.x>=40&&t.x<300){g_volume=(g_volume>=16)?g_volume-16:0;M5.Speaker.setVolume(g_volume);}
      else if(t.x>=340&&t.x<600){g_volume=(g_volume<=239)?g_volume+16:255;M5.Speaker.setVolume(g_volume);}
      else if(t.x>=640&&t.x<900){if(g_note>24)g_note--;g_carrierHz=440.0f*powf(2.0f,(g_note-69)/12.0f);}
      else if(t.x>=940&&t.x<1200){if(g_note<84)g_note++;g_carrierHz=440.0f*powf(2.0f,(g_note-69)/12.0f);}
    }
  }
  static int idx=0;
  static uint32_t lastDraw=0;
  static float dc_x=0,dc_y=0;
  if(rx_handle){
    size_t bytes_read=0;
    esp_err_t ret=i2s_channel_read(rx_handle,g_micBuf,HOP*sizeof(int16_t),&bytes_read,50);
    if(ret==ESP_OK&&bytes_read==HOP*sizeof(int16_t)){
      for(int i=0;i<HOP;i++){float x=g_micBuf[i];float y=x-dc_x+0.995f*dc_y;dc_x=x;dc_y=y;g_micBuf[i]=(int16_t)y;}
      processHop(g_micBuf,g_outBuf[idx]);
      applyFx(g_outBuf[idx],HOP);
      int32_t peak=0;
      for(int i=0;i<HOP;i++){int32_t v=g_outBuf[idx][i];if(v<0)v=-v;if(v>peak)peak=v;}
      if(peak>g_peakHold)g_peakHold=peak;
      uint32_t ws=millis();
      while(M5.Speaker.isPlaying(0)>=2&&millis()-ws<100)delay(1);
      M5.Speaker.playRaw(g_outBuf[idx],HOP,SR,false,1,0);
      idx=(idx+1)&3;
      g_chunks++;
    } else g_errors++;
  }
  if(millis()-lastDraw>=250){
    // ヘッドホン検出: PI4IOE 0x43 P7=HP_DET, P1=スピーカーアンプ
    {
      uint8_t in = M5.In_I2C.readRegister8(0x43, 0x0F, 400000);
      bool hp = (in & 0x80) != 0;
      uint8_t out = M5.In_I2C.readRegister8(0x43, 0x05, 400000);
      uint8_t want = hp ? (out & ~0x02) : (out | 0x02);
      if (want != out) M5.In_I2C.writeRegister8(0x43, 0x05, want, 400000);
      M5.Display.setTextSize(2);
      M5.Display.setTextColor(TFT_WHITE,TFT_BLACK);
      M5.Display.setCursor(620,55);
      M5.Display.printf("%s   ", hp?"HP ON / SPK OFF":"HP OFF / SPK ON");
    }
    lastDraw=millis();
    int w=(int)(sqrtf((float)g_peakHold/32768.0f)*1100.0f);if(w>1100)w=1100;
    M5.Display.fillRect(40,105,1100,40,TFT_DARKGREY);
    M5.Display.fillRect(40,105,w,40,TFT_GREEN);
    M5.Display.setTextSize(3);
    M5.Display.setTextColor(TFT_WHITE,TFT_BLACK);
    M5.Display.setCursor(40,165);
    M5.Display.printf("PEAK %5d VOL %3d NOTE %d %.1fHz   ",(int)g_peakHold,(int)g_volume,g_note,(double)g_carrierHz);
    M5.Display.setCursor(40,215);
    M5.Display.printf("%s CH %lu ERR %lu   ",MODE_NAMES[g_mode],(unsigned long)g_chunks,(unsigned long)g_errors);
    // FXボタン表示
    for(int i=0;i<2;i++){
      bool on=(i==0)?g_chorus:g_reverb;
      int lvl=(i==0)?g_chLevel:g_rvLevel;
      int x=(i==0)?40:580;
      uint16_t bg=on?TFT_GREEN:TFT_BLACK;
      M5.Display.fillRect(x+2,352,256,66,bg);
      M5.Display.setTextColor(on?TFT_BLACK:TFT_WHITE,bg);
      M5.Display.setTextSize(3);
      M5.Display.setCursor(x+20,372);
      M5.Display.printf("%s %d",i==0?"CHORUS":"REVERB",lvl);
    }
    // プリセットボタン表示
    for(int i=0;i<5;i++){
      int x=40+i*240;
      bool on=(i<3&&i==g_mode)||(i==3&&g_octave==-1)||(i==4&&g_octave==1);
      uint16_t bg=on?TFT_GREEN:TFT_BLACK;
      M5.Display.fillRect(x+2,442,196,66,bg);
      M5.Display.setTextColor(on?TFT_BLACK:TFT_WHITE,bg);
      M5.Display.setTextSize(2);
      M5.Display.setCursor(x+15,465);
      M5.Display.print(MODE_NAMES[i]);
    }
    M5.Display.setTextColor(TFT_WHITE,TFT_BLACK);
    g_peakHold=g_peakHold*3/4;
  }
}
