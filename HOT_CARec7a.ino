#include <ArduinoBLE.h>
#include <DHT.h>

const int DHT_PIN =2;
const int RADAR_OUT_PIN = 3;
const int BUZZER_PIN = 8;
const int CAR_RUNNING_PIN=4; //low= car running
const float HOT_TEMP_C = 30;
//alarm if child is in the car and car is hot
const float COLD_TEMP_C = 20;
//too cold at or be3low this 50F
const unsigned long TEMP_CONFIRM_MS = 30000; //temperature must stay unsafe for 30s to filter gliteches
const unsigned long DISCONNECT_GRACE_MS = 10000; //wait 10s after  phone disconnects before alarm
const unsigned long PRESENCE_HOLD_MS = 15000; //keep child present for 15 s after last detection
const unsigned long SENSOR_INTERVAL_MS = 2000; //DHT22 can only read every 2 s
const unsigned long STATUS_INTERVAL_MS = 1000; //send status to phone every 1s
const unsigned long SILENCE_MS = 120000; //phone silenece lasts 2 minutes
const int BUZZER_FREQ_HZ = 4500; // passive buzzer tone
const unsigned long RSSI_INTERVAL_MS = 500; //check signal strength twice a second
//blutooth adaptive baseline which will larn the normal signal strength in each environmengt
const int BASELINE_MIN_SAMPLES = 20; //20 samples *0.5 s - 10 of learning before it is ready
const float BASELINE_ALPHA= 0.1; // alarm margin is never smaller than this
const float MIN_MARGIN_DB = 10; //alarm margin is never smaller  than this
const float MARGIN_SIGMAS = 3; //margin = 3 times how much the signal normally jumps around
//bluetooth setup and id so the phone app can find this devoces data
BLEService carService("19B10000-E8F2-537E-4F6C-D104768A1214");
//status message sent to the phone for example
//"C=1;T=31.5;A=0;R=0;S=-72;B=-68"
//C= is child present , T= temperature in C, A = alar, on, R =car running
//S= phone signal strength in dN (0 = not  connected ),
//B= alrm threshold learned from the baseline (0=still learning)
BLEStringCharacteristic statusChar("19B10001-E8F2-537E-4F6C-D104768A1214",
                                   BLERead | BLENotify, 48);

// The phone writes 1 here to silence the buzzer.
BLEByteCharacteristic silenceChar("19B10002-E8F2-537E-4F6C-D104768A1214",
                                  BLEWrite);

DHT dht(DHT_PIN, DHT22);
//variable that will change while turned one
float tempC = NAN;
bool childPresent = false;
bool everConnected = false; //has a phone connected at least once
bool alarmOn = false;
bool buzzerHigh = false;
unsigned long lastSeenMs = 0;
bool seenOnce = false;
unsigned long lastConnectedMs =0;
unsigned long lastSensorMs = 0;
unsigned long lastStatusMs = 0;
unsigned long silencedUntilMs =0;
unsigned long unsafeSinceMs=0; //when temperature first went put of the safe range
unsigned long lastRssiMs = 0;
float rssiAvg =0; //smothed signal strength in dbm

bool rssiValid= false;
//baseline normal signal stregth when the parent is with teh car
float baseMean = 0; //average baseline signal in dbm
float baseVar=0; //how much the baseline signal jumps apund varience
int baselineCount = 0; //how manu samples have been learned 
float rssiThreshold = 0;
unsigned long lastBeepToggleMs=0;
//add one signal reading to teh baseline rinnong average and apread
void learnBaseline(int r) {
  if (baselineCount ==0){
    baseMean=r;
    baseVar =0;
  
  }else{
    float diff = r - baseMean;
    baseMean +=BASELINE_ALPHA * diff;
    baseVar = (1-BASELINE_ALPHA)*(baseVar + BASELINE_ALPHA * diff *diff);
  }
  baselineCount++;
  float margin = MARGIN_SIGMAS * sqrt(baseVar);
  if (margin < MIN_MARGIN_DB) margin = MIN_MARGIN_DB;
  if (margin > 20) margin = 20;
  rssiThreshold = baseMean - margin;
  }
  void resetBaseline(){
    baselineCount = 0;
    baseMean= 0;
    baseVar=0;
    rssiThreshold = 0;
  }
  void setup(){
    Serial.begin(115200);
    delay(1000);
    pinMode(RADAR_OUT_PIN, INPUT);
    pinMode(BUZZER_PIN, OUTPUT);
    pinMode(CAR_RUNNING_PIN, INPUT_PULLUP);
    noTone(BUZZER_PIN);
dht.begin();
if (!BLE.begin()){
  Serial.println("BLE failed to start. Check the board and ArduinoBLE library.");
  while (true) {
    //fast beep so you know something is wrong.
    tone(BUZZER_PIN, BUZZER_FREQ_HZ, 100);
    delay(300);

  }
}
BLE.setLocalName("HotCarDetector");
BLE.setAdvertisedService(carService);
carService.addCharacteristic(statusChar);
carService.addCharacteristic(silenceChar);
BLE.addService(carService);
statusChar.writeValue("C=0;T=0;A=0");
BLE.advertise();
Serial.println("Hot car detector ready. look for 'HotCarDeterctor' on your phone.");

}
  void loop(){
    unsigned long now =millis();
    //blouetooth
    BLE.poll();
    BLEDevice central = BLE.central();
    bool connected =central && central.connected();
    if (connected){
      lastConnectedMs = now;
      everConnected = true;
    }
    //car running (switch losed) = driver is with the clild.
    bool carRunning = digitalRead(CAR_RUNNING_PIN)==LOW;
    //signal strength RSSI of the parents phone.
    if (connected && now - lastRssiMs >= RSSI_INTERVAL_MS){
      lastRssiMs = now;
      int r = central.rssi();
      if (r < 0 && r > -127){
        //smoothed signal, so one bad reading doesnt trigger the alarm.
        rssiAvg = rssiValid ? (0.8 * rssiAvg + 0.2*r): r;
        rssiValid = true;
        //learn the baseline:
        //alwayls the car is running (parent is in the car), and 
        // during the first 10s after connecting, if it has not learned yet .
        //once the caris parked and the baseline is ready, it stays frozen.
        bool baselineReady = baselineCount >= BASELINE_MIN_SAMPLES;
        if (carRunning || !baselineReady){
          learnBaseline(r);

        }
      }
    }
    if (!connected ){
      rssiValid = false;
    }
    bool baselineReady = baselineCount >= BASELINE_MIN_SAMPLES;
    bool signalWeak = connected && rssiValid && baselineReady && rssiAvg < rssiThreshold;
    //phoneasked to silence the alarm
    if (silenceChar.written() && silenceChar.value()==1){
      silencedUntilMs = now +SILENCE_MS;
      Serial .println("Alarm silenced from phone for 2 minutes.");

    }
    //child detection (mmWave out pin)
    if (digitalRead(RADAR_OUT_PIN)==HIGH){
      lastSeenMs = now;
      seenOnce = true;
    }
    //stay present for a while after the last detection so breif gaps dont reset it.
    childPresent = seenOnce && (now - lastSeenMs < PRESENCE_HOLD_MS);
    //tempereatureevery 2 second
    if (now -lastSensorMs >= SENSOR_INTERVAL_MS){
      lastSensorMs = now;
      float t = dht.readTemperature(); //celsius
      if (!isnan(t)){
        tempC = t;

      }else {
        Serial.println("DHT22 read failed, keeping last value.");

      }
      }

      //decide if the alarm should be on
      bool parentWalkedAway = everConnected && !connected && (now - lastConnectedMs > DISCONNECT_GRACE_MS);
      bool tooHot = !isnan(tempC) && tempC >= HOT_TEMP_C;
      bool tooCold = !isnan(tempC) && tempC <= COLD_TEMP_C;
      //temperature must stay putside the safe range for TEMP_CONFIRM_MS before alrmig
if (tooHot || tooCold) {                       
    if (unsafeSinceMs == 0) unsafeSinceMs = now;
    }else{
      unsafeSinceMs =0;
    }
    bool tempUnsafe = unsafeSinceMs != 0 && (now - unsafeSinceMs >= TEMP_CONFIRM_MS);
    bool silenced = now < silencedUntilMs;
    //parent leaving = signal getting weal 0r already  disconnected. 
    bool parentLeaving = signalWeak || parentWalkedAway ;

    //alarm if a child is present anf
    //  the parent is leaving only when the car is not running 
    //or the cabin is too hot or too cold always even if the parent is there 
    alarmOn = childPresent && !silenced &&
    ((parentLeaving && !carRunning ) || tempUnsafe);

    if (alarmOn){
      if (now - lastBeepToggleMs >= 500){
        lastBeepToggleMs = now;
        buzzerHigh = !buzzerHigh;
        if (buzzerHigh) tone(BUZZER_PIN, BUZZER_FREQ_HZ);
        else noTone(BUZZER_PIN);

      }
    }else if (buzzerHigh){
      noTone (BUZZER_PIN);
      buzzerHigh= false ;

      }

      //send the status to phone and serial monitor every sencond
      if (now - lastStatusMs >= STATUS_INTERVAL_MS){
        lastStatusMs = now;

        String status = "C=" + String(childPresent ? 1 : 0)+ 
        ";T=" + String (isnan(tempC)?0: tempC, 1) +
         ";A=" + String (alarmOn ? 1:0)+
         ";R="+String(carRunning ? 1: 0) + ";S=" + String(rssiValid ? (int)rssiAvg: 0)+ ";B="+ String(baselineReady?
         (int)rssiThreshold :0);
         if (connected){
          statusChar.writeValue(status);

         }
         Serial.print (status);
         Serial.print(" phone=");
         Serial.print(connected ? "connected":"not connected");
         if(connected){
          if(baselineReady){
            Serial.print("baseline=");
            Serial.print(baseMean,1);
            Serial.print("threshold=");
            Serial.print(rssiThreshold,1);
          }else{
            Serial.print(" [learning baseline ");
            Serial.print(baselineCount);
            Serial.print("/");
            Serial.print(BASELINE_MIN_SAMPLES);
            Serial.print("]");
          
          }
         }
if (carRunning) Serial.print ("[car running]");
if (signalWeak) Serial.print (" [signal weak, paernt leaving]");
if (parentWalkedAway) Serial.print ("[parent walked away]");
if (tooHot) Serial.print ("[too hot]");
if (tooCold) Serial.print ("[too cold]");
if ((tooHot|| tooCold ) && !tempUnsafe) Serial.print("[confirming temp..]");
if (silenced ) Serial.print(" [silenced]");
Serial.println();

      }
    }
 