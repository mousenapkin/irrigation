/* Irrigation Controller. by D.Merrett
 *  AnAddressable Remote unit that does following
 *  - Controls water-valve ( via FET-control)
 *     - As remotely instructed ( Vers 1)
 *     - As remotely programmed (Vers 2 - TBC !!)
 *     - As locally triggered 
 *   - Conctrols and monitors SOlar Battery Charger.
 *   - Maybe later Soil-temp/ moisture?
 *   s
 *  MCU: Ardiuno Nano, Comms:RFM69HW.
 *  

 */
 
#include <SPI.h>
#include <TimeLib.h>
#include <RH_RF69.h>
#include <EEPROM.h>

// PINS....
//ADC
#define PIN_12VOLTS A2 // 
#define PIN_BATTVOLTS A1 // to Batt +V via voltage divider
#define PIN_SOLARVOLTS A0 // to panel via voltage divider

// DIGITAL
#define PIN_12VSW 6 // Hi turns on DC Upconvertor
#define PIN_SolSW 7 // Hi turns on SOlar current to charge batt.
#define PIN_RFM69_RESET 9 // Note this changed from Schematic.

#define PIN_VALVE1 8 // TO FETs for solenoids.. Active High.
#define PIN_VALVE2 3
#define PIN_VALVE3 4
#define PIN_VALVE4 5

#define PIN_BUT0 A6 // BUttons on ADC Chans.
#define PIN_BUT1 A7 // 
#define PIN_SPKR A5



// STATES ************
#define VALVE_ON 1
#define ST_ON 1


// CONSTANTS
// EEPROM ADDRESSES
#define EE_TIMES 0 // Defaults start / period times in minutes / seconds. Each one is 6 bytes.
#define EE_LOG_INT 18 // minutes between log entries. (3  
#define EE_BATT_GOOD_MV 20// May Need to adjust these in ROM?
#define EE_BATT_FULL_MV 22 
#define EE_STATUS 32 // START Address of 'status' structure.

#define STAT_LEN 12 // Need Time (4), 3 x INT16 (6) , Status (1), LogType(1) . =12 bytes 
#define EE_STAT_MAX 10 // How many status logs to remember?

#define EE_EVENT 128 // START Address of events structure.
#define EE_EVTLEN 4 // Probably same as water pump..UNix seconds with MSbit as valve state.

//MASKS..
#define MASK_VALVES 0x0F
#define MASK_SW 0xF0


// TIME
#define TNOV21 1636941425
#define T5YEARS_IN_SECONDS 157788000
#define BUTTMR_COUNT 1000

#define ALL_ON   0xFF
#define ALL_OFF 0x00

#define SCALE_SOLV 16.11 // 11.29V = ADC:703, 9.13V:ADC=631.
#define SCALE_12V 16.11 // 
#define SCALE_BATTV 9.9 // 6.24V = ADC:631 

#define BATT_FULL_MV 6700
#define BATT_GOOD_MV 5700 // Minimum to allow Valves

/* SOme Meas... 
 *  Connect Vsol and Vbatt ..
 *  @6.31V, ADC_SOL = 392, ADC_Batt=637
 *  @3.86V, ADC_SOL=265, ADC_BATT=432
 *  
 */
   
// Structures
// THis gets sent to log.
typedef struct StateStatus {
  int battmV;
  int solmV;
  int V12mV;
  byte st;
};

typedef struct logevt_t {
  time_t t;
  StateStatus st;
  byte type;
};

// MAPPING STATE.st.. 
#define BV_BATT_GOOD 0x80
#define BV_12V_ON 0x40
#define BV_SOLCHRG_ON 0x20
#define BV_BUT0_ON 0x10

// EVENT TYPES for log...
#define EVT_POW 0x00 // Power fail?
#define EVT_BUT 0x01 // Button press?
#define EVT_COM 0x02 // Action via COmms?
#define EVT_ALM 0x03 // Action from Alarm Clock?
#define EVT_LOG 0x04 // Action from logging call.
#define EVT_EE 0x08 // Changed Defaults!

// init EEPROM with times
typedef struct { // 6 bytes
    uint8_t dy;      //bit0=MOnday...b6=sunday.This occupies EEPROM zero address
    uint16_t mnt;    //minutes from midnight.
    uint16_t per; // seconds to stay on for
    uint8_t valves; // bit-mapped.     
} mymode_t; // 6 bytes total 

EEMEM mymode_t eemode = {
    0xff, // WHat days? ff= all days -  
    360, // Which Hour? (minutes since 12am) 6am
    300, // How long turn on? Seconds.. 300 = 5 minutes
    0x02 // Which Valves? 
};
// THis for variable reading. Should be replaced immediately with EEPROM vals.
mymode_t def_mode  = {
    0xff, // WHat days? ff= all days -  
    2, // Which Hour? (minutes since 12am) 6am
    60, // How long turn on? Seconds.. 300 = 5 minutes
    0x05 // Which Valves? ALL ON!! 
};

//#define CL_
// Singleton instance of the radio driver
RH_RF69 rf69; //PIns are normally defined here. Defaults are SS=D10, Int = D2
//https://www.airspayce.com/mikem/arduino/RadioHead/classRH__RF69.html

//RH_RF69 rf69(15, 16); // For RF69 on PJRC breakout board with Teensy 3.1
//RH_RF69 rf69(4, 2); // For MoteinoMEGA https://lowpowerlab.com/shop/moteinomega
//RH_RF69 rf69(8, 7); // Adafruit Feather 32u4

// ********* Globals ***********
//boolean goodcomms=0; // If valid Msgs heard... Its Ok.
StateStatus myst = {-1,-1,-1,0x00};
byte printdebug=0; // for user serial?
//int but_timeout; // count down for sequenced button presses.  Not implemented, since no fancy button functions.
byte eestatcnt; // WHich Status address is next?
//volatile unsigned int but0tmr;
//byte cnt;
unsigned long toff; // ABS mS future turnoff time. Must be set when anything turned on.
uint16_t log_int_min=360; // Auto-Log Interval. READ From EEPROM at Start.
uint32_t log_alarm_sec_abs; // Set this ahead of now() by log_int_min at each auto-log.
uint16_t batt_good_mv = BATT_GOOD_MV;
uint16_t batt_full_mv = BATT_FULL_MV;

// ******** FUnction templates..
void process_msg(char* buf, byte len);
boolean a2d(int ain ){   return (ain>50?true:false);}
boolean checkbatt();
void get_serial();
void initme();
byte   check_radio(byte* abuf);
byte turnonoff(byte wantstate);
void mysetTime(time_t sometime);
void power_check();
void check_alarmclk();
void logevt(byte evt_no);
void check_buts();
void disp_stub_help();
void disp_status();
void disp_log(logevt_t alog);


void setup() 
{
  pinMode(PIN_BUT0,INPUT_PULLUP);
  pinMode(PIN_BUT1,INPUT_PULLUP);
  pinMode(PIN_VALVE1,OUTPUT);
  pinMode(PIN_VALVE2,OUTPUT);
  pinMode(PIN_VALVE3,OUTPUT);
  pinMode(PIN_VALVE4,OUTPUT);
  pinMode(PIN_12VSW,OUTPUT);
  pinMode(PIN_SolSW,OUTPUT);
  pinMode(PIN_RFM69_RESET, OUTPUT);
  pinMode(PIN_SPKR,OUTPUT);
  //pinMode(??,OUTPUT);
  Serial.begin(115200);
  while (!Serial) 
    ;
  Serial.println("Init radio..");

  digitalWrite(PIN_RFM69_RESET, HIGH);
  delay(100);
  digitalWrite(PIN_RFM69_RESET, LOW);
  delay(100);
  
  if (!rf69.init())
    Serial.println("init failed");
  // Defaults after init are ???.0MHz, modulation GFSK_Rb250Fd250, +13dbM (for low power module)
  // No encryption
  Serial.println("setFrequency..");

  if (!rf69.setFrequency(915.0))
    Serial.println("setFrequency failed");

  // If you are using a high power RF69 eg RFM69HW, you *must* set a Tx power with the
  // ishighpowermodule flag set like this:
  rf69.setTxPower(10, true);
  
#if 1
  rf69.setModemConfig(RH_RF69::FSK_Rb2_4Fd4_8);
  rf69.setPreambleLength(3);
  uint8_t syncwords[] = { 0x2d, 0x0B };
  rf69.setSyncWords(syncwords, sizeof(syncwords));
  //rf69.setEncryptionKey((uint8_t*)"thisIsEncryptKey");
#endif
  rf69.setModeRx();
  initme();
}

void loop()
{
  static byte cnt;
  static byte buf[64];
  byte tmpb;
  cnt++;
  delay(500);
  check_buts();
  get_serial();
  
  if ((cnt&0x3f)==0x20) // This Must Run at least every 59 seconds, else could miss Alarm
  {
    //Serial.println("P");
    tmpb=myst.st;
    power_check();
    if (!(myst.st&BV_BATT_GOOD) && (tmpb & BV_BATT_GOOD)) // did it just change?
    {
      turnonoff(0);
      logevt(EVT_POW);
    }
    check_charge();
    check_alarmclk();
  }
  Serial.print(".");
  
  tmpb=check_radio(buf);
  if (tmpb) 
    process_msg(buf,tmpb);  
  
  if ( (toff<(millis())) &&(myst.st&MASK_VALVES))
  {
	Serial.print("-Loop says Turn off!");
    turnonoff(0);
  }
}


void check_charge()
{
  if (myst.battmV>batt_full_mv) // dont over charge
  {
    if (myst.st&BV_SOLCHRG_ON) // Is it charging?
    {
      digitalWrite(PIN_SolSW,0); //Turn Off
      myst.st&=~(BV_SOLCHRG_ON);
    }
    else
    {
      //Serial.print("Mystery OVER CHARGED!"); 
      // SHould Also ALERT VIA RF!!
      logevt(EVT_POW);
    }
  } //Batt not full... So lets Charge it!
  else
  {
    if (!(myst.st&BV_SOLCHRG_ON)) // Is it already charging?
    { // NO...
      if ((myst.solmV-50>myst.battmV)&&(myst.battmV<batt_full_mv-400)) 
      // Is solar voltage 50 mV higher? AND NEEDS CHarge?
        // Yes..turn on
      {
        digitalWrite(PIN_SolSW,1);
        myst.st|=BV_SOLCHRG_ON;
        logevt(EVT_POW);
      } 
    }
  }
}

// Set / check alarm
void check_alarmclk()
{
  // Is it right minute , and right day?
  if (((uint16_t)(60*hour()+minute())==def_mode.mnt)&&(def_mode.dy&(byte)(1<<(weekday()-1))))
  {
    toff=millis()+(1000*(long unsigned int)def_mode.per);

    turnonoff( def_mode.valves);
    logevt(EVT_ALM);
  }
  if (log_alarm_sec_abs< now())
  {
    log_alarm_sec_abs = now() + ((unsigned long)log_int_min *60);
    logevt(EVT_LOG+EVT_ALM);
  }
}

void process_msg(char* buf, byte len)
{
  byte achar = buf[0];
  byte tmpd;

#ifdef DEBUG
  Serial.print("Parse Radio:Len:");
  Serial.print(len,DEC);
  Serial.print(",5 bytes:'");
  Serial.print(achar);    
  Serial.print(buf[1]);    
  Serial.print(buf[2]);    
  Serial.print(buf[3]);    
  Serial.println(buf[4]);
  Serial.print(achar,HEX);    
  Serial.print(" ");      
  Serial.print(buf[1],HEX);    
  Serial.print(" "); 
  Serial.print(buf[2],HEX);    
  Serial.print(" "); 
  Serial.print(buf[3],HEX);    
  Serial.print(" ");   
  Serial.println(buf[4],HEX);
#endif

  switch(achar) // A TIme Stamp??
  {
    case 'T':
      Serial.print("Radio Time cmd.");
      time_t *tmp_t;
      tmp_t=(long unsigned int*)&buf[1];
      if (len<2) // Its a request, not demand..
      {
        Serial.println("Got Time Radio Req");
        *tmp_t=now();
      }
      else // set time based on data.
      {
        Serial.println("Set Time!");
        mysetTime(*tmp_t);
      }
      rf69.send(buf,5);
      rf69.waitPacketSent();
      break;
    case 'w': // write Defaults.
      Serial.println("Got Radio eeprom Write Req");
      update_eeprom();
      rf69.send(buf,1);
      rf69.waitPacketSent();
      break;
    case 't': //Text..
      
      Serial.print("Got Radio Text CMD.");
      if (buf[1]=='?')
      {
        String data = String(now(),DEC)+ String(",B")+ String(myst.battmV,DEC)+ String(",S:")+ String(myst.solmV)+String(",V:")+String(myst.st,BIN);
        data.toCharArray(buf, data.length()+1);
        rf69.send(buf, data.length()+1);
        rf69.waitPacketSent();
        //goodcomms=1;
#ifdef DEBUG        
        Serial.print("Sent:"); 
        Serial.print(data);
        Serial.print(", Len:"); 
        Serial.print(data.length());
        Serial.println(".Ask State");
#endif
}
      if (buf[1]=='s')
      {
        Serial.print("Set State:");
        rf69.send(buf,len);
        rf69.waitPacketSent();
        tmpd=buf[2];
        tmpd=tmpd-'0';
        Serial.println(1<<(tmpd-1),DEC);
        if ((tmpd>0)&&(tmpd<5)) turnonoff(myst.st|(1<<(tmpd-1)));
        toff=millis()+(1000*(long unsigned int)def_mode.per); 
        logevt(EVT_COM);
      }
      if (buf[1]=='c')
      { 
        Serial.print(" Clear State:");
        rf69.send(buf,len);
        rf69.waitPacketSent();
        tmpd=buf[2];
        tmpd=tmpd-'0';
        Serial.println(tmpd);
        if ((tmpd>0)&&(tmpd<5)) turnonoff(myst.st&(~(1<<(tmpd-1))));
        logevt(EVT_COM);
      }
      break;
    case 'b': //binary data !!
      Serial.print("Got Radio Binary CMD.");
      if (buf[1]=='?') // READ ALL ?
      {
        //buf[0]='b';
        unsigned long tmp_t = now();
        memcpy(&buf[1],(char*) &tmp_t ,4); // time
        memcpy(&buf[5],(char*) &def_mode,6);
        memcpy(&buf[11],(char*) &myst,7);
        memcpy(&buf[18],(char*) &batt_good_mv,2);
        memcpy(&buf[20],(char*) &batt_full_mv,2);
        rf69.send(buf,22);
        rf69.waitPacketSent();
//        Serial.println("Read all");
      }
      if (buf[1]=='d') // Set DEfaults? 
      {
//        Serial.println("Set Defaults.");
        memcpy((char*) &def_mode,buf+2,6); // First The Defaults.
        rf69.send(buf,8);
        rf69.waitPacketSent();
        if (len>11) // Its also got batt levels.
        {
          batt_good_mv = buf[8]+buf[9]*256;
          batt_full_mv = buf[10]+buf[11]*256;
          log_int_min =  buf[12]+buf[13]*256;
          // Serial.print("Adjusting Batts");
        }
      }
      
      if (buf[1]=='s') // Set State? 
      {
        myst.st=(myst.st&0x80)+(0x7F&buf[2]); // Radio not permitted to affect Batt state.
        rf69.send(buf,3);
        rf69.waitPacketSent();
//        Serial.println("Set state");
        turnonoff(myst.st);
        toff=millis()+(1000*(long unsigned int)def_mode.per); 
        logevt(EVT_COM);
      }
      if (buf[1]=='l') // Log Read? 
      {
        logevt_t tmpl;
        Serial.println("Get Log");
        for(byte cc=0;cc<EE_STAT_MAX;cc++)
        {
          tmpl =getlog(cc);
          rf69.send((char*)&tmpl,12);
          rf69.waitPacketSent();
        }
      }  
      break;

    default:
      Serial.println("Unknown");
      buf[0]='?';
      buf[1]='?';
      buf[2]=0x0d;
      rf69.send(buf,3);
      rf69.waitPacketSent();

  }
}

void power_check()
{
  myst.battmV=(int)(SCALE_BATTV*(float)analogRead(PIN_BATTVOLTS));
  myst.solmV=(int)(SCALE_SOLV*(float)analogRead(PIN_SOLARVOLTS));
  myst.V12mV=(int)(SCALE_12V*(float)analogRead(PIN_12VOLTS));
  if (myst.battmV>batt_good_mv)
    myst.st|=BV_BATT_GOOD;
  else
    myst.st&=~(BV_BATT_GOOD);
/*    
  Serial.print("Float Batt GOT:");
  Serial.print(SCALE_BATTV*(float)analogRead(PIN_BATTVOLTS));
  Serial.print("ADCS GOT:Bat:");
  Serial.print(analogRead(PIN_BATTVOLTS),DEC);
  Serial.print(",12V:");
  Serial.print(analogRead(PIN_12VOLTS),DEC);
  Serial.print(",SolarV:");
  Serial.println(analogRead(PIN_SOLARVOLTS),DEC);}
*/

}

// update_eeprom puts runtime updates.. maybe each 10 seconds?
void logevt(byte evt_type)
{
  Serial.print("LOG:");
  Serial.println(evt_type,HEX);
  logevt_t somelog;
  somelog.t=now();
  somelog.st=myst;
  somelog.type=evt_type;
  EEPROM.put(EE_STATUS+(eestatcnt*STAT_LEN),somelog);
  eestatcnt++;
  if (eestatcnt>=EE_STAT_MAX) eestatcnt=0;
}

logevt_t getlog(byte logno)
{
  logevt_t somelog;
  EEPROM.get(EE_STATUS+(logno*STAT_LEN),somelog);
  return somelog;
}

// update_eeprom updates mode times 
void update_eeprom()
{
  Serial.println("Update EEPROM!");
  EEPROM.put(0,def_mode);
  
  EEPROM.put(EE_LOG_INT,log_int_min);
  EEPROM.put(EE_BATT_GOOD_MV,batt_good_mv);
  EEPROM.put(EE_BATT_FULL_MV,batt_full_mv);
  logevt(EVT_EE);
}

void initme()
{
  Serial.println("Loading EEPROMDefaults");
  EEPROM.get(0,def_mode);
  EEPROM.get(EE_LOG_INT,log_int_min);
  EEPROM.get(EE_BATT_GOOD_MV , batt_good_mv); 
  EEPROM.get(EE_BATT_FULL_MV , batt_full_mv);
  mysetTime(TNOV21+86400);
}
void get_serial() // we suck pretend HW stuff from user serial..
{
  int tmpc,tmpd;
  //Serial.println("s?");
  if (Serial.available()) // read first char..then string
  {
    tmpc=Serial.read();
    switch (tmpc)
    {
      case '?': 
        disp_stub_help(); // diplsy cmds and status
        break;
      case 'o': // OFF valves..
        tmpd=Serial.parseInt();
        if ((tmpd>4)||(tmpd<1))
        {
          Serial.println("Bad Valve! Need 1..4");
          break;
        }
        Serial.print("Turn off valve:");
        //tmpd&=0x000f;
        tmpd=myst.st& ~(1<<((tmpd&0x07)-1));
        Serial.print(tmpd,BIN);
        Serial.print(",");
        if (turnonoff((byte)tmpd))
          Serial.println("Failed.");
        else
          Serial.println("Success.");
        disp_status();
        break;
      case 's': // set valves..
        tmpd=Serial.parseInt();
        Serial.print("Turn on valve:");
        //tmpd&=0x000f;
        tmpd=myst.st| 1<<((tmpd&0x07)-1);
        Serial.print(tmpd,BIN);
        Serial.print(",");
        if (turnonoff((byte)tmpd))
        {
          Serial.println("Failed.");
          logevt(EVT_COM);
        }
        else
        {
          Serial.println("Success.");
          toff=millis()+(1000*(long unsigned int)def_mode.per); 
          logevt(EVT_COM);
        }
        disp_status();
        break;
      case 'c': // Sol CHarge..
        Serial.println("Toggle on Solar");
        digitalWrite(PIN_SolSW,!(myst.st&BV_SOLCHRG_ON));
        myst.st^=BV_SOLCHRG_ON;
        disp_status();
        logevt(EVT_COM);
        break;
      case 'p': // V12 toggle..
        Serial.println("Toggle 12V Supply");
        digitalWrite(PIN_12VSW,!(myst.st&BV_12V_ON));
        myst.st^=BV_12V_ON;
        disp_status();
        logevt(EVT_COM);
        break;
      case 't': // TX ..
        Serial.println("Transmit Hello");
        static uint8_t data[] = "Hello World!";
        rf69.send(data, 12);
          //tmpd=Serial.parseInt();
        break;
      case 'T': // Show Time..
        Serial.print(year(),DEC);
        Serial.print("/");
        Serial.print(month(),DEC);
        Serial.print("/");
        Serial.print(day(),DEC);
        Serial.print(",");
        Serial.print(hour(),DEC);
        Serial.print(":");
        Serial.print(minute(),DEC);
        Serial.print(":");
        Serial.println(second(),DEC);
        break;
      case 'w': // trigger Log write save
        Serial.print("Stub Save Data to Entry #:");
        Serial.println(eestatcnt,DEC);
        logevt(EVT_LOG);
      case 'l': // trigger Log read
        for(byte cc=0;cc<EE_STAT_MAX;cc++)
          disp_log(getlog(cc));
        break;

      case 'd': // Change Defaults
        tmpc=Serial.read(); // day, minute, Per, valves
        tmpd=Serial.parseInt();
        switch (tmpc)
        {
          case 'd': // day
            if ((tmpd>=0)&&(tmpd<0xff)) def_mode.dy=(byte)(tmpd&0xff);
            break;
          case 'm': // minute
            if ((tmpd>=0)&&(tmpd<1440)) def_mode.mnt=(uint16_t)(tmpd);
            break;
          case 'p': // day
            if (tmpd>=0) def_mode.per=(uint16_t)(tmpd);
            break;
          case 'v': // valves
            if ((tmpd>=0)&&(tmpd<16)) def_mode.valves=(byte)(tmpd);
            break;            
          case 'l': // Log int minutes
            if ((tmpd>=0)&&(tmpd<1440))
            {
              log_int_min=(uint16_t)(tmpd);
              log_alarm_sec_abs = now() + ((long)log_int_min *60);
            }
            break;    
          case 'f': // Batt FUll mV level
            if ((tmpd>=0)&&(tmpd<7500)) batt_full_mv=(uint16_t)(tmpd);
            break;            
          case 'g': // Batt GOOD mV level
            if ((tmpd>=0)&&(tmpd<7500)) batt_good_mv=(uint16_t)(tmpd);
              break;
          default:
            Serial.println("Failed Update!");
            break;
        }
        update_eeprom();
        break;
      default:
        break;
    }
  }
}

void disp_stub_help()  // diplsy cmds and status
{
  Serial.print("? Help\ns<n> set valveon\no<n> set valveoff\nc toggle Solar\nd debug display\nw save log \nt TX helloworld via RFM69");
  Serial.println("\nT Current Time\nd{d|m|p|v<nn>|f<nn>|g<nn>} -Set Defaults: dy,minute-offset,period,valves<0-15>Batt Full, Good");
  disp_status();
}


void check_buts()
{
  boolean but0,but1;
  //unsigned long ton;
  //Serial.println(a2d(analogRead(PIN_BUT0)));
  //Serial.println(a2d(analogRead(PIN_BUT1)));
  but0=a2d(analogRead(PIN_BUT0));
  but1=a2d(analogRead(PIN_BUT1));
  if ((!but0)||(!but1))
  { // debounce..
    delay(10);
    but0=a2d(analogRead(PIN_BUT0));
    but1=a2d(analogRead(PIN_BUT1));
  }
  if (!but0)
  {
    //but0tmr=BUTTMR_COUNT;
    
    //Serial.print("B0");
    if (myst.st&0x0f) // if anything is on, turn EVERYTHING off
      turnonoff(ALL_OFF);
    else
    {
      turnonoff(def_mode.valves);
      toff=millis()+(1000*(long unsigned int)def_mode.per);
      Serial.println(toff-millis(),DEC);//ton=now();
      
    }
    if (but0 )
      myst.st|=(byte)BV_BUT0_ON; 
    else
      myst.st&=~(byte)BV_BUT0_ON;
    beep(1);    // some button pressed!
    logevt(EVT_BUT);
  }
  if (!but1)//!=but1old)
  {
    //Serial.print("B1");
    beep(2);  
    //but1old=but1;
  }
  
}


// Controls 4 valves.. and solar and 12V sw.
byte turnonoff(byte wantstate)
{
  Serial.print("*");
  if (myst.st&BV_BATT_GOOD) // Dont bother if batt is shit.
  {
    digitalWrite(PIN_VALVE1,wantstate&0x01);
    digitalWrite(PIN_VALVE2,wantstate&0x02);
    digitalWrite(PIN_VALVE3,wantstate&0x04);
    digitalWrite(PIN_VALVE4,wantstate&0x08);
    if (wantstate&0x0f)
    {
      digitalWrite(PIN_12VSW,1);
      myst.st|=BV_12V_ON;
    }
    else
    {
      digitalWrite(PIN_12VSW,0);
      myst.st&=~(BV_12V_ON);
    }
    delay(200);
    // Now check volts are all ok..
    power_check();
    if (myst.st&BV_BATT_GOOD)
      myst.st=(myst.st&MASK_SW)+(wantstate&MASK_VALVES);
    else // Something bad... turn ALL off.
    {
      digitalWrite(PIN_VALVE1,0);
      digitalWrite(PIN_VALVE2,0);
      digitalWrite(PIN_VALVE3,0);
      digitalWrite(PIN_VALVE4,0);
      myst.st=(myst.st&0xF0);
    }
    return 0;
  }
  else
    return 1;
}

byte   check_radio(byte* abuf)
{
  byte len=60;
  // Should be a message for us now   
  // uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
  //uint8_t len = sizeof(buf);
  if (rf69.available()) 
  {
    if (rf69.recv(abuf, &len))
    {
      //RH_RF69::printBuffer("request: ", buf, RH_RF69_MAX_MESSAGE_LEN);
      Serial.print("RSSI: ");
      Serial.print(rf69.lastRssi(), DEC);
      Serial.print(",Len:");
      Serial.println(len);
      //rf69.send(abuf, len);
      //process_msg(abuf, len);
      //goodcomms=1;
      
    }
    else len=0;
  }
  else len = 0;
  return len;
}

void disp_status()
{
  Serial.print("Batt:");
  Serial.println(myst.battmV,DEC);
  Serial.print("Solar:");
  Serial.println(myst.solmV,DEC);
  Serial.print("12V:");
  Serial.println(myst.V12mV,DEC);
  Serial.print("State (batt_good?,12Vsw,chargesw,_,4Valves:");
  Serial.println(myst.st,BIN);
  Serial.print("Next Alarm Valves:");
  Serial.print(def_mode.valves,BIN);
  Serial.print("Next Alarm days:");
  Serial.print(def_mode.dy,BIN);
  Serial.print(" at HH:MM ");
  Serial.print(((byte)(def_mode.mnt/60)),DEC); // Hours
  Serial.print(":");
  Serial.println(def_mode.mnt % 60,DEC); // MInutes
  Serial.print("Goes for (sec):");
  Serial.println((def_mode.per),DEC);
  Serial.print("Next Log in:");
  Serial.print(log_alarm_sec_abs-now(),DEC);
  Serial.print("Sec.Log Int(s):");
  Serial.println(log_int_min,DEC);
  Serial.print("Batt Good lev:");
  Serial.print(batt_good_mv,DEC);  
  Serial.print("mV. Batt Full lev:");
  Serial.println(batt_full_mv,DEC);  
}

#define BEEP_PULSE 100 // mS
// Really Basic Beeper
void beep(byte beeptype)
{
  byte cntr;

  cntr=3;
  switch (beeptype)
  {
    case 1:
      cntr=1;
      break;

    case 2:
      cntr=2;
      break;

    case 3:
      cntr=1;
      break;

    case 4:
      cntr=2;
      break;
  }
  for (byte k=0;k<cntr;k++)
  {

    digitalWrite(PIN_SPKR,1);
    delay(BEEP_PULSE); // 
    digitalWrite(PIN_SPKR,0);
  }
  //Serial.print("b");
}

void mysetTime(time_t sometime)
{
  if ((sometime> TNOV21)&&(sometime< T5YEARS_IN_SECONDS + TNOV21))
  {
    setTime(sometime);
    Serial.println("Time was set");
  }
  else
  {
    Serial.print("Cant set to");
    Serial.println(sometime,HEX);
  }
    
}

void disp_log(logevt_t alog)
{
  Serial.print(year(alog.t));
  Serial.print("/");
  Serial.print(month(alog.t));
  Serial.print("/");
  Serial.print(day(alog.t));
  Serial.print(",");
  Serial.print(hour(alog.t));
  Serial.print(":");
  Serial.print(minute(alog.t));
  Serial.print(":");
  Serial.print(second(alog.t));
  Serial.print("-Batt:");
  Serial.print(alog.st.battmV,DEC);
  Serial.print("mV, SolBatt:");
  Serial.print(alog.st.solmV,DEC);
  Serial.print("mv, V12:");
  Serial.print(alog.st.V12mV,DEC);
  Serial.print("mv, ST:");
  Serial.print(alog.st.st,BIN);
  Serial.print(".Type:");
  Serial.println(alog.type,DEC);
}
