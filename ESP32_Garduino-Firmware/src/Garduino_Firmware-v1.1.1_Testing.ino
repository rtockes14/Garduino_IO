#include <Arduino.h>
#include <U8g2lib.h>
#include "uRTCLib.h"
#include <WiFi.h>
#include <WiFiManager.h>
#include "esp_wifi.h"
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include "time.h"
#include "sntp.h"
#include "DHT.h"


#ifdef U8X8_HAVE_HW_SPI
#include <SPI.h>
#endif

// define pins
#define BLUE 17
#define RED 25
#define GREEN 26

#define BUZZER 5

#define Relay_1 33 // Pump
#define Relay_3 14 // Plant 1 
#define Relay_4 27 // Plant 2 

#define CLK 21
#define DT 22
#define SW 13

// -- Testing board --
//#define CLK 25
//#define DT 26
//#define SW 27

#define sensorPin 35
#define sensorPin2 34
#define sensorPin3 16
//#define DHTTYPE DHT22

const int widthOfScreen = 128;
const int heightOfScreen = 64;


/* 
======================================================================================================


  Notes during Programming & TO-DO:

  X --- 1. Add state to remove relays triggering on each loop
  X --- 2. Calibrate wet / dry references and update map function
  X --- 3. Ensure on auto trigger there is a timeout so it doesn't keep watering until sensor catches up.  Must wait at least a day for auto trigger
  4. Add timeout to switch back to Passive state(green led)
  X --- |||||||||||||| Tried this and reverted because readings were too smooth..  5. Average readings to reduce jumpy values
  X --- 6. Incorporate scheduling
  7. Switch for Modes / auto-trigger + Schedule + manual, auto-trigger + manual, Schedule + manual



 ======================================================================================================
*/

 // ------- Wifi Creds --------
// The network name and password live in include/secrets.h, which git ignores
// so they never end up on GitHub. Copy include/secrets.example.h to start one.
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Missing include/secrets.h: copy include/secrets.example.h to include/secrets.h and fill in your Wi-Fi name and password"
#endif
const char* ssid       = WIFI_SSID;
const char* password   = WIFI_PASSWORD;


// If the network above can't be joined, WiFiManager takes over: it tries the
// network last chosen through its setup portal, and if that fails it opens its
// own Wi-Fi network with this name and password. Join it from a phone to pick one.
const char* setupPortalName     = "Garduino";
const char* setupPortalPassword = "swordfish";        // 8+ characters
const unsigned long wifiConnectTimeout = 20000;       // ms to try each network
const int setupPortalTimeout = 180;                   // s before restarting to try again

const char* ntpServer1 = "pool.ntp.org";
const char* ntpServer2 = "time.nist.gov";
const long  gmtOffset_sec = -21600;
const int   daylightOffset_sec = 3600;

const int dry = 595;
const int wet = 239;

const int BED_TIME = 22;
const int WAKE_TIME = 6;

//const char* time_zone = "CET-1CEST,M3.5.0,M10.5.0/3";  // TimeZone rule for Europe/Rome including daylight adjustment rules (optional)

// Oled Setup
U8G2_SSD1309_128X64_NONAME0_F_4W_HW_SPI u8g2(U8G2_R0, /* cs=*/ 15, /* dc=*/ 32, /* reset=*/ 4); 

struct plantNumber
{
  String name;
  int DayNumber;
  int hour;
  int minute;
  int mL;
  long lastWaterDay;    // date of the last watering of any kind (see todayStamp), -1 = never
  int plantState;       // 1. Dry   2. Fair   3. Good   4. Wet
  int lastScheduledSlot;   // minute-of-week of the last scheduled cycle run, -1 = none
  long lastScheduledDay;   // date that cycle ran on
};

const int BOX_HEIGHT = 15;
const int BOX_WIDTH = 62;
int SENSOR1_DRY = 3000;
int SENSOR1_WET = 1000;
int SENSOR2_DRY = 3000;
int SENSOR2_WET = 1000;

unsigned long lastButtonPress = 0;   
int currentStateCLK;
int lastStateCLK;       
int btnState = HIGH;   
int lastbtnState;     
unsigned long lastDebounceTime = 0;
unsigned long debounceDelay = 50;
int diffState = false;

byte k = 0;
// define color mode
int mode = 0;

int selector = 0;
int rotPos = 0;

bool menuState = false;
int startState = 0;
int counter = 42;
int counter2 = 42;
float temperatureVal = 69;            // TODO -- fix this later
bool wateringState = false;
bool manualTrigger = false;
bool running = false;
bool flashing = false;
bool initSetup = false;
bool sleepMode = false;
char buffer[18];

float moisture = 0;
float moisture2 = 0;

unsigned long currentMillis = 0;
unsigned long animationPreviousMillis = 0;
unsigned long readingPreviousMillis = 0;
unsigned long postPreviousMillis = 0;
unsigned long postInfoPreviousMillis = 0;
unsigned long menuPreviousMillis = 0;
unsigned long sleepPreviousMillis = 0;
unsigned long wakePreviousMillis = 0;
unsigned long schedulePreviousMillis = 0;

const int animationDelay = 200;
const int readingDelay = 3000;

// ---------------------------------------------     this pump runs 360mL in 30sec >> ~720mL in 60sec       60sec == 60000, 12mL/sec   || desired mL / 12 == wateringDelay
int wateringDelay1 = 3000;         
int wateringDelay2 = 3000;
const int menuDelay = 20000;
const int sendDataDelay = 5000;
const int sleepDelay = 900000;
const unsigned long scheduleDelay = 30000;       // check the server for schedule changes every 30 seconds
const int FAILSAFE_DEFAULT_ML = 36;              // failsafe amount when a plant has no scheduled amount
const int wakeDelay = 10000;

//String serverName = "https://bluegarden-6f0bc98539d7.herokuapp.com/api/plants";
String serverName = "http://192.168.7.50/api/plants";
//String serverSchedule = "https://bluegarden-6f0bc98539d7.herokuapp.com/api/device_info";
String serverSchedule = "http://192.168.7.50/api/device_info";

String DEVICE_ID = "2341";

String shortName1;
String shortName2;

struct tm timeinfo;

// Temp sensor --- Not being used
//DHT dht(sensorPin3, DHTTYPE);

char DaysoftheWeek[8][5] = {"Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun", "N/A"};
char daysOfTheWeek[8][12] = {"Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday", "N/A"};

plantNumber myPlant1 = {"1:", 7, 0, 0, 0, -1, 3, -1, -1};
plantNumber myPlant2 = {"2:", 7, 0, 0, 0, -1, 3, -1, -1};

bool timeSynced = false;   // true once NTP has given us the real time

// Today's date as one number (year * 1000 + day of year), for "watered today" checks.
// Comparing dates means there's no midnight reset that can be missed.
long todayStamp(void)
{
  return (timeinfo.tm_year + 1900) * 1000L + timeinfo.tm_yday;
}

bool wateredToday(const plantNumber &plant)
{
  return plant.lastWaterDay == todayStamp();
}

// The server numbers days 0 = Monday ... 6 = Sunday; tm_wday uses 0 = Sunday.
int serverWeekday(void)
{
  return (timeinfo.tm_wday + 6) % 7;
}

// Day abbreviation, or "N/A" for "no cycle scheduled" (the server sends 7)
const char* dayAbbrev(int day)
{
  return (day >= 0 && day <= 6) ? DaysoftheWeek[day] : DaysoftheWeek[7];
}

// 'New Piskel-1', 47x47px
const unsigned char epd_bitmap_New_Piskel_1 [] PROGMEM = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 
	0x00, 0x00, 0x40, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x10, 0x00, 0x00, 0x00, 0x04, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0xf0, 0x87, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x00, 0x00, 
	0x88, 0x3f, 0x00, 0x00, 0x00, 0x00, 0x84, 0x20, 0x04, 0x00, 0x00, 0x00, 0xd6, 0x20, 0x00, 0x00, 
	0x00, 0x00, 0x44, 0xf0, 0x10, 0x00, 0x00, 0x00, 0x06, 0xb8, 0x03, 0x00, 0x00, 0x00, 0x02, 0x3c, 
	0x06, 0x00, 0x00, 0x00, 0x0c, 0x37, 0x08, 0x00, 0x00, 0x00, 0xfc, 0x71, 0x08, 0x00, 0x00, 0x00, 
	0x00, 0x70, 0x10, 0x00, 0x00, 0x00, 0x02, 0x70, 0x10, 0x00, 0x00, 0x00, 0x00, 0xf0, 0x10, 0x00, 
	0x00, 0x00, 0x00, 0x30, 0x0f, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 
	0x20, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0x02, 0x30, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xf8, 0xff, 0x5f, 0x00, 
	0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xf0, 0xff, 
	0x0f, 0x00, 0x00, 0x00, 0x10, 0x00, 0x08, 0x00, 0x00, 0x00, 0x10, 0x00, 0x08, 0x00, 0x00, 0x00, 
	0x10, 0x00, 0x08, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 
	0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 
	0x04, 0x00, 0x00, 0x00, 0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 
	0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 0x80, 0x00, 0x01, 0x00, 
	0x00, 0x00, 0x80, 0x00, 0x01, 0x00, 0x00, 0x00, 0x80, 0xff, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};
// 'New Piskel-1', 47x47px
const unsigned char epd_bitmap_New_Piskel_2 [] PROGMEM = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x88, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x04, 0x00, 0x00, 0x00, 0x12, 0x00, 0x08, 0x00, 0x00, 0x00, 0x80, 0x1f, 0x01, 0x00, 0x00, 0x00, 
	0xe0, 0x2c, 0x00, 0x00, 0x00, 0x00, 0x32, 0xa6, 0x00, 0x00, 0x00, 0x00, 0x10, 0x23, 0x00, 0x00, 
	0x00, 0x00, 0x08, 0x31, 0x00, 0x00, 0x00, 0x00, 0x88, 0xf1, 0x10, 0x00, 0x00, 0x00, 0x8c, 0xb8, 
	0x01, 0x00, 0x00, 0x00, 0x84, 0x38, 0x0b, 0x00, 0x00, 0x00, 0x04, 0x3c, 0x06, 0x00, 0x00, 0x00, 
	0x04, 0x36, 0x2c, 0x00, 0x00, 0x00, 0xc4, 0x71, 0x08, 0x00, 0x00, 0x00, 0x3c, 0x70, 0x10, 0x00, 
	0x00, 0x00, 0x02, 0xf0, 0x10, 0x02, 0x00, 0x00, 0x00, 0xb0, 0x1b, 0x00, 0x00, 0x00, 0x00, 0x30, 
	0x0e, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xfa, 0xff, 0x1f, 0x00, 
	0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xf0, 0xff, 
	0x0f, 0x00, 0x00, 0x00, 0x10, 0x00, 0x08, 0x00, 0x00, 0x00, 0x10, 0x00, 0x08, 0x00, 0x00, 0x00, 
	0x10, 0x00, 0x08, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 
	0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 
	0x04, 0x00, 0x00, 0x00, 0x60, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 
	0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 0x80, 0x00, 0x01, 0x00, 
	0x00, 0x00, 0x80, 0x00, 0x01, 0x00, 0x00, 0x00, 0x80, 0xff, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};
// 'New Piskel-1', 47x47px
const unsigned char epd_bitmap_New_Piskel_3 [] PROGMEM = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x24, 0x00, 
	0x00, 0x00, 0x88, 0x0f, 0x00, 0x00, 0x00, 0x00, 0xc0, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x70, 0x93, 
	0x00, 0x00, 0x00, 0x00, 0x18, 0x31, 0x28, 0x00, 0x00, 0x00, 0xc8, 0x30, 0x00, 0x00, 0x00, 0x00, 
	0x46, 0x30, 0x00, 0x00, 0x00, 0x00, 0x22, 0x32, 0x22, 0x00, 0x00, 0x00, 0x32, 0x30, 0x00, 0x00, 
	0x00, 0x00, 0x92, 0xf8, 0x07, 0x00, 0x00, 0x00, 0x02, 0x3c, 0x0c, 0x00, 0x00, 0x00, 0x02, 0x36, 
	0x10, 0x00, 0x00, 0x00, 0x82, 0x33, 0x30, 0x00, 0x00, 0x00, 0xfe, 0x30, 0x20, 0x00, 0x00, 0x00, 
	0x00, 0x30, 0x20, 0x00, 0x00, 0x00, 0x00, 0x30, 0x20, 0x00, 0x00, 0x00, 0x00, 0x30, 0x60, 0x00, 
	0x00, 0x00, 0x00, 0x70, 0x60, 0x00, 0x00, 0x00, 0x00, 0xf0, 0x41, 0x00, 0x00, 0x00, 0x00, 0x30, 
	0x7f, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xf8, 0xff, 0x1f, 0x02, 
	0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xf0, 0xff, 
	0x0f, 0x00, 0x00, 0x00, 0x10, 0x00, 0x08, 0x00, 0x00, 0x00, 0x12, 0x00, 0x08, 0x00, 0x00, 0x00, 
	0x10, 0x00, 0x08, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 
	0x00, 0x00, 0x20, 0x00, 0x44, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 
	0x04, 0x00, 0x00, 0x00, 0x60, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 
	0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 0x80, 0x00, 0x01, 0x00, 
	0x00, 0x00, 0x80, 0x00, 0x01, 0x00, 0x00, 0x00, 0x80, 0xff, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};
  // 'New Piskel-1', 47x47px
const unsigned char epd_bitmap_New_Piskel_4 [] PROGMEM = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x1f, 0x00, 0x00, 0x00, 0x00, 
	0xe0, 0x2c, 0x00, 0x00, 0x00, 0x00, 0x30, 0x26, 0x00, 0x00, 0x00, 0x00, 0x10, 0x23, 0x00, 0x00, 
	0x00, 0x00, 0x08, 0x31, 0x00, 0x00, 0x00, 0x00, 0x88, 0xf1, 0x00, 0x00, 0x00, 0x00, 0x8c, 0xb8, 
	0x01, 0x00, 0x00, 0x00, 0x84, 0x38, 0x03, 0x00, 0x00, 0x00, 0x04, 0x3c, 0x06, 0x00, 0x00, 0x00, 
	0x04, 0x36, 0x0c, 0x00, 0x00, 0x00, 0xc4, 0x71, 0x08, 0x00, 0x00, 0x00, 0x3c, 0x70, 0x10, 0x00, 
	0x00, 0x00, 0x00, 0xf0, 0x10, 0x00, 0x00, 0x00, 0x00, 0xb0, 0x1b, 0x00, 0x00, 0x00, 0x00, 0x30, 
	0x0e, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 
	0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xf8, 0xff, 0x1f, 0x00, 0x00, 0x00, 0xf0, 0xff, 
	0x0f, 0x00, 0x00, 0x00, 0x10, 0x00, 0x08, 0x00, 0x00, 0x00, 0x10, 0x00, 0x08, 0x00, 0x00, 0x00, 
	0x10, 0x00, 0x08, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 
	0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 
	0x04, 0x00, 0x00, 0x00, 0x60, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 
	0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00, 0x02, 0x00, 0x00, 0x00, 0x80, 0x00, 0x01, 0x00, 
	0x00, 0x00, 0x80, 0x00, 0x01, 0x00, 0x00, 0x00, 0x80, 0xff, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

// Array of all bitmaps for convenience. (Total bytes used to store images in PROGMEM = 912)
const int epd_bitmap_allArray_LEN = 4;
const unsigned char* epd_bitmap_allArray[4] = {
	epd_bitmap_New_Piskel_1,
	epd_bitmap_New_Piskel_2,
	epd_bitmap_New_Piskel_3,
  epd_bitmap_New_Piskel_4
};


// =======================================================================================================================================================================================================

//                      SETUP 

// ======================================================================================================================================================================================================= 


void printLocalTime(void)
{
  if(!getLocalTime(&timeinfo)){
    Serial.println("No time available (yet)");
    return;
  }
  timeSynced = true;
  Serial.println(&timeinfo, "%H:%M \n");
}

// Callback function (get's called when time adjusts via NTP)
void timeavailable(struct timeval *t)
{
  //Serial.println("Got time adjustment from NTP!");
  printLocalTime();
}

void animation(byte k)
  {    
    u8g2.setDrawColor(1);
    
      if(selector == 1 && menuState == false)
      {
        u8g2.drawXBMP(3, 1, 47 , 47, epd_bitmap_allArray[k]);
        u8g2.drawXBMP(67, 1, 47 , 47, epd_bitmap_allArray[3]);
      }
      else if(selector == 2 && menuState == false)
      {
        u8g2.drawXBMP(3, 1, 47 , 47, epd_bitmap_allArray[3]);
        u8g2.drawXBMP(67, 1, 47 , 47, epd_bitmap_allArray[k]);
      }
      else if(menuState == false)
      {
        u8g2.drawXBMP(3, 1, 47 , 47, epd_bitmap_allArray[3]);
        u8g2.drawXBMP(67, 1, 47 , 47, epd_bitmap_allArray[3]);
      }
      else if(menuState == true && startState == 0)
      {
        u8g2.drawXBMP(3, 1, 47 , 47, epd_bitmap_allArray[3]);
      }
      else
      {
        u8g2.drawXBMP(3, 1, 47 , 47, epd_bitmap_allArray[k]);
      }
  }

void colorSelect(char color)
{
  switch (color) {
    case 'r':
      analogWrite(RED, 0);
      analogWrite(GREEN, 255);
      analogWrite(BLUE, 255);
      break;
    case 'g':
      analogWrite(RED, 255);
      analogWrite(GREEN, 0);
      analogWrite(BLUE, 255);
      break;
    case 'b':
      analogWrite(RED, 255);
      analogWrite(GREEN, 255);
      analogWrite(BLUE, 0);
      break;
    case 'w':
      analogWrite(RED, 0);
      analogWrite(GREEN, 0);
      analogWrite(BLUE, 0);
      break;
    case 'o':
      analogWrite(RED, 255);
      analogWrite(GREEN, 255);
      analogWrite(BLUE, 255);
      break;
    default :
      analogWrite(RED, 255);
      analogWrite(GREEN, 255);
      analogWrite(BLUE, 255);
  }
}

void u8g2_prepare(void)
{
  u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.setFontRefHeightExtendedText();
  u8g2.setDrawColor(1);
  u8g2.setFontPosTop();
  u8g2.setFontDirection(0);
}

void buzz()
{
  digitalWrite(BUZZER, HIGH);
  delay(350);
  digitalWrite(BUZZER, LOW);
}

void update() 
{
 	// Read the current state of CLK
	currentStateCLK = digitalRead(CLK);

  // If there is a minimal movement of 1 step
  if ((currentStateCLK != lastStateCLK) && (currentStateCLK == 1)) {
    
    if (digitalRead(DT) != currentStateCLK) {      // If Pin B is HIGH
      Serial.println("Right");             // Print on screen
      rotPos++;
    } else {
      Serial.println("Left");            // Print on screen
      rotPos--;
    }
    
    Serial.print("Direction: ");
		Serial.print(rotPos);
		Serial.print(" | Counter: ");
		Serial.println(rotPos);
  }
  
  lastStateCLK = currentStateCLK;  
}

void calibrateSensorsDry(void)
{
  int avgdSensor1Readings[15];
  int avgdSensor2Readings[15];
  int sumOfSensor1Readings = 0;
  int sumOfSensor2Readings = 0;
  bool calibrationRecorded = false;

  // Tell user to place both soil moisture sensors in a pot with Bone-Dry soil
  printFramedCenteredText(3, 10, 6, 5000, "PLEASE PLACE BOTH", "SENSORS IN A POT", "WITH BONE DRY SOIL"); 
  
  // Prompt user to click button when ready
  u8g2.clearBuffer();
  u8g2_prepare();
  u8g2.setFontMode(2);
  u8g2.setDrawColor(1);
  u8g2.drawRFrame(1, 1, 126, 62, 3);
  u8g2.drawRBox(28, 32, 69, 13, 3);
  u8g2.setFontMode(2);
  u8g2.setDrawColor(2);
  u8g2.drawStr(54, 20, "DRY");
  u8g2.drawStr(36, 34, "CALIBRATE");
  
  u8g2.sendBuffer();
  delay(1000);

  while(calibrationRecorded == false)
  {
    int reading = digitalRead(SW);
    
    btnState = reading;

    if(btnState == LOW)
    {
      Serial.println("Button Pressed");
      calibrationRecorded = true;
      delay(300);
    }
  }
  
  printFramedCenteredText(2, 10, 6, 3000, "CALIBRATING", "SENSORS", ""); 

  for (int i = 0; i < 15; i++)
  {
    avgdSensor1Readings[i] = analogRead(sensorPin); 
    avgdSensor2Readings[i] = analogRead(sensorPin2); 
    sumOfSensor1Readings += avgdSensor1Readings[i];
    sumOfSensor2Readings += avgdSensor2Readings[i];
    delay(20);
  }
  SENSOR1_DRY = sumOfSensor1Readings / 15;
  SENSOR2_DRY = sumOfSensor2Readings / 15;

  Serial.print("Sensor 1 Dry: ");
  Serial.print(SENSOR1_DRY);
  Serial.print("   //////   ");
  Serial.print("Sensor 2 Dry: ");
  Serial.println(SENSOR2_DRY);
  delay(2000);
}



void calibrateSensorsWet(void)
{
  int avgdSensor1Readings[15];
  int avgdSensor2Readings[15];
  int sumOfSensor1Readings = 0;
  int sumOfSensor2Readings = 0;
  bool calibrationRecorded = false;

  // Tell user to thoroughly water the pot until the soil is fully saturated
  printFramedCenteredText(3, 10, 6, 5000, "NOW THOROUGHLY", "WATER SOIL UNTIL", "FULLY SATURATED"); 
  // Prompt user to click button when ready
  u8g2.clearBuffer();
  u8g2_prepare();
  u8g2.setFontMode(2);
  u8g2.setDrawColor(1);
  u8g2.drawRFrame(1, 1, 126, 62, 3);
  u8g2.drawRBox(28, 32, 69, 13, 3);
  u8g2.setFontMode(2);
  u8g2.setDrawColor(2);
  u8g2.drawStr(54, 20, "WET");
  u8g2.drawStr(36, 34, "CALIBRATE");
  
  u8g2.sendBuffer();
  delay(1000);

  while(calibrationRecorded == false)
  {
    int reading = digitalRead(SW);
    
    btnState = reading;

    if(btnState == LOW)
    {
      Serial.println("Button Pressed");
      calibrationRecorded = true;
      delay(300);
    }
  }
  
  printFramedCenteredText(2, 10, 6, 3000, "CALIBRATING", "SENSORS", ""); 

  for (int i = 0; i < 15; i++)
  {
    avgdSensor1Readings[i] = analogRead(sensorPin); 
    avgdSensor2Readings[i] = analogRead(sensorPin2); 
    sumOfSensor1Readings += avgdSensor1Readings[i];
    sumOfSensor2Readings += avgdSensor2Readings[i];
    delay(20);
  }
  
  SENSOR1_WET = sumOfSensor1Readings / 15;
  SENSOR2_WET = sumOfSensor2Readings / 15;

  Serial.print("Sensor 1 Wet: ");
  Serial.print(SENSOR1_WET);
  Serial.print("   //////   ");
  Serial.print("Sensor 2 Wet: ");
  Serial.println(SENSOR2_WET);
  delay(2000);
}


void printFramedCenteredText(int numberOfLines, int heightOfFont, int widthOfFont, int lengthOfDelay, String string1, String string2, String string3)
{
  int length1 = strlen(string1.c_str());
  int length2 = strlen(string2.c_str());
  int length3 = strlen(string3.c_str());

  u8g2.clearBuffer();
  u8g2_prepare();
  u8g2.setFontMode(2);
  u8g2.setDrawColor(1);
  u8g2.drawRFrame(1, 1, 126, 62, 3);

  if (numberOfLines == 1){
    u8g2.drawStr(((widthOfScreen / 2) - ((widthOfFont * length1) / 2)), (heightOfScreen / 2) - (heightOfFont / 2), string1.c_str());
  } else if (numberOfLines == 2){
    u8g2.drawStr(((widthOfScreen / 2) - ((widthOfFont * length1) / 2)), (heightOfScreen / 2) - 10, string1.c_str());
    u8g2.drawStr(((widthOfScreen / 2) - ((widthOfFont * length2) / 2)), (heightOfScreen / 2) + 2, string2.c_str());
  } else{
    u8g2.drawStr(((widthOfScreen / 2) - ((widthOfFont * length1) / 2)), (heightOfScreen / 2) - 17, string1.c_str());
    u8g2.drawStr(((widthOfScreen / 2) - ((widthOfFont * length2) / 2)), (heightOfScreen / 2) - (heightOfFont / 2), string2.c_str());
    u8g2.drawStr(((widthOfScreen / 2) - ((widthOfFont * length3) / 2)), (heightOfScreen / 2) + 7, string3.c_str());
  }
  
  delay(500);
  u8g2.sendBuffer();
  delay(lengthOfDelay);
}

void u8g2_lastWater(void)
{
  u8g2_prepare();
  if(menuState == 0)
  {
    u8g2.setFontMode(1);
    u8g2.setDrawColor(1);
    u8g2.drawStr(41, 5, dayAbbrev(myPlant1.DayNumber));
    u8g2.drawStr(103, 5, dayAbbrev(myPlant2.DayNumber));
  }
  else if(menuState == 1)
  {
    if(selector == 1)
    {
    u8g2.setFontMode(1);
    u8g2.setDrawColor(1);
    u8g2.drawStr(92, 5, dayAbbrev(myPlant1.DayNumber));
    }
    else if(selector == 2)
    {
      u8g2.setFontMode(1);
      u8g2.setDrawColor(1);
      u8g2.drawStr(92, 5, dayAbbrev(myPlant2.DayNumber));
    }
  }
}

void waterStart(char plant)
{
  buzz();
  Serial.println("Running cycle\n");
  
  switch(plant)
  {
    case '1':
    // Low is active
    digitalWrite(Relay_1, LOW);
    //digitalWrite(Relay_2, HIGH);
    digitalWrite(Relay_3, HIGH);
    digitalWrite(Relay_4, LOW);
    Serial.println("Watering Ivy\n");
    Serial.println(wateringDelay1);
    delay(wateringDelay1);
    running = false;
    wateringState = false;
    myPlant1.lastWaterDay = todayStamp();
    break;
  case '2':
  
    digitalWrite(Relay_1, LOW);
    //digitalWrite(Relay_2, HIGH);
    digitalWrite(Relay_3, LOW);
    digitalWrite(Relay_4, HIGH);
    Serial.println("Watering Azalea\n");
    Serial.println(wateringDelay2);
    delay(wateringDelay2);
    running = false;
    wateringState = false;
    myPlant2.lastWaterDay = todayStamp();
    break;
  
  default: 
    digitalWrite(Relay_1, HIGH);
    //digitalWrite(Relay_2, HIGH);
    digitalWrite(Relay_3, HIGH);
    digitalWrite(Relay_4, HIGH);
    Serial.print("Something aint working\n");
    Serial.println(plant);
    Serial.println(wateringState);
  } 
}

void waterEnd(void)
{
  digitalWrite(Relay_1, HIGH);
  //digitalWrite(Relay_2, HIGH);
  digitalWrite(Relay_3, HIGH);
  digitalWrite(Relay_4, HIGH);
  startState = 0;
}

// Run a plant's scheduled cycle when its day, hour and minute come round.
// Each cycle runs once (remembered by its minute of the week and the date),
// so a plant can have several cycles a day but no cycle can run twice.
void checkScheduledCycle(plantNumber &plant, int plantNum)
{
  int today = serverWeekday();
  if (plant.DayNumber != today || plant.hour != timeinfo.tm_hour ||
      plant.minute != timeinfo.tm_min || plant.mL <= 0)
  {
    return;
  }

  int slot = today * 1440 + plant.hour * 60 + plant.minute;
  if (plant.lastScheduledSlot == slot && plant.lastScheduledDay == todayStamp())
  {
    return;   // already ran this cycle
  }
  plant.lastScheduledSlot = slot;
  plant.lastScheduledDay = todayStamp();

  Serial.printf("Scheduled cycle for plant %d\n", plantNum);
  startCycleActive(counter, counter2, k, plantNum);
}

void checkSchedule()
{
  if (!timeSynced)
  {
    return;
  }
  checkScheduledCycle(myPlant1, 1);
  checkScheduledCycle(myPlant2, 2);
}

// Failsafe watering when the soil reads dry. It only runs on a day the plant
// hasn't been watered at all (scheduled, manual or an earlier failsafe run),
// so it runs at most once a day and a bad sensor can't keep the pump going.
void checkPlantState(void)
{
  if (!timeSynced)
  {
    return;
  }
  if (myPlant1.plantState == 1 && !wateredToday(myPlant1))
  {
    Serial.println("Plant 1 reads dry - failsafe watering");
    startCycleActive(counter, counter2, k, 1);
  }
  if (myPlant2.plantState == 1 && !wateredToday(myPlant2))
  {
    Serial.println("Plant 2 reads dry - failsafe watering");
    startCycleActive(counter, counter2, k, 2);
  }
}

void determineMoisture(int moisture, int moisture2)
{
  if(moisture > 80)
  {
    myPlant1.plantState = 4;
  }
  else if(moisture < 35)
  {
    myPlant1.plantState = 1;
    
  }
  else if(moisture >= 35 && moisture <= 60)
  {
    myPlant1.plantState = 2;
  }
  else
  {
    myPlant1.plantState = 3;
  }
  
  if(moisture2 > 80)
  {
    myPlant2.plantState = 4;
  }
  else if(moisture2 < 35)
  {
    myPlant2.plantState = 1;
  }
  else if(moisture2 >= 35 && moisture2 <= 60)
  {
    myPlant2.plantState = 2;
  }
  else
  {
    myPlant2.plantState = 3;
  }
}

int determineWateringDelay(int mL)
{
  // ------ this pump runs 360mL in 30sec >> ~720mL in 60sec   ||   60sec == 60000, 12mL/sec   ||   (desired mL / 12) * 1000== wateringDelay
  return (long)mL * 1000 / 12;
}

void checkMenu(void)
{
  if(rotPos == 2 && menuState == false)
  {
    selector++;
  }
  else if(rotPos == 0 && menuState == false)
  {
    selector--;
  }
  else if(rotPos == 2 && menuState == true)
  {
    startState++;
    if(startState > 1)
    {
      startState = 0;
    }
  }
  else if(rotPos == 0 && menuState == true)
  {
    menuState = 0;
  }
  else if(diffState == true && menuState == true && startState == 1)
  {
    startState = 2;
    delay(200);
  }

  else if((diffState == true && selector == 1) || (diffState == true && selector == 2))
  {
    if(menuState == true)
    {
      menuState = 0;
    }
    else
    {
      menuState = 1;
    }
    delay(200);
  }

  if(selector > 3)
    {
      selector = 1;
      Serial.println("Selector reset");
    }
  else if(selector < 0)
  {
    selector = 0;
  }

  rotPos = 1;
}

void multibox(void) 
{
  u8g2_prepare();
  animation(k);
  colorSelect('g');
  u8g2.drawRFrame(1, 1, 62, 62, 3);
  u8g2.drawRFrame(65, 1, 62, 62, 3);

  char plant1Schedule[15];
  char plant2Schedule[15];
  //u8g2.setDrawColor(2);

  if(myPlant1.minute < 10)
  {
    sprintf(plant1Schedule, "%d:0%d", myPlant1.hour, myPlant1.minute);
  }
  else
  {
    sprintf(plant1Schedule, "%d:%d", myPlant1.hour, myPlant1.minute);
  }

  if(myPlant2.minute < 10)
  {
    sprintf(plant2Schedule, "%d:0%d", myPlant2.hour, myPlant2.minute);
  }
  else
  {
    sprintf(plant2Schedule, "%d:%d", myPlant2.hour, myPlant2.minute);
  }

    u8g2.drawStr(30, 16, plant1Schedule);
    u8g2.drawStr(93, 16, plant2Schedule);

  if (selector == 1)
  {
    u8g2.drawRBox(1, 48, BOX_WIDTH, BOX_HEIGHT, 3);
    u8g2.drawRFrame(65, 48, BOX_WIDTH, BOX_HEIGHT, 3);
  }
  else if(selector == 2)
  {
    u8g2.drawRFrame(1, 48, BOX_WIDTH, BOX_HEIGHT, 3);
    u8g2.drawRBox(65, 48, BOX_WIDTH, BOX_HEIGHT, 3);
  }
  else
  {
    u8g2.drawRFrame(1, 48, BOX_WIDTH, BOX_HEIGHT, 3);
    u8g2.drawRFrame(65, 48, BOX_WIDTH, BOX_HEIGHT, 3);
  }

  if(myPlant1.plantState == 1)
    {
      u8g2.drawStr(35, 35, "DRY");
    }
    else if(myPlant1.plantState == 2)
    {
      u8g2.drawStr(34, 35, "FAIR");
    }
    else if(myPlant1.plantState == 4)
    {
      u8g2.drawStr(35, 35, "WET");
    }
    else
    {
      u8g2.drawStr(32, 35, "GOOD");
    }

    if(myPlant2.plantState == 1)
    {
      u8g2.drawStr(98, 35, "DRY");
    }
    else if(myPlant2.plantState == 2)
    {
      u8g2.drawStr(97, 35, "FAIR");
    }
    else if(myPlant2.plantState == 4)
    {
      u8g2.drawStr(98, 35, "WET");
    }
    else
    {
      u8g2.drawStr(95, 35, "GOOD");
    }

  u8g2.setFontMode(2);
  u8g2.setDrawColor(2);
  u8g2.drawStr(4, 50, shortName1.c_str());    // Full name might not fit in the small box
  u8g2.drawStr(68, 50, shortName2.c_str());

  u8g2_lastWater();
}

void singleBoxBig(int counter, byte k)
{

  int hour = timeinfo.tm_hour;
  int minutes = timeinfo.tm_min;
  //int day = timeinfo.tm_wday;
  const char* wday = dayAbbrev(serverWeekday());
  char mL_string1[5]; 
  char mL_string2[5];

  itoa(myPlant1.mL, mL_string1, 10);
  itoa(myPlant2.mL, mL_string2, 10);

  u8g2_prepare();
  animation(k);
  u8g2.drawRFrame(1, 1, 126, 62, 3);
  u8g2.drawRBox(1, 48, 126, BOX_HEIGHT, 3);
  if(minutes < 10)
  {
    sprintf(buffer, "%s %d:0%d", wday, hour, minutes);
  }
  else
  {
    sprintf(buffer, "%s %d:%d", wday, hour, minutes);
  }

  if(selector == 1)
  {
    u8g2.setFontMode(2);
    u8g2.setDrawColor(2);
    u8g2.drawStr(4, 50, shortName1.c_str());
    u8g2.drawStr(69, 50, buffer);

    if(myPlant1.plantState == 1)
    {
      u8g2.drawStr(84, 25, "DRY");
    }
    else if(myPlant1.plantState == 2)
    {
      u8g2.drawStr(84, 25, "FAIR");
    }
    else if(myPlant1.plantState == 4)
    {
      u8g2.drawStr(84, 25, "WET");
    }
    else
    {
      u8g2.drawStr(81, 25, "GOOD");
    }

    u8g2.setFont(u8g2_font_fub20_tr);
    u8g2.setFontMode(1);
    u8g2.setDrawColor(1);
    u8g2.drawStr(28, 25, mL_string1);
    u8g2.setFont(u8g2_font_profont11_mf);
    u8g2.setFontMode(1);
    u8g2.setDrawColor(1);
    if (myPlant1.mL < 100)
    {
      u8g2.drawStr(60, 36, "mL");
    }
    else
    {
      u8g2.drawStr(80, 36, "mL");
    }
    u8g2_lastWater();
    u8g2.drawFrame(114, 4, 10, 42);
    
  }
  else if(selector == 2)
  {
    u8g2.setFontMode(2);
    u8g2.setDrawColor(2);
    u8g2.drawStr(4, 50, shortName2.c_str());
    u8g2.drawStr(69, 50, buffer);

    if(myPlant2.plantState == 1)
    {
      u8g2.drawStr(84, 25, "DRY");
    }
    else if(myPlant2.plantState == 2)
    {
      u8g2.drawStr(84, 25, "FAIR");
    }
    else if(myPlant2.plantState == 4)
    {
      u8g2.drawStr(81, 25, "WET");
    }
    else
    {
      u8g2.drawStr(81, 25, "GOOD");
    }

    u8g2.setFont(u8g2_font_fub20_tr);
    u8g2.setFontMode(1);
    u8g2.setDrawColor(1);
    u8g2.drawStr(28, 25, mL_string2);
    u8g2.setFont(u8g2_font_profont11_mf);
    u8g2.setFontMode(1);
    u8g2.setDrawColor(1);
    if (myPlant2.mL < 100)
    {
      u8g2.drawStr(60, 36, "mL");
    }
    else
    {
      u8g2.drawStr(80, 36, "mL");
    }
    u8g2_lastWater();
    u8g2.drawFrame(114, 4, 10, 42);
  }
}

float readSensor() 
{
  float Plantval = analogRead(sensorPin);	// Read the analog value form sensor
	return Plantval;							// Return analog moisture value
}

float readSensor2() 
{
	float Plantval2 = analogRead(sensorPin2);	// Read the analog value form sensor
	return Plantval2;							// Return analog moisture value
}

int conformSensor1Readings(int sensorReading)
{
  if (sensorReading < SENSOR1_WET)
  {
    sensorReading = SENSOR1_WET;
  }
  if (sensorReading > SENSOR1_DRY)
  {
    sensorReading = SENSOR1_DRY;
  }
  return sensorReading;
}


int conformSensor2Readings(int sensorReading)
{
  if (sensorReading < SENSOR2_WET)
  {
    sensorReading = SENSOR2_WET;
  }
  if (sensorReading > SENSOR2_DRY)
  {
    sensorReading = SENSOR2_DRY;
  }
  return sensorReading;
}


void startCyclePassive(int counter, int counter2)
{
  u8g2_prepare();

    u8g2.drawRFrame(40, 4, 45, 12, 3);
    if(selector == 1)
    {
      u8g2.drawBox(114, 46 - counter, 9, counter);
    }
    else
    {
      u8g2.drawBox(114, 46 - counter2, 9, counter2);
    }
    u8g2.setFontMode(2);
    u8g2.setDrawColor(2);
    u8g2.drawStr(47, 6, "START");
}

void startCycleReady(int counter, int counter2)
{
    u8g2_prepare();
    u8g2.drawRBox(40, 4, 45, 12, 3);
    if(selector == 1)
    {
      u8g2.drawBox(114, 46 - counter, 9, counter);
    }
    else
    {
      u8g2.drawBox(114, 46 - counter2, 9, counter2);
    }

    u8g2.setFontMode(2);
    u8g2.setDrawColor(2);
    u8g2.drawStr(47, 6, "START");
    colorSelect('r');
}

bool startCycleActive(int counter, int counter2, byte k, int selector)
{

  u8g2_prepare();
  //animation(k);
  u8g2.drawRBox(40, 4, 45, 12, 3);
  u8g2.setFontMode(2);
  u8g2.setDrawColor(2);
  u8g2.drawStr(45, 6, "ACTIVE");

  if(selector == 1)
  {
    Serial.print("Selector: ");
    Serial.println(selector);
    u8g2.drawBox(114, 46 - counter, 9, counter);
    manualTrigger = true;
    running = true;
    colorSelect('b');
    wateringState = true;
    u8g2.sendBuffer();
    waterStart('1'); 
    waterEnd();
  }
  if(selector == 2)
  {
    Serial.print("Selector: ");
    Serial.print(selector);
    u8g2.drawBox(114, 46 - counter2, 9, counter);
    manualTrigger = true;
    running = true;
    colorSelect('b');
    wateringState = true;
    u8g2.sendBuffer();
    waterStart('2');
    waterEnd();
  }
  return true;
}

void menuStateReturn(void)
{
  if(currentMillis - menuPreviousMillis >= menuDelay) {
    
  menuPreviousMillis = currentMillis;
  menuState = false;
  }
}

// Copy one plant's next cycle from the server's reply. "Plant1" and "Plant2"
// always map to myPlant1 and myPlant2, whatever the plants are called.
void applySchedule(plantNumber &plant, int &wateringDelay, JsonVariantConst info)
{
  if (info["Plant_name"].is<const char*>())
  {
    plant.name = info["Plant_name"].as<const char*>();
  }
  plant.DayNumber = info["Day"].isNull() ? 7 : info["Day"].as<int>();
  plant.hour = info["Hour"].as<int>();
  plant.minute = info["Minute"].as<int>();
  plant.mL = info["Amount"].as<int>();
  // The failsafe uses the scheduled amount, or a small default if there is none
  wateringDelay = determineWateringDelay(plant.mL > 0 ? plant.mL : FAILSAFE_DEFAULT_ML);

  Serial.printf("%s: day %d at %d:%02d, %d mL\n", plant.name.c_str(), plant.DayNumber, plant.hour, plant.minute, plant.mL);
}

void retrieveSchedule(void)
{
  if (WiFi.status() != WL_CONNECTED)
  {
    return;
  }

  HTTPClient http;
  http.setConnectTimeout(3000);
  http.setTimeout(3000);
  http.begin(serverSchedule);
  http.addHeader("Content-Type", "application/json");

  JsonDocument request;
  request["device_id"] = DEVICE_ID;
  String requestBody;
  serializeJson(request, requestBody);

  int httpResponseCode = http.POST(requestBody);

  if (httpResponseCode == 200)
  {
    JsonDocument reply;
    DeserializationError err = deserializeJson(reply, http.getString());

    if (err || reply["Plant1"].isNull() || reply["Plant2"].isNull())
    {
      // Keep the current schedule rather than replacing it with zeros
      Serial.print("Schedule reply not understood, keeping current schedule: ");
      Serial.println(err.c_str());
    }
    else
    {
      applySchedule(myPlant1, wateringDelay1, reply["Plant1"]);
      applySchedule(myPlant2, wateringDelay2, reply["Plant2"]);
    }
  }
  else
  {
    Serial.print("Error code 2: ");
    Serial.println(httpResponseCode);
  }
  http.end();

  shortName1 = myPlant1.name.substring(0, 9);
  shortName2 = myPlant2.name.substring(0, 9);
}

void postData(void)
{
   //if(currentMillis - postPreviousMillis >= 900000 || initSetup == false) {           //300000 for every 5 min      
   if(currentMillis - postPreviousMillis >= 900000) {           //300000 for every 5 min      
    postPreviousMillis = currentMillis;
    colorSelect('r');
    HTTPClient http;

    String serverPath = serverName; 
    
    // Your Domain name with URL path or IP address with path
    http.begin(serverPath.c_str());
    http.addHeader("Content-Type", "application/json");
    
    // If you need Node-RED/server authentication, insert user and password below
    //http.setAuthorization("REPLACE_WITH_SERVER_USERNAME", "REPLACE_WITH_SERVER_PASSWORD");
    StaticJsonDocument<200> doc;
    // Add values in the document
    if(myPlant1.name != "N/A")
    {
      // TODO -- FIX temp value reading
      temperatureVal = 69;
      doc["user_id"] = 5;
      doc["temperature"] = temperatureVal;
      doc["plant1_name"] = myPlant1.name;
      doc["plant1_moisture"] = moisture;
      doc["plant2_name"] = myPlant2.name;
      doc["plant2_moisture"] = moisture2;
      
      String requestBody;
      serializeJson(doc, requestBody);
      
      int httpResponseCode = http.POST(requestBody);

      if (httpResponseCode>0) {
        Serial.print("HTTP Response code: ");
        Serial.println(httpResponseCode);
        String payload = http.getString();
        Serial.println(payload);
      }
      else {
        Serial.print("Error code 1: ");
        Serial.println(httpResponseCode);
      }
    }
    // Free resources
    http.end();

    colorSelect('o');
  }
}

void sleep()
{
  // turn off display 
  u8g2.setPowerSave(true);

  sleepMode = true;

  // turn off led
  colorSelect('o');
}

void wakeup()
{
  // turn on display
  u8g2.setPowerSave(false);

  sleepMode = false;

  // turn on green led 
  colorSelect('g');
}

void sleepWakeTimer()
{
  int hour = timeinfo.tm_hour;
  int minute = timeinfo.tm_min;

  // check if display is currently sleeping
  if (sleepMode)
  {
    // if it is.. check how long it has been sleeping for ||  if it's been long enough, wake it up to flash details
    if(currentMillis - sleepPreviousMillis >= sleepDelay) 
    {
      sleepPreviousMillis = currentMillis;
      wakeup();
    }
  }

  // check if time is after 10pm and before 6:30am && it has been on for at least 10 seconds
  if ((!sleepMode && hour >= BED_TIME) || (!sleepMode && hour <= WAKE_TIME))
  {
    if(currentMillis - wakePreviousMillis >= wakeDelay)
    {
      wakePreviousMillis = currentMillis;
      // put display in sleepmode
      sleep();
    }
  }
}


// Three centred lines in a frame, drawn straight away (for status updates)
void drawStatusScreen(String line1, String line2, String line3)
{
  const int maxChars = 20;   // what fits across the screen
  line1 = line1.substring(0, maxChars);
  line2 = line2.substring(0, maxChars);
  line3 = line3.substring(0, maxChars);

  u8g2.clearBuffer();
  u8g2_prepare();
  u8g2.setFontMode(2);
  u8g2.setDrawColor(1);
  u8g2.drawRFrame(1, 1, 126, 62, 3);
  u8g2.drawStr((widthOfScreen - 6 * line1.length()) / 2, (heightOfScreen / 2) - 17, line1.c_str());
  u8g2.drawStr((widthOfScreen - 6 * line2.length()) / 2, (heightOfScreen / 2) - 5, line2.c_str());
  u8g2.drawStr((widthOfScreen - 6 * line3.length()) / 2, (heightOfScreen / 2) + 7, line3.c_str());
  u8g2.sendBuffer();
}

// Try to join one network, giving up after wifiConnectTimeout.
// Shows progress on the screen while it tries.
bool tryWiFi(const char* networkName, const char* networkPassword)
{
  Serial.printf("Connecting to %s ", networkName);
  WiFi.disconnect();
  WiFi.begin(networkName, networkPassword);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < wifiConnectTimeout)
  {
    int secondsLeft = (wifiConnectTimeout - (millis() - start) + 999) / 1000;
    drawStatusScreen("CONNECTING TO", networkName, "TRYING... " + String(secondsLeft) + "s");
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED)
  {
    Serial.print(" CONNECTED, IP ");
    Serial.println(WiFi.localIP());
    drawStatusScreen("WIFI CONNECTED", networkName, WiFi.localIP().toString());
    delay(3000);
    return true;
  }

  Serial.printf(" failed (status %d)\n", WiFi.status());
  // Status 1 = network not found; 4 or 6 = usually a wrong password
  drawStatusScreen("COULDN'T JOIN", networkName,
                   WiFi.status() == WL_NO_SSID_AVAIL ? "NETWORK NOT FOUND" : "CHECK PASSWORD");
  delay(3000);
  return false;
}

// Join Wi-Fi: the hardcoded network first. Only if that fails is WiFiManager
// used: it tries the network last chosen through its setup portal, and if that
// fails too it opens the portal. If nobody sets it up in time, restart and repeat.
void connectWiFi(void)
{
  WiFi.mode(WIFI_STA);   // also loads the network saved through WiFiManager

  // Remember WiFiManager's saved network, then stop the hardcoded attempt
  // from overwriting it
  wifi_config_t saved = {};
  esp_wifi_get_config(WIFI_IF_STA, &saved);
  esp_wifi_set_storage(WIFI_STORAGE_RAM);

  if (tryWiFi(ssid, password))
  {
    return;
  }

  // Hardcoded network failed: hand over to WiFiManager
  esp_wifi_set_storage(WIFI_STORAGE_FLASH);     // keep what's chosen in the portal
  esp_wifi_set_config(WIFI_IF_STA, &saved);     // give WiFiManager its saved network back
  Serial.println("Hardcoded Wi-Fi failed, starting WiFiManager");
  drawStatusScreen("WIFI MANAGER", "TRYING SAVED", "NETWORK...");

  WiFiManager wm;
  wm.setConnectTimeout(20);
  wm.setConfigPortalTimeout(setupPortalTimeout);
  wm.setAPCallback([](WiFiManager*) {
    Serial.printf("Setup portal open: join the \"%s\" network to choose Wi-Fi\n", setupPortalName);
    drawStatusScreen("NO WIFI - JOIN", setupPortalName, "ON PHONE TO SET UP");
  });

  if (!wm.autoConnect(setupPortalName, setupPortalPassword))
  {
    Serial.println("No Wi-Fi set up, restarting to try again");
    drawStatusScreen("NO WIFI", "RESTARTING TO", "TRY AGAIN");
    delay(2000);
    ESP.restart();
  }

  Serial.print("Connected through WiFiManager, IP ");
  Serial.println(WiFi.localIP());
  drawStatusScreen("WIFI CONNECTED", WiFi.SSID(), WiFi.localIP().toString());
  delay(3000);
}


// =======================================================================================================================================================================================================

//                      SETUP 

// ======================================================================================================================================================================================================= 


void setup(void) 
{
  Serial.begin(115200);
  // set notification call-back function
  sntp_set_time_sync_notification_cb( timeavailable );

    /**
   * NTP server address could be aquired via DHCP,
   *
   * NOTE: This call should be made BEFORE esp32 aquires IP address via DHCP,
   * otherwise SNTP option 42 would be rejected by default.
   * NOTE: configTime() function call if made AFTER DHCP-client run
   * will OVERRIDE aquired NTP server address
   */
  //sntp_servermode_dhcp(1);    // (optional)

  /**
   * This will set configured ntp servers and constant TimeZone/daylightOffset
   * should be OK if your time zone does not need to adjust daylightOffset twice a year,
   * in such a case time adjustment won't be handled automagicaly.
   */
  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer1, ntpServer2);

  /**
   * A more convenient approach to handle TimeZones with daylightOffset 
   * would be to specify a environmnet variable with TimeZone definition including daylight adjustmnet rules.
   * A list of rules for your zone could be obtained from https://github.com/esp8266/Arduino/blob/master/cores/esp8266/TZ.h
   */
  //configTzTime(time_zone, ntpServer1, ntpServer2);

  // Start the screen first so Wi-Fi setup can show messages on it
  u8g2.begin();

  connectWiFi();

  //dht.begin();

  delay(500);

  pinMode(RED, OUTPUT);
  pinMode(GREEN, OUTPUT);
  pinMode(BLUE, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  // LED startup sequence
  colorSelect('o');
  delay(25);
  colorSelect('r');
  delay(500);
  colorSelect('g');
  delay(500);
  colorSelect('b');
  delay(500);

  colorSelect('g');

  // Rotary encoder
  pinMode(SW, INPUT_PULLUP);       // Enable the switchPin as input 
  pinMode(DT, INPUT);                   // Set PinA as input
  pinMode(CLK, INPUT);                   // Set PinB as input

  //Relay module startup
  pinMode(Relay_1, OUTPUT);               // Pump
  // pinMode(Relay_2, OUTPUT);               // Solenoid 1
  pinMode(Relay_3, OUTPUT);               // Solenoid 2
  pinMode(Relay_4, OUTPUT);  
  
  digitalWrite(Relay_1, HIGH);
  // digitalWrite(Relay_2, HIGH);
  digitalWrite(Relay_3, HIGH);
  digitalWrite(Relay_4, HIGH);

  digitalWrite(BUZZER, HIGH);

  // Atach a CHANGE interrupt to PinB and exectute the update function when this change occurs.
  attachInterrupt(digitalPinToInterrupt(22), update, CHANGE);

  lastStateCLK = digitalRead(CLK);

  digitalWrite(BUZZER, LOW);


  Serial.println("CalibratSensorDry");
  calibrateSensorsDry();

  Serial.println("CalibratSensorWet");
  calibrateSensorsWet();

  retrieveSchedule();
  schedulePreviousMillis = millis();
  Serial.println("Retrieved Schedules\n\n");
  
  initSetup = true;
}

// =======================================================================================================================================================================================================

//                      LOOP 

// ======================================================================================================================================================================================================= 

void loop(void) 
{
  if (initSetup)
  {
    initSetup = false;
    u8g2.clearBuffer();
  }
  
  bool justRan = false;

  currentMillis = millis();

  if(currentMillis - animationPreviousMillis >= animationDelay) {
    
    animationPreviousMillis = currentMillis;

    k++;

    if(k > 3)
    {
      k = 0;
    }
  }

  running = false;
  
  if(currentMillis - readingPreviousMillis >= readingDelay) {
  
  readingPreviousMillis = currentMillis;
  
  // TODO: Need these?
  uint32_t readings1 = 0;
  uint32_t readings2 = 0;

  //sleepWakeTimer();
  //int sensorVal1 = conformSensorReadings(analogRead(sensorPin));
  //int sensorVal2 = conformSensorReadings(analogRead(sensorPin2));
  int sensorVal1 = analogRead(sensorPin);
  int sensorVal2 = analogRead(sensorPin2);

  //temperatureVal = dht.readTemperature(true);
  moisture = map(sensorVal1,  SENSOR1_WET, SENSOR1_DRY, 100, 0);
  moisture2 = map(sensorVal2, SENSOR2_WET, SENSOR2_DRY, 100, 0);
  
  Serial.print("SENSOR1_DRY: ");
  Serial.print(SENSOR1_DRY);
  Serial.print("\t\t");
  Serial.print("SENSOR2_DRY: ");
  Serial.println(SENSOR2_DRY);
  Serial.print("SENSOR1_WET: ");
  Serial.print(SENSOR1_WET);
  Serial.print("\t\t");
  Serial.print("SENSOR2_WET: ");
  Serial.println(SENSOR2_WET);
  Serial.print("SensorVal1: ");
  Serial.print(sensorVal1);
  Serial.print("\t");
  Serial.print("Moisture1: ");
  Serial.print(moisture);
  Serial.print("\t\t");
  Serial.print("SensorVal2: ");
  Serial.print(sensorVal2);
  Serial.print("\t");
  Serial.print("Moisture2: ");
  Serial.print(moisture2);
  Serial.print("\t\t");

  printLocalTime();     // it will take some time to sync time :)

  if (moisture > 100)
  {
    moisture = 100;
  }
  if (moisture2 > 100)
  {
    moisture2 = 100;
  }
  if (moisture < 0)
  {
    moisture = 0;
  }
  if (moisture2 < 0)
  {
    moisture2 = 0;
  }

  counter = map(moisture, 0, 100, 0, 41);
  counter2 = map(moisture2, 0, 100, 0, 41);
  }

  postData();

  // Check the server for schedule changes every 30 seconds
  if (currentMillis - schedulePreviousMillis >= scheduleDelay)
  {
    schedulePreviousMillis = currentMillis;
    retrieveSchedule();
  }

  u8g2.clearBuffer();

  int reading = digitalRead(SW);

  // If the switch changed, due to noise or pressing:
  if (reading != lastbtnState) {
    // reset the debouncing timer
    lastDebounceTime = millis();
  }

  // whatever the reading is at, it's been there for longer than the debounce delay, so take it as the actual current state:
  if ((millis() - lastDebounceTime) > debounceDelay) 
  {
    // if the button state has changed:
    if (reading != btnState) 
    {
      btnState = reading;

      if(btnState == LOW)
      {
        diffState = true;
        delay(300);
      }
    }
  }

  // save the btn reading. Next time through the loop, it'll be the lastButtonState:
  lastbtnState = reading;

  checkMenu();

    if (menuState == false)
    {
      multibox();
      startState = 0;
    }
    else if(menuState == true && startState == 0)
    {
      singleBoxBig(counter, k);
      startCyclePassive(counter, counter2);
      colorSelect('g');
    }
    else if(menuState == true && startState == 2)
    {
      singleBoxBig(counter, k);
      justRan = startCycleActive(counter, counter2, k, selector);
      colorSelect('b');
    }
    else if(menuState == true && startState == 1)
    {
      singleBoxBig(counter, k);
      startCycleReady(counter, counter2);
      colorSelect('r');
    }

  determineMoisture(moisture, moisture2);

  checkPlantState();

  checkSchedule();

  if (!justRan)
  {
    u8g2.sendBuffer();
  }
  
  diffState = false;
}