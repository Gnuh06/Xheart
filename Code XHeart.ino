/*
  =====================================================================
  CODE MO HINH DO NHIP TIM VA SPO2
  PHIEN BAN V3.3 - CANH BAO BPM + LIVE WEB
  BY GNUH
  =====================================================================
*/

// =====================================================================
// KHAI BAO CAC THU VIEN CO BAN
#include <Wire.h>
#include <SPI.h>
#include <math.h>
#include <string.h>
#include <time.h>
#include <atomic>

// THU VIEN WIFI 
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Preferences.h>
#include <WebServer.h>

// THU VIEN DO NHIP TIM VÀ SP02
#include <MAX30105.h>
#include "spo2_algorithm.h"

// THU VIEN CHO DS3231
#include <RTClib.h> 

// THU VIEN CHO MAN HINH TFT 2.4" ST7789
#include <Adafruit_GFX.h>
#include <Fonts/FreeSansBold18pt7b.h>
#include <Fonts/FreeSansBold24pt7b.h>
#include <Adafruit_ST7789.h>

// =====================================================================
// CHAN GPIO KET NOI VOI MAN HINH TFT
#define TFT_CS      13 // Chan chon TFT
#define TFT_DC      16 // Chan dieu khien TFT
#define TFT_RST     17 // Chan reset TFT
#define TFT_MOSI    23 // Chan du lieu SPI
#define TFT_SCLK    18 // Chan xung SPI
#define TFT_SPI_FREQ 4000000UL // Toc do SPI 4 MHz

// CHAN GPIO KET NOI VOI MAX30102 + DS3231
#define I2C_SDA     21 // Chan du lieu I2C
#define I2C_SCL     22 // Chan xung I2C

// CHAN GPIO KET NOI VOI LED
#define LED_RED     25 // Chan LED do
#define LED_YELLOW  26 // Chan LED vang
#define LED_GREEN   27 // Chan LED xanh

// CHAN GPIO KET NOI VOI BUZZER
#define BUZZER_PIN  32

// =====================================================================
// CAU HINH WIFI + WEB/APP
const char* BOOTSTRAP_WIFI_SSID     = "Gnuh";     // Ten WiFi mac dinh
const char* BOOTSTRAP_WIFI_PASSWORD = "Hung0980"; // Mat khau WiFi mac dinh

// CAU HINH DIA CHI NHAN DU LIEU CUA WEB/APP
const char* WEB_MEASUREMENT_URL = "https://xheart.shop/api.php";                    // Dia chi gui ket qua
const char* WEB_STATUS_URL      = "https://xheart.shop/api/status.php";             // Dia chi gui trang thai
const char* WEB_HEARTBEAT_URL   = "https://xheart.shop/api/heartbeat.php";          // Dia chi bao online
const char* WEB_CONFIG_URL      = "https://xheart.shop/api/device-config.php";      // Dia chi cau hinh WiFi

const char* WEB_KEY       = "xheart123"; // Khoa truy cap web
const char* WEB_DEVICE_ID = "xheart-01"; // Ma thiet bi
const char* FW_VERSION    = "3.3";       // Phien ban firmware

const char* RESCUE_AP_SSID     = "XHeart-Setup"; // Ten WiFi cuu ho
const char* RESCUE_AP_PASSWORD = "xheart123";    // Mat khau WiFi cuu ho


const uint32_t WIFI_RECONNECT_INTERVAL_MS = 10000;                       // Chu ky thu ket noi lai WiFi
const uint32_t WIFI_RESCUE_AFTER_MS       = 30000;                       // Thoi gian cho truoc khi mo AP
const uint32_t HEARTBEAT_INTERVAL_MS       = 5000;                       // Chu ky bao online
const uint32_t STATUS_INTERVAL_MS          = 2000; // Trang thai khi cho
const uint32_t LIVE_STATUS_INTERVAL_MS     = 500;  // Trang thai khi do / hien ket qua
const uint32_t STATUS_MIN_INTERVAL_MS      = 250;  // Gioi han tan suat khi du lieu thay doi
const uint32_t STATUS_RETRY_MS             = 1000;
const uint32_t RESULT_RETRY_MS             = 1500;
const uint16_t STATUS_HTTP_TIMEOUT_MS      = 1500;
const uint32_t CONFIG_CHECK_INTERVAL_MS    = 30000;                      // Chu ky kiem tra cau hinh WiFi
const uint32_t NTP_CHECK_INTERVAL_MS       = 6UL * 60UL * 60UL * 1000UL; // Chu ky dong bo NTP
const uint32_t NTP_RETRY_INTERVAL_MS       = 20000;                      // Chu ky thu lai NTP
const int32_t VIETNAM_UTC_OFFSET_S         = 7 * 3600;                   // Mui gio Viet Nam UTC+7

Preferences xheartPrefs;                  // Thuc hien lenh
WebServer rescueServer(80);               // Goi ham rescueServer
TaskHandle_t telemetryTaskHandle = nullptr; // Task gui BPM/SpO2 rieng
TaskHandle_t networkTaskHandle = nullptr; // Thuc hien lenh
QueueHandle_t measurementQueue = nullptr; // Thuc hien lenh

// Khai bao bien WiFi
String wifiSSID;                       
String wifiPassword;                 
std::atomic<uint32_t> wifiConfigVersion{0};        
bool wifiLocalOverridePending = false; 
// Khai bao bien du lieu
bool rescueAPActive = false;           
bool sensorFatalError = false; 
// Khai bao bien thoi gian
uint32_t wifiConnectStartedMs = 0;     
uint32_t lastWiFiReconnectMs = 0;  

// =====================================================================
// KHOI TAO CAC DOI TUONG OBJECT
Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST); // Tạo đối tượng điều khiển màn hình TFT ST7789 (giao tiếp SPI)
MAX30105 max30102;                            // Tạo đối tượng cảm biến nhịp tim/SpO2 MAX30102 (giao tiếp I2C)
RTC_DS3231 rtc;                               // Tạo đối tượng đồng hồ thời gian thực DS3231 (giao tiếp I2C)

// =====================================================================
// MAX30102 CONFIG
const byte SENSOR_LED_BRIGHTNESS = 60; // Do sang LED cam bien
const byte SENSOR_SAMPLE_AVERAGE = 4; // So mau trung binh
const byte SENSOR_LED_MODE       = 2; // Bat LED do va IR
const int  SENSOR_SAMPLE_RATE    = 100; // Tan so lay mau Hz
const int  SENSOR_PULSE_WIDTH    = 411; // Do rong xung LED
const int  SENSOR_ADC_RANGE      = 4096; // Thang do ADC

// =====================================================================
// XAC NHAN NGON TAY
const uint32_t FINGER_ON_IR  = 12000; // Nguong xac nhan co tay
const uint32_t FINGER_OFF_IR = 7000;  // Nguong xac nhan nhac tay

const uint32_t FINGER_CONFIRM_MS = 140; // Thoi gian xac nhan dat tay
const uint32_t FINGER_LOST_MS    = 550; // Thoi gian xac nhan roi tay

// =====================================================================
// CAU HINH DO LUONG
const uint16_t ALGO_BUFFER_SIZE = 100; // So mau cho moi lan tinh
const uint16_t ALGO_STEP_SAMPLES = 25; // So mau giua cac lan tinh

const uint8_t MIN_VALID_RESULTS = 3;   // So ket qua hop le toi thieu
const uint8_t RESULT_HISTORY = 5;      // So ket qua de loc trung vi

const uint32_t MIN_MEASURE_MS   = 6000;  // Thoi gian do toi thieu
const uint32_t SOFT_TIMEOUT_MS  = 11000; // Moc ket thuc neu co ket qua
const uint32_t HARD_TIMEOUT_MS  = 15000; // Thoi gian do toi da
const uint32_t RESULT_SHOW_MS   = 10000; // Thoi gian hien thi ket qua

// =====================================================================
// BIEN TRANG THAI, BO DEM VA HAM
enum SystemState
{
  STATE_WAITING,
  STATE_MEASURING,
  STATE_RESULT
};

SystemState state = STATE_WAITING; // Cap nhat trang thai he thong

bool requireFingerRemoval = false; // Co bao hieu yeu cau nguoi dung rut ngon tay ra khoi cam bien
bool measurementFailed = false;    // Co bao hieu qua trinh do bi loi hoac that bai

struct TelemetrySnapshot
{
  int stateCode;              // Ma so trang thai hien tai cua he thong
  bool fingerPresent;         // Trang thai phat hien ngon tay tren cam bien (true: co, false: khong)
  bool measurementFailed;     // Trang thai bao loi phep do
  bool buzzerOn;              // Trang thai coi bao (true: dang keu, false: tat)
  bool ledRed;                // Trang thai den LED do (canh bao nguy hiem/loi)
  bool ledYellow;             // Trang thai den LED vang (dang xu ly/canh bao nhe)
  bool ledGreen;              // Trang thai den LED xanh (hoat dong binh thuong/hoan tat)
  bool sensorFatalError;
  bool alarmActive;
  int liveHR;
  int liveSpO2;
  int finalHR;
  int finalSpO2;
  uint32_t revision;
  char rtcTime[20];
};

struct MeasurementPacket
{
  int hr;           // Khai bao bien gia tri do
  int spo2;         // Khai bao bien gia tri do
  char rtcTime[20]; // Khai bao bien thoi gian
};

portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED; // Khoa bao ve du lieu telemetry tranh xung dot giua cac luong CPU
TelemetrySnapshot telemetrySnapshot = {};                 // Khoi tao bien cau truc luu ban sao du lieu he thong 
uint32_t lastWebSnapshotMs = 0;                           // Luu moc thoi gian (ms) lan cuoi cap nhat du lieu len giao dien Web

// =====================================================================
// QUAN LY TRANG THAI VA DONG BO THOI GIAN (RTC & NTP)
bool rtcReady = false;                                    // Co bao hieu module dong ho thoi gian thuc RTC da san sang hoat dong
bool rtcTimeValid = false;                                // Co xac nhan du lieu thoi gian trong RTC la hop le (chinh xac)
portMUX_TYPE timeSyncMux = portMUX_INITIALIZER_UNLOCKED;  // Khoa bao ve du lieu khi dong bo thoi gian giua cac luong CPU
uint32_t pendingNtpUtc = 0;                               // Luu moc thoi gian chuan UTC lay tu mang (NTP) dang cho cap nhat vao RTC
bool pendingNtpSync = false;                              // Co bao hieu co du lieu thoi gian NTP moi can dong bo xuong RTC
uint32_t lastClockUpdateMs = 0;                           // Luu moc thoi gian (ms) lan cuoi doc du lieu tu module RTC

// LUU TRU MOC THOI GIAN CU DE TOI UU HIEN THI MAN HINH 
int lastClockSecond = -1; // Luu gia tri giay cua lan hien thi truoc (-1 la chua khoi tao)
int lastClockMinute = -1; // Luu gia tri phut cua lan hien thi truoc
int lastClockHour   = -1; // Luu gia tri gio cua lan hien thi truoc
int lastClockDay    = -1; // Luu gia tri ngay cua lan hien thi truoc
int lastClockMonth  = -1; // Luu gia tri thang cua lan hien thi truoc
int lastClockYear   = -1; // Luu gia tri nam cua lan hien thi truoc


// =====================================================================
// KHAI BAO BANG MAU(COLORS) GIAO DIEN MAN HINH TFT (RGB565)
// MAU NEN VA KHUNG GIAO DIEN CHUNG 
uint16_t C_BG;         // Mau nen chinh cua toan man hinh (Background)
uint16_t C_CARD;       // Mau nen cua cac o/the hien thi thong so (Card)
uint16_t C_TEXT;       // Mau chu chinh (so lieu nhip tim, SpO2, ngay gio)
uint16_t C_MUTED;      // Mau chu phu hoac chu thich mo (don vi do, nhan mo ta)
uint16_t C_BORDER;     // Mau duong vien bao quanh cac khung thong tin

// MAU TIEU DE VA TRANG THAI KET NOI 
uint16_t C_HEADER;     // Mau nen thanh tieu de tren cung (Header)
uint16_t C_BLUE;       // Mau xanh duong dam (bieu tuong WiFi, nhan tieu de)
uint16_t C_BLUE_SOFT;  // Mau xanh duong nhat (nen lam noi bat cac vung thong tin)

// MAU CANH BAO VA BAO LOI 
uint16_t C_RED;        // Mau do dam (canh bao nguy hiem, nhip tim bat thuong, bieu tuong trai tim)
uint16_t C_RED_SOFT;   // Mau do nhat (nen khung canh bao)

// MAU TRANG THAI TOT / HOAN TAT 
uint16_t C_GREEN;      // Mau xanh la dam (chi so binh thuong, do thanh cong)
uint16_t C_GREEN_SOFT; // Mau xanh la nhat (nen khung bao trang thai tot)

// MAU CHU Y / DANG XU LY 
uint16_t C_AMBER;      // Mau vang cam dam (dang do, cho dat ngon tay, canh bao nhe)
uint16_t C_AMBER_SOFT; // Mau vang cam nhat (nen khung thong bao cho)

// MAU BIEU DO SONG NHIP TIM (PPG GRAPH) 
uint16_t C_GRAPH;      // Mau nen khu vuc ve bieu do song mach dap
uint16_t C_GRID_MINOR; // Mau duong luoi nho (chia o chi tiet tren bieu do)
uint16_t C_GRID_MAJOR; // Mau duong luoi lon (chia vung chinh tren bieu do)
uint16_t C_WAVE;       // Mau duong ve song nhip tim (Waveform)

// =====================================================================
// KHAI BAO BIEN CAM BIEN VA NHAN DIEN NGON TAY (MAX30102)
// DU LIEU QUANG HOC THO VA BO LOC NHIEU 
uint32_t latestIR = 0;          // Gia tri cuong do tia hong ngoai (Infrared) moi nhat doc tu cam bien
uint32_t latestRed = 0;         // Gia tri cuong do tia sang do (Red) moi nhat doc tu cam bien
float fingerIrEma = 0.0f;       // Gia tri tin hieu hong ngoai da qua bo loc trung binh truot ham mu (EMA) de giam nhieu

// TRANG THAI VA BO DEM THOI GIAN CHONG NHIEU (DEBOUNCE) 
bool fingerPresent = false;     // Trang thai xac nhan da co ngon tay dat on dinh tren cam bien (true: co, false: khong)

uint32_t fingerDetectStart = 0; // Moc thoi gian (ms) bat dau phat hien tin hieu ngon tay cham vao cam bien
uint32_t fingerLostStart = 0;   // Moc thoi gian (ms) bat dau phat hien ngon tay roi khoi cam bien

// =====================================================================
// BO DEM DU LIEU VA BIEN KET QUA THUAT TOAN (BPM & SPO2)
// BO DEM VONG (RING BUFFER) LUU MAU CAM BIEN LIEN TUC 
uint32_t irRing[ALGO_BUFFER_SIZE];    // Mang vong luu gia tri tia hong ngoai (IR) thu thap theo thoi gian thuc
uint32_t redRing[ALGO_BUFFER_SIZE];   // Mang vong luu gia tri tia sang do (Red) thu thap theo thoi gian thuc

// BO DEM TUYEN TINH (LINEAR BUFFER) DUNG DE CHAY THUAT TOAN 
uint32_t irLinear[ALGO_BUFFER_SIZE];  // Mang sap xep lai du lieu IR theo thu tu thoi gian de tinh toan
uint32_t redLinear[ALGO_BUFFER_SIZE]; // Mang sap xep lai du lieu Red theo thu tu thoi gian de tinh toan

// CHI SO QUAN LY BO DEM VONG 
uint16_t ringWrite = 0;               // Vi tri con tro ghi du lieu tiep theo trong bo dem vong
uint16_t ringCount = 0;               // Tong so luong mau hien dang co trong bo dem vong

// BIEN KIEM SOAT CHU KY CHAY THUAT TOAN 
uint16_t samplesSinceAlgorithm = 0;   // Dem so mau moi thu thap duoc ke tu lan chay thuat toan truoc do
bool firstAlgorithmDone = false;      // Co bao hieu da tich luy du du lieu va chay xong thuat toan lan dau tien

// KET QUA TINH TOAN TU THUAT TOAN MAXIM 
int32_t algoSpO2 = -999;              // Gia tri nong do oxy trong mau SpO2 tinh duoc (-999 la chua co du lieu)
int32_t algoHeartRate = -999;         // Gia tri nhip tim BPM tinh duoc (-999 la chua co du lieu)

int8_t validSpO2 = 0;                 // Co xac nhan ket qua SpO2 hop le (1: hop le, 0: nhieu/khong hop le)
int8_t validHeartRate = 0;            // Co xac nhan ket qua nhip tim hop le (1: hop le, 0: nhieu/khong hop le)

// =====================================================================
// BO LOC LAM MUOT VA LUU TRU KET QUA DO (RESULT FILTER)
// MANG LUU LICH SU CAC LAN DO HOP LE DE TINH TRUNG BINH 
float hrHistory[RESULT_HISTORY] = {0};   // Mang luu lich su cac gia tri nhip tim (BPM) hop le gan nhat
float spo2History[RESULT_HISTORY] = {0}; // Mang luu lich su cac gia tri SpO2 (%) hop le gan nhat

// BIEN QUAN LY BO DEM LICH SU 
uint8_t validResultCount = 0;            // Dem so luong ket qua hop le da thu thap duoc (toi da bang RESULT_HISTORY)
uint8_t historyWrite = 0;                // Vi tri con tro ghi tiep theo trong mang lich su (co che ghi de vong tron)

// KET QUA HIEN THI TUC THOI VA KET QUA CHOT CUOI CUNG 
int liveHR = 0;                          // Gia tri nhip tim (BPM) da qua loc trung binh de hien thi truc tiep khi dang do
int liveSpO2 = 0;                        // Gia tri SpO2 (%) da qua loc trung binh de hien thi truc tiep khi dang do

int finalHR = 0;                         // Ket qua nhip tim (BPM) chot cuoi cung sau khi hoan tat qua trinh do
uint32_t lastValidReadingMs = 0; // Moc ket qua live hop le gan nhat
int finalSpO2 = 0;                       // Ket qua SpO2 (%) chot cuoi cung sau khi hoan tat qua trinh do

// =====================================================================
// SESSION TIME
uint32_t measurementStartMs = 0; // Luu moc thoi gian (ms) bat dau phien do khi nguoi dung dat ngon tay vao cam bien
uint32_t resultStartMs = 0;      // Luu moc thoi gian (ms) bat dau hien thi ket qua cuoi cung (hoac thong bao loi)

// =====================================================================
// XU LY TIN HIEU VA THONG SO VE SONG MACH (PPG WAVEFORM)
// BIEN BO LOC TIN HIEU SONG MACH THOI GIAN THUC
double waveDC = 0.0;         // Thanh phan tin hieu mot chieu (DC) dai dien cho do day mo/da tinh (can loai bo)
double waveSmooth = 0.0;     // Tin hieu song da qua bo loc thong thap de lam muot gai nhieu cao tan
double waveFiltered = 0.0;   // Tin hieu xoay chieu (AC) sach chi chua bien thien nhip dap cua mach mau
double waveEnvelope = 250.0; // Duong bao bien do dinh (tu dong co gian khung hinh theo do manh yeu cua mach)
double waveDisplay = 0.0;    // Gia tri bien do cuoi cung da chuan hoa de quy doi thanh toa do diem anh (pixel)

// Khu vuc waveform kieu do thi MATLAB / line plot
const int GRAPH_LEFT   = 18;                             // Toa do mep trai cua khung do thi (pixel)
const int GRAPH_RIGHT  = 309;                            // Toa do mep phai cua khung do thi (pixel)
const int GRAPH_TOP    = 144;                            // Toa do mep tren cua khung do thi (pixel)
const int GRAPH_BOTTOM = 230;                            // Toa do mep duoi cua khung do thi (pixel)
const int GRAPH_CENTER = (GRAPH_TOP + GRAPH_BOTTOM) / 2; // Duong truc giua (vi tri 0 cua song mach)

const uint32_t WAVE_DRAW_INTERVAL_MS = 40; // Chu ky ve diem moi la 40ms (tuong duong toc do quet 25 khung hinh/giay)

int waveX = GRAPH_LEFT - 1;    // Toa do truc ngang (X) cua diem song dang ve hien tai
int wavePrevY = GRAPH_CENTER;  // Toa do truc doc (Y) cua diem truoc do (dung de noi doan thang lien mach)
uint32_t lastWaveDrawMs = 0;   // Luu moc thoi gian (ms) lan cuoi ve mot diem song len man hinh
bool wavePlotFull = false;     // Co bao hieu duong song da ve cham mep phai (can xoa/quet lai tu dau)

// =====================================================================
// KHAI BAO BO NHO DEM GIAO DIEN VA DIEU KHIEN KIEM TRA PHAN CUNG
// BIEN LUU TRU GIA TRI HIEN THI CU DE CHONG NHAP NHAY MAN HINH (DISPLAY CACHE)
int lastDrawnHR = -1000;          // Luu gia tri nhip tim da ve len man hinh o lan truoc (-1000 la chua ve)
int lastDrawnSpO2 = -1000;        // Luu gia tri SpO2 da ve len man hinh o lan truoc
int lastDrawnProgress = -1000;    // Luu phan tram tien trinh do da ve o lan truoc
int lastSignalState = -1000;      // Luu trang thai chat luong tin hieu da ve o lan truoc
int lastResultCountdown = -1000;  // Luu so giay dem nguoc hien thi ket qua o lan truoc

uint32_t lastUiUpdateMs = 0;      // Luu moc thoi gian (ms) lan cuoi cap nhat giao dien man hinh

// =====================================================================
// CANH BAO NHIP TIM - NGUONG RIENG CUA MO HINH
const int HR_ALARM_LOW = 60;
const int HR_ALARM_HIGH = 200;
const uint32_t RED_BLINK_INTERVAL_MS = 250; // 250ms sang / 250ms tat
const uint32_t LIVE_VALID_TIMEOUT_MS = 2500; // Khong canh bao theo so lieu live qua cu
bool buzzerOn = false;
bool alarmActive = false;
uint32_t alarmStartMs = 0;

// BIEN LUU TRANG THAI BAT TAT CUA CAC DEN LED CANH BAO
bool ledRedOn = false;          // Trang thai den LED do (true: sang, false: tat) - bao loi hoac canh bao nguy hiem
bool ledYellowOn = false;       // Trang thai den LED vang (true: sang, false: tat) - bao dang do hoac cho xu ly
bool ledGreenOn = false;        // Trang thai den LED xanh (true: sang, false: tat) - bao ket qua binh thuong hoac hoan tat

// =====================================================================
// KHAI BAO NGUYEN MAU HAM (FUNCTION PROTOTYPES)
// NHOM HAM KHOI TAO HE THONG, THOI GIAN VA KIEM TRA PHAN CUNG
void initColors();                                      // Nap bang mau chuan RGB565 cho giao dien
void initRTC();                                         // Khoi dong module dong ho thoi gian thuc DS3231
void scheduleNtpRtcSync(uint32_t utc);                  // Dat lich dong bo gio chuan tu mang NTP vao RTC
void applyPendingRtcSync();                             // Thuc thi ghi gio NTP moi vao chip RTC
void initTFTSafe();                                     // Khoi dong an toan man hinh mau TFT ST7789

// NHOM HAM DOC CAM BIEN VA NHAN DIEN NGON TAY
void readSensorFIFO();                                  // Doc du lieu mau tu bo nho dem FIFO cua MAX30102
void processFinger(uint32_t ir);                        // Xu ly tin hieu IR de phat hien ngon tay dat/nhac
void processMeasurementSample(uint32_t red, uint32_t ir); // Xu ly tung cap mau Red/IR trong luc dang do

// NHOM HAM QUAN LY BO DEM VA THUAT TOAN MAXIM (BPM & SPO2)
void resetAlgorithmBuffer();                            // Xoa sach bo dem de chuan bi cho phien do moi
void addSampleToAlgorithmBuffer(uint32_t red, uint32_t ir); // Them mau moi vao bo dem vong (Ring Buffer)
void linearizeRingBuffer();                             // Chuyen du lieu tu mang vong sang mang tuyen tinh
void runMaximAlgorithm();                               // Chay thuat toan Maxim tinh nhip tim va SpO2

// NHOM HAM LOC KET QUA VA TINH TOAN THONG KE
bool algorithmResultAcceptable();                       // Kiem tra ket qua tho co nam trong nguong sinh ly hop le
void acceptAlgorithmResult(int hr, int spo2);           // Luu ket qua hop le vao mang lich su de lam muot
bool readingsStable();                                  // Danh gia do on dinh cua cac lan do de chot ket qua

int medianIntFromFloat(const float *data, uint8_t count); // Tinh gia tri trung vi (Median) tu mang du lieu
int minIntFromFloat(const float *data, uint8_t count);    // Tim gia tri nho nhat trong mang du lieu
int maxIntFromFloat(const float *data, uint8_t count);    // Tim gia tri lon nhat trong mang du lieu

// NHOM HAM LOC TIN HIEU VA VE DO THI SONG MACH (PPG)
void updateWaveFilter(uint32_t ir);                     // Loc nhieu DC va can chinh bien do song mach
void drawWaveSample();                                  // Ve tung diem song mach len man hinh theo thoi gian thuc
void drawPPGGrid();                                     // Ve khung nen va luoi toa do cho do thi song
void restorePPGGridColumn(int x);                       // Khoi phuc duong luoi bi xoa khi con tro song quet qua

// NHOM HAM QUAN LY MAY TRANG THAI HE THONG (STATE MACHINE)
void updateStateMachine();                              // Dieu phoi chuyen doi giua cac trang thai hoat dong

void enterWaiting();                                    // Chuyen he thong ve trang thai cho dat ngon tay
void startMeasurement();                                // Chuyen sang trang thai bat dau do chi so
void finishMeasurement(bool stableResult);              // Hoan tat phep do va chuyen sang man hinh ket qua
void failMeasurement();                                 // Huy phep do va chuyen sang man hinh bao loi

// NHOM HAM VE GIAO DIEN MAN HINH CHINH VA DONG HO
void drawHeader(const char *title);                     // Ve thanh tieu de phia tren cung man hinh
void updateClock(bool force = false);                   // Cap nhat hien thi ngay gio tu RTC len man hinh
void drawClockIcon(int x, int y);                       // Ve bieu tuong dong ho nho canh thoi gian

void drawWaitingScreen();                               // Ve giao dien man hinh cho dat ngon tay
void drawMeasuringScreen();                             // Ve khung giao dien luc dang tien hanh do
void drawResultScreen();                                // Ve giao dien hien thi ket qua BPM/SpO2 cuoi cung
void drawFailureScreen();                               // Ve giao dien thong bao phep do that bai
void updateResultCountdown();                           // Cap nhat so giay dem nguoc tren man hinh ket qua

// NHOM HAM CAP NHAT THONG SO DONG TREN MAN HINH DO
void updateMeasuringUI();                               // Cap nhat tong the cac thanh phan dong khi dang do
void drawLiveNumbers();                                 // Ve so lieu nhip tim va SpO2 tuc thoi
void drawSignalStatus();                                // Ve trang thai chat luong tin hieu ngon tay
void drawProgressBar();                                 // Ve thanh tien trinh phan tram qua trinh do

// NHOM HAM VE BIEU TUONG DO HOA (ICONS)
void drawHeartIcon(int cx, int cy, uint16_t color);     // Ve bieu tuong trai tim
void drawFingerSensorIcon(int x, int y);                // Ve bieu tuong huong dan dat ngon tay len cam bien
void drawOxygenIcon(int x, int y, uint16_t color);      // Ve bieu tuong giot mau / khi Oxy (SpO2)
void drawPulseIcon(int x, int y, uint16_t color);       // Ve bieu tuong xung nhip tim

// NHOM HAM HO TRO CAN LE VA HIEN THI CHU/SO TREN MAN HINH TFT
void drawCenteredFontText(
  const char *text,
  int x, int y, int w, int h,
  uint16_t fg, uint16_t bg,
  const GFXfont *font
); 

void drawCenteredFontNumber(
  int value,
  int x, int y, int w, int h,
  uint16_t fg, uint16_t bg,
  const GFXfont *font
); 

void drawCenteredBuiltinText(
  const char *text,
  int x, int y, int w, int h,
  uint8_t textSize,
  uint16_t fg, uint16_t bg
); 

// NHOM HAM DIEU KHIEN PHAN CUNG CANH BAO (DEN LED VA COI)
void setStateLEDs(bool red, bool yellow, bool green);   // Bat tat dong thoi 3 den LED trang thai
bool isHeartRateAlarm(int hr);
void serviceAlarm();

// NHOM HAM KET NOI WIFI, LUU TRU NVS VA GIAO TIEP WEB SERVER
void initNetworkV24();                                  // Khoi tao he thong mang WiFi va tac vu chay ngam
void telemetryTask(void *parameter);
void networkTask(void *parameter);                      // Luong xu ly mang doc lap chay song song tren FreeRTOS
void loadWifiFromNVS();                                 // Doc ten va mat khau WiFi da luu trong bo nho flash NVS
void saveWifiToNVS(const String &ssid, const String &password, uint32_t version, bool localOverridePending); // Luu cau hinh WiFi moi vao bo nho flash NVS
void beginStationConnection();                          // Bat dau ket noi ESP32 vao mang WiFi (che do Station)
void startRescueAP();                                   // Phat diem truy cap WiFi cuu ho (Access Point) khi mat mang
void stopRescueAP();                                    // Tat diem phat WiFi cuu ho sau khi da ket noi thanh cong
void setupRescueRoutes();                               // Cau hinh cac duong dan URL cho trang web cai dat WiFi
void handleRescueRoot();                                // Xu ly hien thi trang chu giao dien cai dat WiFi
void handleRescueSave();                                // Xu ly nhan va luu thong tin WiFi nguoi dung nhap tu Web
void updateWebSnapshot(bool force = false);             // Dong goi du lieu he thong hien tai gui cho luong Web
void queueResultForWeb(int hr, int spo2);               // Dua ket qua do hoan chinh vao hang doi gui len Server
String getRtcDateTimeString();                          // Lay chuoi ngay gio hien tai tu RTC dinh dang chuan
String stateToText(const TelemetrySnapshot &snap);                      // Chuyen ma so trang thai thanh chuoi van ban mo ta
String urlEncode(const String &value);                  // Ma hoa chuoi ky tu theo chuan URL de gui qua HTTP
String urlDecode(const String &value);                  // Giai ma chuoi du lieu nhan duoc tu form Web
bool httpPostForm(const char *url, const String &body, String &response, uint16_t timeoutMs = 5000); // Gui yeu cau HTTP POST kem du lieu len Server
bool sendHeartbeat();                                   // Gui tin hieu duy tri ket noi (Heartbeat) len Server
bool sendStatus(const TelemetrySnapshot &snap);                                      // Gui trang thai hoat dong tuc thoi len Server
bool sendMeasurementPacket(const MeasurementPacket &packet); // Gui goi ket qua nhip tim/SpO2 da do len Server
bool pullRemoteWifiConfig();                            // Tai cau hinh WiFi moi tu Server ve thiet bi
bool syncLocalWifiConfigToServer();                     // Dong bo cau hinh WiFi vua cai dat tai cho len Server

// =====================================================================
// HAM KHOI TAO HE THONG (SETUP)
void setup()
{
  Serial.begin(115200); // Khoi dong cong giao tiep Serial de theo doi va go loi (toc do 115200 baud)

  // CAU HINH CHE DO XUAT TIN HIEU (OUTPUT) CHO CAC CHAN DIEU KHIEN DEN VA COI
  pinMode(LED_RED, OUTPUT);    // Thiet lap chan den LED do la ngo ra
  pinMode(LED_GREEN, OUTPUT);  // Thiet lap chan den LED xanh la ngo ra
  pinMode(LED_YELLOW, OUTPUT); // Thiet lap chan den LED vang la ngo ra
  pinMode(BUZZER_PIN, OUTPUT); // Thiet lap chan coi bao (Buzzer) la ngo ra

  // DUA TOAN BO DEN LED VA COI VE TRANG THAI TAT AN TOAN KHI MOI CAP NGUON
  setStateLEDs(false, false, false); // Tat ca 3 den LED (Do, Vang, Xanh)
  digitalWrite(BUZZER_PIN, LOW);     // Xuat muc thap (LOW) de dam bao coi khong keu khi khoi dong

  // KHOI DONG AN TOAN CHO MAN HINH MAU TFT ST7789V
  initTFTSafe();         // Khoi tao phan cung man hinh TFT qua giao tiep SPI
  initColors();          // Nap bang mau chuan RGB565 cho giao dien
  tft.fillScreen(C_BG);  // To mau nen toan man hinh de xoa nhieu

  // CAU HINH CHUAN GIAO TIEP I2C DUNG CHUNG CHO MAX30102 VA DS3231
  Wire.begin(I2C_SDA, I2C_SCL); // Khoi dong bus I2C tren hai chan SDA va SCL da dinh nghia
  Wire.setClock(400000);        // Thiet lap toc do truyen du lieu I2C nhanh (Fast Mode 400kHz)

  // KHOI DONG MODULE DONG HO THOI GIAN THUC DS3231
  initRTC(); // Kiem tra ket noi va khoi tao chip thoi gian thuc RTC

  // KHOI DONG HE THONG MANG WIFI VA WEB SERVER (V2.4)
  // Khoi chay luong mang truoc MAX30102 de van gui duoc canh bao len Web neu cam bien hong
  initNetworkV24();

  // KHOI DONG VA KIEM TRA CAM BIEN NHIP TIM / SPO2 MAX30102
  if (!max30102.begin(Wire, I2C_SPEED_FAST))
  {
    // XU LY BAY LOI NEU KHONG TIM THAY CAM BIEN MAX30102
    tft.fillScreen(C_BG);           // Xoa man hinh ve mau nen
    drawHeader("LOI CAM BIEN");     // Ve thanh tieu de bao loi phia tren

    tft.setTextSize(2);             // Dat co chu lon (size 2)
    tft.setTextColor(C_RED);        // Chon mau chu do canh bao
    tft.setCursor(70, 78);          // Dat vi tri con tro ve chu
    tft.print("MAX30102");          // Hien thi ten linh kien bi loi

    tft.setTextSize(1);             // Dat co chu nho (size 1) cho dong huong dan
    tft.setTextColor(C_TEXT);       // Chon mau chu chinh

    tft.setCursor(54, 122);
    tft.print("Kiem tra SDA : GPIO21"); // Huong dan kiem tra chan du lieu I2C

    tft.setCursor(54, 143);
    tft.print("Kiem tra SCL : GPIO22"); // Huong dan kiem tra chan xung nhip I2C

    tft.setCursor(54, 164);
    tft.print("Kiem tra nguon 3.3V");   // Huong dan kiem tra cap nguon 3.3V

    setStateLEDs(false, false, false);  // Loi cam bien: khong phat canh bao BPM gia
    sensorFatalError = true;            // Bat co bao loi nghiem trong de gui len Web
    updateWebSnapshot(true);            // Dong bo ngay trang thai loi len giao dien Web

    // VONG LAP KHOA AN TOAN KHI LOI CAM BIEN (VAN DUY TRI DONG HO)
    while (true)
    {
      updateClock(); // Tiep tuc cap nhat gio thuc tren thanh tieu de
      delay(20);     // Tam nghi 20ms giam tai cho CPU
    }
  }

  // CAU HINH THONG SO HOAT DONG CHI TIET CHO CAM BIEN MAX30102
  max30102.setup(
    SENSOR_LED_BRIGHTNESS, // Do sang cua den LED phat quang
    SENSOR_SAMPLE_AVERAGE, // So mau lay trung binh phan cung de giam nhieu
    SENSOR_LED_MODE,       // Che do bat 2 den LED (Red va IR) de do ca BPM lan SpO2
    SENSOR_SAMPLE_RATE,    // Tan so lay mau cua cam bien (so mau moi giay)
    SENSOR_PULSE_WIDTH,    // Do rong xung phat sang cua den LED
    SENSOR_ADC_RANGE       // Dai do cua bo chuyen doi tuong tu sang so (ADC)
  );

  max30102.setPulseAmplitudeGreen(0); // Tat han den LED xanh la tren cam bien (khong su dung)
  max30102.clearFIFO();               // Xoa sach bo nho dem FIFO cu truoc khi bat dau do

  // IN THONG BAO TRANG THAI KHOI TAO THANH CONG RA CONG SERIAL
  Serial.println();
  Serial.println("=========================================");
  Serial.println("MAX30102 + ST7789V + DS3231 READY");
  Serial.print("RTC: ");
  Serial.println(rtcReady ? "OK" : "NOT FOUND"); // In trang thai ket noi cua dong ho RTC
  Serial.println("TFT: 320x240 landscape");        // Xac nhan do phan giai man hinh ngang 320x240
  Serial.println("MAX30102 effective algorithm: 25 Hz"); // Tan so lay mau hieu dung cua thuat toan
  Serial.println("=========================================");

  // DUA HE THONG VAO TRANG THAI CHO DO VA CAP NHAT LEN WEB
  enterWaiting();          // Chuyen man hinh sang giao dien cho dat ngon tay
  updateWebSnapshot(true); // Gui goi du lieu trang thai san sang len Web Server
}

// =====================================================================
// VONG LAP CHINH CUA CHUONG TRINH (LOOP)
void loop()
{
  readSensorFIFO();         // Lay cac mau tin hieu quang hoc moi nhat de tranh tran bo dem FIFO

  applyPendingRtcSync();    // Ghi gio chuan NTP moi (neu co) xuong module dong ho thoi gian thuc RTC

  updateStateMachine();     // Kiem tra dieu kien de chuyen doi qua lai giua cac trang thai (Cho, Do, Ket qua, Loi)
  serviceAlarm();           // LED + buzzer khong dung delay
  updateMeasuringUI();      // Cap nhat so lieu nhip tim, SpO2, thanh tien trinh va ve song mach khi dang do
  updateResultCountdown();  // Cap nhat giay dem nguoc tren man hinh hien thi ket qua cuoi cung

  updateClock();            // Hien thi ngay thang nam va gio phut giay len thanh tieu de

  updateWebSnapshot();      // Sao chep trang thai he thong hien tai vao bo dem de gui len Web Server
}

// =====================================================================
// HAM KHOI TAO AN TOAN MAN HINH TFT ST7789V
// Trinh tu khoi dong gom 4 buoc chuan:
// 1. Reset cung chip ST7789V bang chan GPIO truoc khi khoi tao thu vien.
// 2. Ha xung nhip SPI xuong muc on dinh de tranh nhieu qua day cam.
// 3. Gui lenh truc tiep ep man hinh thoat che do ngu (Sleep) va bat hien thi.
// 4. Tat che do dao mau (invertDisplay) de hien thi dung mau sac cua tam nen.
void initTFTSafe()
{
  Serial.println();
  Serial.println("[TFT] Khoi dong ST7789V...");

  // CAU HINH CHAN DIEU KHIEN VA DAT MUC LOGIC CHO AN TOAN TRUOC KHI BAT SPI
  pinMode(TFT_CS, OUTPUT);    // Thiet lap chan chon chip (Chip Select) la ngo ra
  pinMode(TFT_DC, OUTPUT);    // Thiet lap chan chon du lieu/lenh (Data/Command) la ngo ra
  pinMode(TFT_RST, OUTPUT);   // Thiet lap chan khoi dong lai (Reset) la ngo ra

  digitalWrite(TFT_CS, HIGH); // Dua chan CS len muc cao (tam ngat giao tiep voi man hinh)
  digitalWrite(TFT_DC, HIGH); // Dua chan DC len muc cao (mac dinh che do truyen du lieu)

  // TAO XUNG RESET PHAN CUNG (HARDWARE RESET) CHO CHIP ST7789V
  digitalWrite(TFT_RST, HIGH); // Giu chan Reset o muc cao trong 20ms
  delay(20);

  digitalWrite(TFT_RST, LOW);  // Keo chan Reset xuong muc thap trong 30ms de xoa trang thai cu
  delay(30);

  digitalWrite(TFT_RST, HIGH); // Nha chan Reset ve muc cao va cho 150ms de chip on dinh nguon
  delay(150);

  // KHOI DONG GIAO TIEP SPI PHAN CUNG TREN ESP32
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS); // Khoi tao bus SPI (khong dung chan MISO nen truyen -1)
  delay(20);

  // KHOI TAO THU VIEN MAN HINH VOI DO PHAN GIAI GOC 240x320 PIXEL
  tft.init(240, 320);

  // GIAM TOC DO XUNG NHIP SPI DE DUONG TRUYEN QUA DAY CAM KHONG BI NHIEU
  tft.setSPISpeed(TFT_SPI_FREQ);

  // XOAY MAN HINH SANG CHE DO NAM NGANG (LANDSCAPE 320x240 PIXEL)
  tft.setRotation(1);

  // TAT CHE DO DAO NGUOC MAU DE HIEN THI DUNG TONG MAU CUA TAM NEN NAY
  tft.invertDisplay(false);

  // GUI MA LENH TRUC TIEP EP MAN HINH THOAT CHE DO NGU VA BAT HIEN THI
  tft.sendCommand(ST77XX_SLPOUT); // Lenh Sleep Out: danh thuc bo dieu khien man hinh
  delay(150);                     // Cho 150ms de mach cao ap den nen on dinh

  tft.sendCommand(ST77XX_DISPON); // Lenh Display On: cho phep xuat hinh anh ra tam nen
  delay(120);

  // CAU HINH CHE DO HIEN THI VAN BAN MAC DINH
  tft.setTextWrap(false); // Tat tu dong xuong dong khi chu vuot qua mep phai man hinh
  tft.setFont();          // Chon font chu mac dinh cua thu vien Adafruit GFX

  // XOA MAN HINH VE MAU DEN DE TRANG NHAP NHAY TRANG LUC MOI BAT
  tft.fillScreen(ST77XX_BLACK);

  Serial.println("[TFT] ST7789V READY.");
}

// =====================================================================
// KHOI TAO VA DONG BO DONG HO THOI GIAN THUC (RTC & NTP)
void initRTC()
{
  rtcReady = rtc.begin(); // Kiem tra ket noi I2C voi module DS3231
  if (!rtcReady)
  {
    Serial.println("[RTC] Khong tim thay DS3231. Cho NTP de hien thi gio.");
    return;
  }

  bool powerLost = rtc.lostPower(); // Kiem tra xem chip RTC co bi mat nguon hoac het pin CMOS khong
  DateTime existing = rtc.now();    // Doc thoi gian hien tai dang luu trong chip DS3231
  rtcTimeValid = !powerLost && existing.year() >= 2024 && existing.year() <= 2099;

  if (!rtcTimeValid)
    Serial.println("[RTC] Gio chua hop le. Cho dong bo NTP khi co Wi-Fi.");
  else
    Serial.println("[RTC] Gio DS3231 hop le; NTP se hieu chinh khi online.");
}

void scheduleNtpRtcSync(uint32_t utc)
{
  if (utc < 1704067200UL || utc > 4102444800UL) return;
  portENTER_CRITICAL(&timeSyncMux);
  pendingNtpUtc = utc;   // Luu moc thoi gian chuan UTC (tinh bang giay tu nam 1970)
  pendingNtpSync = true; // Bat co bao hieu co du lieu gio moi can cap nhat xuong RTC
  portEXIT_CRITICAL(&timeSyncMux);
}

void applyPendingRtcSync()
{
  uint32_t ntpUtc = 0;

  portENTER_CRITICAL(&timeSyncMux);
  if (pendingNtpSync)
  {
    ntpUtc = pendingNtpUtc;
    pendingNtpSync = false;
  }
  portEXIT_CRITICAL(&timeSyncMux);

  if (ntpUtc == 0) return; // Thoat ngay neu khong co yeu cau dong bo gio moi

  // Chuyen doi gio quoc te UTC sang gio dia phuong Viet Nam (UTC+7)
  DateTime vnTime(ntpUtc + (uint32_t)VIETNAM_UTC_OFFSET_S);

  if (rtcReady)
  {
    if (!rtcTimeValid || abs((int32_t)(rtc.now().unixtime() - vnTime.unixtime())) > 2)
      rtc.adjust(vnTime);

    rtcTimeValid = true; 
  }

  lastClockUpdateMs = 0; // Dat lai bo dem thoi gian ve dong ho
  updateClock(true);     // Ep man hinh TFT cap nhat hien thi ngay gio moi ngay lap tuc
  Serial.println("[TIME] Dong bo NTP UTC+7 thanh cong.");
}

// =====================================================================
//                            CLOCK HEADER
// =====================================================================

void drawClockIcon(int x, int y)
{
  tft.drawCircle(x, y, 7, C_BLUE);
  tft.drawLine(x, y, x, y - 4, C_BLUE);
  tft.drawLine(x, y, x + 3, y + 2, C_BLUE);
}

void updateClock(bool force)
{
  uint32_t nowMs = millis();
  if (!force && (uint32_t)(nowMs - lastClockUpdateMs) < 1000) return;
  lastClockUpdateMs = nowMs;

  bool hasTime = false;
  DateTime current;
  if (rtcReady && rtcTimeValid)
  {
    current = rtc.now();
    hasTime = true;
  }
  else
  {
    // RTC hong/het pin: dung dong ho he thong khi SNTP da hop le.
    time_t utc = time(nullptr);
    if (utc >= 1704067200)
    {
      current = DateTime((uint32_t)utc + (uint32_t)VIETNAM_UTC_OFFSET_S);
      hasTime = true;
    }
  }

  int hh = hasTime ? current.hour() : -1;
  int mm = hasTime ? current.minute() : -1;
  int ss = hasTime ? current.second() : -1;
  int dd = hasTime ? current.day() : -1;
  int mo = hasTime ? current.month() : -1;
  int yy = hasTime ? current.year() : -1;

  if (!force && hh == lastClockHour && mm == lastClockMinute &&
      ss == lastClockSecond && dd == lastClockDay &&
      mo == lastClockMonth && yy == lastClockYear) return;

  lastClockHour = hh;
  lastClockMinute = mm;
  lastClockSecond = ss;
  lastClockDay = dd;
  lastClockMonth = mo;
  lastClockYear = yy;

  // Chi sua vung chu, giu lai nen + icon: tranh nhap nhay moi giay.
  if (force)
  {
    tft.fillRoundRect(211, 8, 101, 25, 8, C_CARD);
    drawClockIcon(224, 20);
  }
  tft.fillRect(237, 11, 66, 20, C_CARD);
  tft.setFont();
  tft.setTextSize(1);
  tft.setTextColor(C_TEXT, C_CARD);
  char timeStr[12];
  char dateStr[12];
  if (hasTime)
  {
    snprintf(timeStr, sizeof(timeStr), "%02d:%02d:%02d", hh, mm, ss);
    snprintf(dateStr, sizeof(dateStr), "%02d/%02d/%04d", dd, mo, yy);
  }
  else
  {
    strcpy(timeStr, "--:--:--");
    strcpy(dateStr, "CHO NTP");
  }
  tft.setCursor(237, 11);
  tft.print(timeStr);
  tft.setCursor(237, 22);
  // Ngay-thang-nam day du chiem 60 px o font 6px, vua khit 66 px.
  tft.print(dateStr);
}

// =====================================================================
//                            DRAW HEADER
// =====================================================================

void drawHeader(const char *title)
{
  tft.fillRoundRect(5, 5, 310, 32, 10, C_HEADER);

  tft.setTextSize(1);
  tft.setTextColor(C_BLUE);
  tft.setCursor(17, 17);
  tft.print(title);

  updateClock(true);
}

// =====================================================================
//                         READ SENSOR FIFO
// =====================================================================

void readSensorFIFO()
{
  max30102.check();

  while (max30102.available())
  {
    latestRed = max30102.getFIFORed();
    latestIR  = max30102.getFIFOIR();

    max30102.nextSample();

    processFinger(latestIR);

    if (state == STATE_MEASURING && fingerPresent)
    {
      processMeasurementSample(latestRed, latestIR);
    }
  }
}

// =====================================================================
//                        FINGER DETECTION
// =====================================================================

void processFinger(uint32_t ir)
{
  // EMA IR ngan giat do nhieu nhat thoi, giu hysteresis ON/OFF.
  if (fingerIrEma == 0.0f) fingerIrEma = (float)ir;
  else fingerIrEma += 0.40f * ((float)ir - fingerIrEma);
  uint32_t stableIr = (uint32_t)fingerIrEma;
  uint32_t now = millis();

  // Sau ket qua phai nhac tay ra roi moi cho do lan moi
  if (requireFingerRemoval)
  {
    if (stableIr < FINGER_OFF_IR)
    {
      if (fingerLostStart == 0)
        fingerLostStart = now;

      if (now - fingerLostStart >= FINGER_LOST_MS)
      {
        requireFingerRemoval = false;
        fingerPresent = false;

        fingerLostStart = 0;
        fingerDetectStart = 0;

        if (state == STATE_WAITING)
          drawWaitingScreen();
      }
    }
    else
    {
      fingerLostStart = 0;
    }

    return;
  }

  if (!fingerPresent)
  {
    if (stableIr > FINGER_ON_IR)
    {
      if (fingerDetectStart == 0)
        fingerDetectStart = now;

      if (now - fingerDetectStart >= FINGER_CONFIRM_MS)
      {
        fingerPresent = true;

        fingerDetectStart = 0;
        fingerLostStart = 0;

        if (state == STATE_WAITING)
          startMeasurement();
      }
    }
    else
    {
      fingerDetectStart = 0;
    }
  }
  else
  {
    if (stableIr < FINGER_OFF_IR)
    {
      if (fingerLostStart == 0)
        fingerLostStart = now;

      if (now - fingerLostStart >= FINGER_LOST_MS)
      {
        fingerPresent = false;

        fingerLostStart = 0;
        fingerDetectStart = 0;

        if (state == STATE_MEASURING)
          enterWaiting();
      }
    }
    else
    {
      fingerLostStart = 0;
    }
  }
}

// =====================================================================
//                   PROCESS MEASUREMENT SAMPLE
// =====================================================================

void processMeasurementSample(uint32_t red, uint32_t ir)
{
  // Loc song van cap nhat o MOI mau cam bien.
  updateWaveFilter(ir);

  // Ve mot doan ngam theo thoi gian thuc; phan tich nhan du moi mau.
  // Hoanh do duoc tinh theo elapsed ms nen khong bi chay het do thi som.
  uint32_t nowMs = millis();
  if (!wavePlotFull &&
      (lastWaveDrawMs == 0 || nowMs - lastWaveDrawMs >= WAVE_DRAW_INTERVAL_MS))
  {
    lastWaveDrawMs = nowMs;
    drawWaveSample();
  }

  // Thuat toan van nhan DAY DU tat ca mau.
  addSampleToAlgorithmBuffer(red, ir);
}

// =====================================================================
//                      ALGORITHM BUFFER
// =====================================================================

void resetAlgorithmBuffer()
{
  memset(irRing, 0, sizeof(irRing));
  memset(redRing, 0, sizeof(redRing));

  memset(irLinear, 0, sizeof(irLinear));
  memset(redLinear, 0, sizeof(redLinear));

  ringWrite = 0;
  ringCount = 0;

  samplesSinceAlgorithm = 0;
  firstAlgorithmDone = false;

  algoSpO2 = -999;
  algoHeartRate = -999;

  validSpO2 = 0;
  validHeartRate = 0;
}

void addSampleToAlgorithmBuffer(uint32_t red, uint32_t ir)
{
  redRing[ringWrite] = red;
  irRing[ringWrite] = ir;

  ringWrite++;

  if (ringWrite >= ALGO_BUFFER_SIZE)
    ringWrite = 0;

  if (ringCount < ALGO_BUFFER_SIZE)
    ringCount++;

  if (ringCount < ALGO_BUFFER_SIZE)
    return;

  if (!firstAlgorithmDone)
  {
    runMaximAlgorithm();

    firstAlgorithmDone = true;
    samplesSinceAlgorithm = 0;

    return;
  }

  samplesSinceAlgorithm++;

  if (samplesSinceAlgorithm >= ALGO_STEP_SAMPLES)
  {
    samplesSinceAlgorithm = 0;
    runMaximAlgorithm();
  }
}

void linearizeRingBuffer()
{
  for (uint16_t i = 0; i < ALGO_BUFFER_SIZE; i++)
  {
    uint16_t src = ringWrite + i;

    if (src >= ALGO_BUFFER_SIZE)
      src -= ALGO_BUFFER_SIZE;

    irLinear[i] = irRing[src];
    redLinear[i] = redRing[src];
  }
}

void runMaximAlgorithm()
{
  linearizeRingBuffer();

  maxim_heart_rate_and_oxygen_saturation(
    irLinear,
    ALGO_BUFFER_SIZE,
    redLinear,
    &algoSpO2,
    &validSpO2,
    &algoHeartRate,
    &validHeartRate
  );

  Serial.print("HR=");
  Serial.print(algoHeartRate);
  Serial.print(" valid=");
  Serial.print(validHeartRate);

  Serial.print(" | SpO2=");
  Serial.print(algoSpO2);
  Serial.print(" valid=");
  Serial.println(validSpO2);

  if (algorithmResultAcceptable())
  {
    acceptAlgorithmResult(algoHeartRate, algoSpO2);
  }
}

// =====================================================================
//                         RESULT VALIDATION
// =====================================================================

bool algorithmResultAcceptable()
{
  if (!validHeartRate || !validSpO2)
    return false;

  // Khong loai BPM ngoai 35-220 neu thuat toan danh dau hop le.
  // Nguong canh bao 60-200 doc lap voi kiem tra du lieu.
  if (algoHeartRate <= 0)
    return false;

  if (algoSpO2 < 70 || algoSpO2 > 100)
    return false;

  if (!fingerPresent)
    return false;

  return true;
}

void acceptAlgorithmResult(int hr, int spo2)
{
  hrHistory[historyWrite] = (float)hr;
  spo2History[historyWrite] = (float)spo2;

  historyWrite++;

  if (historyWrite >= RESULT_HISTORY)
    historyWrite = 0;

  if (validResultCount < RESULT_HISTORY)
    validResultCount++;

  liveHR = medianIntFromFloat(hrHistory, validResultCount);
  liveSpO2 = medianIntFromFloat(spo2History, validResultCount);
  lastValidReadingMs = millis();
  serviceAlarm();
  updateWebSnapshot(true); // Gui live ngay khi thuat toan co ket qua moi
}

// =====================================================================
//                         FILTER HELPERS
// =====================================================================

int medianIntFromFloat(const float *data, uint8_t count)
{
  if (count == 0)
    return 0;

  if (count > RESULT_HISTORY)
    count = RESULT_HISTORY;

  float temp[RESULT_HISTORY];

  for (uint8_t i = 0; i < count; i++)
    temp[i] = data[i];

  for (uint8_t i = 0; i < count - 1; i++)
  {
    for (uint8_t j = i + 1; j < count; j++)
    {
      if (temp[j] < temp[i])
      {
        float swapValue = temp[i];
        temp[i] = temp[j];
        temp[j] = swapValue;
      }
    }
  }

  float median;

  if (count & 1)
    median = temp[count / 2];
  else
    median = (temp[(count / 2) - 1] + temp[count / 2]) * 0.5f;

  return (int)(median + 0.5f);
}

int minIntFromFloat(const float *data, uint8_t count)
{
  if (count == 0)
    return 0;

  float value = data[0];

  for (uint8_t i = 1; i < count; i++)
  {
    if (data[i] < value)
      value = data[i];
  }

  return (int)(value + 0.5f);
}

int maxIntFromFloat(const float *data, uint8_t count)
{
  if (count == 0)
    return 0;

  float value = data[0];

  for (uint8_t i = 1; i < count; i++)
  {
    if (data[i] > value)
      value = data[i];
  }

  return (int)(value + 0.5f);
}

bool readingsStable()
{
  if (validResultCount < MIN_VALID_RESULTS)
    return false;

  int hrMin = minIntFromFloat(hrHistory, validResultCount);
  int hrMax = maxIntFromFloat(hrHistory, validResultCount);

  int spo2Min = minIntFromFloat(spo2History, validResultCount);
  int spo2Max = maxIntFromFloat(spo2History, validResultCount);

  return ((hrMax - hrMin) <= 8) &&
         ((spo2Max - spo2Min) <= 2);
}

// =====================================================================
//                           WAVE FILTER
// =====================================================================

void updateWaveFilter(uint32_t ir)
{
  if (waveDC == 0.0)
  {
    waveDC = (double)ir;
    waveSmooth = 0.0;
    waveFiltered = 0.0;
    waveEnvelope = 250.0;
    waveDisplay = 0.0;
  }

  // Tach thanh phan DC. Alpha lon hon ban monitor de duong PPG
  // giu duoc bien doi ngan han va trong giong line plot hon.
  waveDC += 0.020 * ((double)ir - waveDC);

  double ac = (double)ir - waveDC;

  // Loc vua phai: bo nhieu cao tan qua manh nhung khong lam song qua tron.
  waveSmooth   += 0.42 * (ac - waveSmooth);
  waveFiltered += 0.58 * (waveSmooth - waveFiltered);

  // Lop hien thi rat nhe de tranh cac doan gap qua giat tren TFT.
  waveDisplay += 0.68 * (waveFiltered - waveDisplay);

  double amplitude = fabs(waveDisplay);

  // Auto scale: tang nhanh khi bien do lon, giam cham khi tin hieu nho lai.
  if (amplitude > waveEnvelope)
    waveEnvelope = 0.82 * waveEnvelope + 0.18 * amplitude;
  else
    waveEnvelope *= 0.9985;

  if (waveEnvelope < 250.0)
    waveEnvelope = 250.0;
}

// =====================================================================
//                       WAVE DRAW - NO FLICKER
// =====================================================================

// =====================================================================
//                  PPG PLOT - MATLAB STYLE
// =====================================================================

void drawPPGGrid()
{
  const int w = GRAPH_RIGHT - GRAPH_LEFT + 1;
  const int h = GRAPH_BOTTOM - GRAPH_TOP + 1;

  // Nen trang nhu vung axes cua MATLAB.
  tft.fillRect(GRAPH_LEFT, GRAPH_TOP, w, h, C_GRAPH);

  // Khung truc.
  tft.drawRect(GRAPH_LEFT, GRAPH_TOP, w, h, C_BORDER);

  // Tick tren + duoi, cach nhau 58 px (~0, 50, 100, 150 theo hinh mau).
  for (int x = GRAPH_LEFT + 2; x < GRAPH_RIGHT; x += 58)
  {
    tft.drawFastVLine(x, GRAPH_TOP, 6, C_BORDER);
    tft.drawFastVLine(x, GRAPH_BOTTOM - 5, 6, C_BORDER);
  }

  // Tick trai + phai, khong ve grid day dac.
  for (int y = GRAPH_TOP + 3; y < GRAPH_BOTTOM; y += 17)
  {
    tft.drawFastHLine(GRAPH_LEFT, y, 6, C_BORDER);
    tft.drawFastHLine(GRAPH_RIGHT - 5, y, 6, C_BORDER);
  }

  // Duong zero rat nhat de de nhin song dao dong quanh tam.
  tft.drawFastHLine(
    GRAPH_LEFT + 1,
    GRAPH_CENTER,
    w - 2,
    C_GRID_MINOR
  );
}

void restorePPGGridColumn(int x)
{
  if (x < GRAPH_LEFT || x > GRAPH_RIGHT)
    return;

  // Xoa vet song cu ve nen plot.
  tft.drawFastVLine(
    x,
    GRAPH_TOP + 1,
    GRAPH_BOTTOM - GRAPH_TOP - 1,
    C_GRAPH
  );

  // Phuc hoi duong zero.
  if (GRAPH_CENTER > GRAPH_TOP && GRAPH_CENTER < GRAPH_BOTTOM)
    tft.drawPixel(x, GRAPH_CENTER, C_GRID_MINOR);

  // Phuc hoi vien tren/duoi.
  tft.drawPixel(x, GRAPH_TOP, C_BORDER);
  tft.drawPixel(x, GRAPH_BOTTOM, C_BORDER);

  // Phuc hoi tick neu cot nay trung vi tri tick.
  int rel = x - (GRAPH_LEFT + 2);
  if (rel >= 0 && (rel % 58) == 0)
  {
    for (int dy = 0; dy < 6; dy++)
    {
      tft.drawPixel(x, GRAPH_TOP + dy, C_BORDER);
      tft.drawPixel(x, GRAPH_BOTTOM - dy, C_BORDER);
    }
  }
}

// =====================================================================
//                 PPG WAVE - THIN BLUE LINE PLOT
// =====================================================================

void drawWaveSample()
{
  if (state != STATE_MEASURING || wavePlotFull) return;

  // Map hoanh do theo thoi gian that, khong theo so lan loop: song se
  // trai dai du 15s va khong bi dung som khi cam bien tra mau nhanh.
  uint32_t elapsed = millis() - measurementStartMs;
  if (elapsed > HARD_TIMEOUT_MS) elapsed = HARD_TIMEOUT_MS;
  int x = GRAPH_LEFT + (int)((uint64_t)elapsed * (GRAPH_RIGHT - GRAPH_LEFT) / HARD_TIMEOUT_MS);
  if (x <= waveX) return;

  double normalized = waveDisplay / waveEnvelope;
  if (normalized > 1.0) normalized = 1.0;
  if (normalized < -1.0) normalized = -1.0;
  int y = GRAPH_CENTER - (int)(normalized * 36.0);
  if (y < GRAPH_TOP + 3) y = GRAPH_TOP + 3;
  if (y > GRAPH_BOTTOM - 3) y = GRAPH_BOTTOM - 3;

  if (waveX < GRAPH_LEFT)
    tft.drawPixel(x, y, C_WAVE);
  else
    tft.drawLine(waveX, wavePrevY, x, y, C_WAVE);

  wavePrevY = y;
  waveX = x;
  wavePlotFull = waveX >= GRAPH_RIGHT;
}

// =====================================================================
//                          STATE MACHINE
// =====================================================================

void updateStateMachine()
{
  if (state == STATE_MEASURING)
  {
    uint32_t elapsed = millis() - measurementStartMs;

    if (elapsed >= MIN_MEASURE_MS &&
        validResultCount >= MIN_VALID_RESULTS &&
        readingsStable())
    {
      finishMeasurement(true);
      return;
    }

    if (elapsed >= SOFT_TIMEOUT_MS &&
        validResultCount >= MIN_VALID_RESULTS)
    {
      finishMeasurement(false);
      return;
    }

    if (elapsed >= HARD_TIMEOUT_MS &&
        validResultCount < MIN_VALID_RESULTS)
    {
      failMeasurement();
      return;
    }
  }

  else if (state == STATE_RESULT)
  {
    if (millis() - resultStartMs >= RESULT_SHOW_MS)
    {
      requireFingerRemoval = true;
      fingerPresent = false;

      state = STATE_WAITING;

      resetAlgorithmBuffer();
      serviceAlarm();
      updateWebSnapshot(true);

      drawWaitingScreen();
    }
  }
}

// =====================================================================
//                         START / FINISH
// =====================================================================

void startMeasurement()
{
  state = STATE_MEASURING;
  measurementFailed = false;

  measurementStartMs = millis();

  resetAlgorithmBuffer();

  memset(hrHistory, 0, sizeof(hrHistory));
  memset(spo2History, 0, sizeof(spo2History));

  validResultCount = 0;
  historyWrite = 0;

  liveHR = 0;
  liveSpO2 = 0;
  lastValidReadingMs = 0;

  finalHR = 0;
  finalSpO2 = 0;

  waveDC = 0.0;
  waveSmooth = 0.0;
  waveFiltered = 0.0;
  waveEnvelope = 250.0;
  waveDisplay = 0.0;

  waveX = GRAPH_LEFT - 1;
  wavePrevY = GRAPH_CENTER;
  lastWaveDrawMs = 0;
  wavePlotFull = false;

  lastDrawnHR = -1000;
  lastDrawnSpO2 = -1000;
  lastDrawnProgress = -1000;
  lastSignalState = -1000;

  serviceAlarm();
  updateWebSnapshot(true);

  drawMeasuringScreen();

  Serial.println("===== START MEASUREMENT =====");
}

void finishMeasurement(bool stableResult)
{
  finalHR = medianIntFromFloat(hrHistory, validResultCount);
  finalSpO2 = medianIntFromFloat(spo2History, validResultCount);

  state = STATE_RESULT;
  measurementFailed = false;

  resultStartMs = millis();
  lastResultCountdown = -1000;

  serviceAlarm();
  updateWebSnapshot(true);
  // Xep hang ket qua truoc khi ve TFT; khong xep hang cac gia tri live.
  queueResultForWeb(finalHR, finalSpO2);

  drawResultScreen();

  Serial.print("FINAL HR=");
  Serial.print(finalHR);
  Serial.print(" SpO2=");
  Serial.println(finalSpO2);

  (void)stableResult;
}

void failMeasurement()
{
  state = STATE_RESULT;
  measurementFailed = true;

  resultStartMs = millis();
  lastResultCountdown = -1000;

  finalHR = 0;
  finalSpO2 = 0;

  serviceAlarm();
  updateWebSnapshot(true);
  drawFailureScreen();
}

void enterWaiting()
{
  state = STATE_WAITING;
  measurementFailed = false;

  fingerPresent = false;

  fingerDetectStart = 0;
  fingerLostStart = 0;

  resetAlgorithmBuffer();
  lastResultCountdown = -1000;

  serviceAlarm();
  updateWebSnapshot(true);
  drawWaitingScreen();
}


// =====================================================================
//                    FREEFONT - SO DEP HON
// =====================================================================

void drawCenteredFontText(
  const char *text,
  int x, int y, int w, int h,
  uint16_t fg, uint16_t bg,
  const GFXfont *font
)
{
  tft.fillRect(x, y, w, h, bg);

  tft.setFont(font);
  tft.setTextSize(1);
  tft.setTextColor(fg);

  int16_t x1, y1;
  uint16_t tw, th;

  tft.getTextBounds(text, 0, 0, &x1, &y1, &tw, &th);

  int16_t cx = x + (w - (int)tw) / 2 - x1;
  int16_t cy = y + (h - (int)th) / 2 - y1;

  tft.setCursor(cx, cy);
  tft.print(text);

  tft.setFont();
  tft.setTextSize(1);
}

void drawCenteredFontNumber(
  int value,
  int x, int y, int w, int h,
  uint16_t fg, uint16_t bg,
  const GFXfont *font
)
{
  char buf[8];
  snprintf(buf, sizeof(buf), "%d", value);

  drawCenteredFontText(
    buf,
    x, y, w, h,
    fg, bg,
    font
  );
}

// =====================================================================
//             DEFAULT FONT - CENTERED / SAFE INSIDE BOX
// =====================================================================

void drawCenteredBuiltinText(
  const char *text,
  int x, int y, int w, int h,
  uint8_t textSize,
  uint16_t fg, uint16_t bg
)
{
  // Xoa dung vung duoc cap, sau do can giua theo bounding box.
  // Cac vung text trong UI deu duoc cap kich thuoc co dinh de tranh tran khung.
  tft.fillRect(x, y, w, h, bg);

  tft.setFont();
  tft.setTextSize(textSize);
  tft.setTextColor(fg, bg);

  int16_t x1, y1;
  uint16_t tw, th;
  tft.getTextBounds(text, 0, 0, &x1, &y1, &tw, &th);

  int16_t cx = x + (w - (int)tw) / 2 - x1;
  int16_t cy = y + (h - (int)th) / 2 - y1;

  if (cx < x + 1) cx = x + 1;
  if (cy < y + 1) cy = y + 1;

  tft.setCursor(cx, cy);
  tft.print(text);

  tft.setTextSize(1);
}

// =====================================================================
//                          SMALL ICONS
// =====================================================================

void drawHeartIcon(int cx, int cy, uint16_t color)
{
  tft.fillCircle(cx - 8, cy - 5, 9, color);
  tft.fillCircle(cx + 8, cy - 5, 9, color);

  tft.fillTriangle(
    cx - 17, cy - 2,
    cx + 17, cy - 2,
    cx, cy + 18,
    color
  );
}

void drawFingerSensorIcon(int x, int y)
{
  // Sensor
  tft.fillRoundRect(x, y + 24, 56, 24, 6, C_BLUE_SOFT);
  tft.drawRoundRect(x, y + 24, 56, 24, 6, C_BLUE);

  tft.fillCircle(x + 28, y + 36, 5, C_RED);

  // Finger
  tft.fillRoundRect(x + 19, y, 18, 37, 9, C_CARD);
  tft.drawRoundRect(x + 19, y, 18, 37, 9, C_MUTED);

  // Contact arrow
  tft.drawLine(x + 47, y + 5, x + 47, y + 20, C_BLUE);
  tft.fillTriangle(
    x + 43, y + 17,
    x + 51, y + 17,
    x + 47, y + 23,
    C_BLUE
  );
}

void drawOxygenIcon(int x, int y, uint16_t color)
{
  tft.drawCircle(x, y, 8, color);
  tft.setTextSize(1);
  tft.setTextColor(color);
  tft.setCursor(x - 5, y - 3);
  tft.print("O2");
}

void drawPulseIcon(int x, int y, uint16_t color)
{
  tft.drawLine(x - 10, y, x - 5, y, color);
  tft.drawLine(x - 5, y, x - 1, y - 7, color);
  tft.drawLine(x - 1, y - 7, x + 4, y + 8, color);
  tft.drawLine(x + 4, y + 8, x + 8, y, color);
  tft.drawLine(x + 8, y, x + 13, y, color);
}

// =====================================================================
//                        WAITING SCREEN
// =====================================================================

void drawWaitingScreen()
{
  tft.setFont();
  tft.setTextSize(1);
  tft.fillScreen(C_BG);

  drawHeader("HEART & OXYGEN");

  // ==========================================================
  // MAIN CARD - bo cuc moi, moi dong chu co vung rieng
  // ==========================================================
  tft.fillRoundRect(10, 46, 300, 139, 15, C_CARD);
  tft.drawRoundRect(10, 46, 300, 139, 15, C_BORDER);

  // Panel icon ben trai
  tft.fillRoundRect(21, 58, 82, 114, 13, C_BLUE_SOFT);
  drawFingerSensorIcon(34, 77);

  tft.fillCircle(
    62, 157, 5,
    requireFingerRemoval ? C_AMBER : C_GREEN
  );

  drawCenteredBuiltinText(
    requireFingerRemoval ? "CHO NHAC TAY" : "CAM BIEN OK",
    25, 143, 74, 20,
    1,
    requireFingerRemoval ? C_AMBER : C_GREEN,
    C_BLUE_SOFT
  );

  // Khu noi dung ben phai: x=114..299
  drawCenteredBuiltinText(
    "PULSE OXIMETER",
    117, 57, 178, 17,
    1, C_MUTED, C_CARD
  );

  if (requireFingerRemoval)
  {
    drawCenteredFontText(
      "NHAC TAY",
      116, 76, 180, 39,
      C_AMBER, C_CARD,
      &FreeSansBold18pt7b
    );

    tft.fillCircle(126, 126, 8, C_AMBER_SOFT);
    drawCenteredBuiltinText("1", 120, 120, 12, 12, 1, C_AMBER, C_AMBER_SOFT);
    drawCenteredBuiltinText("ROI CAM BIEN", 139, 117, 151, 18, 1, C_TEXT, C_CARD);

    tft.fillCircle(126, 150, 8, C_BLUE_SOFT);
    drawCenteredBuiltinText("2", 120, 144, 12, 12, 1, C_BLUE, C_BLUE_SOFT);
    drawCenteredBuiltinText("DAT TAY LAI DE DO", 139, 141, 151, 18, 1, C_TEXT, C_CARD);
  }
  else
  {
    drawCenteredFontText(
      "SAN SANG",
      116, 76, 180, 39,
      C_BLUE, C_CARD,
      &FreeSansBold18pt7b
    );

    tft.fillCircle(126, 126, 8, C_BLUE_SOFT);
    drawCenteredBuiltinText("1", 120, 120, 12, 12, 1, C_BLUE, C_BLUE_SOFT);
    drawCenteredBuiltinText("DAT NGON TAY LEN CAM BIEN", 139, 117, 151, 18, 1, C_TEXT, C_CARD);

    tft.fillCircle(126, 150, 8, C_GREEN_SOFT);
    drawCenteredBuiltinText("2", 120, 144, 12, 12, 1, C_GREEN, C_GREEN_SOFT);
    drawCenteredBuiltinText("GIU TAY YEN KHI DANG DO", 139, 141, 151, 18, 1, C_TEXT, C_CARD);
  }

  // ==========================================================
  // BOTTOM STATUS - 3 vung rieng
  // ==========================================================
  tft.fillRoundRect(10, 194, 300, 36, 11, C_HEADER);
  tft.drawRoundRect(10, 194, 300, 36, 11, C_BORDER);

  tft.fillCircle(23, 212, 4, C_RED);
  drawCenteredBuiltinText("MAX30102", 31, 202, 72, 20, 1, C_TEXT, C_HEADER);

  tft.drawFastVLine(111, 201, 22, C_GRID_MAJOR);

  tft.fillCircle(125, 212, 4, (rtcReady && rtcTimeValid) ? C_GREEN : C_AMBER);
  drawCenteredBuiltinText(
    (rtcReady && rtcTimeValid) ? "RTC OK" : "CHO NTP",
    133, 202, 60, 20,
    1, C_TEXT, C_HEADER
  );

  tft.drawFastVLine(199, 201, 22, C_GRID_MAJOR);

  uint16_t readyBg = requireFingerRemoval ? C_AMBER_SOFT : C_GREEN_SOFT;
  uint16_t readyFg = requireFingerRemoval ? C_AMBER : C_GREEN;
  tft.fillRoundRect(207, 201, 94, 22, 10, readyBg);
  drawCenteredBuiltinText(
    requireFingerRemoval ? "NHAC TAY" : "SAN SANG DO",
    211, 204, 86, 16,
    1, readyFg, readyBg
  );

  updateClock(true);
}

// =====================================================================
//                       MEASURING SCREEN
// =====================================================================

void drawMeasuringScreen()
{
  tft.setFont();
  tft.setTextSize(1);
  tft.fillScreen(C_BG);

  drawHeader("PPG SIGNAL");

  // ======================= HR CARD ===========================
  tft.fillRoundRect(8, 44, 148, 69, 10, C_CARD);
  tft.drawRoundRect(8, 44, 148, 69, 10, C_BORDER);

  drawPulseIcon(27, 59, C_RED);

  tft.setTextColor(C_MUTED);
  tft.setCursor(45, 56);
  tft.print("HEART RATE");

  drawCenteredFontText(
    "--", 18, 69, 92, 36,
    C_RED, C_CARD,
    &FreeSansBold18pt7b
  );

  tft.setFont();
  tft.setTextSize(1);
  tft.setTextColor(C_MUTED);
  tft.setCursor(116, 96);
  tft.print("BPM");

  // ====================== SpO2 CARD ==========================
  tft.fillRoundRect(164, 44, 148, 69, 10, C_CARD);
  tft.drawRoundRect(164, 44, 148, 69, 10, C_BORDER);

  drawOxygenIcon(184, 59, C_BLUE);

  tft.setTextColor(C_MUTED);
  tft.setCursor(200, 56);
  tft.print("SpO2");

  drawCenteredFontText(
    "--", 174, 69, 101, 36,
    C_BLUE, C_CARD,
    &FreeSansBold18pt7b
  );

  tft.setFont();
  tft.setTextSize(1);
  tft.setTextColor(C_MUTED);
  tft.setCursor(292, 96);
  tft.print("%");

  // ================= STATUS + PROGRESS =======================
  tft.fillRoundRect(8, 119, 304, 19, 8, C_CARD);
  tft.drawRoundRect(8, 119, 304, 19, 8, C_BORDER);

  tft.fillCircle(20, 128, 3, C_BLUE);
  tft.setTextColor(C_MUTED);
  tft.setCursor(29, 125);
  tft.print("DANG LAY TIN HIEU");

  // Thanh tien trinh nam rieng ben phai. Khong in them chu trong
  // vung nay de tranh progress bar de len chu nhu ban truoc.
  tft.drawRoundRect(158, 124, 144, 9, 4, C_GRID_MAJOR);

  // ========================= GRAPH ===========================
  drawPPGGrid();

  updateClock(true);
}

// =====================================================================
//                        MEASURING UI UPDATE
// =====================================================================

void updateMeasuringUI()
{
  if (state != STATE_MEASURING)
    return;

  uint32_t now = millis();

  if (now - lastUiUpdateMs < 100)
    return;

  lastUiUpdateMs = now;

  if (validResultCount > 0 && now - lastValidReadingMs >= LIVE_VALID_TIMEOUT_MS)
  {
    liveHR = 0;
    liveSpO2 = 0;
  }
  drawLiveNumbers();
  drawSignalStatus();
  drawProgressBar();
}

void drawLiveNumbers()
{
  if (liveHR != lastDrawnHR)
  {
    lastDrawnHR = liveHR;

    if (liveHR > 0)
      drawCenteredFontNumber(liveHR, 18, 69, 92, 36, C_RED, C_CARD, &FreeSansBold18pt7b);
    else
      drawCenteredFontText("--", 18, 69, 92, 36, C_RED, C_CARD, &FreeSansBold18pt7b);
  }

  if (liveSpO2 != lastDrawnSpO2)
  {
    lastDrawnSpO2 = liveSpO2;

    if (liveSpO2 > 0)
      drawCenteredFontNumber(liveSpO2, 174, 69, 101, 36, C_BLUE, C_CARD, &FreeSansBold18pt7b);
    else
      drawCenteredFontText("--", 174, 69, 101, 36, C_BLUE, C_CARD, &FreeSansBold18pt7b);
  }
}

void drawSignalStatus()
{
  int signalState;

  // 0 = collecting, 1 = stable, 2 = stabilizing, 3 = keep still
  if (!firstAlgorithmDone)
    signalState = 0;
  else if (validResultCount > 0 && millis() - lastValidReadingMs >= LIVE_VALID_TIMEOUT_MS)
    signalState = 3;
  else if (validResultCount >= MIN_VALID_RESULTS && readingsStable())
    signalState = 1;
  else if (validResultCount > 0)
    signalState = 2;
  else
    signalState = 3;

  if (signalState == lastSignalState)
    return;

  lastSignalState = signalState;

  // Chi xoa khu vuc CHU trang thai ben trai, khong cham vao progress bar.
  tft.fillRect(12, 121, 140, 15, C_CARD);
  tft.setTextSize(1);

  switch (signalState)
  {
    case 0:
      tft.fillCircle(20, 128, 3, C_BLUE);
      tft.setTextColor(C_BLUE);
      tft.setCursor(29, 125);
      tft.print("DANG LAY TIN HIEU");
      break;

    case 1:
      tft.fillCircle(20, 128, 3, C_GREEN);
      tft.setTextColor(C_GREEN);
      tft.setCursor(29, 125);
      tft.print("TIN HIEU TOT");
      break;

    case 2:
      tft.fillCircle(20, 128, 3, C_AMBER);
      tft.setTextColor(C_AMBER);
      tft.setCursor(29, 125);
      tft.print("DANG ON DINH");
      break;

    default:
      tft.fillCircle(20, 128, 3, C_RED);
      tft.setTextColor(C_RED);
      tft.setCursor(29, 125);
      tft.print("GIU YEN NGON TAY");
      break;
  }
}

void drawProgressBar()
{
  uint32_t elapsed = millis() - measurementStartMs;

  int progress;

  if (!firstAlgorithmDone)
  {
    progress = (int)((elapsed * 45UL) / 4000UL);

    if (progress > 45)
      progress = 45;
  }
  else
  {
    progress = 45 + validResultCount * 11;

    if (readingsStable())
      progress = 100;

    if (progress > 100)
      progress = 100;
  }

  if (lastDrawnProgress >= 0 &&
      abs(progress - lastDrawnProgress) < 2)
  {
    return;
  }

  lastDrawnProgress = progress;

  // Nam tron trong khung (158,124)-(302,133), tach hoan toan khoi chu.
  const int x = 161;
  const int y = 127;
  const int w = 138;
  const int h = 3;

  // Xoa phan long thanh truoc moi lan cap nhat.
  tft.fillRect(x, y, w, h, C_CARD);

  int fillWidth = (w * progress) / 100;

  if (fillWidth > 0)
  {
    uint16_t barColor = (progress >= 100) ? C_GREEN : C_BLUE;
    tft.fillRect(x, y, fillWidth, h, barColor);
  }
}

// =====================================================================
//                         RESULT SCREEN
// =====================================================================

void drawResultScreen()
{
  tft.setFont();
  tft.setTextSize(1);
  tft.fillScreen(C_BG);

  drawHeader("KET QUA DO");

  // Banner hoan tat
  bool abnormal = isHeartRateAlarm(finalHR);
  uint16_t bannerBg = abnormal ? C_RED_SOFT : C_GREEN_SOFT;
  uint16_t bannerFg = abnormal ? C_RED : C_GREEN;
  tft.fillRoundRect(10, 45, 300, 31, 11, bannerBg);
  tft.fillCircle(27, 60, 6, bannerFg);
  drawCenteredBuiltinText(abnormal ? "CANH BAO" : "DA HOAN TAT", 39, 50, 87, 20, 1, bannerFg, bannerBg);
  drawCenteredBuiltinText(abnormal ? (finalHR < HR_ALARM_LOW ? "NHIP TIM DUOI 60" : "NHIP TIM TREN 200") : "TRUNG VI 3-5 LAN DO", 133, 50, 163, 20, 1, bannerFg, bannerBg);

  // ==========================================================
  // TRAI: HEART RATE
  // ==========================================================
  tft.fillRoundRect(10, 84, 145, 111, 14, C_RED_SOFT);
  tft.drawRoundRect(10, 84, 145, 111, 14, C_RED);

  drawPulseIcon(30, 103, C_RED);
  drawCenteredBuiltinText("HEART RATE", 47, 94, 96, 18, 1, C_RED, C_RED_SOFT);

  drawCenteredFontNumber(
    finalHR,
    17, 113, 102, 51,
    C_RED, C_RED_SOFT,
    &FreeSansBold24pt7b
  );

  drawCenteredBuiltinText("BPM", 119, 137, 30, 18, 1, C_RED, C_RED_SOFT);
  drawCenteredBuiltinText("Nhip tim", 24, 169, 117, 18, 1, C_MUTED, C_RED_SOFT);

  // ==========================================================
  // PHAI: SpO2
  // ==========================================================
  tft.fillRoundRect(165, 84, 145, 111, 14, C_BLUE_SOFT);
  tft.drawRoundRect(165, 84, 145, 111, 14, C_BLUE);

  drawOxygenIcon(185, 103, C_BLUE);
  drawCenteredBuiltinText("SpO2", 202, 94, 88, 18, 1, C_BLUE, C_BLUE_SOFT);

  drawCenteredFontNumber(
    finalSpO2,
    173, 113, 102, 51,
    C_BLUE, C_BLUE_SOFT,
    &FreeSansBold24pt7b
  );

  drawCenteredBuiltinText("%", 278, 137, 25, 18, 2, C_BLUE, C_BLUE_SOFT);
  drawCenteredBuiltinText("Oxygen", 179, 169, 117, 18, 1, C_MUTED, C_BLUE_SOFT);

  // ==========================================================
  // FOOTER: countdown 10 -> 1
  // ==========================================================
  tft.fillRoundRect(10, 202, 300, 30, 11, C_CARD);
  tft.drawRoundRect(10, 202, 300, 30, 11, C_BORDER);

  drawCenteredBuiltinText("TU DONG TRO VE SAU", 18, 207, 116, 19, 1, C_MUTED, C_CARD);
  tft.fillRoundRect(140, 206, 72, 21, 9, C_BLUE_SOFT);
  drawCenteredBuiltinText("NHAC TAY", 220, 207, 78, 19, 1, C_BLUE, C_CARD);

  lastResultCountdown = -1000;
  updateResultCountdown();
  updateClock(true);
}

// =====================================================================
//                         FAILURE SCREEN
// =====================================================================

void drawFailureScreen()
{
  tft.setFont();
  tft.setTextSize(1);
  tft.fillScreen(C_BG);

  drawHeader("CAN DO LAI");

  tft.fillRoundRect(18, 53, 284, 139, 15, C_AMBER_SOFT);
  tft.drawRoundRect(18, 53, 284, 139, 15, C_AMBER);

  drawCenteredFontText(
    "TIN HIEU YEU",
    30, 65, 260, 39,
    C_AMBER, C_AMBER_SOFT,
    &FreeSansBold18pt7b
  );

  drawCenteredBuiltinText("DAT KIN DAU NGON TAY LEN CAM BIEN", 35, 111, 250, 18, 1, C_TEXT, C_AMBER_SOFT);
  drawCenteredBuiltinText("GIU TAY YEN - KHONG AN QUA MANH", 35, 135, 250, 18, 1, C_TEXT, C_AMBER_SOFT);
  drawCenteredBuiltinText("HE THONG SE SAN SANG DO LAI", 35, 159, 250, 18, 1, C_MUTED, C_AMBER_SOFT);

  tft.fillRoundRect(10, 202, 300, 30, 11, C_CARD);
  tft.drawRoundRect(10, 202, 300, 30, 11, C_BORDER);

  drawCenteredBuiltinText("THU LAI SAU", 20, 207, 105, 19, 1, C_MUTED, C_CARD);
  tft.fillRoundRect(132, 206, 72, 21, 9, C_AMBER_SOFT);
  drawCenteredBuiltinText("GIU YEN TAY", 212, 207, 86, 19, 1, C_AMBER, C_CARD);

  lastResultCountdown = -1000;
  updateResultCountdown();
  updateClock(true);
}

// =====================================================================
//                    RESULT / FAILURE COUNTDOWN
// =====================================================================

void updateResultCountdown()
{
  if (state != STATE_RESULT)
    return;

  uint32_t elapsed = millis() - resultStartMs;

  int remaining = 0;
  if (elapsed < RESULT_SHOW_MS)
  {
    remaining = (int)((RESULT_SHOW_MS - elapsed + 999UL) / 1000UL);
  }

  if (remaining < 0) remaining = 0;
  if (remaining > 10) remaining = 10;

  if (remaining == lastResultCountdown)
    return;

  lastResultCountdown = remaining;

  char buf[12];
  snprintf(buf, sizeof(buf), "%d GIAY", remaining);

  if (measurementFailed)
  {
    tft.fillRoundRect(132, 206, 72, 21, 9, C_AMBER_SOFT);
    drawCenteredBuiltinText(buf, 136, 209, 64, 15, 1, C_AMBER, C_AMBER_SOFT);
  }
  else
  {
    tft.fillRoundRect(140, 206, 72, 21, 9, C_BLUE_SOFT);
    drawCenteredBuiltinText(buf, 144, 209, 64, 15, 1, C_BLUE, C_BLUE_SOFT);
  }
}

// =====================================================================
//                         LED + BUZZER
// =====================================================================

void setStateLEDs(bool red, bool yellow, bool green)
{
  ledRedOn = red;
  ledYellowOn = yellow;
  ledGreenOn = green;

  digitalWrite(LED_RED, red ? HIGH : LOW);
  digitalWrite(LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(LED_GREEN, green ? HIGH : LOW);
}

bool isHeartRateAlarm(int hr)
{
  return hr > 0 && (hr < HR_ALARM_LOW || hr > HR_ALARM_HIGH);
}

void serviceAlarm()
{
  const uint32_t now = millis();
  const bool measuring = !sensorFatalError && state == STATE_MEASURING;
  const bool liveValid = measuring && fingerPresent && validResultCount > 0 &&
                         now - lastValidReadingMs < LIVE_VALID_TIMEOUT_MS;
  const bool resultValid = !sensorFatalError && state == STATE_RESULT &&
                           !measurementFailed && finalHR > 0;
  const bool shouldAlarm = (liveValid && isHeartRateAlarm(liveHR)) ||
                           (resultValid && isHeartRateAlarm(finalHR));

  if (shouldAlarm && !alarmActive) alarmStartMs = now;
  alarmActive = shouldAlarm;
  const bool red = alarmActive && ((now - alarmStartMs) / RED_BLINK_INTERVAL_MS % 2 == 0);
  const bool green = resultValid && !alarmActive;
  if (red != ledRedOn || measuring != ledYellowOn || green != ledGreenOn)
    setStateLEDs(red, measuring, green);

  // Buzzer active HIGH: keu lien tuc khi canh bao, tat khi het canh bao.
  if (buzzerOn != alarmActive)
  {
    buzzerOn = alarmActive;
    digitalWrite(BUZZER_PIN, buzzerOn ? HIGH : LOW);
  }
}

// =====================================================================
//                  WIFI + WEB V2.2 / V2.3 / V2.4
// =====================================================================

void loadWifiFromNVS()
{
  xheartPrefs.begin("xheart", true);
  wifiSSID = xheartPrefs.getString("ssid", "");
  wifiPassword = xheartPrefs.getString("pass", "");
  wifiConfigVersion = xheartPrefs.getUInt("cfgver", 0);
  wifiLocalOverridePending = xheartPrefs.getBool("localsync", false);
  xheartPrefs.end();

  if (wifiSSID.length() == 0)
  {
    wifiSSID = BOOTSTRAP_WIFI_SSID;
    wifiPassword = BOOTSTRAP_WIFI_PASSWORD;
    wifiConfigVersion = 0;
    wifiLocalOverridePending = false;
    Serial.println("[WIFI] NVS chua co Wi-Fi -> dung BOOTSTRAP lan dau.");
  }
}

void saveWifiToNVS(const String &ssid, const String &password, uint32_t version, bool localPending)
{
  xheartPrefs.begin("xheart", false);
  xheartPrefs.putString("ssid", ssid);
  xheartPrefs.putString("pass", password);
  xheartPrefs.putUInt("cfgver", version);
  xheartPrefs.putBool("localsync", localPending);
  xheartPrefs.end();

  wifiSSID = ssid;
  wifiPassword = password;
  wifiConfigVersion = version;
  wifiLocalOverridePending = localPending;
}

void beginStationConnection()
{
  Serial.print("[WIFI] Dang ket noi: ");
  Serial.println(wifiSSID);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false); // Giam do tre WiFi; tang muc tieu thu dien
  WiFi.begin(wifiSSID.c_str(), wifiPassword.c_str());
  wifiConnectStartedMs = millis();
  lastWiFiReconnectMs = millis();
}

void setupRescueRoutes()
{
  rescueServer.on("/", HTTP_GET, handleRescueRoot);
  rescueServer.on("/save", HTTP_POST, handleRescueSave);
  rescueServer.onNotFound(handleRescueRoot);
}

void handleRescueRoot()
{
  String html =
    "<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>XHeart Setup</title><style>body{font-family:Arial;background:#f2f4f6;margin:0;padding:24px}"
    ".box{max-width:420px;margin:auto;background:white;padding:22px;border-radius:16px;border:1px solid #ddd}"
    "input{width:100%;box-sizing:border-box;padding:11px;margin:6px 0 14px;border:1px solid #ccc;border-radius:9px}"
    "button{background:#0072bd;color:white;border:0;padding:12px 16px;border-radius:9px;font-weight:bold}</style></head><body>"
    "<div class='box'><h2>XHeart-Setup</h2><p>Nhap Wi-Fi de khoi phuc ket noi Internet.</p>"
    "<form method='post' action='/save'><label>SSID</label><input name='ssid' maxlength='32' required>"
    "<label>Mat khau</label><input type='password' name='password' maxlength='63'>"
    "<button type='submit'>Luu va khoi dong lai</button></form>"
    "<p>Dia chi: 192.168.4.1</p></div></body></html>";

  rescueServer.send(200, "text/html; charset=utf-8", html);
}

void handleRescueSave()
{
  String ssid = rescueServer.arg("ssid");
  String password = rescueServer.arg("password");
  ssid.trim();

  if (ssid.length() == 0 || ssid.length() > 32 || password.length() > 63)
  {
    rescueServer.send(400, "text/plain; charset=utf-8", "SSID / mat khau khong hop le.");
    return;
  }

  // version=0 + localsync=true: khi vao Internet thanh cong, ESP32 se dong bo
  // cau hinh cuc bo nay len server truoc khi nhan cau hinh remote.
  saveWifiToNVS(ssid, password, 0, true);

  rescueServer.send(200, "text/html; charset=utf-8",
                    "<h2>Da luu Wi-Fi.</h2><p>ESP32 dang khoi dong lai...</p>");
  delay(800);
  ESP.restart();
}

void startRescueAP()
{
  if (rescueAPActive)
    return;

  Serial.println("[WIFI] Khong vao duoc Wi-Fi -> mo XHeart-Setup");
  WiFi.mode(WIFI_AP_STA);

  if (WiFi.softAP(RESCUE_AP_SSID, RESCUE_AP_PASSWORD))
  {
    rescueAPActive = true;
    rescueServer.begin();

    Serial.print("[WIFI] Rescue AP: ");
    Serial.println(RESCUE_AP_SSID);
    Serial.print("[WIFI] IP: ");
    Serial.println(WiFi.softAPIP());
  }
}

void stopRescueAP()
{
  if (!rescueAPActive)
    return;

  rescueServer.stop();
  WiFi.softAPdisconnect(false);
  WiFi.mode(WIFI_STA);
  rescueAPActive = false;
  Serial.println("[WIFI] Tat Rescue AP.");
}

void initNetworkV24()
{
  loadWifiFromNVS();
  setupRescueRoutes();

  measurementQueue = xQueueCreate(5, sizeof(MeasurementPacket));
  if (measurementQueue == nullptr)
  {
    Serial.println("[WEB] LOI: khong tao duoc measurementQueue.");
  }

  beginStationConnection();

  if (xTaskCreatePinnedToCore(telemetryTask, "xheartData", 12288, nullptr,
                              1, &telemetryTaskHandle, 0) != pdPASS)
  {
    telemetryTaskHandle = nullptr;
    Serial.println("[WEB] LOI: khong tao duoc task telemetry.");
  }

  xTaskCreatePinnedToCore(
    networkTask,
    "xheartNet",
    12288,
    nullptr,
    1,
    &networkTaskHandle,
    0
  );
}

String getRtcDateTimeString()
{
  if (!rtcReady || lastClockYear < 0)
    return "";

  char buf[20];
  snprintf(
    buf, sizeof(buf),
    "%04d-%02d-%02d %02d:%02d:%02d",
    lastClockYear, lastClockMonth, lastClockDay,
    lastClockHour, lastClockMinute, lastClockSecond
  );

  return String(buf);
}

String stateToText(const TelemetrySnapshot &snap)
{
  if (snap.sensorFatalError || (snap.measurementFailed && snap.stateCode == STATE_RESULT))
    return "ERROR";
  switch (snap.stateCode)
  {
    case STATE_WAITING: return "WAITING";
    case STATE_MEASURING: return "MEASURING";
    case STATE_RESULT: return "RESULT";
    default: return "UNKNOWN";
  }
}

void updateWebSnapshot(bool force)
{
  const uint32_t now = millis();
  if (!force && now - lastWebSnapshotMs < 100) return;
  lastWebSnapshotMs = now;

  TelemetrySnapshot snap = {};
  snap.stateCode = (int)state;
  snap.fingerPresent = fingerPresent;
  snap.measurementFailed = measurementFailed;
  snap.sensorFatalError = sensorFatalError;
  snap.buzzerOn = buzzerOn;
  snap.ledRed = ledRedOn;
  snap.ledYellow = ledYellowOn;
  snap.ledGreen = ledGreenOn;
  snap.alarmActive = alarmActive;
  if (state == STATE_MEASURING && fingerPresent && validResultCount > 0 &&
      now - lastValidReadingMs < LIVE_VALID_TIMEOUT_MS)
  {
    snap.liveHR = liveHR;
    snap.liveSpO2 = liveSpO2;
  }
  if (state == STATE_RESULT && !measurementFailed)
  {
    snap.finalHR = finalHR;
    snap.finalSpO2 = finalSpO2;
  }
  String rtcText = getRtcDateTimeString();
  strncpy(snap.rtcTime, rtcText.c_str(), sizeof(snap.rtcTime) - 1);

  portENTER_CRITICAL(&telemetryMux);
  // Khong tao goi khan cap cho tung lan LED do chop; alarmActive la trang thai canh bao.
  bool changed = force || snap.stateCode != telemetrySnapshot.stateCode ||
      snap.fingerPresent != telemetrySnapshot.fingerPresent ||
      snap.measurementFailed != telemetrySnapshot.measurementFailed ||
      snap.sensorFatalError != telemetrySnapshot.sensorFatalError ||
      snap.alarmActive != telemetrySnapshot.alarmActive ||
      snap.liveHR != telemetrySnapshot.liveHR || snap.liveSpO2 != telemetrySnapshot.liveSpO2 ||
      snap.finalHR != telemetrySnapshot.finalHR || snap.finalSpO2 != telemetrySnapshot.finalSpO2;
  snap.revision = telemetrySnapshot.revision + (changed ? 1 : 0);
  telemetrySnapshot = snap;
  portEXIT_CRITICAL(&telemetryMux);
  if (changed && telemetryTaskHandle != nullptr) xTaskNotifyGive(telemetryTaskHandle);
}

void queueResultForWeb(int hr, int spo2)
{
  if (hr <= 0 || spo2 <= 0 || measurementQueue == nullptr)
    return;

  MeasurementPacket packet = {};
  packet.hr = hr;
  packet.spo2 = spo2;

  String rtcText = getRtcDateTimeString();
  strncpy(packet.rtcTime, rtcText.c_str(), sizeof(packet.rtcTime) - 1);

  if (xQueueSend(measurementQueue, &packet, 0) != pdTRUE)
  {
    // Neu hang doi day, bo ban cu nhat va giu ket qua moi.
    MeasurementPacket dropped;
    xQueueReceive(measurementQueue, &dropped, 0);
    xQueueSend(measurementQueue, &packet, 0);
  }

  if (telemetryTaskHandle != nullptr) xTaskNotifyGive(telemetryTaskHandle);

  Serial.print("[WEB] Xep hang HR=");
  Serial.print(hr);
  Serial.print(" SpO2=");
  Serial.println(spo2);
}

String urlEncode(const String &value)
{
  String out;
  const char *hex = "0123456789ABCDEF";

  for (size_t i = 0; i < value.length(); i++)
  {
    uint8_t c = (uint8_t)value[i];
    if ((c >= 'a' && c <= 'z') ||
        (c >= 'A' && c <= 'Z') ||
        (c >= '0' && c <= '9') ||
        c == '-' || c == '_' || c == '.' || c == '~')
    {
      out += (char)c;
    }
    else
    {
      out += '%';
      out += hex[(c >> 4) & 0x0F];
      out += hex[c & 0x0F];
    }
  }

  return out;
}

String urlDecode(const String &value)
{
  String out;
  for (size_t i = 0; i < value.length(); i++)
  {
    char c = value[i];
    if (c == '%' && i + 2 < value.length())
    {
      char h1 = value[i + 1];
      char h2 = value[i + 2];
      auto hexVal = [](char h) -> int {
        if (h >= '0' && h <= '9') return h - '0';
        if (h >= 'A' && h <= 'F') return h - 'A' + 10;
        if (h >= 'a' && h <= 'f') return h - 'a' + 10;
        return -1;
      };
      int a = hexVal(h1);
      int b = hexVal(h2);
      if (a >= 0 && b >= 0)
      {
        out += (char)((a << 4) | b);
        i += 2;
        continue;
      }
    }
    else if (c == '+')
    {
      out += ' ';
      continue;
    }
    out += c;
  }
  return out;
}

bool httpPostForm(const char *url, const String &body, String &response, uint16_t timeoutMs)
{
  if (WiFi.status() != WL_CONNECTED)
    return false;

  WiFiClientSecure client;
  client.setInsecure();

  HTTPClient http;
  http.setConnectTimeout(timeoutMs);
  http.setTimeout(timeoutMs);

  if (!http.begin(client, url))
    return false;

  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  int code = http.POST(body);
  response = http.getString();
  http.end();

  if (code < 200 || code >= 300)
  {
    Serial.print("[WEB] HTTP ");
    Serial.print(code);
    Serial.print(" -> ");
    Serial.println(response);
    return false;
  }

  return true;
}

bool sendHeartbeat()
{
  String body =
    "key=" + urlEncode(String(WEB_KEY)) +
    "&device_id=" + urlEncode(String(WEB_DEVICE_ID)) +
    "&firmware=" + urlEncode(String(FW_VERSION)) +
    "&wifi_rssi=" + String(WiFi.RSSI()) +
    "&wifi_ssid=" + urlEncode(WiFi.SSID()) +
    "&config_version=" + String(wifiConfigVersion.load());

  String response;
  return httpPostForm(WEB_HEARTBEAT_URL, body, response);
}

bool sendStatus(const TelemetrySnapshot &snap)
{

  String body =
    "key=" + urlEncode(String(WEB_KEY)) +
    "&device_id=" + urlEncode(String(WEB_DEVICE_ID)) +
    "&state=" + urlEncode(stateToText(snap)) +
    "&finger_present=" + String(snap.fingerPresent ? 1 : 0) +
    "&measurement_failed=" + String(snap.measurementFailed ? 1 : 0) +
    "&live_hr=" + String(snap.liveHR) +
    "&live_spo2=" + String(snap.liveSpO2) +
    "&final_hr=" + String(snap.finalHR) +
    "&final_spo2=" + String(snap.finalSpO2) +
    "&alarm_active=" + String(snap.alarmActive ? 1 : 0) +
    "&rtc_time=" + urlEncode(String(snap.rtcTime)) +
    "&buzzer=" + String(snap.buzzerOn ? 1 : 0) +
    "&led_red=" + String(snap.ledRed ? 1 : 0) +
    "&led_yellow=" + String(snap.ledYellow ? 1 : 0) +
    "&led_green=" + String(snap.ledGreen ? 1 : 0) +
    "&wifi_rssi=" + String(WiFi.RSSI()) +
    "&wifi_ssid=" + urlEncode(WiFi.SSID()) +
    "&config_version=" + String(wifiConfigVersion.load()) +
    "&firmware=" + urlEncode(String(FW_VERSION));

  String response;
  return httpPostForm(WEB_STATUS_URL, body, response, STATUS_HTTP_TIMEOUT_MS);
}

bool sendMeasurementPacket(const MeasurementPacket &packet)
{
  String body =
    "key=" + urlEncode(String(WEB_KEY)) +
    "&device_id=" + urlEncode(String(WEB_DEVICE_ID)) +
    "&hr=" + String(packet.hr) +
    "&spo2=" + String(packet.spo2) +
    "&rtc_time=" + urlEncode(String(packet.rtcTime));

  String response;
  bool ok = httpPostForm(WEB_MEASUREMENT_URL, body, response);

  if (ok)
  {
    Serial.print("[WEB] Measurement OK: ");
    Serial.println(response);
  }

  return ok;
}

bool pullRemoteWifiConfig()
{
  String body =
    "key=" + urlEncode(String(WEB_KEY)) +
    "&device_id=" + urlEncode(String(WEB_DEVICE_ID)) +
    "&action=pull" +
    "&config_version=" + String(wifiConfigVersion.load());

  String response;
  if (!httpPostForm(WEB_CONFIG_URL, body, response))
    return false;

  response.trim();

  if (response.startsWith("NO_CHANGE|") || response.startsWith("NO_CONFIG|"))
    return true;

  if (!response.startsWith("UPDATE|"))
  {
    Serial.print("[CONFIG] Phan hoi la: ");
    Serial.println(response);
    return false;
  }

  int p1 = response.indexOf('|');
  int p2 = response.indexOf('|', p1 + 1);
  int p3 = response.indexOf('|', p2 + 1);

  if (p1 < 0 || p2 < 0 || p3 < 0)
    return false;

  uint32_t version = (uint32_t)response.substring(p1 + 1, p2).toInt();
  String newSSID = urlDecode(response.substring(p2 + 1, p3));
  String newPassword = urlDecode(response.substring(p3 + 1));

  if (version <= wifiConfigVersion.load() || newSSID.length() == 0 || newSSID.length() > 32 || newPassword.length() > 63)
    return false;

  Serial.print("[CONFIG] Nhan Wi-Fi moi v");
  Serial.print(version);
  Serial.print(": ");
  Serial.println(newSSID);

  saveWifiToNVS(newSSID, newPassword, version, false);
  delay(300);
  ESP.restart();
  return true;
}

bool syncLocalWifiConfigToServer()
{
  String body =
    "key=" + urlEncode(String(WEB_KEY)) +
    "&device_id=" + urlEncode(String(WEB_DEVICE_ID)) +
    "&action=sync_local" +
    "&ssid=" + urlEncode(wifiSSID) +
    "&password=" + urlEncode(wifiPassword);

  String response;
  if (!httpPostForm(WEB_CONFIG_URL, body, response))
    return false;

  response.trim();
  if (!response.startsWith("SYNCED|"))
    return false;

  uint32_t version = (uint32_t)response.substring(7).toInt();
  if (version == 0)
    return false;

  saveWifiToNVS(wifiSSID, wifiPassword, version, false);

  Serial.print("[CONFIG] Wi-Fi cuu ho da dong bo server v");
  Serial.println(version);
  return true;
}


void networkTask(void *parameter)
{
  (void)parameter;

  uint32_t lastHeartbeat = 0;
  uint32_t lastConfigCheck = 0;
  uint32_t lastNtpCheck = 0;
  bool ntpStarted = false;
  bool ntpAppliedOnce = false;

  for (;;)
  {
    if (rescueAPActive)
      rescueServer.handleClient();

    bool connected = (WiFi.status() == WL_CONNECTED);
    uint32_t now = millis();

    if (!connected)
    {
      if (wifiConnectStartedMs != 0 && now - wifiConnectStartedMs >= WIFI_RESCUE_AFTER_MS)
        startRescueAP();

      if (now - lastWiFiReconnectMs >= WIFI_RECONNECT_INTERVAL_MS)
      {
        lastWiFiReconnectMs = now;
        Serial.println("[WIFI] Thu ket noi lai...");
        WiFi.disconnect();
        WiFi.begin(wifiSSID.c_str(), wifiPassword.c_str());
      }

      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }

    if (rescueAPActive)
      stopRescueAP();

    // Chi task mang dong bo SNTP; loop moi giao tiep DS3231/I2C.
    if (!ntpStarted)
    {
      configTzTime("ICT-7", "time.google.com", "pool.ntp.org", "time.cloudflare.com");
      ntpStarted = true;
      lastNtpCheck = now;
    }
    time_t ntpNow = time(nullptr);
    if (ntpNow >= 1704067200 &&
        (!ntpAppliedOnce || now - lastNtpCheck >= NTP_CHECK_INTERVAL_MS))
    {
      scheduleNtpRtcSync((uint32_t)ntpNow);
      lastNtpCheck = now;
      ntpAppliedOnce = true;
    }
    else if (ntpNow < 1704067200 && now - lastNtpCheck >= NTP_RETRY_INTERVAL_MS)
      lastNtpCheck = now;

    if (wifiConnectStartedMs != 0)
    {
      wifiConnectStartedMs = 0;
      Serial.print("[WIFI] ONLINE | IP: ");
      Serial.print(WiFi.localIP());
      Serial.print(" | RSSI: ");
      Serial.println(WiFi.RSSI());
    }

    // Cau hinh tu AP cuu ho phai dong bo len server truoc,
    // tranh server gui lai cau hinh sai cu.
    if (wifiLocalOverridePending)
    {
      syncLocalWifiConfigToServer();
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    if (now - lastHeartbeat >= HEARTBEAT_INTERVAL_MS)
    {
      lastHeartbeat = now;
      sendHeartbeat();
    }

    if (now - lastConfigCheck >= CONFIG_CHECK_INTERVAL_MS)
    {
      lastConfigCheck = now;
      pullRemoteWifiConfig();
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// =====================================================================
// TASK DU LIEU DOC LAP: KHONG CHO HEARTBEAT / WIFI CONFIG HOAN TAT
void telemetryTask(void *parameter)
{
  (void)parameter;
  MeasurementPacket pendingPacket = {};
  bool hasPendingPacket = false;
  bool retryResult = false;
  uint32_t lastResultFailure = 0;
  bool statusAttempted = false;
  bool statusOK = false;
  uint32_t lastStatusAttempt = 0;
  uint32_t lastSentRevision = 0;

  for (;;)
  {
    if (WiFi.status() != WL_CONNECTED)
    {
      statusAttempted = false;
      retryResult = false;
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
      continue;
    }

    uint32_t now = millis();
    if (!hasPendingPacket && measurementQueue != nullptr)
      hasPendingPacket = xQueueReceive(measurementQueue, &pendingPacket, 0) == pdTRUE;

    // Ket qua chot co uu tien cao nhat; neu loi thi giu lai va thu lai.
    if (hasPendingPacket && (!retryResult || now - lastResultFailure >= RESULT_RETRY_MS))
    {
      if (sendMeasurementPacket(pendingPacket))
      {
        hasPendingPacket = false;
        retryResult = false;
      }
      else
      {
        retryResult = true;
        lastResultFailure = millis();
      }
    }

    TelemetrySnapshot snap;
    portENTER_CRITICAL(&telemetryMux);
    snap = telemetrySnapshot;
    portEXIT_CRITICAL(&telemetryMux);
    now = millis();
    const uint32_t periodic = (snap.stateCode == STATE_WAITING) ? STATUS_INTERVAL_MS : LIVE_STATUS_INTERVAL_MS;
    const uint32_t elapsed = now - lastStatusAttempt;
    const bool changed = snap.revision != lastSentRevision;
    bool sendNow = !statusAttempted ||
      (!statusOK ? elapsed >= STATUS_RETRY_MS :
       (elapsed >= periodic || (changed && elapsed >= STATUS_MIN_INTERVAL_MS)));
    if (sendNow)
    {
      statusAttempted = true;
      lastStatusAttempt = now;
      statusOK = sendStatus(snap);
      if (statusOK) lastSentRevision = snap.revision;
      else lastStatusAttempt = millis();
    }

    // Thuc day ngay khi loop co BPM moi / ket qua chot; khong busy-wait.
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
  }
}

// =====================================================================
//                             COLORS
// =====================================================================

void initColors()
{
  // Light UI, gan phong cach MATLAB/desktop plot.
  C_BG     = tft.color565(242, 244, 246);
  C_CARD   = ST77XX_WHITE;
  C_TEXT   = tft.color565(28, 32, 36);
  C_MUTED  = tft.color565(92, 98, 105);
  C_BORDER = tft.color565(75, 80, 86);

  C_HEADER    = tft.color565(232, 235, 238);
  C_BLUE      = tft.color565(0, 114, 189);
  C_BLUE_SOFT = tft.color565(233, 243, 252);

  C_RED      = tft.color565(200, 55, 70);
  C_RED_SOFT = tft.color565(252, 236, 239);

  C_GREEN      = tft.color565(0, 145, 85);
  C_GREEN_SOFT = tft.color565(232, 247, 239);

  C_AMBER      = tft.color565(190, 125, 0);
  C_AMBER_SOFT = tft.color565(255, 247, 218);

  // Plot: nen trang, truc xam, zero-line rat nhat.
  C_GRAPH      = ST77XX_WHITE;
  C_GRID_MINOR = tft.color565(222, 229, 236);
  C_GRID_MAJOR = tft.color565(190, 195, 200);

  // Xanh duong gan mau line mac dinh cua MATLAB.
  C_WAVE = tft.color565(0, 114, 189);
}
