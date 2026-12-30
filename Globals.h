#pragma once
float getMitRawVelocity(char axis);

#include "Config.h"
#include "zerohero_angle.h"
#include "position_limits.h"
#include "UpperCurrentSense.h"
void armMitTrace(uint8_t source);
void dumpMitTrace(uint8_t source);
void runAxisControl(BLDCMotor& motor,
                    bool axisSleep,
                    uint8_t axisMode,
                    float velocityTarget,
                    float absolutePositionTarget,
                    float torqueCurrentTarget);

// ============================================================
// MT6701 SSI 编码器类声明
// 具体实现放在 Encoder.ino
// ============================================================

class MT6701SSI : public Sensor {
  public:
    MT6701SSI(uint8_t csPin, SPIClass* spiBus);
    void init() override;
    float getSensorAngle() override;
    void update() override;
    float getMechanicalAngle() override;
    float getAngle() override;
    double getPreciseAngle() override;
    float getVelocity() override;
    int32_t getFullRotations() override;
    void setCalibrationUnwrap(bool enabled);
    uint32_t readDiagnosticFrame();

  private:
    uint8_t _csPin;
    SPIClass* _spiBus;
    float _angle;
    float _velocity;
    float _velocityAngle;
    uint32_t _velocityTimestamp;
    bool _hasSample;
    bool _hasVelocitySample;
    bool _calibrationUnwrap;
    bool _unwrapHasSample;
    float _unwrapAngle;
    float _unwrapPrevious;

    uint32_t readRaw24();
};

// ============================================================
// 全局对象声明
// ============================================================

extern SPIClass spiBus;

extern MT6701SSI sensorA;
extern MT6701SSI sensorB;

extern BLDCDriver3PWM driverA;
extern BLDCDriver3PWM driverB;

extern BLDCMotor motorA;
extern BLDCMotor motorB;

extern UpperCurrentSense currentSenseA;
extern UpperCurrentSense currentSenseB;

extern Preferences zeroPrefs;

#if ENABLE_BLE
extern BLEServer* bleServer;
extern BLECharacteristic* txCharacteristic;
extern BLECharacteristic* rxCharacteristic;
extern volatile bool bleDeviceConnected;
extern volatile uint32_t bleEpoch;
#endif

#if ENABLE_CAN
bool gatewayBusy();
void gatewayMalformed(uint8_t source);
bool gatewayReject(uint8_t source);
void gatewayTx(uint8_t source, const char* cmd, uint32_t age);
void gatewayError(uint8_t source, const char* reason);
uint32_t gatewayEpoch(uint8_t source);
bool gatewayConnected(uint8_t source);
bool gatewayWrite(uint8_t source, const char* msg);
#endif

#if WIFI_MODE != WIFI_MODE_OFF
extern WiFiServer wifiServer;
extern WiFiClient wifiClient;
#endif


// ============================================================
// Flash 零位运行变量
// ============================================================

extern float homeAOffset;
extern float homeBOffset;

// ============================================================
// 电机运行变量
// ============================================================

extern float Vfoc;
extern float Ifoc;

extern uint8_t modeA;
extern uint8_t modeB;

extern float targetVelA;
extern float targetVelB;

extern float targetPosA;
extern float targetPosB;

extern float targetIqA;
extern float targetIqB;

extern bool sleepA;
extern bool sleepB;

extern bool limitAUpper;
extern bool limitALower;
extern bool limitBUpper;
extern bool limitBLower;

// ============================================================
// Fault 运行变量
// ============================================================

extern bool currentFaultA;
extern bool currentFaultB;
extern bool currentVonFault;

extern bool latchFaultA;
extern bool latchFaultB;
extern bool latchVonFault;

extern uint64_t A_fault_time_ms;
extern uint64_t B_fault_time_ms;
extern uint64_t Von_fault_time_ms;

extern float Von_fault_value;
extern bool systemProtected;

// ============================================================
// 函数声明
// ============================================================

// Time.ino
extern bool timeSynced;
extern int64_t timeOffsetMs;
extern bool heartbeat;

String msToTimestamp(uint64_t ms);
uint64_t getCorrectedTimeMs();
String getTimestampText();
String getTimestampHeader();
void syncHostTimeMs(uint64_t hostTimeMs);
void syncHostTimeHms(uint8_t hh, uint8_t mm, uint8_t ss);
String getTimeInfo();

// Zero.ino
void loadZeroOffsetsFromFlash();
void saveZeroOffsetsToFlash();
void printZeroOffsetsAtBoot();
float getRelativePosA();
float getRelativePosB();
float getAbsoluteTargetA(float relativeTarget);
float getAbsoluteTargetB(float relativeTarget);
String getCalibrationInfo();
String setCurrentPositionAsZero(char axis, bool persist = true);

// Fault.ino
float readVonVoltage();
bool hasAnyFaultLatch();
bool hasAnyCurrentFault();
String getFaultBriefText();
String getAxisFaultBriefText(char axis);
bool updateFaultLatch();
String getFaultInfo();
String clearFaultLatch();
bool canWakeNow();

// Motor.ino
String axisModeToString(uint8_t mode);
void applyVfoc();
void setVfoc(float value, uint8_t source);
String getVfocInfo();
void applyIfoc();
void setIfoc(float value, uint8_t source);
String getIfocInfo();
void loadPidValuesFromFlash();
String getPidInfo(char loopType, char axis);
bool setPidValues(char loopType, char axis, float p, float i, float d, uint8_t source);
void sleepAxis(char axis);
bool wakeAxis(char axis);
String getCurrentDiagnosticInfo();
String testCurrentZeroVector();
String startCurrentVoltageTest(bool pwmTest);
void handleCurrentDiagnostics();
void sleepAllAxis();
bool wakeAllAxis();
String getAxisLimitText(bool upper, bool lower);
void applyPositionSoftLimit();
void setupDriver(BLDCDriver3PWM& driver);
bool setupMotor(BLDCMotor& motor,
                BLDCDriver3PWM& driver,
                MT6701SSI& sensor,
                InlineCurrentSense& currentSense,
                float maxVel,
                const float velocityPid[3],
                const float positionPid[3],
                const float currentPid[3]);
void setAxisVelocity(char axis, float value, uint8_t source);
void setAxisPosition(char axis, float value, uint8_t source);
void setAxisDisplacement(char axis, float value, uint8_t source);
void setAxisTorqueCurrent(char axis, float value, uint8_t source);
void allTargetZero(uint8_t source);

// Commu.ino
void bleSendText(const String& msg);
void setupBLE();
void setupWiFi();
void handleWiFiCommand();
void handleSerialCommand();

// Led.ino
void setupStatusLeds();
void startInitializationLed();
void stopInitializationLed();
void updateStatusLeds();
void markCommunicationActivity();

// Protocol.ino
void sendReply(uint8_t source, const String& msg);
void broadcastMsg(const String& msg);
void broadcastRaw(const String& msg);
String getWifiBriefText();
String getStatusText();
String getSingleAxisStatus(char axis);
String getCommInfo();
String getLimitInfo();
String getCurrentInfo();
String getCxkText();
void handleCommand(String cmd, uint8_t source);
void broadcastRunningStatus();

// Can.ino; source 3 uses framed classic CAN text commands.
void setupCAN();
void handleCAN();
void flushCanTx(uint32_t timeoutMs);
void canSendText(const String& msg);
String getCanInfo();
void handleBLECommand();

// Damiao-compatible MIT binary transport.
void canSendFrame(uint32_t id, const uint8_t* data, uint8_t dlc);
bool handleMitFrame(uint32_t id, const uint8_t* data, uint8_t dlc);
void resetMitAxis(char axis);
void stopCanMitAxes();
void setAxisMitCommand(char axis, float p, float v, float kp, float kd, float torque);
void runMitControl(BLDCMotor& motor);

extern float aMinPos, aMaxPos;
String setAPositionLimits(float lower, float upper);
String rebaseRuntimeTurn(char axis, int turns);
float getMitDemand(BLDCMotor& motor);

void serviceDamiaoPersistence();
void loadDamiaoConfig();
void saveDamiaoConfig();

bool reinitializeMotors();

float getAxisPhaseCurrent(char axis, uint8_t phase);

void sendCompactCurrent(char axis);

extern float aMaxVel, bMaxVel;

extern float bMinPos, bMaxPos;

extern float IfocA, IfocB;

float getAxisPidGain(char axis, uint8_t rid);
bool setAxisPidGain(char axis, uint8_t rid, float value);
bool saveCanPidValues();
