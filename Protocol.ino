#include "Globals.h"

void sendReply(uint8_t source, const String& msg) {
  String out = getTimestampHeader();
  out += msg;

  if (source == 3) { canSendText(out); return; }

  if (source == 0) {
    Serial.println(out);
  }

#if ENABLE_BLE
  if (source == 1) {
    bleSendText(out);
  }
#endif

#if WIFI_MODE != WIFI_MODE_OFF
  if (source == 2) {
    if (wifiClient && wifiClient.connected()) {
      wifiClient.println(out);
    }
  }
#endif
}


void broadcastMsg(const String& msg) {
  String out = getTimestampHeader();
  out += msg;

  Serial.println(out);
  canSendText(out);

#if ENABLE_BLE
  bleSendText(out);
#endif

#if WIFI_MODE != WIFI_MODE_OFF
  if (wifiClient && wifiClient.connected()) {
    wifiClient.println(out);
  }
#endif
}


void broadcastRaw(const String& msg) {
  Serial.print(msg);
  canSendText(msg);

#if ENABLE_BLE
  bleSendText(msg);
#endif

#if WIFI_MODE != WIFI_MODE_OFF
  if (wifiClient && wifiClient.connected()) {
    wifiClient.print(msg);
  }
#endif
}


String getWifiBriefText() {
#if WIFI_MODE == WIFI_MODE_OFF
  return "disabled";
#else
  if (wifiClient && wifiClient.connected()) {
    return "connected";
  }
  return "waiting";
#endif
}


String getStatusText() {
  updateFaultLatch();

  String msg = "";

  msg += "A_pos=";
  msg += String(getRelativePosA(), 4);
  msg += ", A_vel=";
  msg += String(motorA.shaft_velocity, 4);
  msg += ", A_iq=";
  msg += String(motorA.current.q, 4);
  msg += ", A_sleep=";
  msg += (sleepA ? "YES" : "NO");
  msg += ",\n";

  msg += "B_pos=";
  msg += String(getRelativePosB(), 4);
  msg += ", B_vel=";
  msg += String(motorB.shaft_velocity, 4);
  msg += ", B_iq=";
  msg += String(motorB.current.q, 4);
  msg += ", B_sleep=";
  msg += (sleepB ? "YES" : "NO");
  msg += ", \n";

  msg += "Von=";
  msg += String(readVonVoltage(), 2);
  msg += ", Vfoc=";
  msg += String(Vfoc, 4);
  msg += ", IfocA=" + String(IfocA, 4) + ", IfocB=" + String(IfocB, 4);
  msg += ", Fault=";
  msg += getFaultBriefText();
  msg += ", \n";

  msg += "USB=ready";

#if ENABLE_BLE
  msg += ", BLE=";
  msg += (bleDeviceConnected ? "connected" : "disconnected");
#else
  msg += ", BLE=disabled";
#endif

  msg += ", WIFI=";
  msg += getWifiBriefText();
  String canBrief = getCanInfo();
  int canDetails = canBrief.indexOf(',');
  msg += ", " + (canDetails < 0 ? canBrief : canBrief.substring(0, canDetails));

  return msg;
}


void armMitTrace(uint8_t source) {
  if (!sleepA || !sleepB) { sendReply(source, "ERR, TRACE_REQUIRES_FD"); return; }
  mitTraceCount=0; mitTraceArmed=true;
  sendReply(source, "OK, TRACEB_ARMED");
}

void dumpMitTrace(uint8_t source) {
  if (!sleepA || !sleepB) { sendReply(source, "ERR, TRACE_REQUIRES_FD"); return; }
  mitTraceArmed=false;
  sendReply(source, "TRACEB,us,p_rad,vraw_rad_s,vpid_rad_s,next_iq_A,measured_iq_A");
  for (unsigned i=0; i<mitTraceCount; ++i) {
    const MitTraceSample& s=mitTrace[i];
    sendReply(source,String("TRACEB,")+String(s.us)+","+String(s.p,6)+","+
        String(s.rawV,6)+","+String(s.pidV,6)+","+String(s.nextIq,6)+","+String(s.measuredIq,6));
  }
  sendReply(source,String("TRACEB_END,")+String(mitTraceCount));
}

String getSingleAxisStatus(char axis) {
  updateFaultLatch();

  String prefix = "";
  float pos = 0.0f;
  float vel = 0.0f;
  uint8_t mode = AXIS_MODE_POSITION;
  float targetVel = 0.0f;
  float targetPos = 0.0f;
  float targetIq = 0.0f;
  float measuredId = 0.0f;
  float measuredIq = 0.0f;
  String limit = "NONE";
  String sleep = "NO";
  String fault = "Perfect";
  float maxPos = 0.0f;
  float minPos = 0.0f;
  float maxVel = 0.0f;

  if (axis == 'A') {
    prefix = "A";
    pos = getRelativePosA();
    vel = motorA.shaft_velocity;
    mode = modeA;
    targetVel = targetVelA;
    targetPos = targetPosA;
    targetIq = targetIqA;
    measuredId = motorA.current.d;
    measuredIq = motorA.current.q;
    limit = getAxisLimitText(limitAUpper, limitALower);
    sleep = (sleepA ? "YES" : "NO");
    fault = getAxisFaultBriefText('A');
    maxPos = aMaxPos;
    minPos = aMinPos;
    maxVel = aMaxVel;
  } else if (axis == 'B') {
    prefix = "B";
    pos = getRelativePosB();
    vel = motorB.shaft_velocity;
    mode = modeB;
    targetVel = targetVelB;
    targetPos = targetPosB;
    targetIq = targetIqB;
    measuredId = motorB.current.d;
    measuredIq = motorB.current.q;
    limit = getAxisLimitText(limitBUpper, limitBLower);
    sleep = (sleepB ? "YES" : "NO");
    fault = getAxisFaultBriefText('B');
    maxPos = bMaxPos;
    minPos = bMinPos;
    maxVel = bMaxVel;
  } else {
    return "ERR, UNKNOWN_AXIS";
  }

  String msg = "";

  msg += prefix + "_pos=";
  msg += String(pos, 4);
  msg += ", " + prefix + "_vel=";
  msg += String(vel, 4);
  msg += ", " + prefix + "_mode=";
  msg += axisModeToString(mode);
  msg += ", \n";

  msg += prefix + "_target_pos=";
  msg += String(targetPos, 4);
  msg += ", " + prefix + "_target_vel=";
  msg += String(targetVel, 4);
  msg += ", " + prefix + "_target_iq=";
  msg += String(targetIq, 4);
  msg += ", \n";

  msg += prefix + "_id=";
  msg += String(measuredId, 4);
  msg += ", " + prefix + "_iq=";
  msg += String(measuredIq, 4);
  msg += ", \n";

  msg += prefix + "_MAX_POS=";
  msg += String(maxPos, 4);
  msg += ", " + prefix + "_MIN_POS=";
  msg += isinf(minPos) && minPos < 0 ? String("-inf") : String(minPos, 4);
  msg += ", " + prefix + "_MAX_VEL=";
  msg += String(maxVel, 4);
  msg += ", " + prefix + "_MAX_IQ=";
  msg += String(axis == 'A' ? IfocA : IfocB, 4);
  msg += ", \n";

  msg += prefix + "_limit=";
  msg += limit;
  msg += ", " + prefix + "_sleep=";
  msg += sleep;
  msg += ", " + prefix + "_fault=";
  msg += fault;
  msg += ",\n";

  return msg;
}


String getCommInfo() {
  String msg = "";

  msg += "USB=ready, USB_BAUD=115200, \n";

#if ENABLE_BLE
  msg += "BLE=";
  msg += (bleDeviceConnected ? "connected" : "disconnected");
  msg += ", BLE_NAME=";
  msg += DEVICE_NAME;
#else
  msg += "BLE=disabled";
#endif

  msg += ", \n";

#if WIFI_MODE == WIFI_MODE_OFF
  msg += "WIFI=disabled";
#else

#if WIFI_MODE == WIFI_MODE_ROUTER
  msg += "WIFI=router";
#elif WIFI_MODE == WIFI_MODE_PHONE
  msg += "WIFI=phone_hotspot";
#elif WIFI_MODE == UPPER_WIFI_AP
  msg += "WIFI=ap";
#endif

  msg += ", WIFI_CLIENT=";
  msg += ((wifiClient && wifiClient.connected()) ? "connected" : "waiting");

  msg += ", WIFI_IP=";
#if WIFI_MODE == UPPER_WIFI_AP
  msg += WiFi.softAPIP().toString();
#else
  msg += WiFi.localIP().toString();
#endif

  msg += ", PORT=";
  msg += String(WIFI_TCP_PORT);

#endif

  msg += ",\n" + getCanInfo();
  return msg;
}


String getCurrentInfo() {
  String msg;
  for (char axis : {'A', 'B'}) {
    UpperCurrentSense& sense = axis == 'A' ? currentSenseA : currentSenseB;
    if (axis == 'B') msg += "\n";
    if (!sense.initialized || !sense.params) {
      msg += String(axis) + "_current=NOT_INITIALIZED";
      continue;
    }
    PhaseCurrent_s phase = sense.getPhaseCurrents();
    if (!sense.healthy()) {
      msg += String(axis) + "_current=INVALID," + sense.faultText();
      continue;
    }
    msg += String(axis) + "_iu=" + String(_isset(sense.pinA) ? phase.a : -phase.b - phase.c, 4);
    msg += String(", ") + axis + "_iv=" + String(_isset(sense.pinB) ? phase.b : -phase.a - phase.c, 4);
    msg += String(", ") + axis + "_iw=" + String(_isset(sense.pinC) ? phase.c : -phase.a - phase.b, 4);
  }
  return msg;
}


String getLimitInfo() {
  String msg = "";

  msg += "A_MAX_VEL=";
  msg += String(aMaxVel, 4);
  msg += ", A_MIN_POS=";
  msg += (isinf(aMinPos) ? String(aMinPos < 0 ? "-inf" : "inf") : String(aMinPos, 4));
  msg += ", A_MAX_POS=";
  msg += (isinf(aMaxPos) ? String(aMaxPos < 0 ? "-inf" : "inf") : String(aMaxPos, 4));
  msg += ",\n";

  msg += "B_MAX_VEL=";
  msg += String(bMaxVel, 4);
  msg += ", B_MIN_POS=";
  msg += (isinf(bMinPos) ? String(bMinPos < 0 ? "-inf" : "inf") : String(bMinPos, 4));
  msg += ", B_MAX_POS=";
  msg += (isinf(bMaxPos) ? String(bMaxPos < 0 ? "-inf" : "inf") : String(bMaxPos, 4));
  msg += ",\n";

  for (int i = 0; i < 2; ++i) {
    const char axis = i == 0 ? 'A' : 'B';
    const float* ranges = mitRanges[mitAxisIndex(axis)];
    msg += axis;
    msg += "_P_MAX=";
    msg += String(ranges[0], 4);
    msg += ", ";
    msg += axis;
    msg += "_V_MAX=";
    msg += String(ranges[1], 4);
    msg += ", ";
    msg += axis;
    msg += "_T_MAX=";
    msg += String(ranges[2], 4);
    msg += ",\n";
  }

  msg += "IfocA=";
  msg += String(IfocA, 4);
  msg += ", IfocB=";
  msg += String(IfocB, 4);
  msg += ",\n";
  msg += "VON_MIN=";
  msg += String(VON_MIN, 2);
  msg += ", VON_MAX=";
  msg += String(VON_MAX, 2);
  msg += ", IF_MAX=";
  msg += String(FOC_CURRENT_LIMIT_MAX, 4);
  msg += ", \n";

  msg += "MOTOR_A_RS=";
  msg += String(MOTOR_A_PHASE_RESISTANCE, 4);
  msg += ", MOTOR_A_KV=";
  msg += String(MOTOR_A_KV_RATING, 2);
  msg += ", MOTOR_A_LQ=";
  msg += String(MOTOR_A_LQ, 6);
  msg += ", MOTOR_A_LD=";
  msg += String(MOTOR_A_LD, 6);
  msg += ",\nMOTOR_B_RS=";
  msg += String(MOTOR_B_PHASE_RESISTANCE, 4);
  msg += ", MOTOR_B_KV=";
  msg += String(MOTOR_B_KV_RATING, 2);
  msg += ", MOTOR_B_LQ=";
  msg += String(MOTOR_B_LQ, 6);
  msg += ", MOTOR_B_LD=";
  msg += String(MOTOR_B_LD, 6);
  msg += ",\nTORQUE_CONTROL=FOC_CURRENT";
  msg += ", CURRENT_SENSE=INLINE_INA240A2";
  msg += ", SHUNT_OHM=";
  msg += String(CURRENT_SHUNT_RESISTANCE, 4);
  msg += ", GAIN=";
  msg += String(CURRENT_SENSE_GAIN, 2);

  return msg;
}


String getCxkText() {
  String msg = "\n";
  msg += "⠀⠀⠀⠀⠰⢷⢿⠄\n";
  msg += "⠀⠀⠀⠀⠀⣼⣷⣄\n";
  msg += "⠀⠀⣤⣿⣇⣿⣿⣧⣿⡄\n";
  msg += "⢴⠾⠋⠀⠀⠻⣿⣷⣿⣿⡀\n";
  msg += "⣟⣯⠀⢀⣿⣿⡿⢿⠈⣿\n";
  msg += "⠀⠀⠀⢠⣿⡿⠁⠀⡊⠀⠙\n";
  msg += "⠀⠀⠀⢿⣿⠀⠀⠹⣿\n";
  msg += "⠀⠀⠀⠀⠹⣷⡀⠀⣿⡄\n";
  msg += "⠀⠀⠀⠀⣀⣼⣿⠀⢈⣧";
  return msg;
}


static bool parseFloatList(String text, float* values, uint8_t count) {
  text.replace("，", ",");
  text.trim();

  for (uint8_t i = 0; i < count; i++) {
    int commaIndex = text.indexOf(',');
    String item;

    if (i == count - 1) {
      if (commaIndex >= 0) {
        return false;
      }
      item = text;
    } else {
      if (commaIndex < 0) {
        return false;
      }
      item = text.substring(0, commaIndex);
      text = text.substring(commaIndex + 1);
    }

    item.trim();
    if (item.length() == 0) {
      return false;
    }

    char* endPtr = nullptr;
    values[i] = strtof(item.c_str(), &endPtr);
    if (endPtr == item.c_str() || *endPtr != '\0' || !isfinite(values[i])) {
      return false;
    }
  }

  return true;
}


static bool parsePidValues(String text, float* values) {
  text.replace("，", ",");
  text.trim();

  const char* cursor = text.c_str();

  for (uint8_t index = 0; index < 3; index++) {
    while (*cursor == ' ' || *cursor == '\t') cursor++;

    char* endPtr = nullptr;
    values[index] = strtof(cursor, &endPtr);
    if (endPtr == cursor || !isfinite(values[index]) || values[index] < 0.0f) return false;
    cursor = endPtr;

    bool hadSpace = false;
    while (*cursor == ' ' || *cursor == '\t') {
      hadSpace = true;
      cursor++;
    }

    if (index < 2) {
      if (*cursor == ',' || *cursor == '/') {
        cursor++;
      } else if (!hadSpace) {
        return false;
      }
    } else if (*cursor != '\0') {
      return false;
    }
  }

  while (*cursor == ' ' || *cursor == '\t') cursor++;
  return *cursor == '\0';
}


static bool parseCommandNumber(String text, float& value) {
  text.trim();
  char* end = nullptr;
  value = strtof(text.c_str(), &end);
  return end != text.c_str() && *end == '\0' && isfinite(value);
}

void handleCommand(String cmd, uint8_t source) {
#if ENABLE_CAN
  // BLE/fragmented CAN deliver a complete record. Serial/TCP first assemble lines.
  if (cmd.startsWith("TX,")) { gatewayTx(source,cmd.c_str(),0); return; }
  if (gatewayReject(source)) return;
#endif
  if (cmd.length() > COMMAND_MAX_LENGTH) { sendReply(source, "ERR, COMMAND_TOO_LONG"); return; }
  cmd.trim();

  String rawCmd = cmd;
  String upperCmd = cmd;
  upperCmd.toUpperCase();

  if (upperCmd.length() == 0) {
    return;
  }

  markCommunicationActivity();

  if (upperCmd == "HELLO 5090") {
    sendReply(source, "Hello wxy");
    return;
  }

  if (upperCmd == "HELLO 5060") {
    sendReply(source, "No I'm 5090");
    return;
  }

  if (upperCmd == "CXK") {
    sendReply(source, getCxkText());
    return;
  }

  if (upperCmd == "REINIT") {
    startInitializationLed();
    sleepAllAxis();
    sendReply(source, "REINIT, START");
    if (source == 3) flushCanTx(100);
    bool ok = reinitializeMotors();
    stopInitializationLed();
    sendReply(source, ok ? "OK, REINIT, AWAKE" : "ERR, REINIT_FAILED, SLEEP");
    return;
  }
  if (upperCmd == "TRACEB ARM") { armMitTrace(source); return; }
  if (upperCmd == "TRACEB?") { dumpMitTrace(source); return; }
  if (upperCmd == "STAT?") {
    sendReply(source, getStatusText());
    return;
  }

  if (upperCmd == "STATA?") {
    sendReply(source, getSingleAxisStatus('A'));
    return;
  }

  if (upperCmd == "STATB?") {
    sendReply(source, getSingleAxisStatus('B'));
    return;
  }


  if (upperCmd == "ZHA?" || upperCmd == "ZHB?") {
    const bool isA = upperCmd == "ZHA?";
    BLDCMotor& motor = isA ? motorA : motorB;
    String msg = isA ? "A" : "B";
    msg += "_dir=" + String((int)motor.sensor_direction);
    msg += ", ezero=" + String(motor.zero_electric_angle, 6);
    sendReply(source, msg);
    return;
  }

  if (upperCmd == "ZH?") {
    const float relativeA = getRelativePosA();
    const float relativeB = getRelativePosB();
    String msg = "ZEROHERO=03_MT6701_OfficialSSI";
    msg += ", BUILD=AB_MULTITURN_LIMITS_V2, POSITION_MODE=MULTITURN";
    msg += ", A_single=" + String(sensorA.getMechanicalAngle(), 6);
    msg += ", A_cont=" + String(sensorA.getAngle(), 6);
    msg += ", A_turns=" + String(sensorA.getFullRotations());
    msg += ", A_dir=" + String((int)motorA.sensor_direction);
    msg += ", A_ezero=" + String(motorA.zero_electric_angle, 6);
    msg += ", B_single=" + String(sensorB.getMechanicalAngle(), 6);
    msg += ", B_cont=" + String(sensorB.getAngle(), 6);
    msg += ", B_turns=" + String(sensorB.getFullRotations());
    msg += ", B_dir=" + String((int)motorB.sensor_direction);
    msg += ", B_ezero=" + String(motorB.zero_electric_angle, 6);
    // Raw sensor turns include calibration; use rel_pos for command coordinates.
    msg += ", A_rel_pos=" + String(relativeA, 6);
    msg += ", B_rel_pos=" + String(relativeB, 6);
    msg += ", A_control_turns=" + String((int)(relativeA / _2PI));
    msg += ", B_control_turns=" + String((int)(relativeB / _2PI));
    sendReply(source, msg);
    return;
  }

  if (upperCmd == "ENC?") {
    String msg = "";
    msg += "sensorA=";
    msg += String(sensorA.getSensorAngle(), 6);
    msg += ", sensorB=";
    msg += String(sensorB.getSensorAngle(), 6);
    sendReply(source, msg);
    return;
  }

  if (upperCmd == "SSI?") {
    if (!sleepA || !sleepB) { sendReply(source, "ERR, SSI_REQUIRES_FD"); return; }
    sendReply(source, String("SSI_RAW32,A=") + String(sensorA.readDiagnosticFrame(), HEX) +
                     ",B=" + String(sensorB.readDiagnosticFrame(), HEX));
    return;
  }

  if (upperCmd == "COM?") {
    sendReply(source, getCommInfo());
    return;
  }

  if (upperCmd == "FAULT?") {
    sendReply(source, getFaultInfo());
    return;
  }

  if (upperCmd == "CLEARFAULT") {
    sendReply(source, clearFaultLatch());
    return;
  }

  if (upperCmd == "REBOOT") {
    // Put both bridges in a safe state before restarting the ESP32. Give the
    // selected transport time to send the acknowledgement first.
    sleepAllAxis();
    sendReply(source, "OK, REBOOT");

    if (source == 0) {
      Serial.flush();
    } else if (source == 3) {
      flushCanTx(100);
    }

    delay(100);
    ESP.restart();
    return;
  }

  if (upperCmd == "LIMIT?") {
    sendReply(source, getLimitInfo());
    return;
  }

  if (upperCmd.startsWith("ALIMIT")) {
    float lower, upper;
    float amplitude;
    if (parseCommandNumber(rawCmd.substring(6), amplitude)) {
      if (!(amplitude > 0)) { sendReply(source, "ERR, ALIMIT_REQUIRES_POSITIVE_AMPLITUDE"); return; }
      lower = -amplitude; upper = amplitude;
    } else if (!position_limits::parse(rawCmd.substring(6).c_str(), lower, upper)) {
      sendReply(source, "ERR, ALIMIT_FORMAT, USE_ALIMIT<positive_amplitude>");
      return;
    }
    sendReply(source, setAPositionLimits(lower, upper));
    return;
  }

  if (upperCmd == "ADC?") {
    sendReply(source, getCurrentDiagnosticInfo());
    return;
  }

  if (upperCmd == "ADCTESTB") {
    sendReply(source, testCurrentZeroVector());
    return;
  }

  if (upperCmd == "DIAGB_HIGH" || upperCmd == "DIAGB_PWM") {
    sendReply(source, startCurrentVoltageTest(upperCmd == "DIAGB_PWM"));
    return;
  }

  if (upperCmd == "CUR?") {
    sendReply(source, getCurrentInfo());
    return;
  }

  if (upperCmd == "VF?") {
    sendReply(source, getVfocInfo());
    return;
  }

  if (upperCmd == "IFA?" || upperCmd == "IFB?") {
    sendReply(source, upperCmd.substring(0,3) + "=" + String(upperCmd[2] == 'A' ? IfocA : IfocB, 4)); return;
  }
  if (upperCmd.startsWith("IFA") || upperCmd.startsWith("IFB")) {
    float value;
    if (!parseCommandNumber(upperCmd.substring(3), value) || value < 0 || value > FOC_CURRENT_LIMIT_MAX) {
      sendReply(source, "ERR, IF_RANGE"); return;
    }
    (upperCmd[2] == 'A' ? IfocA : IfocB) = value;
    applyIfoc(); sendReply(source, "OK, " + upperCmd.substring(0,3) + "=" + String(value,4)); return;
  }
  if (upperCmd == "IF?") {
    sendReply(source, getIfocInfo());
    return;
  }

  if (upperCmd == "VPID?") {
    sendReply(source, getPidInfo('V', '\0'));
    return;
  }

  if (upperCmd == "PPID?") {
    sendReply(source, getPidInfo('P', '\0'));
    return;
  }

  if (upperCmd.length() == 6 &&
      (upperCmd.charAt(0) == 'V' || upperCmd.charAt(0) == 'P') &&
      (upperCmd.charAt(1) == 'A' || upperCmd.charAt(1) == 'B') &&
      upperCmd.substring(2) == "PID?") {
    sendReply(source, getPidInfo(upperCmd.charAt(0), upperCmd.charAt(1)));
    return;
  }

  bool isAllAxisPidSet = upperCmd.startsWith("VPID") || upperCmd.startsWith("PPID");
  bool isSingleAxisPidSet = upperCmd.length() > 5 &&
                            (upperCmd.charAt(0) == 'V' || upperCmd.charAt(0) == 'P') &&
                            (upperCmd.charAt(1) == 'A' || upperCmd.charAt(1) == 'B') &&
                            upperCmd.substring(2, 5) == "PID";

  if (isAllAxisPidSet || isSingleAxisPidSet) {
    char loopType = upperCmd.charAt(0);
    char axis = isSingleAxisPidSet ? upperCmd.charAt(1) : '\0';
    uint8_t valueStart = isSingleAxisPidSet ? 5 : 4;
    float values[3] = {0.0f, 0.0f, 0.0f};

    if (!parsePidValues(upperCmd.substring(valueStart), values)) {
      sendReply(source, "ERR, PID_FORMAT, USE_VPID<P,I,D>_OR_VAPID<P,I,D>");
      return;
    }

    setPidValues(loopType, axis, values[0], values[1], values[2], source);
    return;
  }

  if (upperCmd.startsWith("PID") || upperCmd.indexOf("PID") >= 0) {
    sendReply(source, "ERR, PID_FORMAT, USE_VPID<P,I,D>_OR_VAPID<P,I,D>");
    return;
  }

  if (upperCmd == "TIME?") {
    sendReply(source, getTimeInfo());
    return;
  }

  if (upperCmd.startsWith("TIME") && upperCmd.length() > 4) {
    String valueText = upperCmd.substring(4);

    if (valueText.length() != 6) {
      sendReply(source, "ERR, TIME_FORMAT, USE_TIMEHHMMSS");
      return;
    }

    for (uint8_t i = 0; i < valueText.length(); i++) {
      if (!isDigit(valueText.charAt(i))) {
        sendReply(source, "ERR, TIME_FORMAT, USE_TIMEHHMMSS");
        return;
      }
    }

    uint8_t hh = valueText.substring(0, 2).toInt();
    uint8_t mm = valueText.substring(2, 4).toInt();
    uint8_t ss = valueText.substring(4, 6).toInt();

    if (hh > 23 || mm > 59 || ss > 59) {
      sendReply(source, "ERR, TIME_RANGE, USE_000000_TO_235959");
      return;
    }

    syncHostTimeHms(hh, mm, ss);

    String msg = "";
    msg += "OK, TIME_SYNC";
    msg += ", Time_sync=YES";
    msg += ", Time=";
    msg += valueText;
    msg += ", Time_offset_ms=";
    msg += String((long long)timeOffsetMs);

    sendReply(source, msg);
    return;
  }

  if (upperCmd == "MUTE") {
    heartbeat = 0;
    String msg = "OK, heartbeat MUTE";
    sendReply(source, msg);
    return;
  }

  if (upperCmd == "BEAT") {
    heartbeat = 1;
    String msg = "OK, heartbeat GO ON";
    sendReply(source, msg);
    return;
  }

  if (upperCmd == "ZERO?") {
    sendReply(source, getCalibrationInfo());
    return;
  }

  if (upperCmd == "REBASEA+1" || upperCmd == "REBASEA-1" ||
      upperCmd == "REBASEB+1" || upperCmd == "REBASEB-1") {
    sendReply(source, rebaseRuntimeTurn(upperCmd.charAt(6),
                                      upperCmd.charAt(7) == '+' ? 1 : -1));
    return;
  }

  if (upperCmd == "ZERO!") {
    sendReply(source, setCurrentPositionAsZero('X'));
    return;
  }

  if (upperCmd == "ZA!") {
    sendReply(source, setCurrentPositionAsZero('A'));
    return;
  }

  if (upperCmd == "ZB!") {
    sendReply(source, setCurrentPositionAsZero('B'));
    return;
  }


  if (upperCmd == "ALL0") {
    allTargetZero(source);
    return;
  }

  if (upperCmd.startsWith("VF") && upperCmd.length() > 2) {
    float value;
    if (!parseCommandNumber(upperCmd.substring(2), value)) {
      sendReply(source, "ERR, INVALID_NUMBER"); return;
    }
    setVfoc(value, source);
    return;
  }

  if (upperCmd.startsWith("IF") && upperCmd.length() > 2) {
    float value;
    if (!parseCommandNumber(upperCmd.substring(2), value)) {
      sendReply(source, "ERR, INVALID_NUMBER"); return;
    }
    setIfoc(value, source);
    return;
  }

  if (upperCmd.length() >= 3) {
    char type = upperCmd.charAt(0);
    char axis = upperCmd.charAt(1);

    if ((type == 'V' || type == 'P' || type == 'D' || type == 'T') &&
        (axis == 'A' || axis == 'B')) {
      float value;
    if (!parseCommandNumber(upperCmd.substring(2), value)) {
      sendReply(source, "ERR, INVALID_NUMBER"); return;
    }

      if (type == 'V') {
        setAxisVelocity(axis, value, source);
        return;
      }

      if (type == 'P') {
        setAxisPosition(axis, value, source);
        return;
      }

      if (type == 'D') {
        setAxisDisplacement(axis, value, source);
        return;
      }

      if (type == 'T') {
        setAxisTorqueCurrent(axis, value, source);
        return;
      }
    }
  }

  sendReply(source, "ERR, UNKNOWN_CMD=" + rawCmd);
}


void broadcastRunningStatus() {
  broadcastMsg(getStatusText());
}
