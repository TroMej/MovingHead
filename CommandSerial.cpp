#include "CommandSerial.h"
#include "ControlRouter.h"
#include "MotorDriver.h"
#include <ctype.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>
static char serialLine[SERIAL_LINE_LENGTH];
static size_t serialLineLength = 0U;
static bool serialLineOverflow = false;
/* ----------------------------- Serial output ----------------------------- */
static const __FlashStringHelper *yesNo(bool value) {
  return value ? F("YES") : F("NO");
}
static void printStatus(void) {
  int32_t position;
  int32_t target;
  int32_t start;
  int32_t stop;
  int32_t velocityQ16;
  uint32_t minSpeed;
  uint32_t maxSpeed;
  uint32_t acceleration;
  uint32_t deceleration;
  bool enabled;
  uint32_t frames;
  uint32_t breaks;
  uint32_t errors;
  noInterrupts();
  position = motor.currentPosition;
  target = motor.targetPosition;
  start = motor.dmxStartPosition;
  stop = motor.dmxStopPosition;
  velocityQ16 = motor.velocityQ16;
  minSpeed = motor.minSpeed;
  maxSpeed = motor.maxSpeed;
  acceleration = motor.acceleration;
  deceleration = motor.deceleration;
  enabled = motor.enabled;
  frames = dmxFrameCount;
  breaks = dmxBreakCount;
  errors = dmxErrorCount;
  interrupts();
  const int32_t speedRounded = (velocityQ16 >= 0)
                                 ? (velocityQ16 + 32768L) / (int32_t)Q16_ONE
                                 : (velocityQ16 - 32768L) / (int32_t)Q16_ONE;
  COMMAND_PORT.print(F("M1 POS="));
  COMMAND_PORT.print(position);
  COMMAND_PORT.print(F(" TARGET="));
  COMMAND_PORT.print(target);
  COMMAND_PORT.print(F(" START="));
  COMMAND_PORT.print(start);
  COMMAND_PORT.print(F(" STOP="));
  COMMAND_PORT.print(stop);
  COMMAND_PORT.print(F(" SPEED="));
  COMMAND_PORT.print(speedRounded);
  COMMAND_PORT.print(F(" MIN="));
  COMMAND_PORT.print(minSpeed);
  COMMAND_PORT.print(F(" MAX="));
  COMMAND_PORT.print(maxSpeed);
  COMMAND_PORT.print(F(" ACC="));
  COMMAND_PORT.print(acceleration);
  COMMAND_PORT.print(F(" DEC="));
  COMMAND_PORT.print(deceleration);
  COMMAND_PORT.print(F(" ENABLED="));
  COMMAND_PORT.println(yesNo(enabled));
  const uint32_t age = dmxSignalSeen
                         ? (uint32_t)(millis() - dmxLastFrameMillis) : 0U;
  bool valid = dmxSignalSeen;
  if (valid && (dmxTimeoutMs > 0U) && (age > dmxTimeoutMs)) {
    valid = false;
  }
  COMMAND_PORT.print(F("DMX CONTROL="));
  COMMAND_PORT.print(dmxControlEnabled ? F("ON") : F("OFF"));
  COMMAND_PORT.print(F(" VALUE="));
  if (dmxSignalSeen) {
    COMMAND_PORT.print(dmxAppliedChannel1);
  } else {
    COMMAND_PORT.print(F("NA"));
  }
  COMMAND_PORT.print(F(" SIGNAL="));
  COMMAND_PORT.print(valid ? F("VALID") : F("LOST/WAITING"));
  COMMAND_PORT.print(F(" AGE_MS="));
  if (dmxSignalSeen) {
    COMMAND_PORT.print(age);
  } else {
    COMMAND_PORT.print(F("NA"));
  }
  COMMAND_PORT.print(F(" TIMEOUT_MS="));
  COMMAND_PORT.print(dmxTimeoutMs);
  COMMAND_PORT.print(F(" FAILSAFE="));
  COMMAND_PORT.print(dmxFailsafeActive ? F("ACTIVE") : F("NO"));
  COMMAND_PORT.print(F(" FRAMES="));
  COMMAND_PORT.print(frames);
  COMMAND_PORT.print(F(" BREAKS="));
  COMMAND_PORT.print(breaks);
  COMMAND_PORT.print(F(" ERRORS="));
  COMMAND_PORT.println(errors);
}
static void printHelp(void) {
  COMMAND_PORT.println(F("COMMANDS (newline terminated; optional M1 prefix):"));
  COMMAND_PORT.println(F("  M1 RANGE <start> <stop>  DMX 0->start, 255->stop"));
  COMMAND_PORT.println(F("  M1 START <steps>         change DMX start endpoint"));
  COMMAND_PORT.println(F("  M1 END <steps>           change DMX stop endpoint"));
  COMMAND_PORT.println(F("  M1 POS <steps>           manual target; turns DMX OFF"));
  COMMAND_PORT.println(F("  M1 MIN <steps/s>         minimum moving speed"));
  COMMAND_PORT.println(F("  M1 MAX <steps/s>         maximum speed (<=2000)"));
  COMMAND_PORT.println(F("  M1 ACC <steps/s^2>       linear acceleration"));
  COMMAND_PORT.println(F("  M1 DEC <steps/s^2>       linear deceleration"));
  COMMAND_PORT.println(F("  DMX ON | OFF | STATUS"));
  COMMAND_PORT.println(F("  DMX TIMEOUT <ms>         0=hold last target forever"));
  COMMAND_PORT.println(F("  ZERO [1|ALL]             set stopped position to zero"));
  COMMAND_PORT.println(F("  STOP [1|ALL]             immediate hold; turns DMX OFF"));
  COMMAND_PORT.println(F("  ENABLE [1|ALL]           energize coils"));
  COMMAND_PORT.println(F("  DISABLE [1|ALL]          stop and release coils"));
  COMMAND_PORT.println(F("  RANGE? | STATUS [1] | HELP"));
}
/* ----------------------------- Serial parser ----------------------------- */
static bool parseLongStrict(const char *text,
                            long minimum,
                            long maximum,
                            long *result) {
  if ((text == nullptr) || (*text == '\0')) {
    return false;
  }
  errno = 0;
  char *end = nullptr;
  const long value = strtol(text, &end, 10);
  if ((errno != 0) || (end == text) || (*end != '\0') ||
      (value < minimum) || (value > maximum)) {
    return false;
  }
  *result = value;
  return true;
}
static size_t tokenize(char *line, char *tokens[MAX_TOKENS]) {
  size_t count = 0U;
  char *savePointer = nullptr;
  char *token = strtok_r(line, " \t", &savePointer);
  while ((token != nullptr) && (count < MAX_TOKENS)) {
    tokens[count++] = token;
    token = strtok_r(nullptr, " \t", &savePointer);
  }
  if (token != nullptr) {
    return MAX_TOKENS + 1U;
  }
  return count;
}
static void uppercaseInPlace(char *text) {
  while (*text != '\0') {
    *text = (char)toupper((unsigned char)*text);
    ++text;
  }
}
static bool validOptionalSelector(size_t tokenCount, char **tokens) {
  if (tokenCount == 1U) {
    return true;
  }
  return (tokenCount == 2U) &&
         ((strcmp(tokens[1], "1") == 0) ||
          (strcmp(tokens[1], "ALL") == 0));
}
static void printRange(void) {
  noInterrupts();
  const int32_t start = motor.dmxStartPosition;
  const int32_t stop = motor.dmxStopPosition;
  interrupts();
  COMMAND_PORT.print(F("M1 START="));
  COMMAND_PORT.print(start);
  COMMAND_PORT.print(F(" STOP="));
  COMMAND_PORT.println(stop);
}
static void processMotorSetting(const char *command,
                                size_t tokenCount,
                                char **tokens) {
  if (strcmp(command, "RANGE") == 0) {
    if (tokenCount != 3U) {
      COMMAND_PORT.println(F("ERR use RANGE <start> <stop>"));
      return;
    }
    long start;
    long stop;
    if (!parseLongStrict(tokens[1], -SYSTEM_POSITION_LIMIT,
                         SYSTEM_POSITION_LIMIT, &start) ||
        !parseLongStrict(tokens[2], -SYSTEM_POSITION_LIMIT,
                         SYSTEM_POSITION_LIMIT, &stop)) {
      COMMAND_PORT.println(F("ERR range endpoints must be -2000000000..2000000000"));
      return;
    }
    noInterrupts();
    motor.dmxStartPosition = (int32_t)start;
    motor.dmxStopPosition = (int32_t)stop;
    motor.targetPosition = clampToConfiguredRangeUnsafe(motor.targetPosition,
                                                         nullptr);
    interrupts();
    if (dmxControlEnabled && dmxSignalSeen) {
      applyLatestDmxTarget();
    }
    COMMAND_PORT.print(F("OK RANGE START="));
    COMMAND_PORT.print(start);
    COMMAND_PORT.print(F(" STOP="));
    COMMAND_PORT.println(stop);
    return;
  }
  if ((strcmp(command, "START") == 0) || (strcmp(command, "END") == 0)) {
    if (tokenCount != 2U) {
      COMMAND_PORT.println(F("ERR expected one position"));
      return;
    }
    long value;
    if (!parseLongStrict(tokens[1], -SYSTEM_POSITION_LIMIT,
                         SYSTEM_POSITION_LIMIT, &value)) {
      COMMAND_PORT.println(F("ERR position must be -2000000000..2000000000"));
      return;
    }
    noInterrupts();
    if (strcmp(command, "START") == 0) {
      motor.dmxStartPosition = (int32_t)value;
    } else {
      motor.dmxStopPosition = (int32_t)value;
    }
    motor.targetPosition = clampToConfiguredRangeUnsafe(motor.targetPosition,
                                                         nullptr);
    interrupts();
    if (dmxControlEnabled && dmxSignalSeen) {
      applyLatestDmxTarget();
    }
    COMMAND_PORT.print(F("OK "));
    COMMAND_PORT.print(command);
    COMMAND_PORT.print(F("="));
    COMMAND_PORT.println(value);
    return;
  }
  if (tokenCount != 2U) {
    COMMAND_PORT.println(F("ERR expected one numeric value"));
    return;
  }
  long value;
  if (strcmp(command, "POS") == 0) {
    if (!parseLongStrict(tokens[1], -SYSTEM_POSITION_LIMIT,
                         SYSTEM_POSITION_LIMIT, &value)) {
      COMMAND_PORT.println(F("ERR invalid position"));
      return;
    }
    dmxControlEnabled = false;
    dmxFailsafeActive = false;
    bool clamped = false;
    setTargetClamped((int32_t)value, &clamped);
    noInterrupts();
    const int32_t accepted = motor.targetPosition;
    interrupts();
    COMMAND_PORT.print(F("OK TARGET="));
    COMMAND_PORT.print(accepted);
    COMMAND_PORT.print(F(" DMX=OFF"));
    if (clamped) {
      COMMAND_PORT.print(F(" CLAMPED"));
    }
    COMMAND_PORT.println();
    return;
  }
  if (!parseLongStrict(tokens[1], 1L,
                       (strcmp(command, "MIN") == 0 ||
                        strcmp(command, "MAX") == 0)
                         ? (long)SYSTEM_MAX_STEP_RATE
                         : (long)SYSTEM_MAX_ACCELERATION,
                       &value)) {
    COMMAND_PORT.println(F("ERR invalid or out-of-range value"));
    return;
  }
  if (strcmp(command, "MIN") == 0) {
    noInterrupts();
    if ((uint32_t)value > motor.maxSpeed) {
      interrupts();
      COMMAND_PORT.println(F("ERR MIN cannot exceed MAX"));
      return;
    }
    motor.minSpeed = (uint32_t)value;
    interrupts();
  } else if (strcmp(command, "MAX") == 0) {
    noInterrupts();
    if ((uint32_t)value < motor.minSpeed) {
      interrupts();
      COMMAND_PORT.println(F("ERR MAX cannot be below MIN"));
      return;
    }
    motor.maxSpeed = (uint32_t)value;
    interrupts();
  } else if (strcmp(command, "ACC") == 0) {
    noInterrupts();
    motor.acceleration = (uint32_t)value;
    interrupts();
  } else if (strcmp(command, "DEC") == 0) {
    noInterrupts();
    motor.deceleration = (uint32_t)value;
    interrupts();
  } else {
    COMMAND_PORT.println(F("ERR unknown motor command"));
    return;
  }
  COMMAND_PORT.print(F("OK "));
  COMMAND_PORT.print(command);
  COMMAND_PORT.print(F("="));
  COMMAND_PORT.println(value);
}
static void processCommandLine(char *line) {
  uppercaseInPlace(line);
  char *tokens[MAX_TOKENS] = {nullptr};
  size_t tokenCount = tokenize(line, tokens);
  if (tokenCount == 0U) {
    return;
  }
  if (tokenCount > MAX_TOKENS) {
    COMMAND_PORT.println(F("ERR too many tokens"));
    return;
  }
  /* Keep M1-prefixed commands compatible with the previous project. */
  if (strcmp(tokens[0], "M1") == 0) {
    if (tokenCount == 1U) {
      COMMAND_PORT.println(F("ERR missing M1 command"));
      return;
    }
    for (size_t index = 0U; index + 1U < tokenCount; ++index) {
      tokens[index] = tokens[index + 1U];
    }
    --tokenCount;
  }
  const char *command = tokens[0];
  if (strcmp(command, "HELP") == 0) {
    if (tokenCount != 1U) {
      COMMAND_PORT.println(F("ERR unexpected argument"));
    } else {
      printHelp();
    }
    return;
  }
  if ((strcmp(command, "STATUS") == 0) ||
      (strcmp(command, "CONFIG?") == 0)) {
    if (!validOptionalSelector(tokenCount, tokens)) {
      COMMAND_PORT.println(F("ERR use STATUS or STATUS 1"));
    } else {
      printStatus();
    }
    return;
  }
  if (strcmp(command, "RANGE?") == 0) {
    if (tokenCount != 1U) {
      COMMAND_PORT.println(F("ERR unexpected argument"));
    } else {
      printRange();
    }
    return;
  }
  if (strcmp(command, "DMX") == 0) {
    if (tokenCount == 2U && strcmp(tokens[1], "ON") == 0) {
      dmxControlEnabled = true;
      dmxFailsafeActive = false;
      if (dmxSignalSeen) {
        applyLatestDmxTarget();
      }
      COMMAND_PORT.println(F("OK DMX=ON"));
    } else if (tokenCount == 2U && strcmp(tokens[1], "OFF") == 0) {
      dmxControlEnabled = false;
      dmxFailsafeActive = false;
      COMMAND_PORT.println(F("OK DMX=OFF"));
    } else if (tokenCount == 2U && strcmp(tokens[1], "STATUS") == 0) {
      printStatus();
    } else if (tokenCount == 3U && strcmp(tokens[1], "TIMEOUT") == 0) {
      long value;
      if (!parseLongStrict(tokens[2], 0L, 60000L, &value)) {
        COMMAND_PORT.println(F("ERR timeout must be 0..60000 ms"));
      } else {
        dmxTimeoutMs = (uint32_t)value;
        dmxFailsafeActive = false;
        COMMAND_PORT.print(F("OK DMX TIMEOUT="));
        COMMAND_PORT.println(value);
      }
    } else {
      COMMAND_PORT.println(F("ERR use DMX ON|OFF|STATUS|TIMEOUT <ms>"));
    }
    return;
  }
  if ((strcmp(command, "RANGE") == 0) ||
      (strcmp(command, "START") == 0) ||
      (strcmp(command, "END") == 0) ||
      (strcmp(command, "POS") == 0) ||
      (strcmp(command, "MIN") == 0) ||
      (strcmp(command, "MAX") == 0) ||
      (strcmp(command, "ACC") == 0) ||
      (strcmp(command, "DEC") == 0)) {
    processMotorSetting(command, tokenCount, tokens);
    return;
  }
  if ((strcmp(command, "ZERO") == 0) ||
      (strcmp(command, "STOP") == 0) ||
      (strcmp(command, "ENABLE") == 0) ||
      (strcmp(command, "DISABLE") == 0)) {
    if (!validOptionalSelector(tokenCount, tokens)) {
      COMMAND_PORT.println(F("ERR optional selector is 1 or ALL"));
      return;
    }
    if (strcmp(command, "ZERO") == 0) {
      if (!motorIsStopped()) {
        COMMAND_PORT.println(F("ERR motor must be stopped before ZERO"));
        return;
      }
      noInterrupts();
      motor.currentPosition = 0;
      motor.targetPosition = 0;
      motor.phaseAccumulatorQ16 = 0U;
      interrupts();
    } else if (strcmp(command, "STOP") == 0) {
      dmxControlEnabled = false;
      dmxFailsafeActive = false;
      stopMotorImmediately();
    } else if (strcmp(command, "ENABLE") == 0) {
      setMotorEnabled(true);
    } else {
      dmxControlEnabled = false;
      dmxFailsafeActive = false;
      setMotorEnabled(false);
    }
    COMMAND_PORT.print(F("OK "));
    COMMAND_PORT.println(command);
    return;
  }
  COMMAND_PORT.println(F("ERR unknown command; send HELP"));
}
void serviceSerial(void) {
  while (COMMAND_PORT.available() > 0) {
    const char incoming = (char)COMMAND_PORT.read();
    if ((incoming == '\r') || (incoming == '\n')) {
      if (serialLineOverflow) {
        COMMAND_PORT.println(F("ERR command line too long"));
      } else if (serialLineLength > 0U) {
        serialLine[serialLineLength] = '\0';
        processCommandLine(serialLine);
      }
      serialLineLength = 0U;
      serialLineOverflow = false;
      continue;
    }
    if (serialLineOverflow) {
      continue;
    }
    if (serialLineLength < (SERIAL_LINE_LENGTH - 1U)) {
      serialLine[serialLineLength++] = incoming;
    } else {
      serialLineOverflow = true;
    }
  }
}
