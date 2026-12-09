#include "params.h"

#include <Preferences.h>

#include "config.h"
#include "link.h"

namespace Params {

Values P = {ANGLE_KP, ANGLE_KD, SPEED_KP, SPEED_KI, COMP_TAU, NOTCH_HZ, NOTCH_Q, ANGLE_OFFSET_DEG};
volatile bool notchDirty = true;

namespace {

constexpr uint32_t MAGIC = 0x50415231;   // "PAR1": đổi khi đổi cấu trúc Values
const char *source = "default";
bool savePending = false;

struct Key {
  const char *name;
  float Values::*field;
  float lo, hi;   // giới hạn an toàn
};
const Key KEYS[] = {
    {"kp", &Values::kp, 8.0f, 40.0f},     {"kd", &Values::kd, 0.5f, 4.0f},
    {"ksp", &Values::ksp, 0.0f, 12.0f},   {"ksi", &Values::ksi, 0.0f, 8.0f},
    {"tau", &Values::tau, 0.2f, 5.0f},    {"notch", &Values::notch, 0.0f, 40.0f},
    {"nq", &Values::nq, 0.5f, 5.0f},      {"off", &Values::off, -8.0f, 8.0f},
};

bool setOne(const char *k, float v) {
  for (const Key &key : KEYS) {
    if (strcmp(k, key.name) != 0) continue;
    if (!isfinite(v)) return false;
    if (key.field == &Values::notch && v > 0 && v < 5) v = 5;   // notch quá thấp phá vòng cân bằng
    P.*(key.field) = constrain(v, key.lo, key.hi);
    if (key.field == &Values::notch || key.field == &Values::nq) notchDirty = true;
    return true;
  }
  return false;
}

}  // namespace

void begin() {
  Preferences pr;
  if (!pr.begin("bal", true)) return;
  Values v;
  if (pr.getUInt("magic", 0) == MAGIC && pr.getBytes("v", &v, sizeof v) == sizeof v) {
    P = {ANGLE_KP, ANGLE_KD, SPEED_KP, SPEED_KI, COMP_TAU, NOTCH_HZ, NOTCH_Q, ANGLE_OFFSET_DEG};
    // qua setOne để kẹp lại theo giới hạn hiện tại
    for (const Key &key : KEYS) setOne(key.name, v.*(key.field));
    source = "flash";
  }
  pr.end();
  notchDirty = true;
}

void report() {
  Link::sendText("PARAM:kp=%.3g kd=%.3g ksp=%.3g ksi=%.3g tau=%.3g notch=%.3g nq=%.3g off=%.3g src=%s%s", P.kp, P.kd,
                 P.ksp, P.ksi, P.tau, P.notch, P.nq, P.off, source, savePending ? " save=pending" : "");
}

bool handle(const char *line) {
  if (strncmp(line, "SET:", 4) == 0) {
    char buf[96];
    strlcpy(buf, line + 4, sizeof buf);
    bool any = false, bad = false;
    for (char *tok = strtok(buf, ", "); tok; tok = strtok(nullptr, ", ")) {
      char *eq = strchr(tok, '=');
      if (!eq) {
        bad = true;
        continue;
      }
      *eq = 0;
      char *end = nullptr;
      const float v = strtof(eq + 1, &end);
      if (end == eq + 1 || !setOne(tok, v)) bad = true;
      else any = true;
    }
    if (any) source = "set";
    if (bad) Link::sendText("ERR:SET %s", line + 4);
    report();
    return true;
  }
  if (strcmp(line, "GET") == 0) {
    report();
    return true;
  }
  if (strcmp(line, "SAVE") == 0) {
    savePending = true;
    Link::sendText("ACK:SAVE_PENDING");
    return true;
  }
  if (strcmp(line, "DEFAULTS") == 0) {
    P = {ANGLE_KP, ANGLE_KD, SPEED_KP, SPEED_KI, COMP_TAU, NOTCH_HZ, NOTCH_Q, ANGLE_OFFSET_DEG};
    notchDirty = true;
    source = "default";
    report();
    return true;
  }
  return false;
}

void serviceSave(bool balancing) {
  if (!savePending || balancing) return;
  savePending = false;
  Preferences pr;
  bool ok = pr.begin("bal", false);
  if (ok) {
    ok = pr.putBytes("v", &P, sizeof P) == sizeof P && pr.putUInt("magic", MAGIC) == sizeof(uint32_t);
    pr.end();
  }
  if (ok) source = "flash";
  Link::sendText(ok ? "ACK:SAVED" : "ERR:SAVE");
}

}  // namespace Params
