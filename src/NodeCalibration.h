#pragma once
#include <Preferences.h>

class NodeCalibration {
public:
    NodeCalibration(const char* ns = "cal") : _ns(ns) {}

    // ---- GETTERS (only one copy!) ----
    float getZeroRaw() const { return zeroRaw; }
    float getSlope()    const { return slope; }
    float getIntercept() const { return intercept; }
    float getSpanRaw() const { return spanRaw; }
    float getSpanKg()  const { return spanKg; }
    bool  zeroReady()  const { return haveZero; }

    // ---- SETTERS ----
    void setZeroRaw(float v) { zeroRaw = v; }
    void setSlope(float v)   { slope = v; }
    void setIntercept(float v) { intercept = v; }
    void setSpanRaw(float v) { spanRaw = v; }
    void setSpanKg(float v)  { spanKg = v; }

    // ---- Load from flash ----
    void load() {
        Preferences prefs;
        prefs.begin(_ns, true);
        slope     = prefs.getFloat("slope", 1.0f);
        intercept = prefs.getFloat("inter", 0.0f);
        prefs.end();
    }

    // ---- Save to flash ----
    void save() {
        Preferences prefs;
        prefs.begin(_ns, false);
        prefs.putFloat("slope", slope);
        prefs.putFloat("inter", intercept);
        prefs.end();
    }

    // ---- Reset ----
    void reset() {
        slope = 1.0f;
        intercept = 0.0f;
        save();
    }

    // ---- Apply calibrated weight ----
    float apply(float raw) const {
        return slope * raw + intercept;
    }

    // ---- Calibration steps ----
    void captureZero(float raw) {
        zeroRaw = raw;
        haveZero = true;
    }

    bool captureSpan(float rawSpan, float knownKg) {
        if (!haveZero)
            return false;

        if (fabs(rawSpan - zeroRaw) < 0.000001f)
            return false;

        slope = knownKg / (rawSpan - zeroRaw);
        intercept = -slope * zeroRaw;

        if (!isfinite(slope) || fabs(slope) > 10000.0f)
            return false;

        save();
        haveZero = false;
        return true;
    }

    // ---- Import/export slope & intercept ----
    void exportCal(float &s, float &i) const {
        s = slope;
        i = intercept;
    }

    void importCal(float s, float i) {
        slope = s;
        intercept = i;
        save();
    }

private:
    const char* _ns;

    float slope     = 1.0f;
    float intercept = 0.0f;

    float zeroRaw   = 0.0f;
    float spanRaw   = NAN;   // optional debug only
    float spanKg    = NAN;   // optional debug only

    bool  haveZero  = false;
};
