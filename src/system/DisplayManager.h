#ifndef DISPLAY_MANAGER_H
#define DISPLAY_MANAGER_H

#if defined(TARGET_LILYGO)
#include <TFT_eSPI.h>
#include <Arduino.h>
#include <math.h>
#include "RoutingConfig.h"
#include "ChainEditorUI.h"

extern char lastMidiDebug[64];
extern char bleEventDebug[64];
extern char bleScanDebug[64];
extern char bleLatchedDiscReason[64];

#define SHOW_TELEMETRY true
#define DISP_COLOR_OFF  0x001F 
#define DISP_COLOR_ON   TFT_GREEN

struct DisplayData {
    float batVoltage;
    int batPercent;
    bool isCharging;
    
    bool bleConnected;
    bool bleHostConnected;
    bool blePedalConnected;
    bool isNuxConnected;
    
    int activeMode;
    bool fxStates[10];
    uint16_t pb1, pb2, pb3, cc11;
    float paramVals[5];
    const char* paramNames[5];
    float inMeter, outMeter;
    float dspCoreLoad, ctrlCoreLoad;
    uint32_t freeSRAM, freePSRAM;
    uint32_t sampleRate;
    uint32_t peakLatency;
    uint32_t underflows, dmaCount, stackWatermark;
    
    int latencyMode;
    
    bool isKnobEditMode;
    bool isChainEditMode;
    bool chainEditDirty;
    uint8_t chainEditSlot;
    FxRoutingState routing;
    FxRoutingState draftRouting;
    ChainEditorSession chainSession;
    bool showBleWarning;
    bool showSavingScreen;
    bool showKnobModeScreen;
    
    bool isMonoPolyActive;
    bool isVolumeMode;
    
    float whammyToe;
    float whammyHeel;
    
    char debugMsg[64];

    // Advanced Debug Tracking
    uint32_t peakRxCyc;
    uint32_t peakDspCyc;
    uint32_t peakTxCyc;
    uint32_t partialRx;
    uint32_t phaseTears;
    uint32_t rxErrors;
    uint32_t txErrors;
    uint32_t rxOverflows;
    uint32_t txUnderflows;
    uint32_t lutStackWatermark;
};

class DisplayManager {
private:
    TFT_eSPI tft = TFT_eSPI();
    TFT_eSprite spr = TFT_eSprite(&tft);
    TFT_eSprite bgSpr = TFT_eSprite(&tft);

    DisplayData cache = {};
    char cachedMidiDebug[64] = "";
    char cachedBleEvent[64] = "";
    char cachedBleScan[64] = "";
    char cachedDiscReason[64] = "";
    int lastRenderMode = -1;
    bool lastMonoPolyActive = false;
    bool lastVolumeMode = false;
    int lastMonoPolyAlgo = -1;
    bool lastChainEditMode = false;
    
    int bootLogY = 8;

    const char* FX_NAMES[10] = {"WH", "FZ", "FB", "HR", "CP", "SY", "PD", "CH", "SW", "VB"};
    const char* MODE_NAMES[10] = {"WHAMMY", "FREEZE", "FEEDBACK", "HARMONY", "CAPO", "SYNTH", "PAD", "CHORUS", "SWELL", "VIBRATO"};
    
    const char* MONO_ALGOS[5] = {"PSOLA", "YIN SYNTH", "ECKF", "VAR DELAY", "VOCODER"};

    const char* MONO_LABELS[5][5] = {
        {"ALGO", "RNG",  "FRM",  "TOL",  "MIX"},
        {"ALGO", "WAV",  "GLD",  "OCT",  "MIX"},
        {"ALGO", "Q-M",  "R-M",  "SPD",  "MIX"},
        {"ALGO", "WIN",  "Z-C",  "TRN",  "MIX"},
        {"ALGO", "FFT",  "PHS",  "TRN",  "MIX"}
    };

    const char* POLY_LABELS[10][5] = {
        {"DRY",  "WET",  "TOE",  "HEEL", "GLD"}, 
        {"APF",  "ATTK", "REL",  "FADE", "MIX"},
        {"SPD",  "DRV",  "OFFS", "INTV", "MIX"},
        {"MIX",  "VOIC", "DETN", "DRY",  "WET"},
        {"KEY",  "FINE", "DRY",  "WET",  "MIX"},
        {"ATTK", "REL",  "FLTR", "MIX",  "RESO"},
        {"SMTH", "MIX",  "DIFF", "DAMP", "TONE"},
        {"RATE", "MIX",  "DPTH", "WDTH", "TONE"},
        {"THRS", "ATTK", "REL",  "SENS", "MIX"},
        {"DPTH", "RATE", "WAVE", "SENS", "MIX"}
    };

    static uint16_t fxAccentColor565(int mode) {
        static constexpr uint16_t kAccents[10] = {
            0x06FF, // 0 WH: Cyan-Blue
            0x263B, // 1 FZ: Ice Cyan
            0xFB88, // 2 FB: Coral Orange
            0xBA59, // 3 HR: Orchid Purple
            0x65CD, // 4 CP: Emerald Green (matches MultiFxRegistry)
            0xEA0F, // 5 SY: Magenta-Pink
            0x7C39, // 6 PD: Soft Indigo
            0x453F, // 7 CH: Sky Blue
            0xFDB6, // 8 SW: Warm Amber (matches MultiFxRegistry)
            0x9E6C  // 9 VB: Lime Green
        };
        return (mode >= 0 && mode < 10) ? kAccents[mode] : TFT_CYAN;
    }

    void drawKnobStatic(TFT_eSprite& s, int cx, int cy, int r, const char* label) {
        s.drawCircle(cx, cy, r, TFT_DARKGREY);
        if (label) {
            s.setTextDatum(TC_DATUM);
            s.setTextColor(TFT_WHITE, TFT_BLACK);
            s.drawString(label, cx, cy - r - 9, 1);
        }
    }

    void drawKnobDynamic(TFT_eSprite& s, int cx, int cy, int r, float normVal, bool isBipolar, const char* valStr, uint16_t textColor = TFT_WHITE, uint16_t needleOverride = 0) {
        float angleDeg = isBipolar ? (normVal * 135.0f) : (-135.0f + (normVal * 270.0f));
        float rad = (angleDeg - 90.0f) * 0.0174532925f;
        int px = cx + (int)(cosf(rad) * (r - 3));
        int py = cy + (int)(sinf(rad) * (r - 3));

        uint16_t color = (needleOverride != 0) ? needleOverride : (isBipolar ? TFT_CYAN : TFT_GREEN);
        s.drawLine(cx, cy, px, py, color);
        s.fillCircle(px, py, 2, color);

        if (valStr) {
            s.setTextDatum(TC_DATUM);
            s.setTextColor(textColor, TFT_BLACK);
            s.drawString(valStr, cx, cy + r + 2, 1);
        }
    }

    void drawBlueprintNodePill(const BlueprintNodeBox& b) {
        uint16_t fillCol = 0x1106;
        uint16_t borderCol = TFT_CYAN;
        uint16_t textCol = TFT_WHITE;

        if (b.isGhost) {
            fillCol = 0x0841;
            borderCol = TFT_CYAN;
            textCol = TFT_CYAN;
            spr.fillRect(b.x, b.y, b.w, b.h, fillCol);
            for (int dx = 0; dx < b.w; dx += 3) {
                int seg = ((dx + 2) <= b.w) ? 2 : 1;
                spr.drawFastHLine(b.x + dx, b.y, seg, borderCol);
                spr.drawFastHLine(b.x + dx, b.y + b.h - 1, seg, borderCol);
            }
            for (int dy = 0; dy < b.h; dy += 3) {
                int seg = ((dy + 2) <= b.h) ? 2 : 1;
                spr.drawFastVLine(b.x, b.y + dy, seg, borderCol);
                spr.drawFastVLine(b.x + b.w - 1, b.y + dy, seg, borderCol);
            }
            spr.setTextDatum(MC_DATUM);
            spr.setTextColor(textCol, fillCol);
            spr.drawString(b.label, b.x + (b.w / 2), b.y + (b.h / 2), 1);
            return;
        }

        if (b.modeIndex < 0) {
            fillCol = 0x10E5;
            if (strcmp(b.label, "IN") == 0) {
                borderCol = 0x4EE9;
                textCol = 0x4EE9;
            } else if (strcmp(b.label, "VL") == 0 || strcmp(b.label, "VOL") == 0) {
                borderCol = 0xFDB6;
                textCol = 0xFDB6;
            } else {
                borderCol = TFT_CYAN;
                textCol = TFT_CYAN;
            }
        } else if (b.isFocused) {
            fillCol = b.isModified ? TFT_ORANGE : TFT_CYAN;
            borderCol = TFT_WHITE;
            textCol = TFT_BLACK;
            if (b.x > 0 && b.y > 0) {
                spr.drawRoundRect(b.x - 1, b.y - 1, b.w + 2, b.h + 2, 2, TFT_WHITE);
            }
        } else if (b.isModified) {
            fillCol = 0x3921;
            borderCol = TFT_ORANGE;
            textCol = 0xFDB6;
        } else {
            fillCol = 0x1106;
            borderCol = fxAccentColor565(b.modeIndex);
            textCol = TFT_WHITE;
        }

        spr.fillRoundRect(b.x, b.y, b.w, b.h, 2, fillCol);
        if (!b.isFocused) {
            spr.drawRoundRect(b.x, b.y, b.w, b.h, 2, borderCol);
        }
        spr.setTextDatum(MC_DATUM);
        spr.setTextColor(textCol, fillCol);
        spr.drawString(b.label, b.x + (b.w / 2), b.y + (b.h / 2), 1);
    }

    void renderModalOverlays(const DisplayData& d) {
        if (d.showSavingScreen) {
            spr.fillRect(60, 45, 200, 60, TFT_BLUE);
            spr.drawRect(60, 45, 200, 60, TFT_WHITE);
            spr.setTextColor(TFT_WHITE, TFT_BLUE);
            spr.setTextDatum(MC_DATUM);
            spr.drawString("ENABLING BLE", 160, 65, 2);
            spr.drawString("Rebooting...", 160, 85, 2);
        } else if (d.showKnobModeScreen) {
            spr.fillRect(60, 45, 200, 60, TFT_DARKGREEN);
            spr.drawRect(60, 45, 200, 60, TFT_WHITE);
            spr.setTextColor(TFT_WHITE, TFT_DARKGREEN);
            spr.setTextDatum(MC_DATUM);
            spr.drawString("KNOB MODE", 160, 65, 2);
            spr.drawString("Rebooting...", 160, 85, 2);
        } else if (d.showBleWarning) {
            spr.fillRect(60, 45, 200, 60, DISP_COLOR_OFF);
            spr.drawRect(60, 45, 200, 60, TFT_WHITE);
            spr.setTextColor(TFT_WHITE, DISP_COLOR_OFF);
            spr.setTextDatum(MC_DATUM);
            spr.drawString("HOLD TO ENABLE BLE", 160, 65, 2);
            spr.drawString("Reboot Required", 160, 85, 2);
        }
    }

    void renderChainEditBlueprint(const DisplayData& d) {
        const ChainEditorSession& sess = d.chainSession;
        ChainBlueprintLayout layout;
        ChainBlueprintBuilder::buildChainBlueprintLayout(sess, layout);

        // 0. Clear full 320x170 canvas (PB1-4, PAR1-5 dials, VU meters & telemetry dynamically hidden)
        spr.fillSprite(0x0862);

        // 1. Top Header Bar (y = 0..17)
        spr.fillRect(0, 0, 320, 18, 0x08C4);
        spr.drawFastHLine(0, 18, 320, 0x29A9);

        char batShort[16];
        if (d.isCharging) {
            snprintf(batShort, sizeof(batShort), "CHG");
            spr.setTextColor(TFT_YELLOW, 0x08C4);
        } else {
            snprintf(batShort, sizeof(batShort), "%d%%", d.batPercent);
            spr.setTextColor(0x4EE9, 0x08C4);
        }
        spr.setTextDatum(TL_DATUM);
        spr.drawString(batShort, 4, 1, 2);

        char hdrBuf[40];
        const uint8_t dirtyCnt = sess.stagedChangeCount();
        if (sess.isDirty()) {
            snprintf(hdrBuf, sizeof(hdrBuf), "CHAIN EDIT* (%u)", static_cast<unsigned>(dirtyCnt));
            spr.setTextColor(TFT_ORANGE, 0x08C4);
        } else {
            snprintf(hdrBuf, sizeof(hdrBuf), "CHAIN EDIT");
            spr.setTextColor(TFT_CYAN, 0x08C4);
        }
        spr.setTextDatum(TC_DATUM);
        spr.drawString(hdrBuf, 154, 1, 2);

        const uint16_t exitCol = sess.exitToBle ? 0xFDB6 : TFT_CYAN;
        spr.fillRoundRect(274, 3, 42, 12, 2, 0x1127);
        spr.drawRoundRect(274, 3, 42, 12, 2, exitCol);
        spr.setTextDatum(MC_DATUM);
        spr.setTextColor(exitCol, 0x1127);
        spr.drawString(sess.exitToBle ? "->BLE" : "->PAR", 295, 9, 1);

        // 2. Blueprint Grid & Signal Wires (y = 19..92)
        for (int gx = 16; gx < 320; gx += 16) {
            spr.drawFastVLine(gx, 19, 73, 0x10C5);
        }
        for (int gy = 24; gy < 92; gy += 16) {
            spr.drawFastHLine(0, gy, 320, 0x10C5);
        }

        // Anchored Pitch Hub container (x = 91..227, y = 20..75)
        spr.fillRoundRect(layout.hubX, layout.hubY, layout.hubW, layout.hubH, 3, 0x08C5);
        spr.drawRoundRect(layout.hubX, layout.hubY, layout.hubW, layout.hubH, 3, 0x0578);
        spr.drawFastVLine(layout.hubX + 23, layout.hubY + 2, layout.hubH - 4, 0x1989);

        // Main Pre-Hub & Post-Hub audio spine wires (y = 39)
        spr.drawFastHLine(18, 39, layout.hubX - 18, 0x35FF);
        spr.drawFastHLine(layout.hubX + layout.hubW, 39, 298 - (layout.hubX + layout.hubW), 0x35FF);

        bool hasHubSwell = false;
        bool laneHasNodes[4] = {true, false, false, false};
        for (uint8_t i = 0; i < layout.nodeCount; ++i) {
            const BlueprintZone z = layout.nodes[i].zone;
            if (z == BlueprintZone::HUB_SWELL) hasHubSwell = true;
            else if (z == BlueprintZone::HUB_LANE_W1) laneHasNodes[0] = true;
            else if (z == BlueprintZone::HUB_LANE_W2) laneHasNodes[1] = true;
            else if (z == BlueprintZone::HUB_LANE_W3) laneHasNodes[2] = true;
            else if (z == BlueprintZone::HUB_LANE_FB) laneHasNodes[3] = true;
        }

        const int16_t lanesWireX0 = hasHubSwell ? 134 : 115;
        const int16_t hubRightRailX = layout.hubX + layout.hubW - 3;
        static constexpr uint16_t kLaneCols[4] = {0x2DBF, 0xBA59, 0x453F, 0xFB88};
        static constexpr uint8_t kLaneVibBit[4] = {
            VoiceMaskBits::WH, VoiceMaskBits::HR, VoiceMaskBits::CH, VoiceMaskBits::FB
        };
        const bool vibOn = sess.isEffectVisibleInDraft(9);
        const uint8_t vibMask = sanitizeVibratoMask(sess.draftRouting.vibMask);

        int16_t firstLaneY = layout.laneY[0];
        int16_t lastLaneY = layout.laneY[0];
        const bool lane0Vocoder = sess.draftMonoPoly && (sess.liveMonoAlgo == 4);
        const bool lane3FbPitch = sess.draftFbUsesHubPitchTaps();
        for (int ln = 0; ln < 4; ++ln) {
            if (!laneHasNodes[ln]) continue;
            lastLaneY = layout.laneY[ln];
            spr.drawFastHLine(lanesWireX0, layout.laneY[ln], hubRightRailX - lanesWireX0, kLaneCols[ln]);
            const bool laneVibOk = (ln == 0) ? !lane0Vocoder : ((ln == 3) ? lane3FbPitch : true);
            if (vibOn && laneVibOk && (vibMask & kLaneVibBit[ln]) != 0) {
                spr.fillCircle(lanesWireX0 + 2, layout.laneY[ln], 2, 0x9E6C);
            }
        }
        if (lastLaneY > firstLaneY) {
            spr.drawFastVLine(hubRightRailX, firstLaneY, lastLaneY - firstLaneY + 1, 0x0578);
        }

        // Lower Parallel / Drone / Dry bypass rail (y = 83)
        const bool dryAudible = sess.isDryActiveInDraft();
        if (layout.hasLowerLane || dryAudible) {
            const uint16_t lowCol = layout.hasLowerLane ? 0x263B : 0x2589;
            const int16_t lx0 = layout.hubX - 4;
            const int16_t lx1 = layout.hubX + layout.hubW + 3;
            spr.drawFastVLine(lx0, 39, layout.lowerLaneY - 39 + 1, lowCol);
            spr.drawFastHLine(lx0, layout.lowerLaneY, lx1 - lx0 + 1, lowCol);
            spr.drawFastVLine(lx1, 39, layout.lowerLaneY - 39 + 1, lowCol);

            if (!layout.hasLowerLane && dryAudible) {
                spr.fillRoundRect(146, 79, 26, 9, 2, 0x0902);
                spr.drawRoundRect(146, 79, 26, 9, 2, 0x2589);
                spr.setTextDatum(MC_DATUM);
                spr.setTextColor(0x4EE9, 0x0902);
                spr.drawString("DRY", 159, 83, 1);
            }
        }

        for (uint8_t i = 0; i < layout.nodeCount; ++i) {
            drawBlueprintNodePill(layout.nodes[i]);
        }

        // 3. +ADD FX Bypassed Tray Bar (y = 93..107)
        spr.fillRect(0, 93, 320, 15, 0x0884);
        spr.drawFastHLine(0, 93, 320, 0x2168);
        spr.setTextDatum(ML_DATUM);
        spr.setTextColor(0x94B2, 0x0884);
        spr.drawString("+ADD:", 3, 100, 1);

        if (layout.trayCount == 0u) {
            spr.setTextColor(0x4EE9, 0x0884);
            spr.drawString("ALL 10 FX ACTIVE IN SIGNAL CHAIN", 38, 100, 1);
        } else {
            for (uint8_t i = 0; i < layout.trayCount; ++i) {
                const BlueprintNodeBox& tb = layout.trayNodes[i];
                char plusLbl[6];
                snprintf(plusLbl, sizeof(plusLbl), "+%s", tb.label);
                if (tb.isFocused) {
                    const uint16_t fc = tb.isModified ? TFT_ORANGE : TFT_CYAN;
                    spr.drawRoundRect(tb.x - 1, tb.y - 1, tb.w + 2, tb.h + 2, 2, TFT_WHITE);
                    spr.fillRoundRect(tb.x, tb.y, tb.w, tb.h, 2, fc);
                    spr.setTextDatum(MC_DATUM);
                    spr.setTextColor(TFT_BLACK, fc);
                    spr.drawString(plusLbl, tb.x + (tb.w / 2), tb.y + (tb.h / 2), 1);
                } else {
                    const uint16_t ec = fxAccentColor565(tb.modeIndex);
                    spr.fillRoundRect(tb.x, tb.y, tb.w, tb.h, 2, 0x10C4);
                    spr.drawRoundRect(tb.x, tb.y, tb.w, tb.h, 2, ec);
                    spr.setTextDatum(MC_DATUM);
                    spr.setTextColor(0xBDF7, 0x10C4);
                    spr.drawString(plusLbl, tb.x + (tb.w / 2), tb.y + (tb.h / 2), 1);
                }
            }
        }

        // 4. Single-Effect Inspector & Sub-Tab Carousel (y = 108..154)
        spr.fillRect(0, 108, 320, 47, 0x10C5);
        spr.drawFastHLine(0, 108, 320, 0x2A0C);

        const uint8_t curMode = sess.cursorMode % 10;
        const char* curBadge = (curMode == 0 && sess.draftMonoPoly) ? "MW" : FX_NAMES[curMode];
        const char* curFullName = (curMode == 0 && sess.draftMonoPoly) ? "MONO WH" : MODE_NAMES[curMode];
        const uint16_t curAcc = fxAccentColor565(curMode);
        const bool curEnabled = sess.isEffectVisibleInDraft(curMode);

        spr.fillRoundRect(4, 110, 18, 11, 2, curAcc);
        spr.setTextDatum(MC_DATUM);
        spr.setTextColor(TFT_BLACK, curAcc);
        spr.drawString(curBadge, 13, 115, 1);

        spr.setTextDatum(ML_DATUM);
        spr.setTextColor(TFT_WHITE, 0x10C5);
        spr.drawString(curFullName, 25, 115, 1);
        spr.fillCircle(85, 115, 2, curEnabled ? 0x4EE9 : 0x6B6D);

        ChainSubTabKind tabs[kMaxChainSubTabs] = {};
        const uint8_t nTabs = sess.getVisibleSubTabsForMode(curMode, tabs);
        const uint8_t safeSubTabIdx = (sess.subTabIdx < nTabs) ? sess.subTabIdx : 0u;
        int tabGap = (nTabs > 6u) ? 2 : 3;
        int tabW = (222 - (static_cast<int>(nTabs) - 1) * tabGap) / static_cast<int>(nTabs);
        if (tabW > 38) tabW = 38;
        const int tabsTotalW = static_cast<int>(nTabs) * tabW + (static_cast<int>(nTabs) - 1) * tabGap;
        const int tabsStartX = 316 - tabsTotalW;

        for (uint8_t ti = 0; ti < nTabs; ++ti) {
            const int tx = tabsStartX + static_cast<int>(ti) * (tabW + tabGap);
            const bool isAct = (ti == safeSubTabIdx);
            const bool tMod = sess.isSubTabModified(tabs[ti]);
            const uint16_t tFill = isAct ? (tMod ? TFT_ORANGE : TFT_CYAN) : 0x1947;
            const uint16_t tBorder = isAct ? tFill : (tMod ? TFT_ORANGE : 0x2A2C);
            const uint16_t tText = isAct ? TFT_BLACK : (tMod ? 0xFDB6 : 0xCE59);

            spr.fillRoundRect(tx, 110, tabW, 11, 2, tFill);
            if (!isAct) spr.drawRoundRect(tx, 110, tabW, 11, 2, tBorder);

            char tStr[8];
            snprintf(tStr, sizeof(tStr), "%s%s",
                     ChainEditorSession::subTabShortLabel(tabs[ti]),
                     (!isAct && tMod) ? "*" : "");
            spr.setTextDatum(MC_DATUM);
            spr.setTextColor(tText, tFill);
            spr.drawString(tStr, tx + (tabW / 2), 115, 1);
        }

        const ChainSubTabKind activeKind = sess.activeSubTabKind();
        const uint8_t rawTotal = sess.subTabZoneCount(activeKind);
        uint8_t visZones[kMaxSubTabZones] = {};
        const uint8_t visCount = sess.buildVisibleZones(activeKind, visZones);
        const uint8_t draftZone = sess.getZoneIndexForState(activeKind, sess.draftRouting, sess.draftFxEnabled, sess.draftMonoPoly);
        const uint8_t liveZone = sess.getZoneIndexForState(activeKind, sess.liveRouting, sess.liveFxEnabled, sess.liveMonoPoly);
        const bool activeMod = sess.isSubTabModified(activeKind);
        const bool draftAvail = sess.isRawZoneAvailableInDraft(activeKind, draftZone);

        uint8_t draftVisPos = 0;
        for (uint8_t vi = 0; vi < visCount; ++vi) {
            if (visZones[vi] == draftZone) { draftVisPos = vi; break; }
        }

        if (draftVisPos > 0u) {
            char prevStr[20];
            snprintf(prevStr, sizeof(prevStr), "< %.10s",
                     sess.formatContextZoneLabel(activeKind, visZones[draftVisPos - 1u]));
            spr.setTextDatum(ML_DATUM);
            spr.setTextColor(0x73AE, 0x10C5);
            spr.drawString(prevStr, 4, 132, 1);
        }
        if (static_cast<uint8_t>(draftVisPos + 1u) < visCount) {
            char nextStr[20];
            snprintf(nextStr, sizeof(nextStr), "%.10s >",
                     sess.formatContextZoneLabel(activeKind, visZones[draftVisPos + 1u]));
            spr.setTextDatum(MR_DATUM);
            spr.setTextColor(0x73AE, 0x10C5);
            spr.drawString(nextStr, 316, 132, 1);
        }

        const uint16_t valBorder = !draftAvail ? TFT_YELLOW : (activeMod ? TFT_ORANGE : TFT_CYAN);
        const uint16_t valFill = activeMod ? 0x28E1 : 0x0927;
        spr.fillRoundRect(84, 123, 152, 17, 3, valFill);
        spr.drawRoundRect(84, 123, 152, 17, 3, valBorder);
        spr.setTextDatum(MC_DATUM);
        spr.setTextColor(!draftAvail ? TFT_YELLOW : (activeMod ? 0xFF14 : TFT_WHITE), valFill);
        char centerLbl[24];
        snprintf(centerLbl, sizeof(centerLbl), "%s%s",
                 sess.formatContextZoneLabel(activeKind, draftZone),
                 draftAvail ? "" : "!");
        spr.drawString(centerLbl, 160, 131, 2);

        const PickupStatus pk = sess.pickup.status();
        const char* pkStr = "PAR1: TRACKING";
        uint16_t pkCol = 0x4EE9;
        if (pk == PickupStatus::LOCKED_TURN_LEFT) {
            pkStr = "<< TURN PAR1 L";
            pkCol = TFT_YELLOW;
        } else if (pk == PickupStatus::LOCKED_TURN_RIGHT) {
            pkStr = "TURN PAR1 R >>";
            pkCol = TFT_YELLOW;
        }
        spr.setTextDatum(ML_DATUM);
        spr.setTextColor(pkCol, 0x10C5);
        spr.drawString(pkStr, 4, 148, 1);

        static constexpr int kTrackX = 94;
        static constexpr int kTrackW = 132;
        spr.fillRect(kTrackX, 146, kTrackW, 4, 0x1947);
        spr.drawRect(kTrackX, 146, kTrackW, 4, 0x326E);

        const int liveX = kTrackX + constrain(static_cast<int>(lroundf(sess.activeTabLiveNorm() * static_cast<float>(kTrackW - 1))), 0, kTrackW - 1);
        const int draftX = kTrackX + constrain(static_cast<int>(lroundf(sess.activeTabDraftNorm() * static_cast<float>(kTrackW - 1))), 0, kTrackW - 1);

        spr.drawFastVLine(liveX, 144, 8, TFT_CYAN);
        if (liveX + 1 < kTrackX + kTrackW) spr.drawFastVLine(liveX + 1, 144, 8, TFT_CYAN);

        spr.fillRect(draftX - 2, 145, 5, 6, valBorder);
        spr.drawRect(draftX - 2, 145, 5, 6, TFT_WHITE);

        if (pk != PickupStatus::CAPTURED && sess.pickup.hasBaseline) {
            const int potX = kTrackX + constrain(static_cast<int>(lroundf(sess.pickup.lastRawNorm * static_cast<float>(kTrackW - 1))), 0, kTrackW - 1);
            spr.drawCircle(potX, 148, 3, TFT_YELLOW);
        }

        char rightInfo[22];
        if (!draftAvail) {
            snprintf(rightInfo, sizeof(rightInfo), "TARGET FX OFF");
        } else if (activeKind == ChainSubTabKind::EXIT_TARGET) {
            snprintf(rightInfo, sizeof(rightInfo), "%s", sess.exitToBle ? "B+K: SAVE+BLE" : "B+K: SAVE+PAR");
        } else if (activeMod) {
            snprintf(rightInfo, sizeof(rightInfo), "LV:%.10s",
                     sess.formatContextZoneLabel(activeKind, liveZone));
        } else if (visCount < rawTotal) {
            snprintf(rightInfo, sizeof(rightInfo), "%u/%u ACTIVE",
                     static_cast<unsigned>(visCount), static_cast<unsigned>(rawTotal));
        } else {
            snprintf(rightInfo, sizeof(rightInfo), "LIVE == DRAFT");
        }
        spr.setTextDatum(MR_DATUM);
        spr.setTextColor(!draftAvail ? TFT_YELLOW : 0x94B2, 0x10C5);
        spr.drawString(rightInfo, 316, 148, 1);

        // 5. Bottom Control Legend Bar (y = 155..169)
        spr.fillRect(0, 155, 320, 15, 0x0862);
        spr.drawFastHLine(0, 155, 320, 0x2168);
        spr.setTextDatum(MC_DATUM);
        spr.setTextColor(0xCE59, 0x0862);
        spr.drawString("BOOT:FX  KEY:TAB  PAR1:MOVE/SET  K-HLD:ESC  B+K:OK", 160, 163, 1);
    }

    bool checkIsDirty(const DisplayData& d) {
        if (d.isChainEditMode != cache.isChainEditMode ||
            d.chainEditDirty != cache.chainEditDirty ||
            d.chainEditSlot != cache.chainEditSlot ||
            !fxRoutingEquals(d.routing, cache.routing) ||
            !fxRoutingEquals(d.draftRouting, cache.draftRouting)) return true;
        if (d.isChainEditMode) {
            if (d.chainSession.cursorMode != cache.chainSession.cursorMode ||
                d.chainSession.subTabIdx != cache.chainSession.subTabIdx ||
                d.chainSession.exitToBle != cache.chainSession.exitToBle ||
                d.chainSession.draftMonoPoly != cache.chainSession.draftMonoPoly ||
                d.chainSession.pickup.captured != cache.chainSession.pickup.captured ||
                fabsf(d.chainSession.pickup.lastRawNorm - cache.chainSession.pickup.lastRawNorm) > 0.012f) {
                return true;
            }
            for (int i = 0; i < 10; ++i) {
                if (d.chainSession.draftFxEnabled[i] != cache.chainSession.draftFxEnabled[i]) return true;
            }
        }
        if (strcmp(lastMidiDebug, cachedMidiDebug) != 0 ||
            strcmp(bleEventDebug, cachedBleEvent) != 0 ||
            strcmp(bleScanDebug, cachedBleScan) != 0 ||
            strcmp(bleLatchedDiscReason, cachedDiscReason) != 0 ||
            d.bleHostConnected != cache.bleHostConnected ||
            d.blePedalConnected != cache.blePedalConnected ||
            d.isNuxConnected != cache.isNuxConnected) {
            
            strlcpy(cachedMidiDebug, lastMidiDebug, sizeof(cachedMidiDebug));
            strlcpy(cachedBleEvent, bleEventDebug, sizeof(cachedBleEvent));
            strlcpy(cachedBleScan, bleScanDebug, sizeof(cachedBleScan));
            strlcpy(cachedDiscReason, bleLatchedDiscReason, sizeof(cachedDiscReason));
            return true;
        }

        if (d.isKnobEditMode != cache.isKnobEditMode || 
            d.showBleWarning != cache.showBleWarning || 
            d.showSavingScreen != cache.showSavingScreen || 
            d.showKnobModeScreen != cache.showKnobModeScreen ||
            d.isMonoPolyActive != cache.isMonoPolyActive ||
            d.isVolumeMode != cache.isVolumeMode ||
            d.isCharging != cache.isCharging) return true;
            
        if (d.activeMode != cache.activeMode) return true;
        if (d.latencyMode != cache.latencyMode) return true;
        if (d.pb1 != cache.pb1 || d.pb2 != cache.pb2 || d.pb3 != cache.pb3 || d.cc11 != cache.cc11) return true;
        if (fabsf(d.inMeter - cache.inMeter) > 0.02f || fabsf(d.outMeter - cache.outMeter) > 0.02f) return true;
        if (fabsf(d.dspCoreLoad - cache.dspCoreLoad) > 1.0f || fabsf(d.ctrlCoreLoad - cache.ctrlCoreLoad) > 1.0f) return true;
        if (d.batPercent != cache.batPercent || d.sampleRate != cache.sampleRate) return true;
        if (d.peakLatency != cache.peakLatency || d.underflows != cache.underflows || d.dmaCount != cache.dmaCount || d.stackWatermark != cache.stackWatermark) return true;
        if ((d.freeSRAM / 1024) != (cache.freeSRAM / 1024) || (d.freePSRAM / 1024) != (cache.freePSRAM / 1024)) return true;
        
        if (d.whammyToe != cache.whammyToe || d.whammyHeel != cache.whammyHeel) return true;
        if (strcmp(d.debugMsg, cache.debugMsg) != 0) return true;

        if (d.peakDspCyc != cache.peakDspCyc || d.phaseTears != cache.phaseTears || 
            d.rxErrors != cache.rxErrors || d.txErrors != cache.txErrors || 
            d.partialRx != cache.partialRx || d.rxOverflows != cache.rxOverflows ||
            d.txUnderflows != cache.txUnderflows || d.lutStackWatermark != cache.lutStackWatermark) return true;

        for (int i = 0; i < 10; i++) {
            if (d.fxStates[i] != cache.fxStates[i]) return true;
        }
        for (int i = 0; i < 5; i++) {
            if (fabsf(d.paramVals[i] - cache.paramVals[i]) > 0.005f) return true;
        }

        return false;
    }

public:
    void begin() {
        pinMode(15, OUTPUT);
        digitalWrite(15, HIGH);
        
        pinMode(38, OUTPUT);
        digitalWrite(38, HIGH); 
        delay(100);                         
        
        tft.init();
        tft.setRotation(1);
        tft.fillScreen(TFT_BLACK);
        digitalWrite(38, HIGH); 

        spr.setColorDepth(16);
        bgSpr.setColorDepth(16);
        
        spr.createSprite(320, 170);
        bgSpr.createSprite(320, 170);
        
        spr.setTextColor(TFT_WHITE, TFT_BLACK);

        lastRenderMode = -1;
        lastMonoPolyActive = false;
        lastVolumeMode = false;
        lastMonoPolyAlgo = -1;
        lastChainEditMode = false;
        
        bootLogY = 8;
    }

    void drawBootLogLine(const char* line, uint16_t color = 0x07E0) {
        tft.setTextColor(color, TFT_BLACK);
        tft.setTextDatum(TL_DATUM);
        tft.drawString(line, 6, bootLogY, 2);
        bootLogY += 19;
        if (bootLogY > 150) {
            bootLogY = 8;
            tft.fillScreen(TFT_BLACK);
        }
    }

    void drawBootProgress(int percent) {
        tft.drawRect(20, 130, 280, 14, TFT_WHITE);
        int fillW = constrain((percent * 276) / 100, 0, 276);
        tft.fillRect(22, 132, fillW, 10, TFT_GREEN);
        
        char pBuf[16];
        snprintf(pBuf, sizeof(pBuf), "%d%%", percent);
        tft.setTextDatum(MC_DATUM);
        tft.setTextColor(TFT_YELLOW, TFT_BLACK);
        tft.drawString(pBuf, 160, 118, 2);
    }

    void render(const DisplayData& d) {
        if (!checkIsDirty(d)) return;
        cache = d;
        strlcpy(cache.debugMsg, d.debugMsg, sizeof(cache.debugMsg));

        if (!spr.getPointer() || !bgSpr.getPointer()) return;

        // Full-Screen 320x170 Blueprint CHAIN EDIT Mode: dynamically hides PB1-4, PAR1-5 dials,
        // side VU meters & yellow telemetry box, then rebuilds bgSpr cleanly upon exit.
        if (d.isChainEditMode) {
            lastChainEditMode = true;
            lastRenderMode = -1;
            renderChainEditBlueprint(d);
            renderModalOverlays(d);
            spr.pushSprite(0, 0);
            return;
        }
        if (lastChainEditMode) {
            lastChainEditMode = false;
            lastRenderMode = -1;
        }

        int pbCenters[4] = {53, 124, 195, 266};
        int parCenters[5] = {46, 103, 160, 217, 274};

        int monoAlgo = 0;
        if (d.isMonoPolyActive) {
            monoAlgo = (int)(d.paramVals[0] * 4.99f);
            monoAlgo = constrain(monoAlgo, 0, 4);
        }

        if (d.isMonoPolyActive != lastMonoPolyActive ||
            (d.isMonoPolyActive && monoAlgo != lastMonoPolyAlgo) ||
            d.isVolumeMode != lastVolumeMode) {
            lastRenderMode = -1;
        }

        if (d.activeMode != lastRenderMode) {
            bgSpr.fillSprite(TFT_BLACK);
            bgSpr.setTextColor(TFT_WHITE, TFT_BLACK);
            
            bgSpr.drawFastHLine(0, 18, 320, TFT_WHITE);
            
            bgSpr.drawRect(2, 24, 10, 106, TFT_WHITE);
            bgSpr.setTextDatum(TC_DATUM);
            bgSpr.drawString("IN", 7, 132, 1);

            bgSpr.drawRect(308, 24, 10, 106, TFT_WHITE);
            bgSpr.drawString("OUT", 313, 132, 1);
            
            drawKnobStatic(bgSpr, pbCenters[0], 48, 14, "PB1");
            drawKnobStatic(bgSpr, pbCenters[1], 48, 14, "PB2");
            
            const char* pb3Label = d.isVolumeMode ? "Vol" : "PB3";
            drawKnobStatic(bgSpr, pbCenters[2], 48, 14, pb3Label);
            
            const char* pb4Label = d.isVolumeMode ? "Vol" : "PB4-14B";
            drawKnobStatic(bgSpr, pbCenters[3], 48, 14, pb4Label);
            
            const char* currentNames[5];
            if (d.isMonoPolyActive && d.activeMode == 0) {
                for (int i = 0; i < 5; i++) currentNames[i] = MONO_LABELS[monoAlgo][i];
            } else {
                int actMode = d.activeMode % 10;
                for (int i = 0; i < 5; i++) currentNames[i] = POLY_LABELS[actMode][i];
            }

            for (int i = 0; i < 5; i++) {
                drawKnobStatic(bgSpr, parCenters[i], 110, 12, currentNames[i]);
            }
            
            lastRenderMode = d.activeMode;
            lastMonoPolyActive = d.isMonoPolyActive;
            lastMonoPolyAlgo = monoAlgo;
            lastVolumeMode = d.isVolumeMode;
        }

        spr.pushImage(0, 0, 320, 170, (uint16_t*)bgSpr.getPointer());

        spr.setTextDatum(TL_DATUM);
        spr.setTextColor(TFT_WHITE, TFT_BLACK);
        
        char batBuf[32];
        if (d.isCharging) {
            snprintf(batBuf, sizeof(batBuf), "%.2fV CHARGING", d.batVoltage);
        } else {
            snprintf(batBuf, sizeof(batBuf), "%.2fV %d%%", d.batVoltage, d.batPercent);
        }
        spr.drawString(batBuf, 5, 2, 2); 

        spr.setTextDatum(TC_DATUM);
        char headerBuf[64];
        
        if (d.isVolumeMode) {
            spr.setTextColor(TFT_ORANGE, TFT_BLACK);
            snprintf(headerBuf, sizeof(headerBuf), "*** VOLUME MODE ***");
        } else if (d.isMonoPolyActive && d.activeMode == 0) {
            spr.setTextColor(TFT_CYAN, TFT_BLACK);
            snprintf(headerBuf, sizeof(headerBuf), "Mono Whammy [ T:%+d | H:%+d ]", (int)d.whammyToe, (int)d.whammyHeel);
        } else {
            spr.setTextColor(TFT_WHITE, TFT_BLACK);
            snprintf(headerBuf, sizeof(headerBuf), "%s [ T:%+d | H:%+d ]", MODE_NAMES[d.activeMode % 10], (int)d.whammyToe, (int)d.whammyHeel);
        }
        spr.drawString(headerBuf, 160, 2, 2);
        
        spr.setTextDatum(TR_DATUM);
        if (d.isKnobEditMode) {
            spr.setTextColor(DISP_COLOR_OFF, TFT_BLACK);
            spr.drawString("KNOB MODE", 318, 2, 2);
        } else {
            spr.setTextColor(d.blePedalConnected ? DISP_COLOR_ON : DISP_COLOR_OFF, TFT_BLACK);
            spr.drawString("M-vave", 318, 1, 1);
            
            spr.setTextColor(d.bleHostConnected ? DISP_COLOR_ON : DISP_COLOR_OFF, TFT_BLACK);
            spr.drawString("PC", 294, 10, 1);
            
            spr.setTextColor(d.isNuxConnected ? DISP_COLOR_ON : DISP_COLOR_OFF, TFT_BLACK);
            spr.drawString("NUX", 318, 10, 1);
        }

        spr.setTextColor(TFT_WHITE, TFT_BLACK);

        int inH = constrain((int)(d.inMeter * 104.0f), 0, 104);
        int outH = constrain((int)(d.outMeter * 104.0f), 0, 104);
        
        spr.fillRect(3, 129 - inH, 8, inH, TFT_GREEN);
        spr.fillRect(309, 129 - outH, 8, outH, TFT_GREEN);

        float pb1_norm = ((float)d.pb1 - 8192.0f) / 8191.5f;
        float pb2_norm = ((float)d.pb2 - 8192.0f) / 8191.5f;
        float pb3_norm = (float)d.pb3 / 16383.0f;
        float cc11_norm = (float)d.cc11 / 16383.0f;

        char buf[16];

        snprintf(buf, sizeof(buf), "%d%%", (int)(pb1_norm * 100.0f));
        drawKnobDynamic(spr, pbCenters[0], 48, 14, pb1_norm, true, buf);

        snprintf(buf, sizeof(buf), "%d%%", (int)(pb2_norm * 100.0f));
        drawKnobDynamic(spr, pbCenters[1], 48, 14, pb2_norm, true, buf);

        snprintf(buf, sizeof(buf), "%d%%", (int)(pb3_norm * 100.0f));
        drawKnobDynamic(spr, pbCenters[2], 48, 14, pb3_norm, false, buf);
        
        snprintf(buf, sizeof(buf), "%d%%", (int)(cc11_norm * 100.0f));
        drawKnobDynamic(spr, pbCenters[3], 48, 14, cc11_norm, false, buf);

        for (int i = 0; i < 5; i++) {
            bool isBip = false;
            float pNorm = d.paramVals[i];

            if (d.isMonoPolyActive && d.activeMode == 0 && i == 0) {
                snprintf(buf, sizeof(buf), "%s", MONO_ALGOS[monoAlgo]);
                pNorm = monoAlgo / 4.0f;
                isBip = false;
            } else if (d.activeMode == 0) {
                if (!d.isMonoPolyActive && (i == 2 || i == 3)) {
                    snprintf(buf, sizeof(buf), "%+d", (int)d.paramVals[i]);
                    pNorm = d.paramVals[i] / 24.0f;
                    isBip = true;
                } else {
                    snprintf(buf, sizeof(buf), "%.2f", d.paramVals[i]);
                    pNorm = d.paramVals[i];
                    isBip = false;
                }
            } else {
                snprintf(buf, sizeof(buf), "%.2f", d.paramVals[i]);
                isBip = (i == 0 && d.paramVals[i] < 0.0f) || (i == 0);
                pNorm = isBip ? (d.paramVals[i] / 24.0f) : d.paramVals[i];
            }

            drawKnobDynamic(spr, parCenters[i], 110, 12, constrain(pNorm, isBip ? -1.0f : 0.0f, 1.0f), isBip, buf);
        }

        int CHAIN_ORDER[10] = {};
        const int co = buildLinearChainOrder(d.routing, CHAIN_ORDER);
        int activeIndices[10];
        int activeCount = 0;
        for (int i = 0; i < co; i++) {
            int fxIdx = CHAIN_ORDER[i];
            bool isEffectActive = (fxIdx == 0)
                ? (d.fxStates[0] || d.isMonoPolyActive)
                : d.fxStates[fxIdx];
            if (isEffectActive) activeIndices[activeCount++] = fxIdx;
        }

        if (activeCount > 0) {
            int badgeW = 26;
            int totalW = (activeCount * badgeW) + ((activeCount - 1) * 2);
            int startX = (320 - totalW) / 2;

            for (int k = 0; k < activeCount; k++) {
                int fxIdx = activeIndices[k];
                int bx = startX + (k * (badgeW + 2));
                uint16_t bColor = (fxIdx == 0 && d.isMonoPolyActive) ? TFT_DARKGREY : TFT_BLUE;
                const char* bName = (fxIdx == 0 && d.isMonoPolyActive) ? "MW" : FX_NAMES[fxIdx];

                spr.fillRect(bx, 75, badgeW, 14, bColor);
                spr.setTextColor(TFT_WHITE, bColor);
                spr.setTextDatum(TC_DATUM);
                spr.drawString(bName, bx + (badgeW / 2), 79, 1);
            }
        }

        if (SHOW_TELEMETRY) {
            spr.fillRect(16, 130, 288, 38, TFT_BLACK); 
            spr.drawRect(16, 130, 288, 38, TFT_YELLOW);
            
            spr.setTextDatum(TL_DATUM);
            spr.setTextColor(TFT_YELLOW, TFT_BLACK);
            
            char line1[128];
            snprintf(line1, sizeof(line1), "CPU0:%d%% CPU1:%d%% | SR:%luHz | LAT:%ums", 
                     (int)d.dspCoreLoad, (int)d.ctrlCoreLoad, (unsigned long)d.sampleRate,
                     (unsigned int)d.peakLatency);
                     
            char line2[128];
            snprintf(line2, sizeof(line2), "RAM:%uK PS:%uK RXo:%u TXu:%u | %s", 
                     (unsigned int)(d.freeSRAM / 1024), (unsigned int)(d.freePSRAM / 1024), 
                     (unsigned int)d.rxOverflows, (unsigned int)d.txUnderflows, d.debugMsg);

            char line3[128];
            snprintf(line3, sizeof(line3), "Pk:%lu Err:%lu Stk:%u/%uB",
                     (unsigned long)d.peakDspCyc, 
                     (unsigned long)(d.rxErrors + d.txErrors), 
                     (unsigned int)d.stackWatermark, 
                     (unsigned int)d.lutStackWatermark);

            spr.drawString(line1, 20, 132, 1);
            spr.drawString(line2, 20, 144, 1);
            
            uint32_t dspBudgetCyc = (d.sampleRate == 96000) ? 160000u : 320000u;
            if (d.peakDspCyc > dspBudgetCyc || d.underflows > 0 || d.rxErrors > 0 || d.txErrors > 0) {
                spr.setTextColor(TFT_RED, TFT_BLACK);
            }
            spr.drawString(line3, 20, 156, 1);
            spr.setTextColor(TFT_YELLOW, TFT_BLACK);
        }

        renderModalOverlays(d);
        spr.pushSprite(0, 0);
    }
};

#endif
#endif
