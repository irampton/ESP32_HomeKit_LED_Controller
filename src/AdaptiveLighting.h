#ifndef ADAPTIVE_LIGHTING_H
#define ADAPTIVE_LIGHTING_H

#ifndef ADAPTIVE_LIGHTING_DEFINE_CHARACTERISTICS
#define CUSTOM_CHAR_HEADER
#define ADAPTIVE_LIGHTING_UNDEFINE_CUSTOM_CHAR_HEADER
#endif

#include <HomeSpan.h>
#include <vector>

#include "LEDController.h"

// HomeKit Adaptive Lighting characteristics.  These are part of Apple's
// characteristic-value-transition protocol but are not built into HomeSpan.
CUSTOM_CHAR_TLV8(SupportedCharacteristicValueTransitionConfiguration,
                 00000144-0000-1000-8000-0026BB765291, PR);
CUSTOM_CHAR_TLV8(CharacteristicValueTransitionControl,
                 00000143-0000-1000-8000-0026BB765291, PR + PW + WR);
CUSTOM_CHAR(CharacteristicValueActiveTransitionCount,
            0000024B-0000-1000-8000-0026BB765291, PR + EV, UINT8, 0, 0, 255, true);

#ifdef ADAPTIVE_LIGHTING_UNDEFINE_CUSTOM_CHAR_HEADER
#undef CUSTOM_CHAR_HEADER
#undef ADAPTIVE_LIGHTING_UNDEFINE_CUSTOM_CHAR_HEADER
#endif

class AdaptiveLightingController {
public:
    AdaptiveLightingController( SpanCharacteristic *brightness,
                                SpanCharacteristic *colorTemperature,
                                LEDController *ledController );

    bool handleTransitionControlWrite();
    void disable();
    void loop();
    void brightnessChanged();

    SpanCharacteristic *transitionControlCharacteristic() const;

private:
    struct TransitionPoint {
        float temperatureMired;
        float brightnessAdjustment;
        uint32_t transitionMs;
        uint32_t durationMs;
    };

    SpanCharacteristic *brightness;
    SpanCharacteristic *colorTemperature;
    LEDController *ledController;
    SpanCharacteristic *supportedConfiguration;
    SpanCharacteristic *transitionControl;
    SpanCharacteristic *activeTransitionCount;

    std::vector<TransitionPoint> curve;
    std::vector<uint8_t> activeConfiguration;
    std::vector<uint8_t> transitionId;
    std::vector<uint8_t> transitionStart;
    std::vector<uint8_t> transitionId3;
    uint32_t adjustmentIID = 0;
    uint32_t minAdjustment = 0;
    uint32_t maxAdjustment = 100;
    uint32_t updateIntervalMs = 60000;
    uint32_t notifyIntervalMs = 600000;
    uint32_t transitionReceivedMs = 0;
    uint32_t lastUpdateMs = 0;
    uint32_t lastNotifyMs = 0;
    uint64_t transitionReceiptUnixMs = 0;
    bool active = false;
    bool writeResponsePending = false;
    bool restorePending = false;
    bool timeSyncStarted = false;

    void buildSupportedConfiguration();
    bool parseTransitionUpdate( const TLV8 &request,
                                uint32_t initialElapsedMs = 0,
                                bool persist = true );
    void setControlResponse( uint8_t responseTag, bool activationResponse = false );
    void setCurrentStatus();
    void applyCurrentTemperature( bool notifyHomeKit );
    void saveSchedule();
    void loadSchedule();
    void clearSavedSchedule();
    void finishPendingRestore();
};

#endif
