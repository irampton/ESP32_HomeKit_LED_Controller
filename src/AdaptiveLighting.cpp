#define ADAPTIVE_LIGHTING_DEFINE_CHARACTERISTICS
#include "AdaptiveLighting.h"

#include <algorithm>
#include <cstring>

namespace {

constexpr uint8_t TAG_READ_TRANSITION = 0x01;
constexpr uint8_t TAG_UPDATE_TRANSITION = 0x02;

uint32_t readUInt( const TLV8 &tlv, uint8_t tag, uint32_t fallback = 0 ) {
    auto item = tlv.find( tag );
    return item == tlv.end() ? fallback : item->getVal<uint32_t>();
}

std::vector<uint8_t> readBytes( const TLV8 &tlv, uint8_t tag ) {
    auto item = tlv.find( tag );
    if( item == tlv.end()) {
        return {};
    }
    return std::vector<uint8_t>( item->get(), item->get() + item->getLen());
}

float readFloat( const TLV8 &tlv, uint8_t tag ) {
    auto item = tlv.find( tag );
    if( item == tlv.end() || item->getLen() != sizeof( float )) {
        return 0.0f;
    }

    uint32_t bits = item->getVal<uint32_t>();
    float value;
    memcpy( &value, &bits, sizeof( value ));
    return value;
}

bool unpackItem( const TLV8 &parent, uint8_t tag, TLV8 &child ) {
    auto item = parent.find( tag );
    return item != parent.end() && child.unpack( item ) == 0;
}

}    // namespace

AdaptiveLightingController::AdaptiveLightingController( SpanCharacteristic *brightness,
                                                        SpanCharacteristic *colorTemperature,
                                                        LEDController *ledController )
    : brightness( brightness ), colorTemperature( colorTemperature ), ledController( ledController ) {
    supportedConfiguration =
        new Characteristic::SupportedCharacteristicValueTransitionConfiguration();
    transitionControl = new Characteristic::CharacteristicValueTransitionControl();
    activeTransitionCount = new Characteristic::CharacteristicValueActiveTransitionCount( 0 );
    buildSupportedConfiguration();
}

SpanCharacteristic *AdaptiveLightingController::transitionControlCharacteristic() const {
    return transitionControl;
}

void AdaptiveLightingController::buildSupportedConfiguration() {
    TLV8 brightnessConfiguration;
    brightnessConfiguration.add( 0x01, brightness->getIID());
    brightnessConfiguration.add( 0x02, 0x01 );

    TLV8 temperatureConfiguration;
    temperatureConfiguration.add( 0x01, colorTemperature->getIID());
    temperatureConfiguration.add( 0x02, 0x02 );

    TLV8 supported;
    supported.add( 0x01, brightnessConfiguration );
    supported.add( 0x00 );
    supported.add( 0x01, temperatureConfiguration );
    supportedConfiguration->setTLV( supported, false );
}

bool AdaptiveLightingController::handleTransitionControlWrite() {
    TLV8 request;
    if( transitionControl->getNewTLV( request ) == 0 ) {
        LOG0( "Adaptive Lighting: transition request was empty or invalid TLV8\n" );
        return false;
    }

    if( request.find( TAG_UPDATE_TRANSITION ) != request.end()) {
        if( !parseTransitionUpdate( request )) {
            LOG0( "Adaptive Lighting: could not parse transition update\n" );
            return false;
        }
        setControlResponse( TAG_UPDATE_TRANSITION, active );
        return true;
    }

    if( request.find( TAG_READ_TRANSITION ) != request.end()) {
        setControlResponse( TAG_READ_TRANSITION );
        return true;
    }

    LOG0( "Adaptive Lighting: unsupported transition-control request\n" );
    return false;
}

bool AdaptiveLightingController::parseTransitionUpdate( const TLV8 &request ) {
    TLV8 update;
    TLV8 configuration;
    if( !unpackItem( request, TAG_UPDATE_TRANSITION, update ) ||
        !unpackItem( update, 0x01, configuration )) {
        LOG0( "Adaptive Lighting: missing update configuration\n" );
        return false;
    }

    const uint32_t targetIID = readUInt( configuration, 0x01 );
    if( targetIID != colorTemperature->getIID()) {
        LOG0( "Adaptive Lighting: target IID %lu does not match ColorTemperature IID %lu\n",
              static_cast<unsigned long>( targetIID ),
              static_cast<unsigned long>( colorTemperature->getIID()));
        return false;
    }

    // A configuration containing only the target IID disables the transition.
    if( configuration.find( 0x03 ) == configuration.end()) {
        disable();
        return true;
    }

    TLV8 parameters;
    TLV8 curveConfiguration;
    if( !unpackItem( configuration, 0x02, parameters ) ||
        !unpackItem( configuration, 0x05, curveConfiguration )) {
        LOG0( "Adaptive Lighting: missing parameters or transition curve\n" );
        return false;
    }

    std::vector<TransitionPoint> parsedCurve;
    for( auto item = curveConfiguration.begin(); item != curveConfiguration.end(); ++item ) {
        if( item->getTag() != 0x01 ) {
            continue;
        }

        TLV8 entry;
        if( entry.unpack( item ) != 0 ) {
            LOG0( "Adaptive Lighting: malformed curve entry\n" );
            return false;
        }

        TransitionPoint point{
            readFloat( entry, 0x02 ),
            readFloat( entry, 0x01 ),
            readUInt( entry, 0x03 ),
            0,
        };

        // Apple's duration field belongs to the preceding point in the curve.
        if( !parsedCurve.empty()) {
            parsedCurve.back().durationMs = readUInt( entry, 0x04 );
        }
        parsedCurve.push_back( point );
    }

    TLV8 multiplierRange;
    if( !unpackItem( curveConfiguration, 0x03, multiplierRange ) || parsedCurve.size() < 2 ) {
        LOG0( "Adaptive Lighting: missing brightness range or insufficient curve points\n" );
        return false;
    }

    curve = std::move( parsedCurve );
    activeConfiguration.resize( configuration.pack_size());
    configuration.pack( activeConfiguration.data());
    transitionId = readBytes( parameters, 0x01 );
    transitionStart = readBytes( parameters, 0x02 );
    transitionId3 = readBytes( parameters, 0x03 );
    adjustmentIID = readUInt( curveConfiguration, 0x02 );
    minAdjustment = readUInt( multiplierRange, 0x01, 0 );
    maxAdjustment = readUInt( multiplierRange, 0x02, 100 );
    updateIntervalMs = readUInt( configuration, 0x06, 60000 );
    notifyIntervalMs = readUInt( configuration, 0x08, 600000 );

    if( adjustmentIID != brightness->getIID() || transitionId.empty() || transitionStart.empty()) {
        LOG0( "Adaptive Lighting: invalid brightness IID or transition identifiers\n" );
        disable();
        return false;
    }

    transitionReceivedMs = millis();
    lastUpdateMs = transitionReceivedMs - updateIntervalMs;
    lastNotifyMs = transitionReceivedMs;
    active = true;
    activeTransitionCount->setVal( 1 );
    applyCurrentTemperature( false );
    LOG0( "Adaptive Lighting: enabled with %u curve points\n",
          static_cast<unsigned>( curve.size()));
    return true;
}

void AdaptiveLightingController::setControlResponse( uint8_t responseTag, bool activationResponse ) {
    TLV8 response;

    if( active && responseTag == TAG_READ_TRANSITION ) {
        response.add( responseTag, activeConfiguration.size(), activeConfiguration.data());
    } else if( active ) {
        TLV8 parameters;
        parameters.add( 0x01, transitionId.size(), transitionId.data());
        parameters.add( 0x02, transitionStart.size(), transitionStart.data());
        if( !transitionId3.empty()) {
            parameters.add( 0x03, transitionId3.size(), transitionId3.data());
        }

        TLV8 status;
        status.add( 0x01, colorTemperature->getIID());
        status.add( 0x02, parameters );
        status.add( 0x03,
                    static_cast<uint64_t>( activationResponse ? 0 : millis() - transitionReceivedMs ));

        TLV8 statusContainer;
        statusContainer.add( 0x01, status );
        response.add( responseTag, statusContainer );
    } else {
        response.add( responseTag );
    }

    // Transition Control has write-response permission, so this value is returned
    // directly to the Home hub that sent the schedule.
    transitionControl->setTLV( response, false );
    writeResponsePending = true;
}

void AdaptiveLightingController::setCurrentStatus() {
    TLV8 statusContainer;
    if( active ) {
        TLV8 parameters;
        parameters.add( 0x01, transitionId.size(), transitionId.data());
        parameters.add( 0x02, transitionStart.size(), transitionStart.data());
        if( !transitionId3.empty()) {
            parameters.add( 0x03, transitionId3.size(), transitionId3.data());
        }

        TLV8 status;
        status.add( 0x01, colorTemperature->getIID());
        status.add( 0x02, parameters );
        status.add( 0x03, static_cast<uint64_t>( millis() - transitionReceivedMs ));
        statusContainer.add( 0x01, status );
    }
    transitionControl->setTLV( statusContainer, false );
}

void AdaptiveLightingController::disable() {
    if( active ) {
        active = false;
        activeTransitionCount->setVal( 0 );
        LOG0( "Adaptive Lighting: disabled\n" );
    }
    curve.clear();
    activeConfiguration.clear();
    transitionId.clear();
    transitionStart.clear();
    transitionId3.clear();
}

void AdaptiveLightingController::brightnessChanged() {
    if( active ) {
        applyCurrentTemperature( false );
    }
}

void AdaptiveLightingController::loop() {
    if( writeResponsePending ) {
        writeResponsePending = false;
        setCurrentStatus();
    }

    if( !active || millis() - lastUpdateMs < updateIntervalMs ) {
        return;
    }

    lastUpdateMs = millis();
    const bool notify = millis() - lastNotifyMs >= notifyIntervalMs;
    applyCurrentTemperature( notify );
    if( notify ) {
        lastNotifyMs = millis();
    }
}

void AdaptiveLightingController::applyCurrentTemperature( bool notifyHomeKit ) {
    if( !active || curve.size() < 2 ) {
        return;
    }

    const uint32_t elapsed = millis() - transitionReceivedMs;
    uint64_t pointTime = curve.front().transitionMs;
    float temperature = curve.front().temperatureMired;
    float adjustment = curve.front().brightnessAdjustment;
    bool found = false;

    for( size_t i = 0; i + 1 < curve.size(); ++i ) {
        const TransitionPoint &lower = curve[i];
        const TransitionPoint &upper = curve[i + 1];
        const uint64_t holdEnd = pointTime + lower.durationMs;
        const uint64_t transitionEnd = holdEnd + upper.transitionMs;

        if( elapsed <= holdEnd ) {
            temperature = lower.temperatureMired;
            adjustment = lower.brightnessAdjustment;
            found = true;
            break;
        }

        if( elapsed <= transitionEnd ) {
            const float progress = upper.transitionMs == 0
                                       ? 1.0f
                                       : static_cast<float>( elapsed - holdEnd ) / upper.transitionMs;
            temperature = lower.temperatureMired +
                          ( upper.temperatureMired - lower.temperatureMired ) * progress;
            adjustment = lower.brightnessAdjustment +
                         ( upper.brightnessAdjustment - lower.brightnessAdjustment ) * progress;
            found = true;
            break;
        }

        pointTime = transitionEnd;
    }

    if( !found ) {
        disable();
        return;
    }

    const int brightnessValue = std::clamp( brightness->getVal(),
                                            static_cast<int>( minAdjustment ),
                                            static_cast<int>( maxAdjustment ));
    const int minMired = ( 1000000 + TEMP_MAX - 1 ) / TEMP_MAX;
    const int maxMired = 1000000 / TEMP_MIN;
    const int mired = std::clamp(
        static_cast<int>( lroundf( temperature + adjustment * brightnessValue )),
        minMired,
        maxMired );

    colorTemperature->setVal( mired, notifyHomeKit );
    ledController->setColorTemperature( 1000000 / mired );
}
